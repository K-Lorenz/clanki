(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const panel = $("arbeitsraum"), inputs = [...panel.querySelectorAll("[data-zone-axis]")];
  const fmt = number => Number.isFinite(number) ? Number(number.toFixed(1)).toLocaleString("de-DE") : "–";
  const equal = (a, b) => JSON.stringify(a) === JSON.stringify(b);
  const validPoint = p => Array.isArray(p) && p.length === 3 && p.every(v => Number.isFinite(v) && Math.abs(v) <= 2000);
  let saved, draft, revision, zi = -1, pi = -1, busy = false, arm = {};
  const zones = () => draft?.arm_workspace.zones ?? [];
  const zone = () => zones()[zi];
  const points = () => zone()?.points_mm ?? [];
  const dirty = () => Boolean(draft && !equal(draft, saved));

  function notice(text, error = false) {
    $("zone-state").textContent = text;
    $("zone-state").dataset.error = String(error);
  }
  async function request(url, body) {
    const options = {cache: "no-store", signal: AbortSignal.timeout(15000)};
    if (body) Object.assign(options, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
    const response = await fetch(url, options);
    const value = await response.json();
    if (!response.ok) throw new Error(value.error || "Serverfehler " + response.status);
    return value;
  }
  function bounds(points) {
    const valid = points.filter(validPoint);
    if (!valid.length) return null;
    return {
      min: [0, 1, 2].map(i => Math.min(...valid.map(p => p[i]))),
      max: [0, 1, 2].map(i => Math.max(...valid.map(p => p[i])))
    };
  }
  function problem() {
    if (!draft) return "";
    const names = new Set();
    for (const [i, zone] of zones().entries()) {
      const name = zone.name.trim(), prefix = (name || "Zone " + (i + 1)) + " · ";
      if (!name || names.has(name)) return prefix + "einen eindeutigen Namen eingeben.";
      names.add(name);
      if (zone.points_mm.length < 2) return prefix + "mindestens zwei Punkte erfassen.";
      if (!zone.points_mm.every(validPoint)) return prefix + "für jeden Punkt X, Y und Z von −2000 bis 2000 mm eingeben.";
      const box = bounds(zone.points_mm);
      const flat = ["X", "Y", "Z"].filter((_, j) => box.max[j] === box.min[j]);
      if (flat.length) return prefix + "Ausdehnung fehlt in " + flat.join(", ") + ".";
    }
    for (const input of panel.querySelectorAll("[data-work-field],[data-grasp-field]")) {
      const key = input.dataset.workField ?? input.dataset.graspField;
      const v = (input.dataset.workField ? draft.arm_workspace : draft.grasp_settings)[key];
      const zeroAllowed = key === "clearance_mm" || key === "max_skew_deg";
      if (!Number.isFinite(v) || (zeroAllowed ? v < 0 : v <= 0) || v > Number(input.max))
        return "Bitte den Wert für „" + input.parentElement.textContent.trim() + "“ korrigieren.";
    }
    return "";
  }
  function controls() {
    const off = busy || !draft, missing = !zone(), noPoint = !points()[pi];
    panel.querySelectorAll("input,select,button:not([data-cal-action])").forEach(element => { element.disabled = off; });
    $("zone-reload").disabled = busy;
    $("zone-list").disabled = off || !zones().length;
    $("zone-remove").disabled = off || missing;
    $("zone-add").disabled = off || zones().length >= 32;
    const full = points().length >= 256;
    const reasons = arm.blocked || {};
    const noReading = !arm.arm_available || Boolean(reasons.position);
    $("zone-capture").disabled = off || missing || full || noReading;
    $("zone-point-add").disabled = off || missing || full;
    $("zone-remeasure").disabled = off || noPoint || noReading;
    $("zone-move").disabled = off || !arm.arm_available || Boolean(reasons.move_point) || !validPoint(points()[pi]);
    $("zone-move").title = reasons.move_point || "";
    $("zone-capture").title = $("zone-remeasure").title = reasons.position || "";
    $("zone-point-remove").disabled = off || noPoint;
    $("zone-points").disabled = off || noPoint;
    inputs.forEach(input => { input.disabled = off || noPoint; });
    const saveReason = dirty() && reasons.save;
    $("zone-save").disabled = off || !dirty() || Boolean(problem()) || Boolean(saveReason);
    $("zone-save-reason").textContent = saveReason || "";
    $("zone-save-reason").hidden = !saveReason;
  }
  function options(select, labels, index, empty) {
    select.replaceChildren(...(labels.length ? labels : [empty]).map((label, i) => new Option(label, i)));
    select.selectedIndex = Math.max(0, index);
  }
  function fillLists() {
    options($("zone-list"), zones().map((z, i) => "S" + (i + 1) + " · " + (z.name || "Ohne Namen")), zi, "Keine Sperrzonen");
    options($("zone-points"), points().map((p, i) => (i + 1) + " · " + p.map(fmt).join(" / ") + " mm"), pi, "Noch keine Messpunkte");
  }
  function fillPoint() {
    fillLists();
    $("zone-editor").hidden = !zone();
    $("zone-name").value = zone()?.name ?? "";
    inputs.forEach((input, i) => { input.value = points()[pi]?.[i] ?? ""; });
    controls(); redraw();
  }
  function changed() {
    const error = problem();
    notice(error || (dirty() ? "Entwurf · Änderungen werden mit dem Speichern aktiv."
      : "Gespeicherter Arbeitsraum · " + zones().length + " Sperrzonen."), Boolean(error));
    controls(); redraw();
  }
  function adopt(response) {
    saved = {arm_workspace: response.arm_workspace, grasp_settings: response.grasp_settings};
    draft = JSON.parse(JSON.stringify(saved));
    revision = response.revision;
    zi = Math.min(Math.max(zi, 0), zones().length - 1);
    pi = Math.min(Math.max(pi, 0), points().length - 1);
    panel.querySelectorAll("[data-work-field],[data-grasp-field]").forEach(input => {
      input.value = input.dataset.workField ? draft.arm_workspace[input.dataset.workField] : draft.grasp_settings[input.dataset.graspField];
    });
    fillPoint(); changed();
  }
  async function load() {
    if (busy || (dirty() && !confirm("Ungespeicherte Änderungen an Sperrzonen und Greifer verwerfen?"))) return;
    busy = true; controls();
    try { adopt(await request("/armcal/workspace")); }
    catch (error) { notice("Arbeitsraum konnte nicht geladen werden: " + error.message, true); }
    finally { busy = false; controls(); }
  }
  $("zone-reload").addEventListener("click", load);
  $("zone-save").addEventListener("click", async () => {
    if (busy || !dirty() || problem()) return;
    busy = true; controls();
    try {
      adopt(await request("/armcal/workspace", {...draft, revision}));
      notice("Arbeitsraum und Greifer gespeichert · " + zones().length + " aktive Sperrzonen.");
    } catch (error) { notice("Speichern fehlgeschlagen: " + error.message, true); }
    finally { busy = false; controls(); }
  });
  $("zone-list").addEventListener("change", event => { zi = event.target.selectedIndex; pi = points().length ? 0 : -1; fillPoint(); });
  $("zone-points").addEventListener("change", event => { pi = event.target.selectedIndex; fillPoint(); });
  $("zone-add").addEventListener("click", () => {
    let n = 1;
    while (zones().some(z => z.name === "Zone " + n)) n++;
    zones().push({name: "Zone " + n, points_mm: []}); zi = zones().length - 1; pi = -1;
    fillPoint(); changed(); $("zone-name").focus(); $("zone-name").select();
  });
  $("zone-remove").addEventListener("click", () => {
    zones().splice(zi, 1); zi = Math.min(zi, zones().length - 1); pi = points().length ? 0 : -1;
    fillPoint(); changed();
  });
  $("zone-name").addEventListener("input", event => { zone().name = event.target.value; fillLists(); changed(); });
  function appendPoint(p) {
    points().push(p); pi = points().length - 1; fillPoint(); changed();
  }
  $("zone-point-add").addEventListener("click", () => { appendPoint([null, null, null]); inputs[0].focus(); });
  $("zone-point-remove").addEventListener("click", () => {
    points().splice(pi, 1); pi = Math.min(pi, points().length - 1); fillPoint(); changed();
  });
  inputs.forEach((input, axis) => input.addEventListener("input", () => {
    points()[pi][axis] = Number.isFinite(input.valueAsNumber) ? input.valueAsNumber : null;
    fillLists(); changed();
  }));
  panel.querySelectorAll("[data-work-field],[data-grasp-field]").forEach(input => input.addEventListener("input", () => {
    const section = input.dataset.workField ? draft.arm_workspace : draft.grasp_settings;
    section[input.dataset.workField ?? input.dataset.graspField] = Number.isFinite(input.valueAsNumber) ? input.valueAsNumber : null;
    changed();
  }));
  async function measure(replace) {
    busy = true; controls();
    try {
      const result = await request("/armcal/position");
      if (!validPoint(result.arm_mm)) throw new Error("Keine gültige Armposition.");
      if (replace) { points()[pi] = result.arm_mm; fillPoint(); changed(); }
      else appendPoint(result.arm_mm);
      $("zone-arm-status").textContent = "Armposition als Punkt " + (pi + 1) + " übernommen.";
    } catch (error) { $("zone-arm-status").textContent = error.message; }
    finally { busy = false; controls(); }
  }
  $("zone-capture").addEventListener("click", () => measure(false));
  $("zone-remeasure").addEventListener("click", () => measure(true));
  $("zone-move").addEventListener("click", async () => {
    if ($("zone-move").disabled) return;
    busy = true; controls();
    try {
      const result = await request("/armcal/control", {action: "move_point", point_mm: [...points()[pi]]});
      window.dispatchEvent(new CustomEvent("clanki-workspace-control", {detail: result}));
      $("zone-arm-status").textContent = result.message || "Anfahren gestartet.";
    } catch (error) { $("zone-arm-status").textContent = error.message; }
    finally { busy = false; controls(); }
  });
  window.addEventListener("clanki-arm-status", event => {
    const next = event.detail;
    if (next.loose !== arm.loose || next.arm_available !== arm.arm_available || next.message !== arm.message)
      $("zone-arm-status").textContent = next.message || (next.arm_available ? (next.loose ? "Motoren gelöst." : "Motoren fest.") : "Kein Arm verbunden.");
    arm = next; controls();
  });

  function boxCorners(box) {
    const [x0, y0, z0] = box.min, [x1, y1] = box.max;
    return [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0]];
  }
  function plotPoints() {
    const active = saved?.arm_workspace.zones ?? [];
    return [...active, ...zones()].flatMap(z => {
      const points = z.points_mm.filter(validPoint), b = bounds(points);
      return b ? [...points, ...boxCorners(b)] : [];
    });
  }
  function drawFootprints(ctx, project) {
    if (!saved) return;
    const active = saved.arm_workspace.zones;
    function box(z, index, pending) {
      const b = bounds(z.points_mm);
      if (!b) return;
      const polygon = boxCorners(b).map(project);
      ctx.fillStyle = pending ? "rgba(255,195,103,.13)" : "rgba(255,110,121,.19)";
      ctx.strokeStyle = pending ? "#ffd381" : "#ff8590";
      ctx.setLineDash(pending ? [5, 3] : []); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(...polygon[0]);
      for (const p of polygon.slice(1)) ctx.lineTo(...p);
      ctx.closePath(); ctx.fill(); ctx.stroke();
      const [x, y] = polygon.reduce((a, b) => a[1] < b[1] ? a : b);
      ctx.fillStyle = ctx.strokeStyle; ctx.fillText("S" + (index + 1), x + 3, y + 14);
    }
    ctx.save();
    active.forEach((z, i) => box(z, i, false));
    zones().forEach((z, i) => {
      if (!active.some(a => equal(a.points_mm, z.points_mm))) box(z, i, true);
    });
    points().forEach((p, i) => {
      if (!validPoint(p)) return;
      const [x, y] = project(p);
      ctx.beginPath(); ctx.arc(x, y, i === pi ? 5 : 2.5, 0, 2 * Math.PI);
      ctx.fillStyle = i === pi ? "#fff" : "#ffc367"; ctx.fill();
    });
    ctx.restore();
  }
  function redraw() {
    $("zone-legend").hidden = !plotPoints().length;
    const b = bounds(points());
    let text = "Durchgezogen: gespeichert. Gestrichelt: Entwurf.";
    if (b) {
      const dimensions = b.max.map((v, i) => fmt(v - b.min[i])).join(" × ");
      text += " Auswahl: " + dimensions + " mm (X × Y × Z), Z von " + fmt(b.min[2]) + " bis " + fmt(b.max[2]) + " mm.";
    }
    $("zone-dimensions").textContent = text;
    window.dispatchEvent(new Event("clanki-workspace-changed"));
  }
  function volumes() {
    const active = saved?.arm_workspace.zones ?? [];
    return [...active.map(z => ({...bounds(z.points_mm), name: z.name, pending: false})),
      ...zones().filter(z => !active.some(a => equal(a.points_mm, z.points_mm)))
        .map(z => ({...bounds(z.points_mm), name: z.name, pending: true}))].filter(zone => zone.min && zone.max);
  }
  window.clankiWorkspace = {dirty, plotPoints, drawFootprints, volumes};
  load();
})();
