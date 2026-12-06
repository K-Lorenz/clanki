(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const root = $("calibration");
  const corners = ["Schraube rechts oben", "Rechts unten", "Links unten", "Links oben"];
  const measures = [["cal-length", "table_length_mm", 1], ["cal-width", "table_width_mm", 3]];
  const colors = {corner: "#8bd1ff", grid: "#5197ad", probe: "#ffcc70", grip: "#79e4bd", camera: "#ceb2ff", armBase: "#e0f785"};
  const isPoint = point => Array.isArray(point) && point.length >= 2 && point.slice(0, 2).every(Number.isFinite);
  const copy = value => JSON.parse(JSON.stringify(value));
  const fmt = number => Number(number.toFixed(1)).toLocaleString("de-DE");
  const field = id => $(id).value === "" ? null : $(id).valueAsNumber;
  const setField = (id, value) => { $(id).value = value ?? ""; };
  let draft, saved, revision, calibrated = false, selected = 0, preview, probePixel = null;
  let savedTableZ = null;
  let liveArm = null, liveArmExpiry;
  let frame, frameRect, frameLive = false, status = {}, busyAction = false, saving = false, loading = false;
  let retryPreview = false, statusUnavailable = false;
  let previewTimer, generation = 0, previewController, toolListKey = "", statusInFlight = false;
  const dirty = () => draft && JSON.stringify(draft) !== JSON.stringify(saved);

  function message(id, text, error = false) {
    const element = $(id);
    if (!element) return;
    if (element.textContent !== text) element.textContent = text;
    element.dataset.error = String(error);
  }

  async function api(url, data, signal) {
    const options = {cache: "no-store", signal: signal || AbortSignal.timeout(15000)};
    if (data !== undefined) Object.assign(options, {
      method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(data)
    });
    let response, value;
    try {
      response = await fetch(url, options);
      value = await response.json();
    } catch (error) {
      if (options.signal.aborted) throw new Error("Zeitlimit erreicht. Verbindung zu Clanki prüfen.");
      if (error instanceof SyntaxError) throw new Error("Ungültige Serverantwort (HTTP " + response.status + ").");
      throw new Error("Verbindung zu Clanki unterbrochen. Netzwerkverbindung prüfen.");
    }
    if (!response.ok) {
      const error = new Error(value.error || "Serverfehler " + response.status);
      error.retryable = response.status >= 500;
      throw error;
    }
    return value;
  }

  function normalized(source) {
    const result = copy(source);
    result.raw_pixels = corners.map((_, i) => result.raw_pixels?.[i] ?? null);
    result.arm_mm = corners.map((_, i) => result.arm_mm?.[i] ?? [null, null]);
    result.pick_offset_mm = result.pick_offset_mm ?? [0, 0];
    return result;
  }

  function edge(points, index) {
    if (!isPoint(points?.[0]) || !isPoint(points[index])) return null;
    return [points[index][0] - points[0][0], points[index][1] - points[0][1]];
  }
  function tableFrame(points) {
    const vector = edge(points, 1);
    const length = vector && Math.hypot(...vector);
    if (!length) return null;
    const [x, y] = vector.map(v => v / length);
    return {origin_mm: points[0], x_axis: [x, y], y_axis: [y, -x]};
  }
  function tablePoint(arm, frame) {
    if (!isPoint(arm) || !frame) return null;
    const x = arm[0] - frame.origin_mm[0], y = arm[1] - frame.origin_mm[1];
    return [frame.x_axis, frame.y_axis].map(axis => x * axis[0] + y * axis[1]);
  }
  function updateMeasures() {
    for (const [id, key, index] of measures) {
      const axis = edge(draft.arm_mm, index);
      draft[key] = axis ? Math.hypot(...axis) : null;
      $(id).setCustomValidity("");
      setField(id, axis ? Number(draft[key].toFixed(6)) : null);
    }
  }
  const singleFields = {
    "cal-curvature": ["curvature", 1], "cal-camera-x": ["camera_x_m", 1000],
    "cal-camera-y": ["camera_y_m", 1000], "cal-camera-gap": ["camera_gap_m", 1000],
    "cal-side": ["grip_side_mm", 1], "cal-grab": ["grab_table_mm", 1]
  };
  function fillCorner() {
    const arm = draft.arm_mm[selected], pixel = draft.raw_pixels[selected];
    ["cal-cx", "cal-cy", "cal-cz"].forEach((id, i) => setField(id, arm?.[i]));
    ["cal-u", "cal-v"].forEach((id, i) => setField(id, pixel?.[i]));
    $("cal-corner-title").textContent = (selected + 1) + " · " + corners[selected];
    document.querySelectorAll("[data-mark]").forEach((button, i) => {
      button.setAttribute("aria-pressed", String(i === selected));
      button.dataset.complete = String(isPoint(draft.raw_pixels[i]) && isPoint(draft.arm_mm[i]));
    });
  }
  function fill() {
    $("cal-camera-gap").setCustomValidity("");
    for (const [id, [key, scale]] of Object.entries(singleFields))
      setField(id, draft[key] == null ? null : Number((draft[key] * scale).toFixed(8)));
    $("cal-k-slider").value = draft.curvature ?? 0;
    $("cal-mirror-x").checked = Boolean(draft.mirror_x);
    $("cal-mirror-y").checked = Boolean(draft.mirror_y);
    for (const [id, key] of measures) {
      $(id).setCustomValidity("");
      setField(id, Number.isFinite(draft[key]) ? Number(draft[key].toFixed(6)) : null);
    }
    setField("cal-dx", draft.pick_offset_mm[0]); setField("cal-dy", draft.pick_offset_mm[1]);
    fillCorner();
  }
  function geometryReady() {
    return draft && isPoint(draft.image_size) && draft.raw_pixels.every(isPoint) && draft.arm_mm.every(isPoint);
  }
  function invalidInput() {
    return Array.from(root.querySelectorAll('input[type=number]:not(#cal-probe-height)')).find(input =>
      !input.closest("#arbeitsraum") && !input.validity.valid);
  }
  function invalidPixel() {
    if (virtualCorners() || !isPoint(draft?.image_size)) return "";
    const index = draft.raw_pixels.findIndex(p => isPoint(p) && p.some((v, i) => v < 0 || v > draft.image_size[i] - 1));
    return index < 0 ? "" : "Bildpunkt " + (index + 1) + " liegt außerhalb des Kamerabilds.";
  }
  function controls() {
    const blocked = saving || busyAction;
    const reasons = status.blocked || {};
    root.querySelectorAll("input,[data-mark],#cal-clear").forEach(control => {
      if (!control.closest("#arbeitsraum")) control.disabled = !draft;
    });
    const virtual = virtualCorners();
    for (const [i, id] of ["cal-u", "cal-v"].entries()) {
      const input = $(id);
      if (virtual || !isPoint(draft?.image_size)) {
        input.removeAttribute("min"); input.removeAttribute("max");
      } else {
        input.min = 0; input.max = draft.image_size[i] - 1;
      }
    }
    const saveReason = dirty() && (reasons.save || invalidPixel() || (!geometryReady() && "Zum Speichern alle vier Eckpunkte vervollständigen.")
      || (invalidInput() && "Bitte die markierten Zahlenfelder korrigieren."));
    $("cal-save").disabled = blocked || !dirty() || Boolean(saveReason);
    message("cal-save-reason", saveReason || "");
    $("cal-save-reason").hidden = !saveReason;
    $("cal-read").disabled = !draft || blocked || status.arm_available === false || Boolean(reasons.position);
    $("cal-read").title = reasons.position || "";
    root.querySelectorAll("[data-cal-action]").forEach(button => {
      const action = button.dataset.calAction;
      const physical = ["loose", "auto", "grip", "reset"].includes(action);
      const needsSave = ["grip", "auto"].includes(action) && (!draft || dirty() || window.clankiWorkspace?.dirty());
      button.title = reasons[action] || (needsSave ? "Zuerst die Einmessung und geänderte Greiferwerte speichern." : "");
      button.disabled = blocked || (physical && status.arm_available === false) || Boolean(button.title);
    });
  }
  function draftNotice() {
    message("cal-state", dirty() ? "Entwurf · Änderungen noch nicht gespeichert."
      : calibrated ? "Gespeicherte Einmessung geladen." : "Noch keine Einmessung gespeichert.");
    controls();
  }
  async function fetchPreview(current, quiet = false) {
    const controller = new AbortController();
    previewController = controller;
    const timer = setTimeout(() => controller.abort(), 15000);
    try {
      const height = field("cal-probe-height");
      let probeWarning = "";
      if (!Number.isFinite(height) || height < 0) probeWarning = "Prüfhöhe in mm ab der Tischfläche eingeben.";
      else if (height > 0 && !(draft.camera_gap_m > 0))
        probeWarning = "Für einen erhöhten Prüfpunkt den Abstand der Kamera über dem Tisch eingeben.";
      else if (height > 0 && height >= 1000 * draft.camera_gap_m)
        probeWarning = "Der Prüfpunkt muss unterhalb der Kamera liegen.";
      const request = {draft, revision, probe_height_mm: probeWarning ? 0 : height};
      if (probePixel) request.probe_pixel = probePixel;
      const result = await api("/armcal/preview", request, controller.signal);
      if (current !== generation) return;
      if (probeWarning) result.probe = null;
      preview = result;
      retryPreview = false;
      message("cal-preview-state", probeWarning || "Gitter und Greifziel zeigen die aktuellen Eingaben.", Boolean(probeWarning));
      render();
    } catch (error) {
      if (current === generation) {
        retryPreview = error.retryable ?? true;
        if (quiet && preview) preview.arm = null;
        message("cal-preview-state", "Modellvorschau: " + error.message, true); render();
      }
    } finally {
      clearTimeout(timer);
      if (previewController === controller) previewController = null;
    }
  }
  function virtualCorners() {
    return draft?.reference_source === "auto"
      && JSON.stringify(draft.raw_pixels) === JSON.stringify(saved.raw_pixels)
      && JSON.stringify(draft.arm_mm) === JSON.stringify(saved.arm_mm);
  }
  function changed(edit = true) {
    generation++;
    previewController?.abort();
    clearTimeout(previewTimer);
    preview = null; retryPreview = false;
    if (edit) draftNotice();
    if (draft) {
      const virtual = virtualCorners();
      $("cal-corner-source").hidden = !virtual;
      if (virtual) $("cal-corner-source").textContent = "Diese vier Referenzpunkte stammen aus der automatischen Abbildung.";
    }
    render();
    if (!geometryReady()) {
      message("cal-preview-state", "Für das Modell alle vier Bildpunkte und ihre Armkoordinaten erfassen.");
      return;
    }
    if (invalidPixel() || invalidInput()) {
      message("cal-preview-state", invalidPixel() || "Bitte die Zahlenfelder vollständig und innerhalb ihrer Grenzen ausfüllen.", true);
      return;
    }
    message("cal-preview-state", "Modell wird berechnet …");
    const current = generation;
    previewTimer = setTimeout(() => fetchPreview(current), 140);
  }
  function adopt(response) {
    saved = normalized(response.draft);
    draft = copy(saved);
    calibrated = response.calibrated;
    savedTableZ = response.z_table_mm ?? null;
    revision = response.revision;
    selected = Math.max(0, draft.raw_pixels.findIndex(point => !isPoint(point)));
    fill(); draftNotice(); changed(false);
  }
  async function reload() {
    if (saving || busyAction || loading) return;
    if (dirty() && !window.confirm("Ungespeicherte Änderungen verwerfen und die Einmessung neu laden?")) return;
    const at = generation;
    loading = true;
    try {
      const result = await api("/armcal/state");
      if (at === generation) adopt(result);
    } catch (error) { message("cal-state", "Einmessung konnte nicht geladen werden: " + error.message, true); }
    finally { loading = false; }
  }
  $("cal-reload").addEventListener("click", reload);
  $("cal-save").addEventListener("click", async () => {
    if (!draft || saving || !geometryReady() || invalidInput() || invalidPixel()) return;
    const sent = copy(draft);
    saving = true; controls();
    try {
      const result = await api("/armcal/save", {draft: sent, revision});
      if (JSON.stringify(sent) === JSON.stringify(draft)) {
        adopt(result);
        message("cal-state", "Einmessung und Greiferwerte gespeichert.");
      } else {
        saved = normalized(result.draft); revision = result.revision; calibrated = result.calibrated;
        draftNotice(); changed(false);
      }
    } catch (error) { message("cal-state", "Speichern fehlgeschlagen: " + error.message, true); }
    finally { saving = false; controls(); }
  });
  Object.entries(singleFields).forEach(([id, [key, scale]]) => {
    $(id).addEventListener("input", () => {
      if (!draft) return;
      const value = field(id);
      draft[key] = value == null ? null : value / scale;
      if (key === "camera_gap_m")
        $(id).setCustomValidity(value != null && !(value > 0) ? "Der Abstand muss größer als null sein." : "");
      if (id === "cal-curvature" && Number.isFinite(value)) $("cal-k-slider").value = value;
      changed();
    });
  });
  for (const [id, key, index] of measures) $(id).addEventListener("input", () => {
    if (!draft) return;
    const value = field(id), points = draft.arm_mm;
    const axis = edge(points, index), other = edge(points, index === 1 ? 3 : 1);
    const cross = (a, b) => a[0] * b[1] - a[1] * b[0];
    const det = axis && other ? cross(axis, other) : 0;
    const error = value == null || !(value > 0) ? "Ein positives Tischmaß eingeben."
      : Math.abs(det) < 1e-8 || !points.every(isPoint) ? "Zuerst vier Armpositionen mit zwei unabhängigen Tischkanten erfassen." : "";
    $(id).setCustomValidity(error);
    if (!error) {
      const oldLength = Math.hypot(...axis);
      // In der Basis der gemessenen Kanten skalieren. So bleibt auch bei schiefer Messung die andere Kante fest.
      draft.arm_mm = points.map((point, i) => {
        if (i !== index && i !== 2) return point;
        const fraction = i === index ? 1 : cross(edge(points, i), other) / det;
        const delta = (value - oldLength) * fraction / oldLength;
        return [point[0] + axis[0] * delta, point[1] + axis[1] * delta, ...point.slice(2)];
      });
      draft[key] = value;
      fillCorner();
    }
    changed();
  });
  $("cal-k-slider").addEventListener("input", () => {
    $("cal-curvature").value = $("cal-k-slider").value;
    $("cal-curvature").dispatchEvent(new Event("input"));
  });
  ["x", "y"].forEach(axis => $("cal-mirror-" + axis).addEventListener("change", event => {
    if (!draft) return;
    draft["mirror_" + axis] = event.target.checked; changed();
  }));
  ["cal-dx", "cal-dy"].forEach((id, i) => $(id).addEventListener("input", () => {
    if (!draft) return;
    draft.pick_offset_mm[i] = field(id); changed();
  }));
  $("cal-probe-height").addEventListener("input", () => changed(false));
  function select(index) { selected = index; fillCorner(); controls(); render(); }
  $("cal-marks").addEventListener("click", event => {
    const button = event.target.closest("[data-mark]");
    if (draft && button) {
      select(Number(button.dataset.mark));
      root.querySelector('[name="cal-click"][value="corner"]').checked = true;
    }
  });
  [["cal-cx", "arm_mm", 0], ["cal-cy", "arm_mm", 1], ["cal-cz", "arm_mm", 2],
    ["cal-u", "raw_pixels", 0], ["cal-v", "raw_pixels", 1]].forEach(([id, key, i]) => {
    $(id).addEventListener("input", () => {
      if (!draft) return;
      const point = draft[key][selected] ?? [null, null], value = field(id);
      if (i === 2 && value == null) point.length = 2;
      else point[i] = value;
      draft[key][selected] = point;
      if (key === "arm_mm" && i < 2) updateMeasures();
      const button = $("cal-marks").querySelector('[data-mark="' + selected + '"]');
      button.dataset.complete = String(isPoint(draft.raw_pixels[selected]) && isPoint(draft.arm_mm[selected]));
      changed();
    });
  });
  $("cal-clear").addEventListener("click", () => {
    if (!draft) return;
    draft.raw_pixels = corners.map(() => null);
    if (frame) draft.image_size = [frame.naturalWidth, frame.naturalHeight];
    probePixel = null; select(0); changed();
  });
  $("cal-read").addEventListener("click", async () => {
    if (!draft || busyAction) return;
    const index = selected;
    busyAction = true; controls();
    try {
      const result = await api("/armcal/position");
      if (!isPoint(result.arm_mm) || !Number.isFinite(result.arm_mm[2])) throw new Error("Unvollständige Armposition.");
      draft.arm_mm[index] = result.arm_mm.slice(0, 3);
      updateMeasures(); fillCorner(); changed();
      message("cal-arm-status", "Armposition für Marke " + (index + 1) + " übernommen.");
    } catch (error) { message("cal-arm-status", error.message, true); }
    finally { busyAction = false; controls(); }
  });

  function surface(id) {
    const canvas = $(id), w = canvas.clientWidth, h = canvas.clientHeight;
    const density = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(w * density) || canvas.height !== Math.round(h * density)) {
      canvas.width = Math.round(w * density); canvas.height = Math.round(h * density);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(density, 0, 0, density, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.font = "12px system-ui, sans-serif";
    return {ctx, w, h};
  }
  function line(ctx, points, color, width = 1) {
    if (!points || points.length < 2) return;
    ctx.beginPath();
    let connected = false;
    for (const point of points) {
      if (!isPoint(point)) { connected = false; continue; }
      if (connected) ctx.lineTo(...point); else ctx.moveTo(...point);
      connected = true;
    }
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.stroke();
  }
  function label(ctx, text, x, y, color) {
    ctx.lineWidth = 3; ctx.strokeStyle = "#10191e"; ctx.strokeText(text, x, y);
    ctx.fillStyle = color; ctx.fillText(text, x, y);
  }
  function point(ctx, xy, color, caption, shape = "dot", below = false) {
    if (!isPoint(xy)) return;
    const [x, y] = xy;
    if (shape === "cross") {
      line(ctx, [[x - 6, y], [x + 6, y]], "#10191e", 4);
      line(ctx, [[x, y - 6], [x, y + 6]], "#10191e", 4);
      line(ctx, [[x - 6, y], [x + 6, y]], color, 2);
      line(ctx, [[x, y - 6], [x, y + 6]], color, 2);
    } else {
      ctx.beginPath(); ctx.arc(x, y, shape === "ring" ? 7 : 4, 0, Math.PI * 2);
      ctx.strokeStyle = "#10191e"; ctx.lineWidth = 4; ctx.stroke();
      ctx.fillStyle = color; ctx.strokeStyle = color; ctx.lineWidth = 2;
      if (shape === "ring") ctx.stroke(); else ctx.fill();
    }
    if (caption) {
      const end = ctx.canvas.clientWidth - ctx.measureText(caption).width - 3;
      const left = Math.max(3, Math.min(x + 7, end));
      const baseline = Math.max(13, Math.min(y + (below ? 16 : -6), ctx.canvas.clientHeight - 3));
      label(ctx, caption, left, baseline, color);
    }
  }
  function frameMatches() {
    if (!frame || !isPoint(draft?.image_size)) return true;
    const [w, h] = draft.image_size;
    return w === frame.naturalWidth && h === frame.naturalHeight;
  }
  function cameraArmPixel() {
    const modelArm = preview?.arm;
    if (modelArm && liveArm?.xyz_mm.every((value, i) => value === modelArm.xyz_mm[i])) return modelArm.pixel;
    return null;
  }
  function cameraView() {
    const {ctx, w, h} = surface("cal-camera");
    frameRect = null;
    if (!frame) {
      label(ctx, "Warte auf Tischkamera …", 16, h / 2, "#c2ccd1");
      return;
    }
    const iw = frame.naturalWidth, ih = frame.naturalHeight, scale = Math.min(w / iw, h / ih);
    const dw = iw * scale, dh = ih * scale, left = (w - dw) / 2, top = (h - dh) / 2;
    ctx.save(); ctx.translate(left + (draft?.mirror_x ? dw : 0), top + (draft?.mirror_y ? dh : 0));
    ctx.scale(draft?.mirror_x ? -1 : 1, draft?.mirror_y ? -1 : 1);
    ctx.drawImage(frame, 0, 0, dw, dh); ctx.restore();
    if (!draft || !frameMatches()) return;
    const [rw, rh] = isPoint(draft.image_size) ? draft.image_size : [iw, ih];
    if (frameLive) frameRect = {left, top, dw, dh, rw, rh};
    function toScreen(p) {
      if (!isPoint(p)) return null;
      let u = (p[0] + .5) / rw, v = (p[1] + .5) / rh;
      if (draft.mirror_x) u = 1 - u;
      if (draft.mirror_y) v = 1 - v;
      return [left + u * dw, top + v * dh];
    }
    ctx.save(); ctx.beginPath(); ctx.rect(left, top, dw, dh); ctx.clip();
    for (const segment of preview?.grid ?? [])
      line(ctx, segment.pixels.map(toScreen), "rgba(108,210,229,.75)", 1.15);
    for (const segment of preview?.outline ?? [])
      line(ctx, segment.map(toScreen), colors.corner, 1.8);
    (preview?.raw_corners ?? draft.raw_pixels).forEach((p, i) =>
      point(ctx, toScreen(p), colors.corner, String(i + 1), i === selected ? "ring" : "dot"));
    point(ctx, toScreen(cameraArmPixel()), "#ffffff", "Greifer", "cross", true);
    point(ctx, toScreen(preview?.probe?.grip_pixel), colors.grip, "", "ring");
    point(ctx, toScreen(preview?.probe?.pixel ?? probePixel), colors.probe, "", "cross");
    ctx.restore();
  }
  $("cal-camera").addEventListener("click", event => {
    if (!draft || !frameRect || saving) return;
    const bounds = event.target.getBoundingClientRect(), r = frameRect;
    let u = (event.clientX - bounds.left - r.left) / r.dw, v = (event.clientY - bounds.top - r.top) / r.dh;
    if (u < 0 || u > 1 || v < 0 || v > 1) return;
    if (draft.mirror_x) u = 1 - u;
    if (draft.mirror_y) v = 1 - v;
    const pixel = [Math.min(r.rw - 1, Math.floor(u * r.rw)), Math.min(r.rh - 1, Math.floor(v * r.rh))];
    if (root.querySelector('[name="cal-click"]:checked').value === "probe") {
      probePixel = pixel; changed(false);
    } else {
      draft.image_size = [r.rw, r.rh];
      draft.raw_pixels[selected] = pixel;
      const next = draft.raw_pixels.findIndex((p, i) => i > selected && !isPoint(p));
      select(next === -1 || !isPoint(draft.arm_mm[selected]) ? selected : next);
      changed();
    }
  });
  function mapView() {
    const references = preview?.arm_corners_mm ?? draft?.arm_mm ?? [];
    const frame = preview?.table_frame ?? tableFrame(references);
    const marks = references.filter(isPoint);
    const camera = preview?.camera_xy_mm ?? (marks.length === 4 ? ["camera_x_m", "camera_y_m"].map((key, i) =>
      Number.isFinite(draft?.[key]) ? draft[key] * 1000 : marks.reduce((sum, p) => sum + p[i], 0) / 4) : null);
    const probe = preview?.probe;
    let tableZ = preview?.z_table_mm ?? savedTableZ;
    if (!preview && marks.length === 4 && marks.every(p => Number.isFinite(p[2]))
        && (tableZ === null || marks.some((p, i) => p[2] !== saved?.arm_mm[i]?.[2]))) {
      tableZ = marks.reduce((sum, p) => sum + p[2], 0) / 4;
    }
    const gripper = liveArm && {xy_mm: liveArm.xyz_mm.slice(0, 2), elbow_mm: liveArm.elbow_mm,
      height_mm: Number.isFinite(tableZ) ? liveArm.xyz_mm[2] - tableZ : null};
    const armBase = tablePoint([0, 0], frame);
    const armBaseCoordinates = $("cal-arm-base-coordinates");
    let baseText = " · Tischbezug fehlt";
    if (armBase) {
      const xy = ` · Tisch ${virtualCorners() ? "≈ " : ""}X ${fmt(armBase[0])} / Y ${fmt(armBase[1])}`;
      baseText = Number.isFinite(tableZ) ? `${xy} / Z ${fmt(-tableZ)} mm` : `${xy} mm (XY)`;
    }
    if (armBaseCoordinates.textContent !== baseText) armBaseCoordinates.textContent = baseText;
    if (!$("cal-setup-panel").hidden) {
      window.clankiSetup3d.update(frame && {references, toTable: p => tablePoint(p, frame), tableZ, armBase,
        armBaseColor: colors.armBase,
        camera, cameraApprox: draft.camera_x_m == null || draft.camera_y_m == null, gap: draft.camera_gap_m,
        grid: preview?.grid ?? [], probe, gripper, zones: window.clankiWorkspace?.volumes() ?? []});
      return;
    }
    const {ctx, w, h} = surface("cal-map");
    if (!w || !h) return;
    if (!frame) {
      label(ctx, "Eckpunkte 1 und 2 am Arm erfassen.", 12, h / 2, "#c2ccd1");
      return;
    }
    const workPoints = window.clankiWorkspace?.plotPoints() ?? [];
    const points = [...marks, ...workPoints, camera, probe?.xy_mm, probe?.grip_mm, gripper?.xy_mm]
      .filter(isPoint).map(p => tablePoint(p, frame));
    points.push(armBase);
    // Tisch-X zeigt zur Armseite (unten), Tisch-Y nach links. Beide Achsen nutzen denselben Maßstab.
    const xs = points.map(p => p[0]), ys = points.map(p => p[1]);
    const loX = Math.min(...xs), hiX = Math.max(...xs), loY = Math.min(...ys), hiY = Math.max(...ys);
    const spanX = Math.max(hiX - loX, 100), spanY = Math.max(hiY - loY, 100);
    const scale = Math.min((w - 68) / spanY, (h - 64) / spanX);
    if (scale <= 0) return;
    const midX = (loX + hiX) / 2, midY = (loY + hiY) / 2;
    const project = p => isPoint(p) ? [w / 2 - (p[1] - midY) * scale, h / 2 + (p[0] - midX) * scale] : null;
    const projectArm = p => project(tablePoint(p, frame));
    const minX = midX - (h / 2 - 20) / scale, maxX = midX + (h / 2 - 20) / scale;
    const minY = midY - (w / 2 - 20) / scale, maxY = midY + (w / 2 - 20) / scale;
    const wanted = 62 / scale, decade = 10 ** Math.floor(Math.log10(wanted));
    const step = ([1, 2, 5, 10].find(n => n * decade >= wanted) ?? 10) * decade;
    for (let x = Math.ceil(minX / step) * step; x <= maxX; x += step) {
      const a = project([x, maxY]), b = project([x, minY]);
      line(ctx, [a, b], "#293a43"); ctx.fillStyle = "#98aab1"; ctx.fillText(fmt(x), 2, a[1] - 3);
    }
    for (let y = Math.ceil(minY / step) * step; y <= maxY; y += step) {
      const a = project([maxX, y]), b = project([minX, y]);
      line(ctx, [a, b], "#293a43"); ctx.fillStyle = "#98aab1"; ctx.fillText(fmt(y), b[0] + 2, h - 4);
    }
    line(ctx, [project([minX, 0]), project([maxX, 0])], "#79909c", 1.4);
    line(ctx, [project([0, minY]), project([0, maxY])], "#79909c", 1.4);
    const xLabel = project([maxX, 0]), yLabel = project([0, maxY]);
    label(ctx, "+X ↓", xLabel[0] + 4, xLabel[1] - 4, "#dce6e9");
    label(ctx, "← +Y", yLabel[0], yLabel[1] + 15, "#dce6e9");
    for (const segment of preview?.grid ?? [])
      line(ctx, segment.xy_mm.map(projectArm), colors.grid, .9);
    if (marks.length === 4) {
      const loop = [...marks, marks[0]].map(projectArm);
      ctx.beginPath(); loop.forEach(([x, y], i) => i ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
      ctx.fillStyle = "rgba(75,151,180,.12)"; ctx.fill();
      line(ctx, loop, colors.corner, 1.6);
    }
    window.clankiWorkspace?.drawFootprints(ctx, projectArm);
    references.forEach((p, i) => point(ctx, projectArm(p), colors.corner, i ? String(i + 1) : "1 · Tischursprung", i === selected ? "ring" : "dot"));
    const knownCamera = Number.isFinite(draft?.camera_x_m) && Number.isFinite(draft?.camera_y_m);
    point(ctx, projectArm(camera), colors.camera, knownCamera ? "Kamera" : "Kamera ≈", "cross");
    point(ctx, projectArm(gripper?.xy_mm), "#ffffff", "Greifer", "cross", true);
    if (probe) {
      line(ctx, [projectArm(probe.xy_mm), projectArm(probe.grip_mm)], colors.grip, 2);
      point(ctx, projectArm(probe.grip_mm), colors.grip, "", "ring");
      point(ctx, projectArm(probe.xy_mm), colors.probe, "", "cross");
    }
    point(ctx, project(armBase), colors.armBase, "Armbasis", "ring", true);
  }
  function render() {
    cameraView(); mapView();
    const p = preview?.probe;
    const frame = preview?.table_frame ?? tableFrame(draft?.arm_mm);
    const xy = pair => "X " + fmt(pair[0]) + " / Y " + fmt(pair[1]) + " mm";
    let text = "Prüfpunkt und Greifziel erscheinen mit gültigen Messwerten.";
    if (frame && isPoint(p?.xy_mm) && isPoint(p?.grip_mm)) {
      text = "Tischkoordinaten · Prüfpunkt " + xy(tablePoint(p.xy_mm, frame)) + " · Greifziel " + xy(tablePoint(p.grip_mm, frame));
      if (Number.isFinite(p.grip_height_mm)) {
        text += " · Greifhöhe " + fmt(p.grip_height_mm) + " mm";
        if (p.grip_projected_height_mm !== p.grip_height_mm) text += " (im Bild auf Tischhöhe projiziert)";
      }
    }
    $("cal-probe-readout").textContent = text;
  }
  function showLiveArm(arm, unavailable = "Keine aktuelle Rückmeldung") {
    const coordinates = arm?.xyz_mm;
    const readout = $("cal-live-gripper-value");
    const text = coordinates ? `Arm X ${fmt(coordinates[0])} / Y ${fmt(coordinates[1])} / Z ${fmt(coordinates[2])} mm` : unavailable;
    if (readout.textContent !== text) readout.textContent = text;
    $("cal-live-gripper").dataset.stale = String(!coordinates);
    if (coordinates?.every((value, i) => value === liveArm?.xyz_mm[i]) || (!arm && !liveArm)) return;
    const oldPixel = cameraArmPixel();
    liveArm = arm;
    if (cameraArmPixel() !== oldPixel) cameraView();
    mapView();
  }
  async function pollLiveArm() {
    const start = performance.now();
    try {
      if (document.hidden) return;
      const sample = await api("/armcal/live-position", undefined, AbortSignal.timeout(1000));
      if (document.hidden) return;
      clearTimeout(liveArmExpiry);
      const coords = sample.arm?.xyz_mm;
      const ttl = 500 - sample.age_ms - (performance.now() - start);
      if (sample.state === "ok" && Array.isArray(coords) && coords.length === 3 && coords.every(Number.isFinite) && ttl > 0) {
        showLiveArm(sample.arm);
        liveArmExpiry = setTimeout(() => showLiveArm(null), ttl);
      } else {
        showLiveArm(null, sample.state === "disconnected" ? "Kein Arm verbunden" : "Keine aktuelle Rückmeldung");
      }
    } catch {
      clearTimeout(liveArmExpiry);
      showLiveArm(null, "Verbindung unterbrochen");
    } finally {
      setTimeout(pollLiveArm, document.hidden ? 500 : Math.max(0, 1000 / 6 - (performance.now() - start)));
    }
  }
  async function frames() {
    if (!document.hidden) {
      let url;
      try {
        const response = await fetch("/armcal/raw.jpg", {cache: "no-store", signal: AbortSignal.timeout(8000)});
        if (!response.ok) throw new Error("kein Bild");
        url = URL.createObjectURL(await response.blob());
        const image = new Image(); image.src = url; await image.decode();
        frame = image; frameLive = true;
        const valid = frameMatches();
        message("cal-camera-state", valid ? "Live · " + image.naturalWidth + " × " + image.naturalHeight
          : "Bildgröße geändert · neu laden oder Bildpunkte neu setzen", !valid);
        cameraView();
      } catch {
        frameLive = false; frameRect = null;
        message("cal-camera-state", frame ? "Verbindung unterbrochen · letztes Bild" : "Kamera nicht erreichbar", true);
      } finally { if (url) URL.revokeObjectURL(url); }
    }
    setTimeout(frames, 500);
  }

  function showStatus(next) {
    const finishedAuto = status.auto && !next.auto;
    if (statusUnavailable) {
      const recovered = next.arm_available ? (next.loose ? "Motoren gelöst." : "Motoren fest.") : "Kein Arm verbunden.";
      message("cal-arm-status", next.message || recovered);
      statusUnavailable = false;
    } else if (next.message && next.message !== status.message) message("cal-arm-status", next.message);
    else if (next.arm_available === false && status.arm_available !== false) message("cal-arm-status", "Kein Arm verbunden.");
    if (next.grip_message && next.grip_message !== status.grip_message) message("cal-grip-status", next.grip_message);
    status = next;
    window.dispatchEvent(new CustomEvent("clanki-arm-status", {detail: status}));
    const names = Array.isArray(next.tools) ? next.tools : [];
    const key = JSON.stringify(names);
    const box = $("cal-grip-tools");
    if (box && toolListKey !== key) {
      toolListKey = key;
      box.replaceChildren(...names.map(name => {
        const button = document.createElement("button");
        button.type = "button"; button.dataset.calAction = "grip"; button.dataset.name = name;
        button.textContent = name + " greifen"; return button;
      }));
      if (!names.length) box.textContent = "Keine Werkzeuge erkannt.";
    }
    controls();
    if (finishedAuto) {
      if (!dirty()) reload();
      else message("cal-state", "Automatik beendet. Die lokale Vorschau enthält weiterhin deine Änderungen.");
    }
  }
  async function poll() {
    if (document.hidden || statusInFlight || busyAction) return;
    statusInFlight = true;
    try { showStatus(await api("/armcal/status")); }
    catch (error) {
      statusUnavailable = true;
      message("cal-arm-status", "Armstatus nicht verfügbar: " + error.message, true);
    }
    finally { statusInFlight = false; }
  }
  root.addEventListener("click", async event => {
    const button = event.target.closest("[data-cal-action]");
    if (!button || button.disabled || busyAction) return;
    const action = button.dataset.calAction;
    if (["auto", "grip"].includes(action) && (dirty() || window.clankiWorkspace?.dirty())) return;
    busyAction = true; controls();
    const target = button.closest("#arbeitsraum") ? "zone-arm-status" : ["grip", "tools"].includes(action) ? "cal-grip-status" : "cal-arm-status";
    try {
      const request = {action};
      if (button.dataset.name) request.name = button.dataset.name;
      const result = await api("/armcal/control", request);
      if ("arm_available" in result) showStatus(result);
      else if (result.message) message(target, result.message);
    } catch (error) { message(target, error.message, true); }
    finally { busyAction = false; controls(); poll(); }
  });
  new ResizeObserver(render).observe($("cal-camera"));
  window.addEventListener("resize", render);
  window.addEventListener("clanki-setup-view", mapView);
  window.addEventListener("clanki-workspace-changed", () => { mapView(); controls(); });
  window.addEventListener("clanki-workspace-control", event => showStatus(event.detail));
  controls(); reload(); frames(); poll(); pollLiveArm();
  setInterval(poll, 2200);
  setInterval(() => {
    if (document.hidden || !frameLive) return;
    if (!draft) reload();
    else if ((preview || retryPreview) && !previewController && !saving)
      fetchPreview(generation, true);
  }, 3000);
})();
