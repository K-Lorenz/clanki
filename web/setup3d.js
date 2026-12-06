// Orthografische Ansicht in Tisch-mm. Alle Bedienhandlungen ändern nur die Ansicht im Browser.
(() => {
  "use strict";
  const byId = id => document.getElementById(id);
  const panel = byId("cal-setup-panel"), canvas = byId("cal-setup-3d");
  const toggle = byId("cal-3d-toggle"), status = byId("cal-3d-status");
  const number = Number.isFinite;
  const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
  const homeYaw = -.6, homeElevation = .48;
  let yaw = homeYaw, elevation = homeElevation, zoom = 1, drag = null, scene = null;

  function geometry(data) {
    const strokes = [], faces = [], markers = [], notes = [];
    const local = (arm, z) => [...data.toTable(arm), z];
    const segment = (a, b, color, width = 1, dashed = false) => strokes.push({a, b, color, width, dashed});
    const marker = (p, label, color, radius = 3, ring = false) => markers.push({p, label, color, radius, ring});
    const cornerLabel = i => i ? String(i + 1) : "1 · Tischursprung";
    const table = data.references.map(p => data.toTable(p)).map(p => p && [...p, 0]);
    if (table.length === 4 && table.every(Boolean)) {
      faces.push({points: table, color: "#293f48"});
      table.forEach((a, i) => {
        segment(a, table[(i + 1) % 4], "#84bfd5", 1.8);
        marker(a, cornerLabel(i), "#a6deff", i ? 3 : 4);
      });
      data.grid.forEach(({xy_mm: ends}) => segment(local(ends[0], 0), local(ends[1], 0), "#46636c"));
      const axisLength = clamp(Math.min(Math.hypot(...table[1]), Math.hypot(...table[3])) * .20, 15, 75);
      [["X", "#ffba92"], ["Y", "#8fdabd"], ["Z", "#a9bdfa"]].forEach(([name, color], i) => {
        const to = [0, 0, 0]; to[i] = axisLength;
        segment(table[0], to, color, 2);
        marker(to, "+" + name, color, 2);
      });
    } else {
      table.forEach((p, i) => { if (p) marker(p, cornerLabel(i), "#a6deff"); });
    }

    const hasTableZ = number(data.tableZ);
    const base = [...data.armBase, hasTableZ ? -data.tableZ : 0];
    if (hasTableZ && data.tableZ !== 0)
      segment([...data.armBase, 0], base, data.armBaseColor, 1, true);
    marker(base, hasTableZ ? "Armbasis" : "Armbasis · XY", data.armBaseColor, 8, true);
    if (!hasTableZ) notes.push("Arm-Z der Tischfläche fehlt. Arm und Sperrzonen erscheinen nur im Grundriss.");
    if (data.camera) {
      const hasGap = number(data.gap) && data.gap > 0;
      const camera = local(data.camera, hasGap ? data.gap * 1000 : 0);
      if (hasGap) segment(local(data.camera, 0), camera, "#957bba", 1, true);
      marker(camera, (data.cameraApprox ? "Kamera ≈" : "Kamera") + (hasGap ? "" : " · XY"), "#d3b3ff", 5);
      if (!hasGap) notes.push("Kameraabstand offen. Der Kameramarker zeigt ihre XY-Lage.");
    }
    if (data.gripper) {
      const arm = data.gripper, hasHeight = number(arm.height_mm);
      const tip = local(arm.xy_mm, hasHeight ? arm.height_mm : 0);
      if (hasTableZ && hasHeight && arm.elbow_mm) {
        const elbow = local(arm.elbow_mm, arm.elbow_mm[2] - data.tableZ);
        segment(base, elbow, "#7896a4", 7);
        segment(elbow, tip, "#c8d8dd", 5);
        marker(elbow, "", "#cedae1", 4);
      }
      marker(tip, hasHeight ? "Greifer" : "Greifer · XY", "#ffffff", 4);
    } else {
      notes.push("Keine Greiferposition verfügbar.");
    }
    if (data.probe) {
      const probe = local(data.probe.xy_mm, data.probe.height_mm);
      const target = local(data.probe.grip_mm, data.probe.grip_height_mm);
      segment(probe, target, "#93cda9", 1, true);
      marker(probe, "Prüfpunkt", "#ffcc70");
      marker(target, "Greifziel", "#79e4bd");
    }
    for (const zone of data.zones) {
      const [x0, y0, z0] = zone.min, [x1, y1, z1] = zone.max;
      const xy = [[x0,y0], [x1,y0], [x1,y1], [x0,y1]];
      const bottom = xy.map(p => local(p, hasTableZ ? z0 - data.tableZ : 0));
      const top = xy.map(p => local(p, hasTableZ ? z1 - data.tableZ : 0));
      const color = zone.pending ? "#ffd381" : "#ff8590";
      for (let i = 0; i < 4; i++) {
        const j = (i + 1) % 4;
        segment(bottom[i], bottom[j], color, 1, zone.pending || !hasTableZ);
        if (hasTableZ) {
          segment(top[i], top[j], color, 1.5, zone.pending);
          segment(top[i], bottom[i], color, 1, zone.pending);
          faces.push({points: [bottom[i], bottom[j], top[j], top[i]], color: zone.pending ? "#ffc36718" : "#ff79851c"});
        }
      }
      marker(top[2], (zone.name || "Sperrzone") + (zone.pending ? " · Entwurf" : ""), color, 2);
    }
    return {faces, strokes, markers, notes: notes.join(" ")};
  }

  function paint() {
    if (panel.hidden) return;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, w, h);
    if (!scene) { status.textContent = "Für den Tischbezug zuerst Eckpunkte 1 und 2 erfassen."; return; }
    const cy = Math.cos(yaw), sy = Math.sin(yaw), ce = Math.cos(elevation), se = Math.sin(elevation);
    function rotate([x, y, z]) {
      const forward = x * cy + y * sy;
      return [x * sy - y * cy, forward * se - z * ce, forward * ce + z * se];
    }
    const paths = [
      ...scene.faces.map(f => ({...f, fill: true})),
      ...scene.strokes.map(s => ({...s, points: [s.a, s.b]}))
    ].map(path => ({...path, points: path.points.map(rotate)}));
    const marks = scene.markers.map(m => ({...m, p: rotate(m.p)}));
    const all = [...paths.flatMap(p => p.points), ...marks.map(m => m.p)];
    const xs = all.map(p => p[0]), ys = all.map(p => p[1]);
    const left = Math.min(...xs), right = Math.max(...xs), top = Math.min(...ys), bottom = Math.max(...ys);
    const scale = zoom * Math.min((w - 62) / Math.max(50, right - left), (h - 44) / Math.max(50, bottom - top));
    const screen = ([x, y]) => [w / 2 + (x - (left + right) / 2) * scale, h / 2 + (y - (top + bottom) / 2) * scale];
    // Transparente Volumina und die Tischfläche bilden die Unterlage für Konturen, Gelenke und Messpunkte.
    const depth = shape => shape.points.reduce((sum, p) => sum + p[2], 0) / shape.points.length;
    paths.sort((a, b) => Number(Boolean(b.fill)) - Number(Boolean(a.fill)) || depth(a) - depth(b));
    ctx.lineJoin = ctx.lineCap = "round";
    for (const path of paths) {
      const pts = path.points.map(screen);
      ctx.beginPath(); ctx.moveTo(...pts[0]);
      for (const p of pts.slice(1)) ctx.lineTo(...p);
      if (path.fill) {
        ctx.closePath(); ctx.fillStyle = path.color; ctx.fill();
      } else {
        ctx.setLineDash(path.dashed ? [4, 4] : []);
        ctx.lineWidth = path.width; ctx.strokeStyle = path.color; ctx.stroke();
      }
    }
    ctx.setLineDash([]); ctx.font = "12px system-ui, sans-serif";
    const labels = [];
    for (const mark of marks) {
      const [x, y] = screen(mark.p);
      if (x < 0 || y < 0 || x > w || y > h) continue;
      ctx.beginPath(); ctx.arc(x, y, mark.radius, 0, 2 * Math.PI);
      if (mark.ring) {
        ctx.strokeStyle = "#132128"; ctx.lineWidth = 5; ctx.stroke();
        ctx.strokeStyle = mark.color; ctx.lineWidth = 2.5; ctx.stroke();
      } else {
        ctx.fillStyle = mark.color; ctx.fill(); ctx.strokeStyle = "#132128"; ctx.lineWidth = 1; ctx.stroke();
      }
      if (!mark.label) continue;
      const width = Math.min(w - 12, ctx.measureText(mark.label).width);
      const tx = clamp(x + 6, 4, w - width - 5);
      const slots = [-7, 17, -23, 33].map(dy => clamp(y + dy, 13, h - 4));
      const ty = slots.find(v => labels.every(b => tx + width < b.x || tx > b.x + b.w || Math.abs(v - b.y) > 13)) ?? slots[0];
      labels.push({x: tx, y: ty, w: width});
      ctx.lineWidth = 3; ctx.strokeStyle = "#10191e"; ctx.strokeText(mark.label, tx, ty, width);
      ctx.fillStyle = mark.color; ctx.fillText(mark.label, tx, ty, width);
    }
    if (status.textContent !== scene.notes) status.textContent = scene.notes;
  }

  function magnify(factor) {
    zoom = clamp(zoom * factor, .5, 5);
    byId("cal-3d-in").disabled = zoom >= 5;
    byId("cal-3d-out").disabled = zoom <= .5;
    paint();
  }
  function orbit(dx, dy) {
    yaw += dx; elevation = clamp(elevation + dy, -1.35, 1.48); paint();
  }
  function home() { yaw = homeYaw; elevation = homeElevation; zoom = 1; magnify(1); }
  toggle.addEventListener("click", () => {
    const open = panel.hidden;
    panel.hidden = !open; byId("cal-map").hidden = open;
    toggle.setAttribute("aria-expanded", String(open));
    toggle.textContent = open ? "Draufsicht" : "3D-Ansicht";
    window.dispatchEvent(new Event("clanki-setup-view"));
  });
  byId("cal-3d-in").addEventListener("click", () => magnify(1.25));
  byId("cal-3d-out").addEventListener("click", () => magnify(.8));
  byId("cal-3d-reset").addEventListener("click", home);
  canvas.addEventListener("pointerdown", e => {
    if (drag || e.button !== 0) return;
    canvas.focus({preventScroll: true}); canvas.setPointerCapture(e.pointerId);
    drag = {id: e.pointerId, x: e.clientX, y: e.clientY};
  });
  canvas.addEventListener("pointermove", e => {
    if (drag?.id !== e.pointerId) return;
    orbit((e.clientX - drag.x) * .012, (e.clientY - drag.y) * .009);
    drag.x = e.clientX; drag.y = e.clientY;
  });
  for (const event of ["pointerup", "pointercancel", "lostpointercapture"])
    canvas.addEventListener(event, e => { if (drag?.id === e.pointerId) drag = null; });
  canvas.addEventListener("wheel", e => {
    e.preventDefault(); magnify(e.deltaY < 0 ? 1.12 : 1 / 1.12);
  }, {passive: false});
  canvas.addEventListener("keydown", e => {
    const actions = {ArrowLeft: () => orbit(-.12, 0), ArrowRight: () => orbit(.12, 0),
      ArrowDown: () => orbit(0, -.1), ArrowUp: () => orbit(0, .1),
      "+": () => magnify(1.25), "=": () => magnify(1.25), "-": () => magnify(.8), Home: home};
    if (Object.hasOwn(actions, e.key)) { e.preventDefault(); actions[e.key](); }
  });
  new ResizeObserver(paint).observe(canvas);
  window.clankiSetup3d = {update(data) { scene = data ? geometry(data) : null; paint(); }};
})();
