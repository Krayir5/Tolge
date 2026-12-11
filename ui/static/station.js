// Mergen station UI — vanilla JS, 2-D canvas only. Physics runs on the server;
// this page only draws the frames it receives (decoupled from the RK4 step).
"use strict";

const $ = (id) => document.getElementById(id);
const C = { act: "#2563eb", nom: "#9ca3af", r: "#dc2626", a: "#059669", c: "#7c3aed", warn: "#d97706",
            sun: "#f59e0b", night: "#1f2937", array: "#1e3a8a", rad: "#e5e7eb", mod: "#6b7280" };
const DEG = Math.PI / 180;
const EV_LABEL = { reboost: "Reboost", dock: "Dock", undock: "Undock", mmod: "MMOD", debris: "Debris", detach: "Detach" };
const PLANNED = new Set(["reboost", "dock", "undock"]);

const S = {
  cfg: null, params: {}, events: [], runId: null, es: null, d: null, nominal: null, last: null,
  anims: [], eventTimes: [], dirty: true, lowPower: false, view: { az: 0.6, el: 0.5 }, dockSeq: 0,
};
PLOT.lowPower = () => S.lowPower;
PLOT.eventTimes = () => S.eventTimes;

function freshData() {
  const k = ["t", "alt", "devR", "devA", "devC", "att", "roll", "pitch", "yaw", "hx", "hy", "hz", "hn",
             "pg", "pl", "soc", "Ts", "Tc", "Tr", "r", "lat", "lon", "illum"];
  return Object.fromEntries(k.map((x) => [x, []]));
}

// ---------------------------------------------------------------- charts (x in minutes)
const D = () => S.d, N = () => S.nominal || {};
const lim = () => (S.cfg ? S.cfg.limits : {});
const charts = [
  new Chart($("ch-alt"), "Altitude", "km", [
    { label: "nominal", color: C.nom, dash: true, x: () => N().tm, y: () => N().alt_km },
    { label: "actual", color: C.act, x: () => D().t, y: () => D().alt }], { xUnit: "min", limits: () => [lim().min_altitude / 1e3] }),
  new Chart($("ch-dev"), "Trajectory deviation (LVLH)", "m", [
    { label: "radial", color: C.r, x: () => D().t, y: () => D().devR },
    { label: "along", color: C.a, x: () => D().t, y: () => D().devA },
    { label: "cross", color: C.c, x: () => D().t, y: () => D().devC }], { xUnit: "min" }),
  new Chart($("ch-att"), "Attitude vs LVLH", "deg", [
    { label: "error", color: C.r, width: 2, x: () => D().t, y: () => D().att },
    { label: "roll", color: C.warn, x: () => D().t, y: () => D().roll },
    { label: "pitch", color: C.a, x: () => D().t, y: () => D().pitch },
    { label: "yaw", color: C.c, x: () => D().t, y: () => D().yaw }], { xUnit: "min", limits: () => [lim().max_attitude_err_deg] }),
  new Chart($("ch-cmg"), "CMG h / h_max", "%", [
    { label: "max", color: C.r, width: 2, x: () => D().t, y: () => D().hn },
    { label: "x", color: C.warn, x: () => D().t, y: () => D().hx },
    { label: "y", color: C.a, x: () => D().t, y: () => D().hy },
    { label: "z", color: C.c, x: () => D().t, y: () => D().hz }], { xUnit: "min", limits: () => [100 * lim().max_wheel_frac] }),
  new Chart($("ch-pow"), "Power · SOC", "kW, %", [
    { label: "nom.", color: C.nom, dash: true, x: () => N().tm, y: () => N().soc },
    { label: "SOC", color: C.act, width: 2, x: () => D().t, y: () => D().soc },
    { label: "load", color: C.r, x: () => D().t, y: () => D().pl },
    { label: "array", color: C.sun, x: () => D().t, y: () => D().pg }], { xUnit: "min", limits: () => [100 * (1 - lim().max_dod)] }),
  new Chart($("ch-T"), "Temperature", "°C", [
    { label: "nom.", color: C.nom, dash: true, x: () => N().tm, y: () => N().T_cabin },
    { label: "cabin", color: C.r, width: 2, x: () => D().t, y: () => D().Tc },
    { label: "rad.", color: C.act, x: () => D().t, y: () => D().Tr },
    { label: "shell", color: C.warn, x: () => D().t, y: () => D().Ts }],
    { xUnit: "min", limits: () => (lim().cabin_T || []).map((k) => k - 273.15) }),
];

// ---------------------------------------------------------------- station geometry
function partRect(ctx, p, sc, fill, stroke) {
  // body (x, y) -> screen (y right, x up)
  const x = p.cm[0] - S.cfg.cm0[0], y = p.cm[1];
  ctx.fillStyle = fill; ctx.strokeStyle = stroke || "rgba(0,0,0,.25)"; ctx.lineWidth = 1;
  ctx.fillRect((y - p.ly / 2) * sc, -(x + p.lx / 2) * sc, p.ly * sc, p.lx * sc);
  ctx.strokeRect((y - p.ly / 2) * sc, -(x + p.lx / 2) * sc, p.ly * sc, p.lx * sc);
}

function drawStationTop(ctx, f, sc, now) {
  const parts = new Set(f ? f.parts : S.cfg.parts.map((p) => p.name));
  const dmg = (f && f.damage) || {};
  const order = ["module", "structure", "truss", "radiator", "array"];
  const byKind = (k) => S.cfg.parts.filter((p) => p.kind === k && parts.has(p.name));
  for (const kind of order) for (const p of byKind(kind)) {
    if (kind === "module" || kind === "structure") partRect(ctx, p, sc, kind === "module" ? "#9ca3af" : "#cbd5e1");
    else if (kind === "truss") { const q = { ...p, lx: 1.6 }; partRect(ctx, q, sc, "#4b5563"); }
    else if (kind === "radiator") partRect(ctx, p, sc, (dmg[p.name] || 0) > 0 ? "#fecaca" : C.rad, "#9ca3af");
    else {
      partRect(ctx, p, sc, C.array);
      const lost = dmg[p.name] || 0;          // string loss: red band ∝ lost fraction (min 2 px)
      if (lost > 0) {
        const y = p.cm[1], x = p.cm[0] - S.cfg.cm0[0], wpx = Math.max(2, lost * p.ly * sc);
        ctx.fillStyle = C.r; ctx.fillRect((y + p.ly / 2) * sc - wpx, -(x + p.lx / 2) * sc, wpx, p.lx * sc);
      }
      ctx.strokeStyle = "rgba(255,255,255,.25)"; ctx.beginPath();     // cell lines
      for (let i = 1; i < 6; i++) { const yy = (p.cm[1] - p.ly / 2 + (i * p.ly) / 6) * sc;
        ctx.moveTo(yy, -(p.cm[0] - S.cfg.cm0[0] + p.lx / 2) * sc); ctx.lineTo(yy, -(p.cm[0] - S.cfg.cm0[0] - p.lx / 2) * sc); }
      ctx.stroke();
    }
  }
  // visiting vehicles at their ports
  for (const v of (f && f.visitors) || []) drawVisitor(ctx, v, sc, 1);
  // reboost plume at the aft thruster
  if (f && f.burn) {
    const xa = S.cfg.thruster_x - S.cfg.cm0[0], fl = (2.5 + 0.6 * Math.sin(now / 60)) * sc;
    ctx.fillStyle = C.sun; ctx.beginPath();
    ctx.moveTo(-0.8 * sc, -xa * sc); ctx.lineTo(0, -xa * sc + fl * 2); ctx.lineTo(0.8 * sc, -xa * sc); ctx.fill();
  }
  // detached parts / departing vehicles drift away
  for (const a of S.anims) {
    const k = (now - a.t0) / 2000; if (k > 1) continue;
    ctx.save(); ctx.globalAlpha = 1 - k;
    const dir = Math.sign(a.p.cm[1]) || -1;
    ctx.translate(dir * k * 25 * sc, k * 4 * sc); ctx.rotate(dir * k * 1.5);
    if (a.p.port) drawVisitor(ctx, a.p, sc, 1); else partRect(ctx, a.p, sc, "rgba(220,38,38,.75)");
    ctx.restore();
  }
  // CM shift marker (×100)
  if (f) {
    const k = 100 / 1000;    // mm -> m, ×100
    ctx.strokeStyle = C.r; ctx.fillStyle = "#fff"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(f.cm_mm[1] * k * sc, -f.cm_mm[0] * k * sc, 4, 0, 7); ctx.fill(); ctx.stroke();
  }
}

function drawVisitor(ctx, v, sc, alpha) {
  const port = S.cfg.ports[v.port]; if (!port) return;
  const n = port.normal, p = port.point, x = p[0] - S.cfg.cm0[0];
  ctx.fillStyle = `rgba(124,58,237,${0.85 * alpha})`;
  if (Math.abs(n[2]) > 0.5) { ctx.beginPath(); ctx.arc(p[1] * sc, -x * sc, 2.2 * sc, 0, 7); ctx.fill(); }
  else { const L = 8, xx = x + (n[0] > 0 ? L / 2 : -L / 2); ctx.fillRect((p[1] - 1.5) * sc, -(xx + L / 2) * sc, 3 * sc, L * sc); }
  ctx.fillStyle = "#4c1d95"; ctx.font = "10px system-ui"; ctx.textAlign = "left";
  ctx.fillText(v.name, (p[1] + 2.5) * sc, -(x + 6 * Math.sign(n[0] || 0)) * sc);
}

function drawGeometry() {
  const { ctx, w, h } = fit($("geom"));
  ctx.clearRect(0, 0, w, h);
  if (!S.cfg) return;
  const f = S.last, now = performance.now();
  const rpy = f ? f.rpy : [0, 0, 0];
  // --- top view (left 62 %)
  const tw = w * 0.62, sc = Math.min(tw / 74, (h - 30) / 46);
  ctx.save(); ctx.beginPath(); ctx.rect(0, 0, tw, h); ctx.clip(); ctx.translate(tw / 2, h * 0.5);
  ctx.strokeStyle = "#e5e7eb"; ctx.setLineDash([3, 4]);
  ctx.beginPath(); ctx.moveTo(0, -h * 0.45); ctx.lineTo(0, h * 0.45); ctx.stroke(); ctx.setLineDash([]);
  ctx.fillStyle = "#9ca3af"; ctx.font = "10px system-ui"; ctx.textAlign = "center"; ctx.fillText("velocity (LVLH)", 0, -h * 0.45 + 8);
  ctx.rotate(rpy[2] * DEG);            // yaw about nadir
  drawStationTop(ctx, f, sc, now);
  ctx.restore();
  ctx.fillStyle = "#6b7480"; ctx.font = "11px system-ui"; ctx.textAlign = "left";
  if (f) {
    ctx.fillText(`yaw ${rpy[2].toFixed(3)}° · CM shift (${f.cm_mm.map((v) => v.toFixed(0)).join(", ")}) mm, marker ×100`, 8, h - 8);
    ctx.fillText(`m ${(f.mass / 1000).toFixed(2)} t${f.visitors.length ? " · docked: " + f.visitors.map((v) => v.name).join(", ") : ""}`, 8, 14);
  }

  ctx.strokeStyle = "#eef0f3"; ctx.beginPath(); ctx.moveTo(tw + 0.5, 6); ctx.lineTo(tw + 0.5, h - 6); ctx.stroke();
  // --- side view (top right): body x right, z (nadir) down, rotated by pitch
  const sx = tw + (w - tw) / 2, sy = h * 0.3, ss = Math.min((w - tw) / 46, h * 0.4 / 18);
  ctx.save(); ctx.beginPath(); ctx.rect(tw + 1, 0, w - tw, h * 0.56); ctx.clip(); ctx.translate(sx, sy);
  ctx.strokeStyle = "#bfdbfe"; ctx.lineWidth = 2;   // Earth limb below
  ctx.beginPath(); ctx.arc(0, 9 * ss + 400, 400, Math.PI * 1.35, Math.PI * 1.65); ctx.stroke();
  ctx.rotate(-rpy[1] * DEG);
  ctx.fillStyle = "#9ca3af";
  for (const p of S.cfg.parts.filter((q) => q.kind === "module")) {
    const x = p.cm[0] - S.cfg.cm0[0], z = p.cm[2] - S.cfg.cm0[2];
    ctx.fillRect((x - p.lx / 2) * ss, (z - 2.2) * ss, p.lx * ss, 4.4 * ss);
  }
  if (S.cfg.truss) { ctx.fillStyle = "#4b5563";
    ctx.fillRect((S.cfg.truss[0] - S.cfg.cm0[0] - 0.8) * ss, (S.cfg.truss[2] - S.cfg.cm0[2] - 0.8) * ss, 1.6 * ss, 1.6 * ss); }
  if (f && f.burn) { ctx.fillStyle = C.sun; const xa = (S.cfg.thruster_x - S.cfg.cm0[0]) * ss;
    ctx.beginPath(); ctx.moveTo(xa, -0.7 * ss); ctx.lineTo(xa - 4 * ss, 0); ctx.lineTo(xa, 0.7 * ss); ctx.fill(); }
  ctx.restore();
  ctx.fillStyle = "#6b7480"; ctx.textAlign = "center"; ctx.font = "11px system-ui";
  ctx.fillText(`side · pitch ${rpy[1].toFixed(3)}° · roll ${rpy[0].toFixed(3)}°`, sx, sy + 9 * ss + 14);

  // --- CMG momentum bars (bottom right): signed fraction of h_max, limit ticks
  const bx = tw + 22, bw = w - tw - 34, by = h * 0.66;
  const hf = f ? f.h_frac : [0, 0, 0], L = S.cfg.limits.max_wheel_frac;
  ctx.font = "11px system-ui"; ctx.textAlign = "left"; ctx.fillStyle = "#6b7480";
  ctx.fillText("CMG h / h_max (limit ticks)", bx - 14, by - 8);
  ["x", "y", "z"].forEach((ax, i) => {
    const y = by + i * 18, mid = bx + bw / 2;
    ctx.fillStyle = "#f3f4f6"; ctx.fillRect(bx, y, bw, 11);
    const v = Math.max(-1, Math.min(1, hf[i]));
    ctx.fillStyle = Math.abs(v) >= L ? C.r : C.act;
    ctx.fillRect(v >= 0 ? mid : mid + v * bw / 2, y, Math.abs(v) * bw / 2, 11);
    ctx.strokeStyle = C.warn; ctx.beginPath();
    for (const s of [-1, 1]) { const xx = mid + s * L * bw / 2; ctx.moveTo(xx, y - 1); ctx.lineTo(xx, y + 12); }
    ctx.stroke();
    ctx.fillStyle = "#6b7480"; ctx.fillText(ax, bx - 12, y + 10);
  });
  ctx.textAlign = "right"; ctx.fillStyle = f && f.illum < 0.5 ? C.night : C.sun;
  ctx.fillText(f ? (f.illum < 0.5 ? "● eclipse" : f.illum < 0.99 ? "◐ penumbra" : "☀ sunlit") : "", w - 8, h - 8);
}

// ---------------------------------------------------------------- orbit view (orthographic ECI) / ground track
function project([x, y, z]) {
  const { az, el } = S.view;
  const X = x * Math.cos(az) + y * Math.sin(az), dp = -x * Math.sin(az) + y * Math.cos(az);
  return [X, z * Math.cos(el) - dp * Math.sin(el), z * Math.sin(el) - dp * Math.cos(el)];  // [screen x, screen y, toward viewer]
}

function drawOrbit() {
  const cv = $("orbit");
  if ($("oview").value === "ground") return drawGround();
  const { ctx, w, h } = fit(cv);
  ctx.clearRect(0, 0, w, h);
  if (!S.cfg) return;
  const Re = S.cfg.r_earth_km, sc = (Math.min(w, h) * 0.46) / (Re + 600), ox = w / 2, oy = h / 2;
  const P = (p) => [ox + p[0] * sc, oy - p[1] * sc];
  const hidden = (p) => p[2] < 0 && p[0] * p[0] + p[1] * p[1] < Re * Re;
  const sun = (S.nominal && S.nominal.sun) || [1, 0, 0], sp = project(sun);
  // shaded Earth: radial gradient toward the projected sun
  const g = ctx.createRadialGradient(ox + sp[0] * Re * sc * 0.5, oy - sp[1] * Re * sc * 0.5, Re * sc * 0.1, ox, oy, Re * sc * 1.05);
  g.addColorStop(0, "#dbeafe"); g.addColorStop(0.6, "#93c5fd"); g.addColorStop(1, "#1e3a8a");
  ctx.fillStyle = sp[2] > -0.2 ? g : "#1e3a8a"; ctx.beginPath(); ctx.arc(ox, oy, Re * sc, 0, 7); ctx.fill();
  // equator
  ctx.strokeStyle = "rgba(255,255,255,.55)"; ctx.lineWidth = 1; ctx.beginPath();
  for (let i = 0; i <= 72; i++) { const a = (i / 72) * 2 * Math.PI, p = project([Re * Math.cos(a), Re * Math.sin(a), 0]);
    const [x, y] = P(p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); }
  ctx.stroke();
  const track = (pts, illum, color, dash, width) => {
    ctx.lineWidth = width; ctx.setLineDash(dash ? [5, 4] : []);
    const step = Math.max(1, Math.floor(pts.length / 600));
    for (let i = step; i < pts.length; i += step) {
      const a = project(pts[i - step]), b = project(pts[i]);
      ctx.strokeStyle = hidden(b) ? "rgba(156,163,175,.25)" : illum && illum[i] < 0.5 ? C.night : color;
      const [x1, y1] = P(a), [x2, y2] = P(b); ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    }
    ctx.setLineDash([]);
  };
  if (S.nominal) track(S.nominal.r_km, S.nominal.illum, C.nom, true, 1.5);
  track(S.d.r, S.d.illum, C.act, false, 2.5);
  // sun direction
  const [sx, sy] = P([sp[0] * (Re + 1500), sp[1] * (Re + 1500)]);
  ctx.fillStyle = C.sun; ctx.font = "16px system-ui"; ctx.textAlign = "center"; ctx.fillText("☀", sx, sy + 5);
  if (S.last) {
    const p = project(S.last.r_km), [x, y] = P(p);
    ctx.fillStyle = hidden(p) ? "#9ca3af" : S.last.illum < 0.5 ? C.night : C.r;
    ctx.beginPath(); ctx.arc(x, y, 5, 0, 7); ctx.fill();
  }
  ctx.fillStyle = "#6b7480"; ctx.font = "11px system-ui"; ctx.textAlign = "left";
  ctx.fillText("altitude to scale · deviations (m) are in the charts", 8, h - 8);
}

function drawGround() {
  const { ctx, w, h } = fit($("orbit"));
  ctx.clearRect(0, 0, w, h);
  const mw = Math.min(w - 20, (h - 24) * 2), mh = mw / 2, ox = (w - mw) / 2, oy = 8;
  const P = (lat, lon) => [ox + ((lon + 180) / 360) * mw, oy + ((90 - lat) / 180) * mh];
  ctx.fillStyle = "#eff6ff"; ctx.fillRect(ox, oy, mw, mh);
  ctx.strokeStyle = "#dbeafe"; ctx.lineWidth = 1; ctx.font = "10px system-ui"; ctx.fillStyle = "#9ca3af";
  for (let lon = -180; lon <= 180; lon += 30) { const [x] = P(0, lon); ctx.beginPath(); ctx.moveTo(x, oy); ctx.lineTo(x, oy + mh); ctx.stroke(); }
  for (let lat = -90; lat <= 90; lat += 30) { const [, y] = P(lat, 0); ctx.strokeStyle = lat === 0 ? "#93c5fd" : "#dbeafe";
    ctx.beginPath(); ctx.moveTo(ox, y); ctx.lineTo(ox + mw, y); ctx.stroke(); if (lat > -90 && lat < 90) ctx.fillText(`${lat}°`, ox + 2, y - 2); }
  const track = (lat, lon, illum, color, dash, width) => {
    ctx.lineWidth = width; ctx.setLineDash(dash ? [5, 4] : []);
    for (let i = 1; i < lat.length; i++) {
      if (Math.abs(lon[i] - lon[i - 1]) > 180) continue;
      ctx.strokeStyle = illum && illum[i] < 0.5 ? C.night : color;
      const [x1, y1] = P(lat[i - 1], lon[i - 1]), [x2, y2] = P(lat[i], lon[i]);
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    }
    ctx.setLineDash([]);
  };
  if (S.nominal) track(S.nominal.lat, S.nominal.lon, S.nominal.illum, C.nom, true, 1.5);
  track(S.d.lat, S.d.lon, S.d.illum, C.act, false, 2.5);
  if (S.last) { const [x, y] = P(S.last.lat, S.last.lon); ctx.fillStyle = C.r; ctx.beginPath(); ctx.arc(x, y, 5, 0, 7); ctx.fill(); }
  ctx.fillStyle = "#6b7480"; ctx.font = "11px system-ui"; ctx.textAlign = "left";
  if (S.last) ctx.fillText(`lat ${S.last.lat.toFixed(1)}°, lon ${S.last.lon.toFixed(1)}° · inclination ${S.params.inclination || 51.6}°`, ox, h - 6);
}

// ---------------------------------------------------------------- render loop (throttled)
let lastDraw = 0;
function loop(ts) {
  const minDt = S.lowPower ? 150 : 40;
  const animating = S.anims.some((a) => ts - a.t0 < 2000) || (S.last && S.last.burn && S.es);
  if ((S.dirty || animating) && ts - lastDraw >= minDt) {
    lastDraw = ts;
    drawGeometry();
    if (S.dirty) { drawOrbit(); charts.forEach((c) => c.draw()); }
    S.dirty = false;
  }
  requestAnimationFrame(loop);
}

// ---------------------------------------------------------------- controls
const fmtParam = (v) => (Math.abs(v) >= 1000 ? (v / 1000).toFixed(1).replace(/\.0$/, "") + "k" : Number(v.toFixed(4)).toString());

function buildParams() {
  const box = $("params"); box.innerHTML = "";
  let group = null;
  const entries = Object.entries(S.cfg.params).sort((a, b) => a[1].subsystem.localeCompare(b[1].subsystem));
  for (const [k, p] of entries) {
    if (p.subsystem !== group) { group = p.subsystem; const g = document.createElement("div"); g.className = "group"; g.textContent = group; box.appendChild(g); }
    const div = document.createElement("div"); div.className = "param";
    div.innerHTML = `<div class="top"><span>${p.label}</span><span class="val" id="v-${k}"></span></div>
      <input type="range" min="${p.min}" max="${p.max}" step="${p.step}">`;
    box.appendChild(div);
    const inp = div.querySelector("input");
    inp.value = S.params[k];
    const show = () => {
      const v = Number(inp.value); S.params[k] = v;
      const el = $("v-" + k); el.textContent = `${fmtParam(v)} ${p.unit === "-" ? "" : p.unit}`;
      el.classList.toggle("changed", Math.abs(v - p.default) > 1e-9);
    };
    inp.addEventListener("input", show); show();
  }
}

function thirdControl(e) {
  const opt = (list, sel) => list.map((p) => `<option ${p === sel ? "selected" : ""}>${p}</option>`).join("");
  if (e.type === "reboost") return `<input type="number" min="30" max="3000" step="30" value="${e.duration}" title="burn duration [s]">`;
  if (e.type === "dock") return `<select title="port">${opt(Object.keys(S.cfg.ports), e.port)}</select>`;
  if (e.type === "undock") return `<select title="vehicle">${opt(S.events.filter((x) => x.type === "dock").map((x) => x.name), e.name)}</select>`;
  if (e.type === "detach") return `<select title="part">${opt(S.cfg.detachable, e.part)}</select>`;
  return `<select title="target">${opt(S.cfg.targets, e.part)}</select>`;
}

function renderEvents() {
  const box = $("events"); box.innerHTML = "";
  if (!S.events.length) box.innerHTML = '<div class="muted">None — nominal orbit.</div>';
  S.events.forEach((e, i) => {
    const row = document.createElement("div"); row.className = "ev st";
    row.innerHTML = `<span title="${PLANNED.has(e.type) ? "planned" : "anomaly"}">${EV_LABEL[e.type]}${e.type === "dock" ? " " + e.name : ""}</span>
      <input type="number" min="0" step="1" value="${e.tmin}" title="time [min]">${thirdControl(e)}<button class="x" title="remove">✕</button>`;
    row.querySelector("input").onchange = (ev) => (e.tmin = Number(ev.target.value));
    const third = row.children[2];
    third.onchange = (ev) => {
      const v = ev.target.value;
      if (e.type === "reboost") e.duration = Number(v); else if (e.type === "dock") e.port = v;
      else if (e.type === "undock") e.name = v; else e.part = v;
    };
    row.querySelector("button").onclick = () => { S.events.splice(i, 1); renderEvents(); };
    box.appendChild(row);
  });
}

function addEvent(type) {
  const last = S.events.length ? S.events[S.events.length - 1].tmin : 0;
  const e = { type, tmin: last + 10 };
  if (type === "reboost") e.duration = 900;
  if (type === "dock") { e.name = `visitor${++S.dockSeq}`; e.port = "nadir"; }
  if (type === "undock") { const d = S.events.filter((x) => x.type === "dock"); if (!d.length) return; e.name = d[d.length - 1].name; }
  const first = (kind) => (S.cfg.parts.find((p) => p.kind === kind) || {}).name;
  if (type === "mmod") e.part = first("array") || S.cfg.targets[0];
  if (type === "debris") e.part = first("radiator") || S.cfg.targets[0];
  if (type === "detach") e.part = first("radiator") || S.cfg.detachable[0];
  S.events.push(e); renderEvents();
}

const toServer = (e) => ({ ...e, t: 60 * e.tmin });

function setRunning(on) {
  $("run").disabled = on; $("stop").disabled = !on;
  document.querySelectorAll("[data-live]").forEach((b) => (b.disabled = !on));
}

async function startRun() {
  if (S.es) S.es.close();
  S.d = freshData(); S.last = null; S.anims = []; S.eventTimes = []; S.nominal = null;
  $("log").innerHTML = ""; $("report").innerHTML = '<span class="muted">Running…</span>';
  $("banner").classList.add("hidden");
  S.lowPower = $("lowpower").checked;
  const body = { design: S.design, params: S.params, events: S.events.map(toServer), orbits: Number($("orbits").value),
                 space_weather: S.sw.value(),
                 speed: Number($("speed").value), parametric: $("parametric").checked, low_power: S.lowPower };
  const r = await fetch("/api/station/runs", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  const js = await r.json();
  if (!r.ok) return showError(js.error || "request failed", "Run not started: ");
  S.runId = js.id; setRunning(true);
  const es = (S.es = new EventSource(`/api/runs/${js.id}/stream`));
  es.addEventListener("nominal", (m) => { const n = JSON.parse(m.data); n.tm = n.t.map((t) => t / 60); S.nominal = n; S.dirty = true; });
  es.addEventListener("frame", (m) => onFrame(JSON.parse(m.data)));
  es.addEventListener("event", (m) => onEvent(JSON.parse(m.data)));
  es.addEventListener("done", (m) => { const d = JSON.parse(m.data); setRunning(false);
    logLine(`t=${(d.t / 60).toFixed(1)} min  run ${d.stopped ? "stopped" : "complete"} · compute ${d.compute_s.toFixed(1)} s` +
      (d.t > 600 ? " · diagnosing…" : " · too short to diagnose (< 10 min)")); });
  es.addEventListener("report", (m) => renderReport(JSON.parse(m.data)));
  es.addEventListener("error", (m) => { if (m.data) showError(JSON.parse(m.data).reason); });
  es.addEventListener("end", () => { es.close(); S.es = null; setRunning(false); S.dirty = true; });
}

function onFrame(f) {
  const d = S.d, tm = f.t / 60, hn = Math.max(...f.h_frac.map(Math.abs));   // clamp is per axis
  d.t.push(tm); d.alt.push(f.alt_km); d.devR.push(f.dev[0]); d.devA.push(f.dev[1]); d.devC.push(f.dev[2]);
  d.att.push(f.att_err); d.roll.push(f.rpy[0]); d.pitch.push(f.rpy[1]); d.yaw.push(f.rpy[2]);
  d.hx.push(100 * f.h_frac[0]); d.hy.push(100 * f.h_frac[1]); d.hz.push(100 * f.h_frac[2]); d.hn.push(100 * hn);
  d.pg.push(f.p_gen_kw); d.pl.push(f.p_load_kw); d.soc.push(f.soc);
  d.Ts.push(f.T_c[0]); d.Tc.push(f.T_c[1]); d.Tr.push(f.T_c[2]);
  d.r.push(f.r_km); d.lat.push(f.lat); d.lon.push(f.lon); d.illum.push(f.illum);
  if (S.last) {
    const now = performance.now();
    for (const p of S.last.parts) if (!f.parts.includes(p)) S.anims.push({ p: S.cfg.parts.find((q) => q.name === p), t0: now });
    for (const v of S.last.visitors) if (!f.visitors.some((x) => x.name === v.name)) S.anims.push({ p: { ...v, cm: [0, -1, 0] }, t0: now });
  }
  S.last = f; S.dirty = true;
  const L = S.cfg.limits, cab = f.T_c[1] + 273.15;
  $("c-t").textContent = tm.toFixed(1); $("c-orb").textContent = (f.t / S.cfg.period_s).toFixed(2);
  $("c-alt").textContent = f.alt_km.toFixed(3); $("c-att").textContent = f.att_err < 10 ? f.att_err.toFixed(3) : f.att_err.toFixed(0);
  $("c-cmg").textContent = (100 * hn).toFixed(0); $("c-soc").textContent = f.soc.toFixed(1);
  $("c-p").textContent = `${f.p_gen_kw.toFixed(0)}/${f.p_load_kw.toFixed(0)}`; $("c-cab").textContent = f.T_c[1].toFixed(1);
  $("c-m").textContent = (f.mass / 1000).toFixed(2);
  $("c-sun").textContent = f.illum < 0.5 ? "eclipse" : f.illum < 0.99 ? "penumbra" : "sunlit";
  $("chip-sun").classList.toggle("eclipse", f.illum < 0.5);
  $("chip-att").classList.toggle("alarm", f.att_err > L.max_attitude_err_deg);
  $("chip-cmg").classList.toggle("alarm", Math.max(...f.h_frac.map(Math.abs)) >= L.max_wheel_frac);
  $("chip-cab").classList.toggle("alarm", cab < L.cabin_T[0] || cab > L.cabin_T[1]);
}

function onEvent(e) {
  const t = `t=${(e.t / 60).toFixed(1)} min`;
  if (e.kind !== "damage") S.eventTimes.push(e.t / 60);
  const mm = (v) => v.map((x) => x.toFixed(0)).join(", ");
  if (e.kind === "impact") {
    if (e.missed || e.impulse == null) return logLine(`${t}  ${e.label} missed ${e.part}`);
    logLine(`${t}  ${e.label} → ${e.part}: |J| ${e.impulse.toFixed(1)} N·s, ${e.energy_kj.toFixed(0)} kJ, joint load ${e.joint_load.toFixed(0)} N, ` +
      `graze ${e.grazing_deg.toFixed(0)}°, Δω ${e.d_omega.toExponential(1)} rad/s` +
      (e.fractured ? ` — <span class="bad">FRACTURE</span>` : e.margin != null ? ` — holds (margin +${(100 * e.margin).toFixed(0)}%)` : ""));
  } else if (e.kind === "damage") logLine(`${t}  ${e.part}: <span class="bad">${(100 * e.fraction).toFixed(1)}% of function lost</span>`);
  else if (e.kind === "detach") logLine(`${t}  <span class="bad">${e.part} detached</span>: Δm ${e.dm.toFixed(0)} kg, Δr_cm (${mm(e.dcm_mm)}) mm`);
  else if (e.kind === "undock") logLine(e.rejected ? `${t}  undock rejected: ${e.rejected}` : `${t}  ${e.part} undocked: Δm ${e.dm.toFixed(0)} kg, Δr_cm (${mm(e.dcm_mm)}) mm`);
  else if (e.kind === "dock") logLine(e.rejected ? `${t}  docking of ${e.name} rejected: ${e.rejected}` :
    `${t}  ${e.name} docked at ${e.port}: Δm +${e.dm.toFixed(0)} kg, Δr_cm (${mm(e.dcm_mm)}) mm, port load ${e.peak_force.toFixed(0)} N` +
    (e.overload ? ` — <span class="bad">PORT OVERLOAD</span>` : ""));
  else if (e.kind === "reboost") logLine(`${t}  reboost ${e.duration.toFixed(0)} s (propellant on board ${e.propellant.toFixed(0)} kg)`);
  else logLine(`${t}  ${e.kind}`);
}

function logLine(html) { const li = document.createElement("li"); li.innerHTML = html; $("log").appendChild(li); li.scrollIntoView({ block: "nearest" }); }
function showError(msg, prefix = "Simulation aborted: ") { const b = $("banner"); b.textContent = prefix + msg; b.classList.remove("hidden"); setRunning(false); }

function bars(title, entries, fmtv) {
  const max = Math.max(1e-12, ...entries.map((e) => Math.abs(e[1])));
  return `<div class="bars"><h3>${title}</h3>` + entries.map(([k, v]) =>
    `<span>${k}</span><div><div class="bar" style="width:${(100 * Math.abs(v)) / max}%"></div></div><span class="num">${fmtv(v)}</span>`).join("") + "</div>";
}

const esc = (s) => String(s).replace(/[&<>]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" })[c]);

// thermospheric density factor at the station altitude (same law as physics/environment.py)
function spaceSummary(w) {
  const T = (f, a) => 379 + 3.24 * f + 1.3 * a, Tref = T(150, 15), H = 59.7;      // km per 1000 K
  const alt = (S.cfg ? S.cfg.altitude_m : 400e3) / 1e3;
  const ds = alt <= 120 ? 1 : Math.exp((alt - 120) * (1 / (H * Tref / 1000) - 1 / (H * T(w.f107, w.ap) / 1000)));
  const flux = w.tsi_scale / w.sun_distance_au ** 2;
  return `≈ drag density × ${ds.toFixed(2)} at ${alt.toFixed(0)} km · sunlight × ${flux.toFixed(3)} · ` +
    `array power × ${(flux * (1 - w.array_degradation)).toFixed(3)}`;
}

function renderReport(r) {
  const box = $("report");
  if (!r.anomaly) { box.innerHTML = `<div class="cause ok">No anomaly — all residuals below detection thresholds and all limits met.</div>`; return; }
  const kind = r.root_cause.kind;
  const cls = { parameter: "param", margin: "param", ambiguous: "param", dispersion: "ok", environment: "env" }[kind] || "";
  let html = `<div class="cause ${cls}">${esc(r.root_cause.domain || "")}: ${esc(r.root_cause.summary)}</div>`;
  html += `<div id="checks">` + r.checks.map((c) =>
    `<span>${c.name}</span><span>${c.value == null ? "–" : fmt(c.value)} ${c.unit} <span class="muted">(${c.limit})</span></span>` +
    `<span class="${c.passed ? "ok" : "bad"}">${c.passed ? "ok" : "VIOLATED"}</span>`).join("") + `</div>`;
  html += `<pre>${esc(r.text.split("\n").slice(1).join("\n"))}</pre>`;
  const terms = Object.entries(r.terms || {}).filter(([, v]) => v.changed).map(([k, v]) => [k, v.relative]).sort((a, b) => b[1] - a[1]).slice(0, 6);
  if (terms.length) html += bars("Equation terms changed (Δ RMS / nominal RMS)", terms, (v) => (v >= 10 ? v.toFixed(0) + "×" : (100 * v).toFixed(0) + "%"));
  if (r.ranking && r.ranking.length)
    html += bars("Design-parameter fit (R²)", r.ranking.slice(0, 5).map((p) => [p.label, Math.max(0, p.r2)]), (v) => v.toFixed(2));
  if (r.event_share != null && r.events && r.events.length) html += bars("Residual explained by events", [["events", r.event_share]], (v) => (100 * v).toFixed(1) + "%");
  box.innerHTML = html;
}

// ---------------------------------------------------------------- init
async function loadDesign(ref) {
  const r = await fetch("/api/station/config" + (ref ? `?design=${encodeURIComponent(ref)}` : ""));
  const cfg = await r.json();
  if (!r.ok) return showError(cfg.error);
  S.cfg = cfg; S.design = cfg.design.ref; S.params = {};
  for (const [k, p] of Object.entries(S.cfg.params)) S.params[k] = p.default;
  const wing = S.cfg.detachable.find((n) => S.cfg.targets.includes(n)) || S.cfg.targets[0];
  $("live-part").innerHTML = S.cfg.targets.map((p) => `<option ${p === wing ? "selected" : ""}>${p}</option>`).join("");
  // keep scheduled events whose targets still exist
  S.events = S.events.filter((e) => !e.part || S.cfg.targets.includes(e.part) || S.cfg.detachable.includes(e.part));
  S.events.forEach((e) => { if (e.type === "dock" && !S.cfg.ports[e.port]) e.port = Object.keys(S.cfg.ports)[0]; });
  S.d = freshData(); S.last = null; S.nominal = null; S.eventTimes = [];
  $("design").title = cfg.design.description || "";
  buildParams(); renderEvents(); S.dirty = true;
}

async function init() {
  S.d = freshData();
  S.events = [{ type: "reboost", tmin: 10, duration: 900 }, { type: "mmod", tmin: 45, part: "array_p2" }];
  await loadDesign(null);
  S.sw = weatherEditor("space_weather", weatherEditorEls("sw"), { onError: (m) => alert(m), derived: spaceSummary });
  await S.sw.refresh("quiet");
  const refresh = await designPicker("station", $("design"), $("design-file"), loadDesign,
    (msg) => { const b = $("banner"); b.textContent = msg; b.style.whiteSpace = "pre-line"; b.classList.remove("hidden"); });
  await refresh(S.design);
  $("load-design").onclick = () => $("design-file").click();
  $("reset").onclick = () => { for (const [k, p] of Object.entries(S.cfg.params)) S.params[k] = p.default; buildParams(); };
  document.querySelectorAll("[data-add]").forEach((btn) => (btn.onclick = () => addEvent(btn.dataset.add)));
  document.querySelectorAll("[data-live]").forEach((btn) => (btn.onclick = () => {
    if (!S.runId) return;
    const type = btn.dataset.live, part = $("live-part").value;
    if (type === "detach" && !S.cfg.detachable.includes(part)) return logLine(`detach: pick an array or radiator (not ${part})`);
    fetch(`/api/runs/${S.runId}/trigger`, { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify(type === "reboost" ? { type, duration: 300 } : { type, part }) });
  }));
  $("run").onclick = startRun;
  $("stop").onclick = () => S.runId && fetch(`/api/runs/${S.runId}/stop`, { method: "POST" });
  $("oview").onchange = () => (S.dirty = true);
  $("lowpower").onchange = (e) => { S.lowPower = e.target.checked; S.dirty = true; };
  const oc = $("orbit"); let drag = null;
  oc.addEventListener("mousedown", (e) => (drag = [e.clientX, e.clientY]));
  window.addEventListener("mouseup", () => (drag = null));
  window.addEventListener("mousemove", (e) => {
    if (!drag || $("oview").value !== "orbit") return;
    S.view.az += (e.clientX - drag[0]) * 0.01;
    S.view.el = Math.max(-1.5, Math.min(1.5, S.view.el + (e.clientY - drag[1]) * 0.01));
    drag = [e.clientX, e.clientY]; S.dirty = true;
  });
  window.addEventListener("resize", () => (S.dirty = true));
  requestAnimationFrame(loop);
}
init();
