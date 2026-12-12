// Mergen UI — vanilla JS, 2D canvas only (no libraries, no WebGL): low-end friendly.
"use strict";

const $ = (id) => document.getElementById(id);
const COLORS = { act: "#2563eb", nom: "#9ca3af", r: "#dc2626", a: "#059669", c: "#7c3aed", warn: "#d97706" };
// rear-view angle of each fin (deg clockwise from +y) and its side, from the design's fin positions
const finAngle = (name) => { const f = S.cfg.fins.find((x) => x.name === name); return f ? Math.atan2(f.z, f.y) * 180 / Math.PI : 0; };
const finSideOf = (name) => { const f = S.cfg.fins.find((x) => x.name === name); return !f ? 0 : Math.abs(f.z) > Math.abs(f.y) ? Math.sign(f.z) : 0; };

const S = {
  cfg: null, params: {}, events: [], runId: null, es: null,
  d: null, nominal: null, last: null, parts: [], anims: [], eventTimes: [],
  dirty: true, lowPower: false, view: { az: -0.6, el: 0.45 },
};

function freshData() {
  return { t: [], alt: [], devR: [], devA: [], devC: [], roll: [], p: [], q: [], r: [], qk: [], aoa: [], att: [], enu: [], enuNom: [] };
}

PLOT.lowPower = () => S.lowPower;
PLOT.eventTimes = () => S.eventTimes;

const D = () => S.d;
const charts = [
  new Chart($("ch-alt"), "Altitude", "km", [
    { label: "nominal", color: COLORS.nom, dash: true, x: () => S.nominal && S.nominal.t, y: () => S.nominal && S.nominal.altKm },
    { label: "actual", color: COLORS.act, x: () => D().t, y: () => D().alt }]),
  new Chart($("ch-dev"), "Deviation vs nominal", "m", [
    { label: "radial", color: COLORS.r, x: () => D().t, y: () => D().devR },
    { label: "along", color: COLORS.a, x: () => D().t, y: () => D().devA },
    { label: "cross", color: COLORS.c, x: () => D().t, y: () => D().devC }]),
  new Chart($("ch-roll"), "Roll angle", "deg", [{ label: "roll", color: COLORS.act, x: () => D().t, y: () => D().roll }]),
  new Chart($("ch-rates"), "Body rates", "deg/s", [
    { label: "p (roll)", color: COLORS.r, x: () => D().t, y: () => D().p },
    { label: "q (pitch)", color: COLORS.a, x: () => D().t, y: () => D().q },
    { label: "r (yaw)", color: COLORS.c, x: () => D().t, y: () => D().r }]),
  new Chart($("ch-q"), "Dynamic pressure", "kPa", [{ label: "q", color: COLORS.warn, x: () => D().t, y: () => D().qk }]),
  new Chart($("ch-att"), "Angle of attack / attitude error", "deg", [
    { label: "AoA", color: COLORS.act, x: () => D().t, y: () => D().aoa },
    { label: "att. err", color: COLORS.r, x: () => D().t, y: () => D().att }]),
];

// ---------------------------------------------------------------- vehicle geometry
// Exhaust plume from the propulsion effect state: a few filled paths, no particles.
// length ∝ intensity, width ∝ expansion ratio (vacuum plumes balloon), colour by regime.
function drawPlume(ctx, tail, pf, now) {
  const sput = pf.regime === "sputtering_flameout";
  if (pf.intensity > 0) {
    const flick = sput ? 0.35 + 0.65 * Math.abs(Math.sin(now / 35)) : 0.9 + 0.1 * Math.sin(now / 40);
    const len = (20 + 90 * pf.intensity) * flick, wid = 5 * Math.min(pf.expansion, 6);
    const shock = pf.regime === "overexpanded" || pf.regime === "nominal";
    ctx.fillStyle = sput ? "#fb923c" : pf.regime === "underexpanded_vacuum" ? "rgba(251,191,36,0.45)" : "#f59e0b";
    ctx.beginPath(); ctx.moveTo(tail, -6);
    ctx.quadraticCurveTo(tail - len * 0.35, -wid, tail - len, 0);
    ctx.quadraticCurveTo(tail - len * 0.35, wid, tail, 6); ctx.fill();
    ctx.fillStyle = "#fde68a";                                   // hot core
    ctx.beginPath(); ctx.moveTo(tail, -3); ctx.lineTo(tail - len * 0.45, 0); ctx.lineTo(tail, 3); ctx.fill();
    if (shock) {                                                 // shock diamonds in dense air
      ctx.fillStyle = "rgba(255,255,255,0.7)";
      for (let k = 1; k <= 3; k++) { ctx.beginPath(); ctx.arc(tail - len * 0.18 * k, 0, 2.2, 0, 7); ctx.fill(); }
    }
  }
  if (pf.leak > 0) {                                             // venting puff on the side
    ctx.fillStyle = "rgba(148,163,184,0.6)";
    for (let k = 0; k < 3; k++) {
      const r = 4 + 3 * k + 2 * Math.sin(now / 90 + k);
      ctx.beginPath(); ctx.arc(-10 - 6 * k, -10 - 7 * k, r, 0, 7); ctx.fill();
    }
  }
}

function drawGeometry() {
  const { ctx, w, h } = fit($("geom"));
  ctx.clearRect(0, 0, w, h);
  const f = S.last, now = performance.now();
  const parts = new Set(f ? f.parts : S.cfg ? S.cfg.parts : []);
  const elev = f ? f.elev_deg : 90 - (S.params.pitch_kick_deg || 2);
  const roll = f ? f.roll_deg : 0;
  const thrust = f ? f.thrust_kn : 0;
  const pf = f ? f.propulsion : null;
  const bendZ = f ? Math.max(-1, Math.min(1, f.load_z)) : 0;

  // --- side view
  const cx = w * 0.3, cy = h * 0.52, Lb = Math.min(w * 0.5, h * 0.8);
  ctx.strokeStyle = "#e5e7eb"; ctx.setLineDash([4, 4]);   // local horizon
  ctx.beginPath(); ctx.moveTo(cx - Lb * 0.6, cy); ctx.lineTo(cx + Lb * 0.6, cy); ctx.stroke(); ctx.setLineDash([]);
  ctx.save(); ctx.translate(cx, cy); ctx.rotate(-elev * Math.PI / 180);
  const tail = -Lb / 2, nose = Lb / 2, bend = bendZ * Lb * 0.05;   // body x right, body z down (exaggerated bend)
  if (pf) drawPlume(ctx, tail, pf, now);
  else if (thrust > 0) {
    const fl = 18 + 0.4 * thrust * (0.85 + 0.15 * Math.sin(now / 40));
    ctx.fillStyle = "#f59e0b"; ctx.beginPath(); ctx.moveTo(tail, -6); ctx.lineTo(tail - fl, 0); ctx.lineTo(tail, 6); ctx.fill();
  }
  ctx.strokeStyle = "#374151"; ctx.lineWidth = 14; ctx.lineCap = "round";
  ctx.beginPath(); ctx.moveTo(tail, 0); ctx.quadraticCurveTo(0, bend * 2, nose - 18, 0); ctx.stroke();
  ctx.fillStyle = "#374151"; ctx.beginPath(); ctx.moveTo(nose - 18, -7); ctx.lineTo(nose + 6, 0); ctx.lineTo(nose - 18, 7); ctx.fill();
  const finSide = (sign, on) => {
    if (!on) return; ctx.fillStyle = "#4b5563";
    ctx.beginPath(); ctx.moveTo(tail + 4, sign * 7); ctx.lineTo(tail + 4, sign * 30); ctx.lineTo(tail + 26, sign * 7); ctx.fill();
  };
  for (const fn of S.cfg.fins) {          // fins in the pitch plane stick out; the others are seen edge-on
    if (!parts.has(fn.name)) continue;
    const side = finSideOf(fn.name);
    if (side) finSide(side, true);
    else if (fn.y > 0) { ctx.fillStyle = "rgba(107,114,128,.6)"; ctx.fillRect(tail + 4, -3, 22, 6); }
  }
  if (f) { // CM marker: true axial station, lateral (z) offset ×20 for visibility; 11 m vehicle ↔ Lb px
    const s = Lb / S.cfg.geometry.length;
    ctx.fillStyle = "#fff"; ctx.strokeStyle = COLORS.r; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc((f.cm_mm[0] / 1000) * s, (f.cm_mm[2] / 1000) * s * 20, 4, 0, 7); ctx.fill(); ctx.stroke();
  }
  // detached fins drift aft in side view
  for (const a of S.anims) {
    const k = (now - a.t0) / 1600; if (k > 1) continue;
    ctx.globalAlpha = 1 - k; ctx.fillStyle = COLORS.r;
    const sgn = finSideOf(a.name) || 1;
    ctx.save(); ctx.translate(tail - k * 90, sgn * (14 + k * 50)); ctx.rotate(k * 4);
    ctx.fillRect(-10, -3, 22, 6); ctx.restore(); ctx.globalAlpha = 1;
  }
  ctx.restore();
  ctx.fillStyle = "#6b7480"; ctx.font = "11px system-ui"; ctx.textAlign = "left";
  ctx.fillText(`elev ${elev.toFixed(1)}°  ·  thrust ${thrust.toFixed(1)} kN`, 8, h - 8);
  if (f) ctx.fillText(`CM y ${f.cm_mm[1].toFixed(1)} mm, z ${f.cm_mm[2].toFixed(1)} mm (marker ×20)`, 8, 14);

  // --- rear view
  const rx = w * 0.8, ry = h * 0.48, rb = Math.min(w, h) * 0.08, fl = rb * 2.2;
  ctx.save(); ctx.translate(rx, ry);
  ctx.strokeStyle = "#e5e7eb"; ctx.beginPath(); ctx.arc(0, 0, rb + fl + 8, 0, 7); ctx.stroke();
  ctx.rotate(roll * Math.PI / 180);
  ctx.fillStyle = "#374151"; ctx.beginPath(); ctx.arc(0, 0, rb, 0, 7); ctx.fill();
  for (const { name } of S.cfg.fins) {
    if (!parts.has(name)) continue;
    const ang = finAngle(name);
    ctx.save(); ctx.rotate(ang * Math.PI / 180); ctx.fillStyle = "#4b5563"; ctx.fillRect(rb - 2, -3, fl, 6); ctx.restore();
  }
  ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(rb * 0.55, 0, 3, 0, 7); ctx.fill();  // roll index mark
  for (const a of S.anims) {
    const k = (now - a.t0) / 1600; if (k > 1) continue;
    ctx.save(); ctx.globalAlpha = 1 - k; ctx.rotate(finAngle(a.name) * Math.PI / 180);
    ctx.translate(rb + k * 70, k * 20); ctx.rotate(k * 5); ctx.fillStyle = COLORS.r; ctx.fillRect(0, -3, fl, 6); ctx.restore();
  }
  ctx.restore();
  ctx.fillStyle = "#6b7480"; ctx.textAlign = "center";
  ctx.fillText(`rear view · roll ${roll.toFixed(0)}°`, rx, h - 8);
}

// ---------------------------------------------------------------- 3-D trajectory (orthographic)
function drawTrajectory() {
  const { ctx, w, h } = fit($("traj"));
  ctx.clearRect(0, 0, w, h);
  const { az, el } = S.view, k = Number($("exag").value);
  const proj = ([e, n, u]) => {
    const X = e * Math.cos(az) + n * Math.sin(az), dp = -e * Math.sin(az) + n * Math.cos(az);
    return [X, u * Math.cos(el) - dp * Math.sin(el)];
  };
  const d = S.d, nomP = S.nominal ? S.nominal.enu.map(proj) : [];
  const act = d.enu.map((p, i) => { const q = d.enuNom[i]; return proj([0, 1, 2].map((j) => q[j] + k * (p[j] - q[j]))); });
  const all = nomP.concat(act);
  let span = 1000;
  for (const [x, y] of all) span = Math.max(span, Math.abs(x) * 2, Math.abs(y) * 2);
  // ground grid in E/N
  const g = span * 0.5, sc = (Math.min(w, h) * 0.85) / span, ox = w / 2, oy = h * 0.55;
  const P = (p) => [ox + p[0] * sc, oy - p[1] * sc];
  ctx.strokeStyle = "#eef0f3"; ctx.lineWidth = 1;
  for (let i = -4; i <= 4; i++) {
    const s = (g * i) / 4;
    for (const [a, b] of [[[s, -g, 0], [s, g, 0]], [[-g, s, 0], [g, s, 0]]]) {
      const [x1, y1] = P(proj(a)), [x2, y2] = P(proj(b));
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    }
  }
  ctx.font = "11px system-ui"; ctx.fillStyle = "#6b7480";
  for (const [lab, v] of [["E", [g * 0.5, 0, 0]], ["N", [0, g * 0.5, 0]], ["U", [0, 0, g * 0.5]]]) {
    const [x0, y0] = P(proj([0, 0, 0])), [x1, y1] = P(proj(v));
    ctx.strokeStyle = "#9ca3af"; ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke(); ctx.fillText(lab, x1 + 3, y1);
  }
  const line = (pts, color, dash, width) => {
    if (pts.length < 2) return;
    const step = Math.max(1, Math.floor(pts.length / 800));
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash ? [5, 4] : []);
    ctx.beginPath(); pts.forEach((p, i) => { if (i % step && i !== pts.length - 1) return; const [x, y] = P(p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
    ctx.stroke(); ctx.setLineDash([]);
  };
  line(nomP, COLORS.nom, true, 1.5);
  line(act, COLORS.act, false, 2);
  if (act.length) { const [x, y] = P(act[act.length - 1]); ctx.fillStyle = COLORS.act; ctx.beginPath(); ctx.arc(x, y, 4, 0, 7); ctx.fill(); }
  ctx.fillStyle = "#6b7480"; ctx.textAlign = "right";
  ctx.fillText(`grid ${fmt(g / 4 / 1000)} km`, w - 6, h - 6); ctx.textAlign = "left";
}

// ---------------------------------------------------------------- render loop (throttled)
let lastDraw = 0;
function loop(ts) {
  const minDt = S.lowPower ? 100 : 33;
  const animating = S.anims.some((a) => ts - a.t0 < 1600) || (S.last && S.last.thrust_kn > 0 && S.es);
  if ((S.dirty || animating) && ts - lastDraw >= minDt) {
    lastDraw = ts;
    drawGeometry();
    if (S.dirty) { drawTrajectory(); charts.forEach((c) => c.draw()); }
    S.dirty = false;
  }
  requestAnimationFrame(loop);
}

// ---------------------------------------------------------------- controls
function buildParams() {
  const box = $("params"); box.innerHTML = "";
  for (const [k, p] of Object.entries(S.cfg.params)) {
    const div = document.createElement("div"); div.className = "param";
    div.innerHTML = `<div class="top"><span>${p.label}</span><span class="val" id="v-${k}"></span></div>
      <input type="range" min="${p.min}" max="${p.max}" step="${p.step}" id="p-${k}">`;
    box.appendChild(div);
    const inp = div.querySelector("input");
    inp.value = S.params[k];
    const show = () => {
      const v = Number(inp.value); S.params[k] = v;
      const el = $("v-" + k); el.textContent = `${fmtParam(v)} ${p.unit}`;
      el.classList.toggle("changed", Math.abs(v - p.default) > 1e-12);
      if (k === "pitch_kick_deg") S.dirty = true;
    };
    inp.addEventListener("input", show); show();
  }
}
const fmtParam = (v) => (Math.abs(v) >= 1000 ? (v / 1000).toFixed(0) + "k" : Number(v.toFixed(3)).toString());

const tankNames = () => (S.cfg.propulsion ? S.cfg.propulsion.tanks.map((t) => t.name) : []);
const partOptions = (type, sel) => {
  const list = type === "bird" ? S.cfg.targets : type === "leak" ? tankNames() : S.cfg.parts;
  return list.map((p) => `<option ${p === sel ? "selected" : ""}>${p}</option>`).join("");
};
const EV_LABEL = { bird: "Bird strike", debris: "Debris graze", detach: "Detach", leak: "Fuel leak", cutoff: "Engine cutoff" };
const REGIME_TEXT = {
  off: "off", nominal: "nominal", overexpanded: "overexpanded", underexpanded: "underexpanded",
  underexpanded_vacuum: "vacuum plume", sputtering_flameout: "SPUTTERING", fuel_leak_vent: "LEAK VENTING", cutoff_meco: "cutoff",
};

function renderEvents() {
  const box = $("events"); box.innerHTML = "";
  if (!S.events.length) box.innerHTML = '<div class="muted">None — nominal flight.</div>';
  S.events.forEach((e, i) => {
    const row = document.createElement("div"); row.className = "ev";
    const target = e.type === "cutoff" ? '<span class="muted">main engine</span>'
      : e.type === "leak" ? `<select>${partOptions("leak", e.tank)}</select>` +
        `<input type="number" class="rate" min="0.01" step="0.5" value="${e.rate}" title="leak rate [kg/s]">`
      : `<select>${partOptions(e.type, e.part)}</select>`;
    row.innerHTML = `<span>${EV_LABEL[e.type]}</span>
      <input type="number" min="0" step="0.5" value="${e.t}" title="time [s]">
      ${target}<button class="x" title="remove">✕</button>`;
    row.querySelector("input").onchange = (ev) => (e.t = Number(ev.target.value));
    const sel = row.querySelector("select");
    if (sel) sel.onchange = (ev) => (e.type === "leak" ? (e.tank = ev.target.value) : (e.part = ev.target.value));
    const rate = row.querySelector("input.rate");
    if (rate) rate.onchange = (ev) => (e.rate = Number(ev.target.value));
    row.querySelector("button").onclick = () => { S.events.splice(i, 1); renderEvents(); };
    box.appendChild(row);
  });
}

function setRunning(on) {
  $("run").disabled = on; $("stop").disabled = !on;
  document.querySelectorAll("[data-live]").forEach((b) => (b.disabled = !on));
}

async function startRun() {
  if (S.es) S.es.close();
  S.d = freshData(); S.last = null; S.anims = []; S.eventTimes = []; S.nominal = null; S.parts = [];
  $("log").innerHTML = ""; $("report").innerHTML = '<span class="muted">Running…</span>';
  $("banner").classList.add("hidden");
  S.lowPower = $("lowpower").checked;
  const body = { design: S.design, params: S.params, events: S.events, t_end: Number($("t_end").value), weather: S.wx.value(),
                 speed: Number($("speed").value), parametric: $("parametric").checked, low_power: S.lowPower };
  const r = await fetch("/api/runs", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  const js = await r.json();
  if (!r.ok) return showError(js.error || "request failed", "Run not started: ");
  S.runId = js.id; setRunning(true);
  const es = (S.es = new EventSource(`/api/runs/${js.id}/stream`));
  es.addEventListener("nominal", (m) => { const n = JSON.parse(m.data); n.altKm = n.alt.map((a) => a / 1000); S.nominal = n; S.dirty = true; });
  es.addEventListener("frame", (m) => onFrame(JSON.parse(m.data)));
  es.addEventListener("event", (m) => onEvent(JSON.parse(m.data)));
  es.addEventListener("done", (m) => { const d = JSON.parse(m.data); setRunning(false);
    logLine(`t=${d.t.toFixed(2)}  run ${d.stopped ? "stopped" : "complete"} · compute ${d.compute_s.toFixed(1)} s${$("parametric").checked ? " · diagnosing…" : ""}`); });
  es.addEventListener("report", (m) => renderReport(JSON.parse(m.data)));
  es.addEventListener("error", (m) => { if (m.data) showError(JSON.parse(m.data).reason); });
  es.addEventListener("end", () => { es.close(); S.es = null; setRunning(false); S.dirty = true; });
}

function onFrame(f) {
  const d = S.d, deg = 180 / Math.PI;
  d.t.push(f.t); d.alt.push(f.alt / 1000); d.devR.push(f.dev[0]); d.devA.push(f.dev[1]); d.devC.push(f.dev[2]);
  d.roll.push(f.roll_deg); d.p.push(f.rates[0] * deg); d.q.push(f.rates[1] * deg); d.r.push(f.rates[2] * deg);
  d.qk.push(f.q_kpa); d.aoa.push(f.aoa_deg); d.att.push(f.att_err); d.enu.push(f.enu); d.enuNom.push(f.enu_nom);
  if (S.last) for (const p of S.last.parts) if (!f.parts.includes(p)) S.anims.push({ name: p, t0: performance.now() });
  S.last = f; S.dirty = true;
  $("c-t").textContent = f.t.toFixed(1); $("c-alt").textContent = (f.alt / 1000).toFixed(2);
  $("c-v").textContent = f.speed.toFixed(0); $("c-q").textContent = f.q_kpa.toFixed(1);
  $("c-m").textContent = f.mass.toFixed(0); $("c-roll").textContent = f.roll_deg.toFixed(0);
  $("c-dev").textContent = Math.hypot(...f.dev).toFixed(1);
  const a = f.atm;
  if (a) $("c-atm").textContent = `${a.layer} · ${a.T.toFixed(0)} K · ρ ${a.rho.toExponential(1)} kg/m³ · ${a.regime}` +
    (a.heat_kw_m2 >= 0.1 ? ` · ${a.heat_kw_m2.toFixed(1)} kW/m²` : "");
  $("wind-chip").classList.toggle("hidden", f.wind == null);
  if (f.wind != null) $("c-wind").textContent = f.wind.toFixed(1);
  const pf = f.propulsion;
  $("prop-chip").classList.toggle("hidden", !pf);
  if (pf) {
    $("c-regime").textContent = REGIME_TEXT[pf.regime] || pf.regime;
    $("c-thr").textContent = pf.intensity > 0 ? ` · ${(100 * pf.throttle).toFixed(0)}% · Isp ${pf.isp.toFixed(0)} s` : "";
    $("c-tanks").textContent = Object.entries(pf.tanks).map(([k, v]) => `${k} ${(100 * v.fill).toFixed(0)}%`).join(" ");
    $("prop-chip").className = "chip" + (/sputter|leak/.test(pf.regime) ? " bad" : pf.throttle_limit ? " warn" : "");
    $("prop-chip").title = `exhaust ${pf.regime} · plume intensity ${pf.intensity.toFixed(2)}, expansion ${pf.expansion.toFixed(2)}` +
      (pf.throttle_limit ? ` · throttle limited by ${pf.throttle_limit}` : "") + (pf.slosh > 0.05 ? ` · slosh ${(100 * pf.slosh).toFixed(0)}% R` : "");
  }
  if (f.crew) {
    $("c-g").textContent = f.crew.g.toFixed(1); $("c-dose").textContent = f.crew.dose.toFixed(0);
    $("crew-chip").className = "chip" + (f.crew.worst === "fatal" ? " bad" : f.crew.worst === "injury" ? " warn" : "");
  }
}

function onEvent(e) {
  S.eventTimes.push(e.t);
  if (e.kind === "impact") {
    logLine(`t=${e.t.toFixed(2)}  ${e.label} → ${e.part}: J=${e.impulse.toFixed(2)} N·s, peak ${(e.peak_force / 1e3).toFixed(1)} kN, ` +
      `graze ${e.grazing_deg.toFixed(0)}°, Δω=${e.d_omega.toFixed(4)} rad/s` +
      (e.fractured ? ` — <span class="bad">FRACTURE (margin ${(100 * e.margin).toFixed(0)}%)</span>` :
        e.margin != null ? ` — holds (margin +${(100 * e.margin).toFixed(0)}%)` : ""));
  } else if (e.kind === "detach") {
    logLine(`t=${e.t.toFixed(2)}  <span class="bad">${e.part} detached</span>: Δm=${e.dm.toFixed(1)} kg, Δr_cm=(${e.dcm_mm.map((v) => v.toFixed(1)).join(", ")}) mm`);
  } else if (e.kind === "crew") {
    const unit = e.unit || (e.cause === "g_dose" ? "g·s" : "g");
    logLine(`t=${e.t.toFixed(2)}  <span class="${e.severity === "fatal" ? "bad" : "warn"}">CREW ${e.severity.toUpperCase()}</span> ` +
      `${e.passenger}: ${e.cause.replace("_", " ")} ${e.value.toFixed(1)} ${unit} (limit ${e.limit.toFixed(1)})` +
      (e.hazard ? ` · ${e.hazard}` : "") + (e.event ? ` · ${e.event} on ${e.part}` : ""));
  } else if (e.kind === "proximity") {
    if (e.event === "touchdown")
      logLine(`t=${e.t.toFixed(2)}  touchdown ${e.speed.toFixed(1)} m/s — <span class="${e.outcome === "landing" ? "" : "bad"}">${e.outcome}</span>`);
    else logLine(`t=${e.t.toFixed(2)}  <span class="${e.event === "collision" ? "bad" : "warn"}">${e.event.replace("_", " ")}</span> ` +
      `${e.hazard}: ${e.event === "collision" ? `${e.speed.toFixed(0)} m/s` : `closest ${e.distance.toFixed(0)} m (< ${e.limit} m)`}`);
  } else if (e.kind === "rail_exit") {
    logLine(`t=${e.t.toFixed(2)}  rail exit at ${e.speed.toFixed(1)} m/s, wind ${e.wind_mps.toFixed(1)} m/s → angle of attack ${e.aoa_deg.toFixed(1)}°`);
  } else if (e.kind === "icing") {
    logLine(`t=${e.t.toFixed(2)}  <span class="warn">icing</span> started: ${e.ice_kg.toFixed(2)} kg so far (fin lift × ${e.lift_factor.toFixed(2)})`);
  } else if (e.kind === "aero_overload") {
    logLine(`t=${e.t.toFixed(2)}  <span class="bad">AERO OVERLOAD</span> ${e.part}: ${(e.load_N / 1e3).toFixed(1)} kN vs joint ${(e.joint_strength_N / 1e3).toFixed(1)} kN`);
  } else if (e.kind === "leak") {
    logLine(`t=${e.t.toFixed(2)}  <span class="bad">FUEL LEAK</span> ${e.tank}: ${e.rate.toFixed(2)} kg/s, venting push ${e.vent_force_N.toFixed(0)} N`);
  } else if (e.kind === "cutoff") {
    logLine(`t=${e.t.toFixed(2)}  engine cutoff (MECO), ${e.propellant_left.toFixed(1)} kg usable propellant left`);
  } else if (e.kind === "flameout") {
    logLine(`t=${e.t.toFixed(2)}  <span class="warn">flameout</span>: ${e.empty.join(", ")} at residual · left ` +
      Object.entries(e.tanks).map(([k, v]) => `${k} ${v.toFixed(1)} kg`).join(", "));
  } else if (e.kind === "throttle") {
    logLine(`t=${e.t.toFixed(2)}  throttle limit engaged (${e.reason.replace(/_at_min$/, " — at minimum throttle").replace("max_q", "max-Q").replace("max_g", "G limit")}) at q ${e.q_kpa.toFixed(1)} kPa`);
  } else if (e.kind === "exhaust") {
    logLine(`t=${e.t.toFixed(2)}  exhaust: ${REGIME_TEXT[e.from] || e.from} → <b>${REGIME_TEXT[e.regime] || e.regime}</b>`);
  } else if (e.kind === "recovery") {
    logLine(`t=${e.t.toFixed(2)}  ${e.stage} parachute deployed at ${e.alt.toFixed(0)} m, ${e.speed.toFixed(0)} m/s (C<sub>D</sub>A ${e.cd_area_m2} m²)`);
  } else logLine(`t=${e.t.toFixed(2)}  ${e.part}: ${e.reason || e.kind}`);
}

function logLine(html) { const li = document.createElement("li"); li.innerHTML = html; $("log").appendChild(li); li.scrollIntoView({ block: "nearest" }); }
function showError(msg, prefix = "Simulation aborted: ") { const b = $("banner"); b.textContent = prefix + msg; b.classList.remove("hidden"); setRunning(false); }

function bars(title, entries, fmtv) {
  const max = Math.max(1e-12, ...entries.map((e) => Math.abs(e[1])));
  return `<div class="bars"><h3>${title}</h3>` + entries.map(([k, v]) =>
    `<span>${k}</span><div><div class="bar" style="width:${(100 * Math.abs(v)) / max}%"></div></div><span class="num">${fmtv(v)}</span>`).join("") + "</div>";
}

function crewHtml(c) {
  if (!c) return "";
  const cls = c.status === "safe" ? "ok" : c.status === "near_miss" ? "param" : "bad";
  const lines = c.text.split("\n");
  let html = `<div class="cause ${cls}">${lines[0]}</div><pre>${lines.slice(1).join("\n")}</pre>`;
  const pax = Object.entries(c.summary.passengers);
  if (pax.length) html += bars("Crew peak load / tolerance", pax.map(([n, p]) => [n, p.peak_g / p.g_tol_max]), (v) => (100 * v).toFixed(0) + "%");
  if (c.mechanism && c.mechanism.terms_g)
    html += bars("Felt load at peak by term (g)", Object.entries(c.mechanism.terms_g).sort((a, b) => Math.abs(b[1]) - Math.abs(a[1])), (v) => v.toFixed(1));
  return html;
}

// quick feel for the edited profile: mean wind at a few heights (same law as physics/environment.py)
function windSummary(w) {
  const dir = (deg) => [-Math.sin(deg * Math.PI / 180), -Math.cos(deg * Math.PI / 180)];
  const add = (v, k, deg) => { const d = dir(deg); v[0] += k * d[0]; v[1] += k * d[1]; };
  const at = (h) => {
    const v = [0, 0];
    if (w.surface_wind_mps) add(v, w.surface_wind_mps * Math.pow(Math.min(Math.max(h, 1), w.boundary_layer_m) / 10, w.shear_exponent), w.wind_from_deg);
    if (w.jet_mps) add(v, w.jet_mps * Math.exp(-(((h - w.jet_alt_m) / w.jet_width_m) ** 2)), w.jet_from_deg);
    for (const s of w.shear_layers || []) add(v, s.delta_mps * 0.5 * (1 + Math.tanh(2 * (h - s.alt_m) / Math.max(s.thickness_m, 1))), s.from_deg);
    return Math.hypot(v[0], v[1]);
  };
  const hs = [10, 1000, 3000, 10000];
  return "mean wind " + hs.map((h) => `${at(h).toFixed(0)} m/s @ ${h >= 1000 ? h / 1000 + " km" : h + " m"}`).join(" · ") +
    (w.gust_sigma_mps ? ` · turbulence σ ${w.gust_sigma_mps} m/s` : "") + (w.rain_rate_mmh ? ` · rain ${w.rain_rate_mmh} mm/h` : "") +
    (w.lwc_gm3 && w.delta_T < 0 ? " · icing possible" : "");
}

function weatherHtml(w) {
  if (!w) return "";
  const cls = w.verdict.kind === "weather" ? "param" : w.verdict.kind === "design_margin" ? "bad" : "ok";
  const lines = w.text.split("\n");
  return `<div class="cause ${cls}">${lines[0]}</div><pre>${lines.slice(1).join("\n")}</pre>`;
}

function renderReport(r) {
  const box = $("report");
  const crew = crewHtml(r.crew) + weatherHtml(r.weather);
  if (!r.anomaly) { box.innerHTML = crew + `<div class="cause ok">No trajectory anomaly — all residuals below detection thresholds.</div>`; return; }
  const cls = r.root_cause.kind === "parameter" ? "param" : "";
  const own = r.text.split("\n\n").pop();
  const lines = own.split("\n").slice(1).join("\n");
  let html = crew + `<div class="cause ${cls}">${r.root_cause.summary}</div><pre>${lines}</pre>`;
  const pct = (v) => (100 * v).toFixed(0) + "%";
  html += bars("Rotational equation terms (share of Δω̇)", Object.entries(r.terms.rotational_share).sort((a, b) => b[1] - a[1]), pct);
  html += bars("Translational equation terms (share of Δa)", Object.entries(r.terms.translational_share).sort((a, b) => b[1] - a[1]), pct);
  if (r.params && r.params.ranking.length)
    html += bars("Design-parameter fit (R²)", r.params.ranking.slice(0, 5).map((p) => [p.label, Math.max(0, p.r2)]), (v) => v.toFixed(2));
  if (r.phase_share) html += bars("Deviation growth by flight phase", Object.entries(r.phase_share).sort((a, b) => b[1] - a[1]), pct);
  box.innerHTML = html;
}

// ---------------------------------------------------------------- design selection
async function loadDesign(ref) {
  const r = await fetch("/api/config" + (ref ? `?design=${encodeURIComponent(ref)}` : ""));
  const cfg = await r.json();
  if (!r.ok) return showError(cfg.error);
  S.cfg = cfg; S.design = cfg.design.ref; S.params = {};
  for (const [k, p] of Object.entries(S.cfg.params)) S.params[k] = p.default;
  $("live-part").innerHTML = S.cfg.parts.map((p) => `<option>${p}</option>`).join("");
  $("t_end").value = cfg.t_end; $("t_end").max = cfg.max_t_end;
  const tEv = Math.min(8, Math.round(cfg.t_end / 3));
  if (S.events === null) S.events = [{ type: "bird", t: tEv, part: S.cfg.parts[0] || S.cfg.core }];
  S.events = S.events.filter((e) => (e.type === "cutoff" ? !!cfg.propulsion
    : e.type === "leak" ? tankNames().includes(e.tank) : S.cfg.targets.includes(e.part)));
  document.querySelectorAll(".prop-only").forEach((b) => b.classList.toggle("hidden", !cfg.propulsion));
  $("prop-chip").classList.add("hidden");
  S.d = freshData(); S.last = null; S.nominal = null; S.eventTimes = []; S.anims = [];
  $("design").title = cfg.design.description || "";
  $("crew-chip").classList.toggle("hidden", !cfg.crew.length);
  if (cfg.weather && cfg.weather !== "custom" && S.wx) S.wx.select(cfg.weather);
  buildParams(); renderEvents(); S.dirty = true;
}

// ---------------------------------------------------------------- init
async function init() {
  S.d = freshData();
  S.events = null;
  S.wx = weatherEditor("weather", weatherEditorEls("wx"), { onError: (m) => alert(m), derived: windSummary });
  await S.wx.refresh("calm");
  await loadDesign(null);
  const b = S.cfg.backend;
  $("backend").textContent = `${b.name === "cupy" ? "GPU" : "CPU"} · ${b.detail} · ${b.cpus} cores`;
  $("backend").title = $("backend").textContent;
  const refresh = await designPicker("rocket", $("design"), $("design-file"), loadDesign,
    (msg) => { const bn = $("banner"); bn.textContent = msg; bn.style.whiteSpace = "pre-line"; bn.classList.remove("hidden"); });
  await refresh(S.design);
  $("load-design").onclick = () => $("design-file").click();
  $("reset").onclick = () => { for (const [k, p] of Object.entries(S.cfg.params)) S.params[k] = p.default; buildParams(); };
  document.querySelectorAll("[data-add]").forEach((btn) => (btn.onclick = () => {
    const type = btn.dataset.add, last = S.events.length ? S.events[S.events.length - 1].t : 5;
    if (type === "leak") S.events.push({ type, t: last + 5, tank: tankNames()[0], rate: 5 });
    else if (type === "cutoff") S.events.push({ type, t: last + 5 });
    else S.events.push({ type, t: last + 5, part: S.cfg.parts[type === "debris" ? Math.min(2, S.cfg.parts.length - 1) : 0] || S.cfg.core });
    renderEvents();
  }));
  document.querySelectorAll("[data-live]").forEach((btn) => (btn.onclick = () => {
    if (!S.runId) return;
    fetch(`/api/runs/${S.runId}/trigger`, { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ type: btn.dataset.live, part: $("live-part").value }) });
  }));
  $("run").onclick = startRun;
  $("stop").onclick = () => S.runId && fetch(`/api/runs/${S.runId}/stop`, { method: "POST" });
  $("exag").onchange = () => (S.dirty = true);
  $("lowpower").onchange = (e) => { S.lowPower = e.target.checked; S.dirty = true; };
  const tc = $("traj"); let drag = null;
  tc.addEventListener("mousedown", (e) => (drag = [e.clientX, e.clientY]));
  window.addEventListener("mouseup", () => (drag = null));
  window.addEventListener("mousemove", (e) => {
    if (!drag) return;
    S.view.az += (e.clientX - drag[0]) * 0.01;
    S.view.el = Math.max(-1.45, Math.min(1.45, S.view.el + (e.clientY - drag[1]) * 0.01));
    drag = [e.clientX, e.clientY]; S.dirty = true;
  });
  window.addEventListener("resize", () => (S.dirty = true));
  requestAnimationFrame(loop);
}
init();
