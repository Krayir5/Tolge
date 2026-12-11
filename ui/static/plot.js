// Shared 2-D canvas helpers (line charts, HiDPI fit, number format) — no libraries.
"use strict";

// pages override these hooks
const PLOT = { lowPower: () => false, eventTimes: () => [] };

class Chart {
  constructor(canvas, title, unit, series, opts = {}) {
    Object.assign(this, { canvas, title, unit, series, xUnit: opts.xUnit || "s", limits: opts.limits || (() => []) });
  }
  draw() {
    const { ctx, w, h } = fit(this.canvas);
    ctx.clearRect(0, 0, w, h);
    const L = 46, Rm = 8, T = 18, B = 18, pw = w - L - Rm, ph = h - T - B;
    let x0 = 0, x1 = 1, y0 = Infinity, y1 = -Infinity;
    const lines = this.series.map((s) => ({ s, x: s.x(), y: s.y() }));
    for (const { x, y } of lines) {
      if (!x || !x.length) continue;
      x1 = Math.max(x1, x[x.length - 1]);
      for (const v of y) if (v != null && isFinite(v)) { if (v < y0) y0 = v; if (v > y1) y1 = v; }
    }
    const lims = this.limits().filter((v) => v != null && isFinite(v));
    if (isFinite(y0)) for (const v of lims) { const span = Math.max(y1 - y0, 1e-9); if (v > y0 - 0.5 * span && v < y1 + 0.5 * span) { y0 = Math.min(y0, v); y1 = Math.max(y1, v); } }
    if (!isFinite(y0)) { y0 = 0; y1 = 1; }
    if (y1 - y0 < 1e-9) { y0 -= 0.5; y1 += 0.5; }
    const pad = (y1 - y0) * 0.08; y0 -= pad; y1 += pad;
    const X = (v) => L + ((v - x0) / (x1 - x0)) * pw, Y = (v) => T + (1 - (v - y0) / (y1 - y0)) * ph;
    // grid + labels
    ctx.font = "11px system-ui"; ctx.fillStyle = "#6b7480"; ctx.strokeStyle = "#eef0f3"; ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const v = y0 + ((y1 - y0) * i) / 4, yy = Math.round(Y(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(L, yy); ctx.lineTo(w - Rm, yy); ctx.stroke();
      ctx.textAlign = "right"; ctx.fillText(fmt(v), L - 4, yy + 3);
    }
    ctx.textAlign = "left"; ctx.fillStyle = "#1d232b"; ctx.font = "600 11px system-ui";
    ctx.fillText(`${this.title} [${this.unit}]`, L, 12);
    ctx.font = "11px system-ui"; ctx.textAlign = "right"; ctx.fillStyle = "#6b7480";
    ctx.fillText(`${fmt(x1)} ${this.xUnit}`, w - Rm, h - 4);
    if (y0 < 0 && y1 > 0) { ctx.strokeStyle = "#d1d5db"; ctx.beginPath(); ctx.moveTo(L, Y(0)); ctx.lineTo(w - Rm, Y(0)); ctx.stroke(); }
    ctx.strokeStyle = "rgba(217,119,6,.8)"; ctx.setLineDash([6, 3]);
    for (const v of lims) { if (v < y0 || v > y1) continue; const yy = Y(v); ctx.beginPath(); ctx.moveTo(L, yy); ctx.lineTo(w - Rm, yy); ctx.stroke(); }
    ctx.setLineDash([]);
    // event markers
    ctx.strokeStyle = "rgba(220,38,38,.5)"; ctx.setLineDash([3, 3]);
    for (const te of PLOT.eventTimes()) { const xx = X(te); ctx.beginPath(); ctx.moveTo(xx, T); ctx.lineTo(xx, T + ph); ctx.stroke(); }
    ctx.setLineDash([]);
    // series (decimated to ≤ 1 point per pixel)
    let lx = w - Rm;
    for (const { s, x, y } of lines) {
      if (!x || x.length < 2) continue;
      const step = Math.max(1, Math.floor(x.length / pw));
      ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 1.5; ctx.setLineDash(s.dash ? [5, 4] : []);
      ctx.beginPath();
      let started = false;
      for (let i = 0; i < x.length; i += step) {
        const v = y[i]; if (v == null || !isFinite(v)) continue;
        const px = X(x[i]), py = Y(v);
        started ? ctx.lineTo(px, py) : ctx.moveTo(px, py); started = true;
      }
      const k = x.length - 1; if (y[k] != null) ctx.lineTo(X(x[k]), Y(y[k]));
      ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = s.color; ctx.textAlign = "right"; ctx.fillText(s.label, lx, 12);
      lx -= ctx.measureText(s.label).width + 10;
    }
  }
}

function fmt(v) {
  const a = Math.abs(v);
  if (a >= 1e4) return v.toExponential(1);
  if (a >= 100) return v.toFixed(0);
  if (a >= 1) return v.toFixed(1);
  if (a === 0) return "0";
  return a >= 0.01 ? v.toFixed(3) : v.toExponential(1);
}

function fit(canvas) {
  const dpr = PLOT.lowPower() ? 1 : Math.min(window.devicePixelRatio || 1, 2);
  // logical height is read once: assigning canvas.height (HiDPI backing store) overwrites the attribute
  if (canvas._h == null) canvas._h = Number(canvas.getAttribute("height"));
  const w = canvas.clientWidth, h = canvas._h;
  if (canvas.width !== Math.round(w * dpr) || canvas._dpr !== dpr) {
    canvas.width = Math.round(w * dpr); canvas.style.height = h + "px"; canvas.height = Math.round(h * dpr); canvas._dpr = dpr;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}


// ---------------------------------------------------------------- design picker (shared by both pages)
// Fills <select> with presets + custom designs of one kind; a file input uploads a JSON/YAML design
// (validated by the server, kept in memory). onPick(ref) is called with the chosen design.
// ---------------------------------------------------------------- weather picker + editor (shared)
// Preset / custom / uploaded weather from /api/weather, a "customize" panel with every editable field
// (grouped, slider + number), file upload and "save as file". value() is what a run sends: the
// chosen name, or {extends: name, ...changed keys} once something was edited.
const LAYER_DEFAULTS = {
  shear_layers: { alt_m: 3000, thickness_m: 400, delta_mps: 0, from_deg: 270 },
  discrete_gusts: { alt_m: 1500, thickness_m: 300, amplitude_mps: 0, from_deg: 0 },
};

function weatherEditor(kind, el, { onError = alert, derived = null, onChange = null } = {}) {
  const st = { list: [], fields: [], base: null, over: {} };
  const item = () => st.list.find((w) => w.name === el.select.value);
  const cur = () => ({ ...(st.base || {}), ...st.over });
  const get = (key) => {
    const [k, i, f] = key.split(".");
    if (!f) return cur()[k];
    const row = (cur()[k] || [])[+i];
    return row ? row[f] : LAYER_DEFAULTS[k][f];
  };
  const set = (key, v) => {
    const [k, i, f] = key.split(".");
    if (!f) { st.over[k] = v; return; }
    const rows = (cur()[k] || []).map((r) => ({ ...r }));
    while (rows.length <= +i) rows.push({ ...LAYER_DEFAULTS[k] });
    rows[+i][f] = v;
    st.over[k] = rows;
  };
  const nOver = () => Object.keys(st.over).length;
  const status = () => {
    el.status.textContent = nOver() ? `customized: ${nOver()} change${nOver() > 1 ? "s" : ""}` : "";
    el.reset.classList.toggle("hidden", !nOver());
    if (el.derived && derived) el.derived.textContent = derived(cur());
    if (onChange) onChange();
  };
  const fmtv = (v, step) => (step >= 1 ? String(Math.round(v)) : String(+(+v).toFixed(4)));
  const render = () => {
    const groups = [...new Set(st.fields.map((f) => f.group))];
    el.box.innerHTML = groups.map((g) => `<details${g === groups[0] ? " open" : ""}><summary>${g}</summary>` +
      st.fields.filter((f) => f.group === g).map((f) => {
        const v = get(f.key) ?? f.min;
        return `<div class="wx-row" data-key="${f.key}"><span class="wx-l" title="${f.key}">${f.label}</span>` +
          `<input type="range" min="${f.min}" max="${f.max}" step="${f.step}" value="${v}">` +
          `<input type="number" min="${f.min}" max="${f.max}" step="${f.step}" value="${fmtv(v, f.step)}">` +
          `<span class="muted wx-u">${f.unit}</span></div>`;
      }).join("") + `</details>`).join("");
    for (const row of el.box.querySelectorAll(".wx-row")) {
      const key = row.dataset.key, spec = st.fields.find((f) => f.key === key);
      const [range, num] = row.querySelectorAll("input");
      const upd = (v, from) => {
        v = Number(v); if (!Number.isFinite(v)) return;
        if (spec.step >= 1) v = Math.round(v);
        set(key, v);
        if (from !== range) range.value = v;
        if (from !== num) num.value = fmtv(v, spec.step);
        row.classList.add("changed"); status();
      };
      range.oninput = () => upd(range.value, range);
      num.onchange = () => upd(num.value, num);
      if (key.split(".")[0] in st.over || key in st.over) row.classList.add("changed");
    }
    status();
  };
  const pick = () => {
    const w = item(); st.base = w ? w.values : null; st.over = {};
    el.select.title = w ? (w.description || w.label) : "";
    render();
  };
  const refresh = async (selected) => {
    const js = await (await fetch(`/api/weather?kind=${kind}`)).json();
    st.list = js.weather || []; st.fields = js.fields || [];
    el.select.innerHTML = st.list.map((w) => `<option value="${w.name}"${w.error ? " disabled" : ""}>` +
      `${w.preset ? "" : w.uploaded ? "⇪ " : "★ "}${w.error ? "⚠ " : ""}${w.label}</option>`).join("");
    if (selected && st.list.some((w) => w.name === selected)) el.select.value = selected;
    pick();
  };
  el.select.onchange = pick;
  el.edit.onclick = () => {
    el.panel.classList.toggle("hidden");
    el.edit.textContent = el.panel.classList.contains("hidden") ? "customize…" : "hide editor";
  };
  el.reset.onclick = () => { st.over = {}; render(); };
  el.load.onclick = () => el.file.click();
  el.file.onchange = async () => {
    const f = el.file.files[0]; if (!f) return;
    const text = await f.text(); el.file.value = "";
    const r = await fetch("/api/weather", { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ text, filename: f.name }) });
    const js = await r.json();
    if (!r.ok) return onError(js.problems ? `${f.name}:\n• ` + js.problems.join("\n• ") : js.error);
    if (js.kind !== kind) return onError(`${f.name} is a ${js.kind.replace("_", " ")} file, not a ${kind.replace("_", " ")}`);
    await refresh(js.name);
  };
  const value = () => {
    if (!nOver()) return el.select.value;
    const w = item();
    return { extends: el.select.value, name: `${el.select.value}_custom`,
             label: `${w ? w.label : el.select.value} (customized)`, ...st.over };
  };
  el.save.onclick = () => {
    const name = (prompt("Name for the weather file (letters, digits, _):", `${el.select.value}_custom`) || "")
      .trim().replace(/[^A-Za-z0-9_-]/g, "_");
    if (!name) return;
    const v = value();
    const doc = { schema: "mergen.weather/1", kind, name,
                  label: typeof v === "string" ? `${item().label} (copy)` : v.label,
                  description: `Customized from ${el.select.value}.`, extends: el.select.value, ...st.over };
    const a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([JSON.stringify(doc, null, 2) + "\n"], { type: "application/json" }));
    a.download = `${name}.json`; a.click(); URL.revokeObjectURL(a.href);
  };
  return { refresh, value, select: (name) => { if (st.list.some((w) => w.name === name)) { el.select.value = name; pick(); } } };
}

// weather editor markup: one call per page, inserted after the given row
function weatherEditorEls(prefix) {
  const $p = (id) => document.getElementById(`${prefix}-${id}`);
  return { select: $p("select"), edit: $p("edit"), load: $p("load"), file: $p("file"), panel: $p("panel"),
           box: $p("fields"), status: $p("status"), reset: $p("reset"), save: $p("save"), derived: $p("derived") };
}

async function designPicker(kind, select, fileInput, onPick, onError) {
  const refresh = async (selected) => {
    const js = await (await fetch(`/api/designs?kind=${kind}`)).json();
    select.innerHTML = "";
    for (const d of js.designs) {
      const o = document.createElement("option");
      o.value = d.ref || d.name;
      o.textContent = d.error ? `⚠ ${d.name} (invalid)` : `${d.preset ? "" : "★ "}${d.label || d.name}`;
      o.disabled = !!d.error; o.title = d.error || d.description || d.source || "";
      if (o.value === selected) o.selected = true;
      select.appendChild(o);
    }
  };
  select.onchange = () => onPick(select.value);
  if (fileInput) fileInput.onchange = async () => {
    const f = fileInput.files[0]; if (!f) return;
    const text = await f.text(); fileInput.value = "";
    const r = await fetch("/api/designs", { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ text, filename: f.name }) });
    const js = await r.json();
    if (!r.ok) return onError(js.problems ? `${f.name}:\n• ` + js.problems.join("\n• ") : js.error);
    if (js.design.kind !== kind) return onError(`${f.name} is a ${js.design.kind} design, not a ${kind}`);
    await refresh(js.design.name); onPick(js.design.name);
  };
  return refresh;
}
