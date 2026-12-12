// "Üretim" workshop: build your own rocket the way Tinkercad builds shapes. The vehicle stands on a
// gridded workplane (render/workshopView.js); click a part to select it and it gets a bounding
// box with white handles: drag the top handle for its length, a corner handle for its diameter
// (Shift: both together, proportional), the fin handles for root chord / span / tip chord. Its
// dimensions show as numbers (mm) beside the box: click one and type a new value. Sizes snap to
// the chosen grid step. Shapes are added from the "Şekiller" panel (click, or drag onto the
// vehicle where they should go); the "Şekil" panel edits the rest (material, propellant, wall,
// thrust…). Undo / redo, duplicate, delete, stack order and the live analysis (length, mass, T/W,
// errors) are always at hand. "Bitti" hands the design to the scene (same schema as
// design/presets.js), "Vazgeç" drops the edits, "Fırlat" hands it over and launches it from the
// main base. This is the only builder: the pre-launch fault badge (⛔/⚠, ui/designReport.js), the
// full analysis report, templates and JSON export / import live here too.
//
// Parts stay a stack from the nose (top) to the tail (bottom), as the analysis and the physics
// conversion need: a shape's place is its position in that stack, not a free 3D position.

import { analyzeDesign } from '../design/analysis.js';
import { buildRocketMesh } from '../design/rocketMesh.js';
import { materials, propellants, componentTypes } from '../design/materials.js';
import { FIELDS, DEFAULTS } from '../design/fields.js';
import { analysisHtml, createFaultBadge, downloadJson } from './designReport.js';
import { createWorkshopView } from '../render/workshopView.js';
import { mountUavBuilder } from './uavBuilder.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const fmt = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d }) : '–');
const mm = (m) => fmt(m * 1000, m * 1000 < 100 ? 1 : 0);
const MIN_M = 0.001;
export const SNAPS = [[0, 'Kapalı'], [0.001, '1 mm'], [0.005, '5 mm'], [0.01, '1 cm'], [0.05, '5 cm'], [0.1, '10 cm'], [0.25, '25 cm'], [0.5, '50 cm']];

// ------------------------------------------------------------------ pure helpers (node tests)

// Rounded to 1 µm as well, so 0.1 + 0.2-style float noise never reaches the fields.
export const snapTo = (v, step) => Math.round((step > 0 ? Math.round(v / step) * step : v) * 1e6) / 1e6;

// Each part's world-space shape for picking and handles (y up, base of the stack at y = 0).
// hull: { kind: 'hull', y0, y1, r }; fins: { kind: 'fins', yb, root, tip, span, r0, count, t }.
export function partShapes(design, analysis) {
  return design.components.map((c, i) => {
    const p = analysis.layout[i];
    if (c.type === 'fins') {
      return { kind: 'fins', i, yb: p.xBase, root: c.root, tip: c.tip || 0, span: c.span, r0: p.hostRadius || 0,
        count: c.count, t: c.thickness / 1000 };
    }
    return { kind: 'hull', i, y0: p.xBase, y1: p.xTop, r: c.diameter / 2 };
  });
}

// Ray { o, d } against the parts: the nearest hit { i, t } or null.
export function pickPart(shapes, ray) {
  const { o, d } = ray;
  let best = null;
  const take = (i, t) => {
    if (t > 0 && (!best || t < best.t)) best = { i, t };
  };
  for (const s of shapes) {
    if (s.kind === 'hull') { // cylinder about the y axis between y0 and y1, with its caps
      const a = d[0] * d[0] + d[2] * d[2], b = 2 * (o[0] * d[0] + o[2] * d[2]), c = o[0] * o[0] + o[2] * o[2] - s.r * s.r;
      const disc = b * b - 4 * a * c;
      if (a > 1e-12 && disc >= 0) {
        for (const t of [(-b - Math.sqrt(disc)) / (2 * a), (-b + Math.sqrt(disc)) / (2 * a)]) {
          const y = o[1] + t * d[1];
          if (y >= s.y0 && y <= s.y1) take(s.i, t);
        }
      }
      for (const y of [s.y0, s.y1]) {
        if (Math.abs(d[1]) < 1e-12) continue;
        const t = (y - o[1]) / d[1], x = o[0] + t * d[0], z = o[2] + t * d[2];
        if (x * x + z * z <= s.r * s.r) take(s.i, t);
      }
    } else { // each fin: a trapezoid in the plane through the axis at its angle
      for (let k = 0; k < s.count; k++) {
        const a = (2 * Math.PI * k) / s.count, u = [Math.cos(a), 0, Math.sin(a)], n = [-Math.sin(a), 0, Math.cos(a)];
        const dn = d[0] * n[0] + d[2] * n[2];
        if (Math.abs(dn) < 1e-9) continue;
        const t = -(o[0] * n[0] + o[2] * n[2]) / dn, p = [o[0] + t * d[0], o[1] + t * d[1], o[2] + t * d[2]];
        const rad = p[0] * u[0] + p[2] * u[2], y = p[1] - s.yb, f = (rad - s.r0) / s.span;
        if (f >= 0 && f <= 1 && y >= 0 && y <= s.root + (s.tip - s.root) * f) take(s.i, t);
      }
    }
  }
  return best;
}

// Where a shape dropped at height y [m] goes in the nose-to-tail stack.
export function insertIndexAt(design, analysis, y) {
  let best = design.components.length;
  for (let i = 0; i < design.components.length; i++) {
    const c = design.components[i], p = analysis.layout[i];
    if (c.type === 'fins') continue;
    if (y > p.xTop) return Math.min(best, i);
    if (y >= p.xBase) return y > (p.xBase + p.xTop) / 2 ? i : i + 1;
  }
  return best;
}

// The dimensions shown in the view, per type: [key, label, isDiameter]. Values in metres except
// the fin thickness (mm in the design).
export function dimsOf(type) {
  if (type === 'fins') return [['root', 'Kök'], ['span', 'Açıklık'], ['tip', 'Uç'], ['thickness', 'Kalınlık']];
  return [['length', 'Boy'], ['diameter', 'Çap']];
}

// Set one dimension (metres; fin thickness in mm) with sane limits.
export function setDimension(c, key, value) {
  if (!Number.isFinite(value)) return;
  if (key === 'thickness') c.thickness = Math.max(0.1, value);
  else if (key === 'tip') c.tip = Math.max(0, value);
  else c[key] = Math.max(MIN_M, value);
  if (key === 'diameter' && c.wall !== undefined) c.wall = Math.min(c.wall, (c.diameter * 1000) / 2 - 0.1); // wall < radius
}

// ------------------------------------------------------------------ the workshop

// deps: { getDesign(), onApply(design) }
// opts: getDesign(), onApply(design), presets ({ key: design }), onLaunch() (after onApply: fly it
// from the main base), onUav(design) (the UAV / drone section, ui/uavBuilder.js: fly it from the
// base's UAV pad), and returns { show, hide, setFindings(list), open }.
// One line under a ready-made rocket's name: stages, height, what it carries.
export function presetBlurb(p) {
  const cs = p.components || [];
  const stages = new Set(cs.map((c) => c.stage)).size;
  const sat = cs.filter((c) => c.type === 'payload').reduce((m, c) => m + (c.mass || 0), 0);
  let h = 0;
  for (const c of cs) if (c.type !== 'fins') h += (c.length || 0) - (c.overlap || 0);
  return `${stages} kademe · ${h.toFixed(1)} m${sat ? ` · ${sat} kg yük` : ''}`;
}

export function createWorkshop(root, { getDesign, onApply, presets = {}, onLaunch = null, onUav = null }) {
  root.innerHTML = `
    <div class="ws-top">
      <button type="button" class="primary" data-act="done" title="Tasarımı sahneye al">Bitti</button>
      <button type="button" data-act="cancel" title="Değişiklikleri at (Esc)">Vazgeç</button>
      <button type="button" class="launch" data-act="launch" title="Tasarımı sahneye al ve ana üsten fırlat">Fırlat 🚀</button>
      <strong class="ws-title">Üretim</strong><input type="text" data-k="name" maxlength="40" aria-label="Araç adı">
      <span data-out="faults"></span>
      <span class="ws-sep"></span>
      <button type="button" data-act="undo" title="Geri al (Ctrl+Z)" aria-label="Geri al">↶</button>
      <button type="button" data-act="redo" title="Yinele (Ctrl+Shift+Z)" aria-label="Yinele">↷</button>
      <button type="button" data-act="dup" title="Çoğalt (Ctrl+D)">Çoğalt</button>
      <button type="button" data-act="del" title="Sil (Delete)">Sil</button>
      <button type="button" data-act="up" title="Yukarı taşı (↑)" aria-label="Yukarı taşı">▲</button>
      <button type="button" data-act="down" title="Aşağı taşı (↓)" aria-label="Aşağı taşı">▼</button>
      <span class="ws-sep"></span>
      <button type="button" data-act="fit" title="Sığdır (F)">Sığdır</button>
      <button type="button" data-act="home" title="Ev görünümü">Ev</button>
    </div>
    <div class="ws-main">
      <aside class="ws-list" aria-label="Parçalar"><h4>Parçalar <small>burun → kuyruk</small></h4><ol data-out="list"></ol></aside>
      <div class="ws-view">
        <canvas aria-label="Üretim çalışma düzlemi"></canvas>
        <svg class="ws-lines" aria-hidden="true"></svg>
        <div class="ws-handles"></div>
        <p class="ws-help">Sol tık: seç · boşta sürükle / sağ tık: döndür · Shift+sürükle / orta tık: kaydır · tekerlek: yakınlaş ·
          kutuyu tutup çek: boyutlandır (Shift: orantılı) · sayıya tıkla: yaz</p>
        <label class="ws-snap">Izgara adımı <select data-k="snap">${SNAPS.map(([v, l]) => `<option value="${v}">${l}</option>`).join('')}</select></label>
      </div>
      <aside class="ws-side">
        <section class="ws-presets"><h4>Hazır roketler <small>tek tıkla yükle (geri alınabilir)</small></h4>
          <div class="preset-list">${Object.entries(presets).map(([k, p]) => `<button type="button" data-preset="${esc(k)}"
            title="${esc(p.name)}: tasarımı yükle (Ctrl+Z ile geri alınır)"><b>${esc(p.name)}</b><small>${esc(presetBlurb(p))}</small></button>`).join('')}</div></section>
        <section class="ws-shapes"><h4>Şekiller</h4><div class="tiles">${Object.entries(componentTypes).map(([k, n]) =>
          `<button type="button" class="tile" data-shape="${k}" title="${esc(n)}: tıkla ya da araca sürükle">${shapeIcon(k)}<span>${esc(n)}</span></button>`).join('')}</div></section>
        <section class="ws-inspect" data-out="inspect"></section>
        <div data-out="uav"></div>
        <details class="ws-more" data-k="analysis-box"><summary>Analiz <small>boyut, ham madde, kütle, kademeler</small></summary>
          <div class="ws-report" data-out="analysis"></div></details>
        <details class="ws-more"><summary>Dosya</summary>
          <div class="ws-file">
            <button type="button" data-act="dl-design">Tasarımı indir (JSON)</button>
            <button type="button" data-act="dl-physics" title="physics/ Part / Engine biçimi: kg, m, kg·m², N; +x burna doğru, orijin taban">Fizik parçalarını indir (JSON)</button>
            <label class="block">Tasarım içe aktar (JSON yapıştır)<textarea data-k="import" rows="4" spellcheck="false"></textarea></label>
            <button type="button" data-act="import">İçe aktar</button><span class="import-msg" role="status"></span>
          </div></details>
      </aside>
    </div>
    <div class="ws-bottom" data-out="summary" aria-live="polite"></div>`;

  const $ = (s) => root.querySelector(s);
  const canvas = $('canvas'), svg = $('.ws-lines'), handlesEl = $('.ws-handles');
  let view = null, design = null, analysis = null, shapes = [], sel = -1, hover = -1;
  let history = [], future = [], snap = 0.01, drag = null, raf = 0, open = false, dirtyMesh = true;

  // ---------------------------------------------------------------- state
  const snapshot = () => JSON.stringify(design);
  function commit() { // after an edit is finished: one undo step
    const s = snapshot();
    if (history[history.length - 1] !== s) {
      history.push(s);
      if (history.length > 100) history.shift();
      future = [];
    }
  }
  function changed(full = true) { // full = false during a drag: list and inspector stay as they are
    analysis = analyzeDesign(design);
    if (analysis.ok) shapes = partShapes(design, analysis);
    dirtyMesh = true;
    if (full) {
      renderList();
      renderInspect();
      renderReport();
    }
    renderSummary();
    renderFaults();
  }
  // The full report, only while its box is open (cheap, but no work for a closed box).
  function renderReport() {
    if ($('[data-k=analysis-box]').open) $('[data-out=analysis]').innerHTML = analysisHtml(analysis);
  }
  // Fault badge: the draft's own input errors (live) and the checks of the vehicle in the scene
  // (pre-launch design check, last flight's limits: main.js) while the draft is that vehicle.
  const faults = createFaultBadge($('[data-out=faults]'));
  let outside = [];
  function renderFaults() {
    const input = analysis && !analysis.ok ? analysis.errors.map((e) => {
      const m = /^(.+?):\s*(.+)$/.exec(e);
      return { code: 'input', severity: 'critical', title: m ? `Girdi hatası: ${m[2]}` : `Girdi hatası: ${e}`, message: e,
        components: m ? [m[1]] : [], params: {}, fix: 'Parçayı seçip bu alanı geçerli bir değerle düzeltin.', source: 'input' };
    }) : [];
    const same = design && snapshot() === JSON.stringify(getDesign());
    const list = [...input, ...(same ? outside.filter((f) => f.source !== 'input') : [])];
    faults.setFindings(list);
    const crit = list.some((f) => f.severity === 'critical');
    const L = $('[data-act=launch]');
    L.hidden = !onLaunch;
    L.disabled = !analysis.ok || crit;
    L.title = crit ? 'Kritik hata var: fırlatma engellendi (⛔ işaretine tıkla)' : 'Tasarımı sahneye al ve ana üsten fırlat';
  }
  $('[data-k=analysis-box]').addEventListener('toggle', renderReport);
  $('[data-act=launch]').addEventListener('click', () => {
    if (!analysis.ok || !onLaunch) return;
    onApply(structuredClone(design));
    hide();
    onLaunch();
  });
  root.querySelectorAll('[data-preset]').forEach((b) => b.addEventListener('click', () => {
    const p = presets[b.dataset.preset];
    if (!p) return;
    design = structuredClone(p);
    $('[data-k=name]').value = design.name;
    sel = -1;
    changed();
    commit();
    fit();
  }));
  const slugName = () => (design.name || 'arac').toLowerCase().replace(/[^a-z0-9]+/g, '-');
  $('[data-act=dl-design]').addEventListener('click', () => downloadJson(`${slugName()}-tasarim.json`, design));
  $('[data-act=dl-physics]').addEventListener('click', () => {
    if (analysis.ok) downloadJson(`${slugName()}-fizik.json`, analysis.physics);
  });
  $('[data-act=import]').addEventListener('click', () => {
    const msg = $('.import-msg');
    try {
      const d = JSON.parse($('[data-k=import]').value);
      if (!d || !Array.isArray(d.components)) throw new Error('"components" dizisi yok');
      design = { name: String(d.name || 'Araç'), components: d.components };
      $('[data-k=name]').value = design.name;
      sel = -1;
      changed();
      commit();
      fit();
      msg.textContent = 'İçe aktarıldı (Geri al ile dönebilirsin).';
    } catch (err) {
      msg.textContent = `Geçersiz JSON: ${err.message}`;
    }
  });
  function restore(s) {
    design = JSON.parse(s);
    sel = Math.min(sel, design.components.length - 1);
    changed();
  }

  // ---------------------------------------------------------------- open / close
  function show() {
    design = structuredClone(getDesign());
    history = [snapshot()];
    future = [];
    sel = -1;
    root.hidden = false;
    open = true;
    document.body.classList.add('workshop-open');
    if (!view) {
      view = createWorkshopView(canvas);
      if (!view) {
        $('.ws-view').insertAdjacentHTML('beforeend', '<p class="ws-help">WebGL yok: 3B çalışma düzlemi açılamadı.</p>');
      }
    }
    const L = analyzeDesign(design).totals?.length || 5;
    snap = L > 8 ? 0.1 : L > 2 ? 0.01 : 0.005;
    $('[data-k=snap]').value = String(snap);
    $('[data-k=name]').value = design.name;
    changed();
    home();
    loop();
  }
  function hide() {
    root.hidden = true;
    open = false;
    document.body.classList.remove('workshop-open');
    cancelAnimationFrame(raf);
  }
  $('[data-act=done]').addEventListener('click', () => {
    if (!analysis.ok) return; // the button is disabled then
    onApply(structuredClone(design));
    hide();
  });
  $('[data-act=cancel]').addEventListener('click', hide);
  $('[data-k=name]').addEventListener('input', (e) => {
    design.name = e.target.value.trim() || 'Araç';
  });
  $('[data-k=name]').addEventListener('change', commit);
  $('[data-k=snap]').addEventListener('change', (e) => (snap = Number(e.target.value)));

  // ---------------------------------------------------------------- commands
  function cmd(act) {
    const comps = design.components;
    if (act === 'undo' && history.length > 1) {
      future.push(history.pop());
      restore(history[history.length - 1]);
    } else if (act === 'redo' && future.length) {
      const s = future.pop();
      history.push(s);
      restore(s);
    } else if (act === 'fit' || act === 'home') act === 'fit' ? fit() : home();
    else if (sel >= 0) {
      if (act === 'del') {
        comps.splice(sel, 1);
        sel = Math.min(sel, comps.length - 1);
      } else if (act === 'dup') {
        comps.splice(sel + 1, 0, structuredClone(comps[sel]));
        sel++;
      } else if (act === 'up' && sel > 0) {
        [comps[sel - 1], comps[sel]] = [comps[sel], comps[sel - 1]];
        sel--;
      } else if (act === 'down' && sel < comps.length - 1) {
        [comps[sel + 1], comps[sel]] = [comps[sel], comps[sel + 1]];
        sel++;
      } else return;
      changed();
      commit();
    }
  }
  root.querySelector('.ws-top').addEventListener('click', (e) => {
    const b = e.target.closest('button[data-act]');
    if (b && !['done', 'cancel'].includes(b.dataset.act)) cmd(b.dataset.act);
  });
  // Capture phase: while the workshop is open the scene's shortcuts (hud.js, T, flight keys) stay quiet.
  window.addEventListener('keydown', (e) => {
    if (!open) return;
    e.stopPropagation();
    const typing = e.target.matches('input, select, textarea');
    const k = e.key.toLowerCase(), mod = e.ctrlKey || e.metaKey;
    if (mod && k === 'z') cmd(e.shiftKey ? 'redo' : 'undo');
    else if (mod && k === 'y') cmd('redo');
    else if (mod && k === 'd') cmd('dup');
    else if (typing) return;
    else if (k === 'delete' || k === 'backspace') cmd('del');
    else if (k === 'arrowup') cmd('up');
    else if (k === 'arrowdown') cmd('down');
    else if (k === 'f') fit();
    else if (k === 'escape') {
      if (faults.open) faults.close();
      else if (sel >= 0) select(-1);
      else hide();
    } else return;
    e.preventDefault();
  }, true);

  function addShape(type, at) {
    const comps = design.components;
    const stage = comps.length ? Math.max(...comps.map((c) => c.stage || 1)) : 1;
    const c = { type, name: componentTypes[type], stage, ...structuredClone(DEFAULTS[type]) };
    // match the new part's diameter to its neighbour: shapes snap onto the stack like Tinkercad's
    const near = comps[Math.min(at, comps.length - 1)] || comps[at - 1];
    if (near && c.diameter !== undefined && near.diameter) c.diameter = type === 'engine' ? near.diameter * 0.8 : near.diameter;
    if (c.wall !== undefined && c.diameter) c.wall = Math.min(c.wall, c.diameter * 1000 * 0.05);
    comps.splice(at, 0, c);
    sel = at;
    changed();
    commit();
  }

  // ---------------------------------------------------------------- shapes palette (click / drag)
  root.querySelector('.tiles').addEventListener('pointerdown', (e) => {
    const tile = e.target.closest('.tile');
    if (!tile) return;
    e.preventDefault();
    const type = tile.dataset.shape, x0 = e.clientX, y0 = e.clientY;
    let ghost = null;
    const move = (ev) => {
      if (!ghost && Math.hypot(ev.clientX - x0, ev.clientY - y0) > 6) {
        ghost = document.createElement('div');
        ghost.className = 'ws-ghost';
        ghost.innerHTML = shapeIcon(type);
        document.body.appendChild(ghost);
      }
      if (ghost) ghost.style.transform = `translate(${ev.clientX - 20}px, ${ev.clientY - 20}px)`;
    };
    const up = (ev) => {
      window.removeEventListener('pointermove', move);
      window.removeEventListener('pointerup', up);
      if (!ghost) return addShape(type, sel >= 0 ? sel + 1 : design.components.length); // click
      ghost.remove();
      const r = canvas.getBoundingClientRect();
      if (!view || ev.clientX < r.left || ev.clientX > r.right || ev.clientY < r.top || ev.clientY > r.bottom) return;
      addShape(type, analysis.ok ? insertIndexAt(design, analysis, dropHeight(ev.clientX - r.left, ev.clientY - r.top)) : design.components.length);
    };
    window.addEventListener('pointermove', move);
    window.addEventListener('pointerup', up);
  });
  // Height where a ray meets the upright plane through the axis that faces the camera.
  function dropHeight(px, py) {
    const { o, d } = view.ray(px, py);
    const n = [o[0] - view.cam.target[0], 0, o[2] - view.cam.target[2]], dn = d[0] * n[0] + d[2] * n[2];
    if (Math.abs(dn) < 1e-9) return 0;
    const t = -(o[0] * n[0] + o[2] * n[2]) / dn;
    return o[1] + t * d[1];
  }

  // ---------------------------------------------------------------- parts list
  function renderList() {
    $('[data-out=list]').innerHTML = design.components.map((c, i) =>
      `<li class="${i === sel ? 'sel' : ''}" data-i="${i}"><span class="sw" style="background:${cssColor(colorOf(c))}"></span>
        <span class="nm">${esc(c.name)}</span><small>${esc(componentTypes[c.type])} · K${c.stage}</small></li>`).join('') ||
      '<li class="empty">Henüz parça yok: sağdan bir şekil ekle.</li>';
  }
  $('[data-out=list]').addEventListener('click', (e) => {
    const li = e.target.closest('li[data-i]');
    if (li) select(Number(li.dataset.i));
  });
  function select(i) {
    sel = i;
    renderList();
    renderInspect();
  }

  // ---------------------------------------------------------------- inspector ("Şekil")
  function renderInspect() {
    const el = $('[data-out=inspect]'), c = design.components[sel];
    if (!c) {
      el.innerHTML = '<h4>Şekil</h4><p class="muted">Bir parça seç: boyutlarını kutunun tutamaçlarıyla ya da sayılara tıklayarak değiştir.</p>';
      return;
    }
    const field = ([key, label, unit, kind]) => {
      let input;
      if (kind === 'material' || kind === 'propellant') {
        const lib = kind === 'material' ? materials : propellants;
        input = `<select data-key="${key}">${Object.entries(lib).map(([k, m]) => `<option value="${k}"${c[key] === k ? ' selected' : ''}>${esc(m.name)}</option>`).join('')}</select>`;
      } else {
        input = `<input type="number" step="any" min="0" data-key="${key}" data-kind="${kind || 'num'}" value="${c[key] ?? ''}">`;
      }
      return `<label><span>${label}${unit ? ` <small>${unit}</small>` : ''}</span>${input}</label>`;
    };
    const err = analysis.ok ? '' : analysis.errors.filter((m) => m.startsWith(`${sel + 1}.`)).map((m) => `<p class="err">${esc(m)}</p>`).join('');
    el.innerHTML = `<h4>Şekil <small>${esc(componentTypes[c.type])}</small></h4>
      <label><span>Ad</span><input type="text" data-key="name" value="${esc(c.name)}"></label>
      <label><span>Kademe</span><input type="number" min="1" step="1" data-key="stage" data-kind="int" value="${c.stage}"></label>
      ${FIELDS[c.type].map(field).join('')}${err}`;
  }
  // During a handle drag: refresh the numbers in place (rebuilding would steal the focus).
  function renderInspectValues() {
    const c = design.components[sel];
    if (!c) return;
    root.querySelectorAll('[data-out=inspect] input[type=number]').forEach((el) => {
      const v = c[el.dataset.key];
      if (typeof v === 'number') el.value = String(Math.round(v * 1e6) / 1e6);
    });
  }
  $('[data-out=inspect]').addEventListener('input', (e) => {
    const t = e.target, key = t.dataset.key, c = design.components[sel];
    if (!key || !c) return;
    if (t.tagName === 'SELECT' || key === 'name') c[key] = t.value;
    else if (t.value !== '') c[key] = t.dataset.kind === 'int' ? Math.round(Number(t.value)) : Number(t.value);
    analysis = analyzeDesign(design);
    if (analysis.ok) shapes = partShapes(design, analysis);
    dirtyMesh = true;
    renderSummary();
    if (key === 'name' || key === 'stage' || key === 'material') renderList();
  });
  $('[data-out=inspect]').addEventListener('change', () => {
    commit();
    renderInspect();
  });

  // ---------------------------------------------------------------- summary bar
  function renderSummary() {
    const el = $('[data-out=summary]');
    $('[data-act=done]').disabled = !analysis.ok;
    if (!analysis.ok) {
      el.innerHTML = `<span class="bad">${analysis.errors.length} hata</span> ${esc(analysis.errors[0] || '')}`;
      return;
    }
    const t = analysis.totals, st = analysis.stages[0];
    el.innerHTML = `<span>Boy <b>${mm(t.length)} mm</b></span><span>En büyük çap <b>${mm(t.maxDiameter)} mm</b></span>
      <span>Kanat açıklığı <b>${mm(t.finSpan)} mm</b></span><span>Kalkış kütlesi <b>${t.totalMass >= 1000 ? `${fmt(t.totalMass / 1000, 2)} t` : `${fmt(t.totalMass, 1)} kg`}</b></span>
      <span>Ağırlık merkezi <b>tabandan ${mm(t.cmX)} mm</b></span>
      ${st ? `<span class="${st.tw < 1.2 ? 'bad' : ''}">İtki/ağırlık <b>${fmt(st.tw, 2)}</b></span>` : ''}
      <span>Δv <b>${fmt(t.dvTotal, 0)} m/s</b></span>
      ${analysis.warnings.length ? `<span class="warn" title="${esc(analysis.warnings.join('\n'))}">⚠ ${analysis.warnings.length} uyarı</span>` : ''}`;
  }

  // ---------------------------------------------------------------- camera
  function frameBox() {
    const t = analysis.ok ? analysis.totals : { length: 2, maxDiameter: 0.5, finSpan: 0.5 };
    return { h: t.length, w: Math.max(t.maxDiameter, t.finSpan) };
  }
  function home() {
    if (!view) return;
    const { h, w } = frameBox();
    Object.assign(view.cam, { target: [0, h / 2, 0], yaw: 0.75, pitch: 0.38, dist: Math.max(h, w * 2) * 1.6 });
    regrid();
  }
  function fit() {
    if (!view) return;
    const { h, w } = frameBox();
    const s = sel >= 0 && shapes[sel] ? shapes[sel] : null;
    if (s && s.kind === 'hull') Object.assign(view.cam, { target: [0, (s.y0 + s.y1) / 2, 0], dist: Math.max(s.y1 - s.y0, s.r * 4) * 2.2 });
    else if (s) Object.assign(view.cam, { target: [0, s.yb + s.root / 2, 0], dist: Math.max(s.root, s.span * 2 + s.r0 * 2) * 2.4 });
    else Object.assign(view.cam, { target: [0, h / 2, 0], dist: Math.max(h, w * 2) * 1.6 });
  }
  function regrid() {
    const { h, w } = frameBox(), ext = Math.max(h * 0.8, w * 3, 1);
    const step = [0.01, 0.05, 0.1, 0.5, 1].find((s) => ext / s <= 60) || 1;
    view.setGrid(ext, step);
  }

  // ---------------------------------------------------------------- viewport pointer input
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());
  canvas.addEventListener('pointerdown', (e) => {
    if (!view) return;
    canvas.setPointerCapture(e.pointerId);
    const hit = e.button === 0 && !e.shiftKey ? pick(e) : null;
    drag = { kind: hit ? 'select' : e.button === 1 || e.shiftKey ? 'pan' : 'orbit', x: e.clientX, y: e.clientY, moved: false, hit };
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!view) return;
    if (!drag) {
      const h = pick(e);
      hover = h ? h.i : -1;
      canvas.style.cursor = h ? 'pointer' : 'grab';
      return;
    }
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 3) drag.moved = true;
    drag.x = e.clientX;
    drag.y = e.clientY;
    const cam = view.cam;
    if (drag.kind === 'orbit' || (drag.kind === 'select' && drag.moved)) {
      cam.yaw -= dx * 0.008;
      cam.pitch = Math.min(1.5, Math.max(0.03, cam.pitch + dy * 0.006));
    } else if (drag.kind === 'pan') {
      const k = (cam.dist * Math.tan(cam.fov / 2) * 2) / view.size[1];
      const right = [Math.cos(cam.yaw), 0, -Math.sin(cam.yaw)];
      cam.target = [cam.target[0] - right[0] * dx * k, Math.max(0, cam.target[1] + dy * k), cam.target[2] - right[2] * dx * k];
    }
  });
  canvas.addEventListener('pointerup', () => {
    if (drag && drag.kind !== 'pan' && !drag.moved) select(drag.hit ? drag.hit.i : -1);
    drag = null;
  });
  canvas.addEventListener('wheel', (e) => {
    if (!view) return;
    e.preventDefault();
    view.cam.dist = Math.min(500, Math.max(0.05, view.cam.dist * Math.exp(e.deltaY * 0.0012)));
  }, { passive: false });
  function pick(e) {
    if (!analysis.ok) return null;
    const r = canvas.getBoundingClientRect();
    return pickPart(shapes, view.ray(e.clientX - r.left, e.clientY - r.top));
  }

  // ---------------------------------------------------------------- handles & dimension labels
  // Handles of the selected part: [{ id, at (world), axis (world unit), key, gain, cls }].
  function handlesOf(s) {
    if (s.kind === 'hull') {
      const c = Math.SQRT1_2;
      return [
        { id: 'len', at: [0, s.y1, 0], axis: [0, 1, 0], key: 'length', gain: 1, cls: 'top' },
        ...[[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([a, b], k) =>
          ({ id: `d${k}`, at: [a * s.r, s.y0, b * s.r], axis: [a * c, 0, b * c], key: 'diameter', gain: 2 * Math.SQRT2 * c, cls: 'corner' })),
      ];
    }
    const R = s.r0 + s.span;
    return [
      { id: 'root', at: [s.r0, s.yb + s.root, 0], axis: [0, 1, 0], key: 'root', gain: 1, cls: 'top' },
      { id: 'span', at: [R, s.yb, 0], axis: [1, 0, 0], key: 'span', gain: 1, cls: 'corner' },
      { id: 'tip', at: [R, s.yb + s.tip, 0], axis: [0, 1, 0], key: 'tip', gain: 1, cls: 'corner' },
    ];
  }
  // Label anchors: [key, world point, value text].
  function labelsOf(s, c) {
    const L = analysis.totals.length, gap = Math.max(s.kind === 'hull' ? s.r * 0.8 : s.span * 0.35, L * 0.035, 0.02);
    if (s.kind === 'hull') { // beside the part on the camera's right, and in front of its base
      const yaw = view.cam.yaw, rt = [Math.cos(yaw), 0, -Math.sin(yaw)], fr = [Math.sin(yaw), 0, Math.cos(yaw)], k = s.r + gap;
      return [['length', [rt[0] * k, (s.y0 + s.y1) / 2, rt[2] * k], c.length], ['diameter', [fr[0] * k, s.y0, fr[2] * k], c.diameter]];
    }
    const R = s.r0 + s.span;
    return [['root', [s.r0 - gap, s.yb + s.root / 2, 0], c.root], ['span', [s.r0 + s.span / 2, s.yb - gap, 0], c.span],
      ['tip', [R + gap, s.yb + s.tip / 2, 0], c.tip || 0], ['thickness', [R, s.yb + s.root + gap, 0], c.thickness / 1000]];
  }
  const LABEL = { length: 'Boy', diameter: 'Çap', root: 'Kök', span: 'Açıklık', tip: 'Uç', thickness: 'Kalınlık' };

  let handleKey = '', handleDrag = false;
  function drawOverlay() {
    const s = analysis.ok && sel >= 0 ? shapes[sel] : null, c = design.components[sel];
    const key = s ? `${sel}|${JSON.stringify(c)}` : '';
    if (handleDrag && s) { // keep the grabbed handle's element; refresh the numbers only
      for (const [k, , v] of labelsOf(s, c)) {
        const inp = handlesEl.querySelector(`[data-dim="${k}"] input`);
        if (inp) inp.value = mm(v);
      }
    } else if (key !== handleKey && !handlesEl.contains(document.activeElement)) { // rebuild the DOM when the selection or its numbers change
      handleKey = key;
      handlesEl.innerHTML = s
        ? handlesOf(s).map((h) => `<div class="ws-h ${h.cls}" data-h="${h.id}" title="Sürükle: ${LABEL[h.key]}${h.key === 'length' || h.key === 'diameter' ? ' (Shift: orantılı)' : ''}"></div>`).join('') +
          labelsOf(s, c).map(([k, , v]) => `<label class="ws-dim" data-dim="${k}"><small>${LABEL[k]}</small><input type="text" inputmode="decimal" value="${mm(v)}" aria-label="${LABEL[k]} (mm)"></label>`).join('')
        : '';
    }
    if (!s) {
      svg.innerHTML = '';
      return;
    }
    for (const h of handlesOf(s)) {
      const el = handlesEl.querySelector(`[data-h="${h.id}"]`), [x, y, ok] = view.project(h.at);
      if (el) Object.assign(el.style, { left: `${x}px`, top: `${y}px`, display: ok ? '' : 'none' });
    }
    for (const [k, p] of labelsOf(s, c)) {
      const el = handlesEl.querySelector(`[data-dim="${k}"]`), [x, y, ok] = view.project(p);
      if (el) Object.assign(el.style, { left: `${x}px`, top: `${y}px`, display: ok ? '' : 'none' });
    }
    // bounding box and dimension lines (2D, crisp, always on top)
    const P = (p) => view.project(p).slice(0, 2).map((v) => v.toFixed(1)).join(',');
    let box = [];
    if (s.kind === 'hull') {
      const { r, y0, y1 } = s, q = [[-r, -r], [r, -r], [r, r], [-r, r]];
      for (let k = 0; k < 4; k++) {
        const [a, b] = q[k], [c2, d2] = q[(k + 1) % 4];
        box.push([[a, y0, b], [c2, y0, d2]], [[a, y1, b], [c2, y1, d2]], [[a, y0, b], [a, y1, b]]);
      }
    } else {
      const R = s.r0 + s.span, t = s.t / 2;
      const corners = [[s.r0, s.yb], [s.r0, s.yb + s.root], [R, s.yb + s.tip], [R, s.yb]];
      for (let k = 0; k < 4; k++) {
        const [a, b] = corners[k], [c2, d2] = corners[(k + 1) % 4];
        box.push([[a, b, t], [c2, d2, t]], [[a, b, -t], [c2, d2, -t]]);
      }
    }
    const dims = [];
    if (s.kind === 'hull') {
      const [[, pl], [, pd]] = labelsOf(s, c), yaw = view.cam.yaw, rt = [Math.cos(yaw), 0, -Math.sin(yaw)];
      dims.push([[pl[0], s.y0, pl[2]], [pl[0], s.y1, pl[2]]]);
      dims.push([[pd[0] - rt[0] * s.r, s.y0, pd[2] - rt[2] * s.r], [pd[0] + rt[0] * s.r, s.y0, pd[2] + rt[2] * s.r]]);
    }
    svg.innerHTML = box.map(([a, b]) => `<polyline class="bb" points="${P(a)} ${P(b)}"/>`).join('') +
      dims.map(([a, b]) => `<polyline class="dim" points="${P(a)} ${P(b)}"/>`).join('');
  }

  handlesEl.addEventListener('pointerdown', (e) => {
    const el = e.target.closest('.ws-h');
    if (!el) return;
    e.preventDefault();
    e.stopPropagation();
    const s = shapes[sel], h = handlesOf(s).find((q) => q.id === el.dataset.h), c = design.components[sel];
    const a = view.project(h.at), b = view.project(h.at.map((v, k) => v + h.axis[k]));
    const sx = b[0] - a[0], sy = b[1] - a[1], s2 = sx * sx + sy * sy || 1;
    const start = { x: e.clientX, y: e.clientY, v: c[h.key] || 0, len: c.length, dia: c.diameter };
    el.classList.add('active');
    el.setPointerCapture(e.pointerId);
    handleDrag = true;
    const move = (ev) => {
      const delta = ((ev.clientX - start.x) * sx + (ev.clientY - start.y) * sy) / s2; // world metres along the axis
      const v = Math.max(snapTo(start.v + delta * h.gain, snap), h.key === 'tip' ? 0 : MIN_M);
      if (ev.shiftKey && (h.key === 'length' || h.key === 'diameter') && start.v > 0) {
        const f = v / start.v;
        setDimension(c, 'length', snapTo(start.len * f, snap));
        setDimension(c, 'diameter', snapTo(start.dia * f, snap));
      } else setDimension(c, h.key, v);
      changed(false);
      renderInspectValues();
    };
    const up = () => {
      el.classList.remove('active');
      handleDrag = false;
      el.removeEventListener('pointermove', move);
      el.removeEventListener('pointerup', up);
      commit();
    };
    el.addEventListener('pointermove', move);
    el.addEventListener('pointerup', up);
  });
  handlesEl.addEventListener('change', (e) => {
    const lab = e.target.closest('.ws-dim');
    if (!lab) return;
    const v = Number(e.target.value.replace(/\./g, '').replace(',', '.')) / 1000; // typed in mm (tr-TR)
    if (!(v >= 0)) return;
    const k = lab.dataset.dim;
    setDimension(design.components[sel], k, k === 'thickness' ? v * 1000 : v);
    e.target.blur();
    changed();
    commit();
  });
  handlesEl.addEventListener('focusin', (e) => e.target.select && e.target.select());

  // ---------------------------------------------------------------- frame loop
  function loop() {
    if (!open) return;
    raf = requestAnimationFrame(loop);
    if (!view) return;
    if (dirtyMesh && analysis.ok) {
      const meshes = buildRocketMesh(design, analysis);
      view.setMeshes(meshes, analysis.totals.cmX);
      dirtyMesh = false;
    }
    view.meshes.forEach((m, i) => {
      m.sel = i === sel ? 1 : 0;
      m.hover = i === hover && i !== sel ? 1 : 0;
    });
    // ruler: total height beside the stack
    const lines = [];
    if (analysis.ok) {
      const t = analysis.totals, x = -Math.max(t.maxDiameter, t.finSpan) * 0.9, tick = t.maxDiameter * 0.15;
      lines.push({ verts: [x, 0, 0, x, t.length, 0, x - tick, 0, 0, x + tick, 0, 0, x - tick, t.length, 0, x + tick, t.length, 0],
        color: [0.15, 0.25, 0.45, 0.8], onTop: true });
      rulerLabel(view.project([x, t.length / 2, 0]), t.length);
    }
    view.render(lines);
    drawOverlay();
  }
  const ruler = document.createElement('div');
  ruler.className = 'ws-ruler';
  handlesEl.after(ruler);
  function rulerLabel([x, y, ok], L) {
    ruler.style.display = ok ? '' : 'none';
    ruler.style.left = `${x}px`;
    ruler.style.top = `${y}px`;
    ruler.textContent = `${mm(L)} mm`;
  }

  if (onUav) mountUavBuilder($('[data-out=uav]'), { onFly: (d) => { hide(); onUav(d); } });

  root.hidden = true;
  return {
    show, hide, get open() { return open; },
    // findings of the vehicle in the scene (main.js: input errors, design check, flight limits)
    setFindings(list) {
      outside = list || [];
      if (open) renderFaults();
    },
  };
}

// ------------------------------------------------------------------ small things

function colorOf(c) {
  if (c.type === 'payload') return [0.93, 0.93, 0.92];
  return materials[c.material] ? materials[c.material].color : [0.9, 0.9, 0.9];
}
const cssColor = (c) => `rgb(${c.map((v) => Math.round(v * 255)).join(',')})`;

// Flat icons for the shapes palette (Tinkercad-style tiles).
function shapeIcon(type) {
  const g = {
    nose: '<path d="M20 4 C27 14 29 24 29 34 H11 C11 24 13 14 20 4Z"/>',
    tank: '<rect x="12" y="5" width="16" height="30" rx="3"/><path d="M12 12 H28 M12 28 H28" class="ln"/>',
    body: '<rect x="12" y="9" width="16" height="22"/>',
    payload: '<rect x="11" y="10" width="18" height="20" rx="2"/><path d="M15 16 h10 M15 20 h10 M15 24 h6" class="ln"/>',
    engine: '<path d="M15 5 H25 V14 L31 35 H9 L15 14Z"/>',
    fins: '<path d="M17 6 V34 H8 L8 26Z M23 6 V34 H32 L32 26Z"/><rect x="17" y="4" width="6" height="30" class="ln2"/>',
  }[type] || '';
  return `<svg viewBox="0 0 40 40" aria-hidden="true" class="ic ${type}">${g}</svg>`;
}
