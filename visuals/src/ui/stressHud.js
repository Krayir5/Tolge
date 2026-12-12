// Vehicle damage schematic (bottom-right of the screen), in the style of a race car's damage
// display: the flown vehicle drawn upright from its own components (design analysis layout),
// each one filled by its live stress level (scene/componentStress.js stressColor).
//
// Inspecting a part never fights the cursor:
//   - the details sit in a fixed side panel beside the drawing (same size whatever it shows), so
//     moving toward the text neither hides nor moves it;
//   - hovering previews a part at once; leaving the drawing keeps the last part the pointer rested
//     on (crossing other parts on the way out does not count); a click locks a part until another
//     is clicked, the same one is clicked again, × or Esc;
//   - the pointer picks parts geometrically with a padded target (~12 px), small parts first, so a
//     thin fin is easy to hit; every part is also a button in the list below;
//   - frames (≤ 10/s, main.js) only change fills, numbers and, when it changed, the panel text:
//     no element under the cursor is ever replaced.

import { stressColor } from '../scene/componentStress.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const rgb = (c) => `rgb(${c[0]},${c[1]},${c[2]})`;
const TYPE_NAMES = { nose: 'Burun konisi', body: 'Gövde / kademe', tank: 'Tank', engine: 'Motor', fins: 'Kanatçıklar', payload: 'Yük / kabin', fairing: 'Burun kaplaması',
  rotor: 'Pervane', frame: 'Gövde', motors: 'Motorlar / ESC', avionics: 'Aviyonik + kamera', battery: 'Batarya', wing: 'Kanat' };
export const PICK_PAD_PX = 12;      // forgiving target around every part, screen pixels
export const SMALL_PART_PX2 = 900;  // parts smaller than this on screen (fins) win inside the pad
export const DWELL_MS = 150;        // a part counts as "looked at" after resting this long on it

// Upright outline of each component: [[x, y] ...] in metres (x across, y up), fins as a pair.
export function schematicShapes(design, analysis) {
  const out = [];
  design.components.forEach((c, i) => {
    const p = analysis.layout[i];
    if (!p) return;
    const r = (c.diameter || 0) / 2;
    if (c.type === 'fins') {
      const r0 = p.hostRadius || 0, yb = p.xBase, root = c.root || 0, tip = c.tip || 0, span = c.span || 0;
      out.push({ i, polys: [
        [[r0, yb], [r0, yb + root], [r0 + span, yb + tip], [r0 + span, yb]],
        [[-r0, yb], [-r0, yb + root], [-r0 - span, yb + tip], [-r0 - span, yb]]] });
    } else if (c.type === 'nose') {
      out.push({ i, polys: [[[-r, p.xBase], [-r * 0.75, p.xBase + c.length * 0.55], [0, p.xTop], [r * 0.75, p.xBase + c.length * 0.55], [r, p.xBase]]] });
    } else if (c.type === 'engine') {
      out.push({ i, polys: [[[-r * 0.55, p.xBase], [-r, p.xTop], [r, p.xTop], [r * 0.55, p.xBase]]] });
    } else {
      out.push({ i, polys: [[[-r, p.xBase], [-r, p.xTop], [r, p.xTop], [r, p.xBase]]] });
    }
  });
  return out;
}

// --- geometry for picking (pure) ---
export function polyArea(pts) {
  let a = 0;
  for (let k = 0; k < pts.length; k++) {
    const [x0, y0] = pts[k], [x1, y1] = pts[(k + 1) % pts.length];
    a += x0 * y1 - x1 * y0;
  }
  return Math.abs(a) / 2;
}
function inside(pts, x, y) {
  let c = false;
  for (let k = 0, j = pts.length - 1; k < pts.length; j = k++) {
    const [xi, yi] = pts[k], [xj, yj] = pts[j];
    if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
  }
  return c;
}
// Distance from (x, y) to a polygon, 0 inside.
export function distToPoly(pts, x, y) {
  if (inside(pts, x, y)) return 0;
  let d = Infinity;
  for (let k = 0; k < pts.length; k++) {
    const [ax, ay] = pts[k], [bx, by] = pts[(k + 1) % pts.length];
    const vx = bx - ax, vy = by - ay, L2 = vx * vx + vy * vy;
    const t = L2 > 0 ? Math.min(1, Math.max(0, ((x - ax) * vx + (y - ay) * vy) / L2)) : 0;
    d = Math.min(d, Math.hypot(x - ax - t * vx, y - ay - t * vy));
  }
  return d;
}
// The part under (x, y): shapes in screen-scaled units [{ i, polys }]; within `pad` of a small
// part (total area < `small`) that part wins (nearest small one); otherwise the part the point is
// in, else the nearest within `pad`; null when nothing is that close.
export function pickPart(shapes, x, y, pad = PICK_PAD_PX, small = SMALL_PART_PX2) {
  let bestSmall = null, bestAny = null;
  for (const s of shapes) {
    const d = Math.min(...s.polys.map((p) => distToPoly(p, x, y)));
    if (d > pad) continue;
    const area = s.polys.reduce((a, p) => a + polyArea(p), 0);
    if (area < small && (!bestSmall || d < bestSmall.d)) bestSmall = { i: s.i, d };
    if (!bestAny || d < bestAny.d || (d === bestAny.d && area < bestAny.area)) bestAny = { i: s.i, d, area };
  }
  return bestSmall ? bestSmall.i : bestAny ? bestAny.i : null;
}

// --- hover / lock state (pure) ---
// shown(): the locked part, unless the pointer is over the drawing (a hover preview).
// On leaving the drawing: with a lock, back to it; without one, the last part the pointer
// rested on (≥ DWELL_MS), so parts crossed on the way to the panel do not replace it.
export function createInspectState(dwellMs = DWELL_MS) {
  const s = { locked: null, hover: null, hoverSince: 0, rested: null, over: false };
  return {
    get locked() { return s.locked; },
    enter(i, now) {
      s.over = true;
      if (i === s.hover) return;
      if (s.hover != null && now - s.hoverSince >= dwellMs) s.rested = s.hover;
      s.hover = i;
      s.hoverSince = now;
    },
    leave(now) {
      if (s.hover != null && now - s.hoverSince >= dwellMs) s.rested = s.hover;
      s.over = false;
      s.hover = null;
    },
    click(i) {
      s.locked = s.locked === i ? null : i;
      s.rested = i;
    },
    clear() { s.locked = null; s.hover = null; s.rested = null; },
    shown() {
      if (s.over && s.hover != null) return s.hover;
      return s.locked ?? s.rested;
    },
    preview() { return s.over && s.hover != null && s.locked != null && s.hover !== s.locked; },
  };
}

// --- folded / open (pure) ---
// The panel folds into a small pill (integrity and a dot coloured by the worst part) so it does
// not cover the scene. H or the header button folds / unfolds it (remembered); hovering the folded
// pill opens it for a peek, which stays while the pointer is on it and closes PEEK_GRACE_MS after
// it leaves (no flicker on the way in or out).
export const PEEK_GRACE_MS = 300;
export function createFoldState(folded = true, graceMs = PEEK_GRACE_MS) {
  const s = { folded, over: false, leftAt: -Infinity };
  return {
    get folded() { return s.folded; },
    toggle() { s.folded = !s.folded; s.over = false; s.leftAt = -Infinity; return s.folded; },
    enter() { s.over = true; },
    leave(now) { if (s.over) { s.over = false; s.leftAt = now; } },
    // open: unfolded, or folded and peeked (pointer on it, or left less than graceMs ago)
    open(now) { return !s.folded || s.over || now - s.leftAt < graceMs; },
    peeking(now) { return s.folded && (s.over || now - s.leftAt < graceMs); },
  };
}
const FOLD_KEY = 'mergen.damageHud.folded';
const loadFolded = () => {
  try { const v = localStorage.getItem(FOLD_KEY); return v == null ? true : v === '1'; } catch { return true; }
};
const saveFolded = (v) => { try { localStorage.setItem(FOLD_KEY, v ? '1' : '0'); } catch { /* private mode */ } };

export function createStressHud(root) {
  const fold = createFoldState(loadFolded());
  let peekTimer = 0;
  // Fold state -> classes (and a timer to close the peek after its grace).
  function applyFold() {
    const now = performance.now();
    root.classList.toggle('min', !fold.open(now));
    root.classList.toggle('peek', fold.peeking(now));
    const b = root.querySelector('[data-act=fold]');
    if (b) {
      b.textContent = fold.folded ? '▸' : '▾';
      b.setAttribute('aria-expanded', String(!fold.folded));
      b.title = fold.folded ? 'Aç (H) — üstüne gelince de açılır' : 'Küçült (H)';
    }
  }
  function toggleFold() {
    saveFolded(fold.toggle());
    applyFold();
  }
  root.addEventListener('pointerenter', () => { clearTimeout(peekTimer); fold.enter(); applyFold(); });
  root.addEventListener('pointerleave', () => {
    fold.leave(performance.now());
    applyFold();
    clearTimeout(peekTimer);
    peekTimer = setTimeout(applyFold, PEEK_GRACE_MS + 20);
  });
  root.addEventListener('click', (ev) => { if (ev.target.closest('[data-act=fold]')) { ev.stopPropagation(); toggleFold(); } });
  window.addEventListener('keydown', (e) => {
    if (e.target instanceof HTMLElement && e.target.closest('input, select, textarea')) return;
    if (e.code === 'KeyH' && !e.ctrlKey && !e.metaKey && !e.altKey && !root.hidden) toggleFold();
  });

  let key = null, last = null, shapesPx = [], headKey = '', bodyKey = '';
  const st = createInspectState();
  const $ = (k) => root.querySelector(`[data-out=${k}]`);

  function build(vehicle) {
    const { design, analysis } = vehicle;
    // vehicle.shapes / extent: a schematic of its own (scene/uav.js: the drone from above)
    const L = vehicle.extent ? vehicle.extent.length : analysis.totals.length;
    const span = vehicle.extent ? vehicle.extent.span : Math.max(analysis.totals.finSpan || 0, analysis.totals.maxDiameter || 0);
    // Width exaggerated for slender rockets (a schematic, like a race car's damage display): at
    // least ~30 % of the height, at most 94 px.
    const maxW = vehicle.extent ? 170 : 94;   // a drone seen from above is as wide as it is long
    const H = vehicle.extent ? 180 : 230, sc = Math.min((H - 16) / L, maxW / Math.max(span, 1e-6));
    const sx = Math.min(Math.max(sc, (0.3 * (H - 16)) / Math.max(span, 1e-6)), maxW / Math.max(span, 1e-6));
    // a margin as wide as the pick pad on every side: the forgiving target stays inside the
    // <svg> element, which is what receives the pointer
    const W = Math.max(60, span * sx + 16) + 2 * PICK_PAD_PX;
    const X = (x) => W / 2 + x * sx, Y = (y) => H - 8 - y * sc;
    const shapes = vehicle.shapes || schematicShapes(design, analysis);
    shapesPx = shapes.map(({ i, polys }) => ({ i, polys: polys.map((p) => p.map(([x, y]) => [X(x), Y(y)])) }));
    // fins behind the hull
    const order = [...shapesPx].sort((a, b) => (design.components[a.i].type === 'fins' ? -1 : 0) - (design.components[b.i].type === 'fins' ? -1 : 0));
    const svg = order.map(({ i, polys }) => `<g class="cmp" data-i="${i}">${
      polys.map((pts) => `<polygon points="${pts.map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`).join(' ')}"/>`).join('')}</g>`).join('');
    const list = design.components.map((c, i) => `<li><button type="button" data-i="${i}" aria-pressed="false">
      <i></i><span class="nm">${esc(c.name)}</span><b></b></button></li>`).join('');
    root.innerHTML = `<header><i class="dot" data-out="dot"></i><b>${esc(vehicle.title || 'Araç hasarı')}</b><span data-out="integrity"></span>
        <button type="button" class="fold" data-act="fold" aria-controls="stress" aria-label="Hasar panelini aç / küçült (H)"></button></header>
      <div class="body">
        <svg viewBox="0 ${-PICK_PAD_PX} ${W.toFixed(0)} ${H + 2 * PICK_PAD_PX}" role="img" aria-label="Parça parça hasar şeması: üstüne gel ya da dokun">${svg}</svg>
        <aside class="detail" data-out="detail"><div data-out="dhead"></div><div data-out="dbody" aria-live="polite"></div></aside>
      </div>
      <ol class="parts" data-out="parts" aria-label="Parçalar">${list}</ol>
      <p class="legend">${[[stressColor(0.2), 'sağlam'], [stressColor(0.7), 'zorlanıyor'], [stressColor(1), 'kritik'],
        [stressColor(1, 'failed'), 'koptu'], [stressColor(0, 'detached'), 'ayrıldı']].map(([c, t]) => `<span><i style="background:${rgb(c)}"></i>${t}</span>`).join('')}</p>`;

    const svgEl = root.querySelector('svg');
    const at = (ev) => {
      const m = svgEl.getScreenCTM();
      if (!m) return null;
      const p = new DOMPoint(ev.clientX, ev.clientY).matrixTransform(m.inverse());
      return pickPart(shapesPx, p.x, p.y, PICK_PAD_PX / (m.a || 1), SMALL_PART_PX2 / ((m.a || 1) * (m.d || 1)));
    };
    svgEl.addEventListener('pointermove', (ev) => {
      const i = at(ev);
      if (i == null) st.leave(performance.now()); else st.enter(i, performance.now());
      svgEl.style.cursor = i == null ? 'default' : 'pointer';
      refresh();
    });
    svgEl.addEventListener('pointerleave', () => { st.leave(performance.now()); refresh(); });
    svgEl.addEventListener('click', (ev) => {
      const i = at(ev);
      if (i != null) st.click(i);
      refresh();
    });
    $('parts').addEventListener('click', (ev) => {
      const b = ev.target.closest('button[data-i]');
      if (b) { st.click(+b.dataset.i); refresh(); }
    });
    // list rows preview like the drawing does
    $('parts').addEventListener('pointerover', (ev) => {
      const b = ev.target.closest('button[data-i]');
      if (b) { st.enter(+b.dataset.i, performance.now()); refresh(); }
    });
    $('parts').addEventListener('pointerleave', () => { st.leave(performance.now()); refresh(); });
    $('detail').addEventListener('click', (ev) => {
      if (ev.target.closest('[data-act=unlock]')) { st.clear(); refresh(); }
    });
    root.addEventListener('keydown', (ev) => { if (ev.key === 'Escape' && st.locked != null) { st.clear(); refresh(); } });
    headKey = bodyKey = '';
    applyFold();
  }

  // Header (name, lock button) only changes with the part or the lock, so the button under the
  // cursor is never replaced by a frame; the body below carries the live numbers.
  function headHtml(p, locked, preview) {
    const tag = locked ? '<button type="button" class="unlock" data-act="unlock" title="Seçimi bırak (Esc)" aria-label="Seçimi bırak">📌 ×</button>'
      : preview ? '<small class="tag">önizleme</small>' : '';
    return `<div class="dh"><b>${esc(p.name)}</b>${tag}</div>`;
  }
  function bodyHtml(p) {
    const kind = TYPE_NAMES[p.type] || p.type;
    const head = `${kind !== p.name ? `<small>${esc(kind)}</small> ` : ''}<span class="chip ${p.tone}">${esc(p.state)}</span>`;
    const lines = [`Tepe yük: <b>%${Math.round(p.level * 100)}</b> kırılma sınırının${p.status === 'ok' ? ` · şimdi %${Math.round(p.current * 100)}` : ''}`];
    if (p.cause) lines.push(`Neden: <b>${esc(p.cause)}</b>${p.detail ? ` · ${esc(p.detail)}` : ''}`);
    if (p.status === 'ok' && p.now && p.now !== p.cause) lines.push(`Şimdi: ${esc(p.now)} · ${esc(p.nowDetail)}`);
    for (const f of p.findings) lines.push(`<span class="find ${f.severity}">Teşhis: ${esc(f.title)}</span> ${esc(f.message)}${f.fix ? ` <i>${esc(f.fix)}</i>` : ''}`);
    if (!p.cause && !p.findings.length) lines.push('<span class="muted">Yük yok denecek kadar az.</span>');
    return `${head}<p>${lines.join('</p><p>')}</p>`;
  }

  // Selection and panel text only (cheap; also on every pointer move).
  function refresh() {
    if (!last) return;
    const shown = st.shown(), locked = st.locked;
    for (const g of root.querySelectorAll('.cmp')) {
      const i = +g.dataset.i;
      g.classList.toggle('sel', i === locked);
      g.classList.toggle('hov', i === shown && i !== locked);
    }
    for (const b of root.querySelectorAll('.parts button')) {
      const i = +b.dataset.i;
      b.setAttribute('aria-pressed', String(i === locked));
      b.classList.toggle('hov', i === shown && i !== locked);
    }
    const p = last.parts.find((q) => q.i === shown);
    const head = p ? headHtml(p, shown === locked, st.preview()) : '';
    const body = p ? bodyHtml(p) : '<p class="muted">Bir parçanın üstüne gel: ayrıntısı burada görünür. Tıklayınca burada sabitlenir.</p>';
    if (head !== headKey) { headKey = head; $('dhead').innerHTML = head; }   // only on change: the button
    if (body !== bodyKey) { bodyKey = body; $('dbody').innerHTML = body; }   // and text selection stay put
  }

  function paint(res) {
    for (const p of res.parts) {
      const c = rgb(stressColor(p.level, p.status));
      const g = root.querySelector(`.cmp[data-i="${p.i}"]`);
      if (g) {
        g.style.fill = c;
        g.classList.toggle('failed', p.status === 'failed');
        g.classList.toggle('detached', p.status === 'detached');
        g.classList.toggle('crit', p.status === 'ok' && p.level >= 1);
      }
      const b = root.querySelector(`.parts button[data-i="${p.i}"]`);
      if (b) {
        b.querySelector('i').style.background = c;
        b.querySelector('b').textContent = p.status === 'failed' ? '✕' : p.status === 'detached' ? '–' : `%${Math.round(p.level * 100)}`;
        b.classList.toggle('bad', p.status === 'failed' || p.level >= 1);
      }
    }
    $('integrity').textContent = `sağlamlık %${Math.round(res.integrity * 100)}${res.brokeUp ? ' · parçalandı' : ''}`;
    root.classList.toggle('bad', res.brokeUp || res.worst >= 1);
    // folded, the pill still tells: its dot takes the worst live part's colour
    const scored = res.parts.filter((p) => p.status !== 'detached');
    const worst = scored.reduce((a, p) => (!a || (p.status === 'failed') > (a.status === 'failed') || (p.status === a.status && p.level > a.level) ? p : a), null);
    $('dot').style.background = worst ? rgb(stressColor(worst.level, worst.status)) : '';
    refresh();
  }

  return {
    update(res, vehicle) {
      if (!res || !vehicle) { root.hidden = true; return; }
      const k = (vehicle.title || '') + vehicle.design.components.map((c) => `${c.type}:${c.name}`).join('|') + vehicle.analysis.totals.length;
      if (k !== key) { key = k; st.clear(); build(vehicle); }
      root.hidden = false;
      last = res;
      paint(res);
    },
    hide() { root.hidden = true; },
  };
}
