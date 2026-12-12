// Post-flight damage report (scene/damage.js assessDamage): verdict, impact numbers, a side
// view of the vehicle coloured by each part's damage, and the part list. Used by main.js's
// flight panel (and ui/flightPanel.js). v: the drawn vehicle { design, analysis }.

import { damageColor } from '../scene/damage.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const tr = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { maximumFractionDigits: d, minimumFractionDigits: d }) : '–');

// "Hasar raporu": verdict, impact numbers, a side view coloured by each part's damage, the list.
export function damageCard(d, v) {
  const integrity = 100 * (1 - d.parts.reduce((a, q) => a + q.level, 0) / d.parts.length);
  const rows = d.parts.map((q) => {
    const [r, g, b] = damageColor(q.level);
    return `<li><span class="nm">${esc(q.name)}</span><span class="chip ${q.tone}">${q.state}</span>
      <span class="bar"><i style="width:${Math.round(q.level * 100)}%;background:rgb(${r},${g},${b})"></i></span>
      <small>${esc(q.cause)}${q.fire ? ' 🔥' : ''}</small></li>`;
  }).join('');
  return `<section class="damage ${d.tone}" aria-label="Hasar raporu"><h4>Hasar raporu</h4>
    <p class="verdict">${esc(d.verdict)}</p>
    <p class="muted">Çarpma hızı <b>${tr(d.speed, 1)} m/s</b> · enerji <b>${tr(d.energyKJ, d.energyKJ < 10 ? 1 : 0)} kJ</b> ·
      temas: <b>${d.contactName}</b>${d.lostInFlight ? ` · uçuşta ${d.lostInFlight} parça koptu` : ''} · sağlamlık <b>%${tr(integrity, 0)}</b></p>
    ${damageView(d, v)}
    <ul class="dparts">${rows}</ul></section>`;
}

// Side view of the vehicle, nose to the right, each component filled by its damage colour;
// broken parts dashed and pulled apart, a star where it hit the ground.
function damageView(d, v) {
  const an = v.analysis, L = an.totals.length, span = Math.max(an.totals.finSpan, an.totals.maxDiameter);
  const W = 300, sc = Math.min((W - 30) / L, 70 / span), H = span * sc + 30, cy = H / 2;
  const X = (x) => 15 + x * sc, Y = (r) => cy - r * sc;
  const shapes = [[], []]; // fins behind, hulls in front
  v.design.components.forEach((c, i) => {
    const q = d.parts[i], p = an.layout[i], [r, g, b] = damageColor(q.level);
    const broken = q.state === 'Parçalandı', dy = broken ? (i % 2 ? 5 : -5) : 0;
    const attr = `fill="rgb(${r},${g},${b})" stroke="#0b0f18" stroke-width="1"${broken ? ' stroke-dasharray="3 2"' : ''} transform="translate(0 ${dy})"`;
    const poly = (pts) => `<polygon points="${pts.map(([x, y]) => `${X(x).toFixed(1)},${y.toFixed(1)}`).join(' ')}" ${attr}><title>${esc(q.name)}: ${q.state}</title></polygon>`;
    const rr = (c.diameter || 0) / 2;
    if (c.type === 'fins') {
      const r0 = p.hostRadius || 0, xb = p.xBase;
      shapes[0].push(poly([[xb, Y(r0)], [xb + c.root, Y(r0)], [xb + (c.tip || 0), Y(r0 + c.span)], [xb, Y(r0 + c.span)]]));
      shapes[0].push(poly([[xb, Y(-r0)], [xb + c.root, Y(-r0)], [xb + (c.tip || 0), Y(-r0 - c.span)], [xb, Y(-r0 - c.span)]]));
    } else if (c.type === 'nose') shapes[1].push(poly([[p.xBase, Y(rr)], [p.xBase + c.length * 0.55, Y(rr * 0.75)], [p.xTop, cy], [p.xBase + c.length * 0.55, Y(-rr * 0.75)], [p.xBase, Y(-rr)]]));
    else if (c.type === 'engine') shapes[1].push(poly([[p.xBase, Y(rr)], [p.xTop, Y(rr * 0.5)], [p.xTop, Y(-rr * 0.5)], [p.xBase, Y(-rr)]]));
    else shapes[1].push(poly([[p.xBase, Y(rr)], [p.xTop, Y(rr)], [p.xTop, Y(-rr)], [p.xBase, Y(-rr)]]));
  });
  const hx = d.contact === 'tail' ? X(0) - 6 : d.contact === 'nose' ? X(L) + 6 : X(L / 2);
  const hy = d.contact === 'side' ? H - 6 : cy;
  const star = [...Array(8)].map((_, k) => {
    const a = (k / 8) * 2 * Math.PI, r1 = k % 2 ? 4 : 8;
    return `<line x1="${hx.toFixed(1)}" y1="${hy.toFixed(1)}" x2="${(hx + r1 * Math.cos(a)).toFixed(1)}" y2="${(hy + r1 * Math.sin(a)).toFixed(1)}"/>`;
  }).join('');
  return `<svg class="dview" viewBox="0 0 ${W} ${H.toFixed(0)}" role="img" aria-label="Parçalara göre hasar">
    ${shapes[0].join('')}${shapes[1].join('')}<g class="hit">${star}</g></svg>
    <p class="legend"><i style="background:rgb(${damageColor(0)})"></i>sağlam <i style="background:rgb(${damageColor(0.5)})"></i>hasarlı
      <i style="background:rgb(${damageColor(1)})"></i>parçalandı · ✶ yere çarptığı yer</p>`;
}
