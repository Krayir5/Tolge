// Üretim → "İHA / Drone": the controllable UAV's airframe, rotors, wing, battery, motors and
// camera payload (scene/uav.js UAV_FIELDS), the ready-to-fly presets (design/uav_presets.js), a
// live summary (mass, thrust / weight, hover power, endurance, warnings) and "Uçur 🚁", which
// starts the drone on the main base's UAV pad (main.js startUav). Kept in localStorage.
//
// mountUavBuilder(host, { onFly(design) }) -> { get design() }

import { UAV_FIELDS, uavSummary, cleanUavDesign } from '../scene/uav.js';
import { uavPresets } from '../design/uav_presets.js';

export const UAV_KEY = 'mergen.uav';
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const tr = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { maximumFractionDigits: d, minimumFractionDigits: d }) : '–');

export function loadUavDesign(storage = globalThis.localStorage) {
  try {
    const raw = storage && storage.getItem(UAV_KEY);
    if (raw) return cleanUavDesign(JSON.parse(raw));
  } catch { /* fall through to the preset */ }
  return cleanUavDesign(uavPresets.k4_gozcu);
}

export function uavSummaryHtml(s) {
  const warn = s.warnings.map((w) => `<li>${esc(w)}</li>`).join('');
  return `<dl class="uav-sum">
      <dt>Kütle</dt><dd>${tr(s.mass, 2)} kg</dd>
      <dt>İtki / ağırlık</dt><dd>${tr(s.tw, 2)}</dd>
      <dt>Askıda gaz</dt><dd>%${tr(s.hoverThrottle * 100)}</dd>
      <dt>Askıda güç</dt><dd>${tr(s.hoverW)} W</dd>
      <dt>Havada kalma</dt><dd>~${tr(s.minutes)} dk</dd></dl>${warn ? `<ul class="uav-warn">${warn}</ul>` : ''}`;
}

export function mountUavBuilder(host, { onFly }) {
  let design = loadUavDesign();
  host.innerHTML = `<details class="ws-more ws-uav"><summary>İHA / Drone <small>hazır, kumandalı · İHA pistinden kalkar</small></summary>
    <div class="preset-list">${Object.entries(uavPresets).map(([k, p]) => `<button type="button" data-uav-preset="${esc(k)}"
      title="${esc(p.name)}: yükle"><b>${esc(p.name)}</b><small>${esc(p.blurb)}</small></button>`).join('')}</div>
    <label class="block">Ad <input type="text" data-uav="name" maxlength="60"></label>
    <div class="uav-fields">${UAV_FIELDS.map(([k, label, unit, min, max, step]) => k === 'rotors'
      ? `<label>${esc(label)} <select data-uav="rotors">${[4, 6, 8].map((n) => `<option value="${n}">${n}</option>`).join('')}</select></label>`
      : `<label>${esc(label)}${unit ? ` <small>${esc(unit)}</small>` : ''} <input type="number" data-uav="${k}" min="${min}" max="${max}" step="${step}"></label>`).join('')}</div>
    <div data-out="uav-sum"></div>
    <button type="button" class="primary" data-act="uav-fly" title="İHA pistine koy ve kumandayı aç">İHA'yı uçur 🚁</button>
  </details>`;
  const q = (s) => host.querySelector(s);
  function fill() {
    q('[data-uav=name]').value = design.name;
    for (const [k] of UAV_FIELDS) q(`[data-uav=${k}]`).value = String(design[k]);
    refresh();
  }
  function refresh() {
    const s = uavSummary(design);
    q('[data-out=uav-sum]').innerHTML = uavSummaryHtml(s);
    q('[data-act=uav-fly]').disabled = !s.ok;
    try { localStorage.setItem(UAV_KEY, JSON.stringify(design)); } catch { /* private mode */ }
  }
  host.addEventListener('input', (e) => {
    const k = e.target.dataset && e.target.dataset.uav;
    if (!k) return;
    const raw = { ...design, [k]: k === 'name' ? e.target.value : Number(e.target.value) };
    if (k !== 'name' && !Number.isFinite(raw[k])) return;
    design = cleanUavDesign(raw);
    refresh();
  });
  host.addEventListener('change', (e) => { if (e.target.dataset && e.target.dataset.uav) fill(); });   // show the clamped value
  host.addEventListener('click', (e) => {
    const p = e.target.closest('[data-uav-preset]');
    if (p) {
      design = cleanUavDesign(uavPresets[p.dataset.uavPreset]);
      fill();
    } else if (e.target.closest('[data-act=uav-fly]') && uavSummary(design).ok) onFly(design);
  });
  fill();
  return { get design() { return design; } };
}
