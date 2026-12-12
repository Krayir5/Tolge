// The vehicle's analysis report and its design-fault badge, shown in the "Üretim" workshop
// (ui/workshop.js): the only place a vehicle is built, checked and handed to launch.
//   analysisHtml(a)          dimensions, raw materials, propellants, mass properties, stages
//   createFaultBadge(host)   ⛔/⚠ badge: hover = short summary, click = full findings with fixes
//                            (input errors, diagnostics/design_check.py, flight limit violations)
//   downloadJson(name, obj)  save a design / physics part list
import { materials } from '../design/materials.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const fmt = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d }) : '–');
const kg = (v) => (v >= 10000 ? `${fmt(v / 1000, 2)} t` : `${fmt(v, 1)} kg`);

export function analysisHtml(a) {
  if (!a || !a.ok) {
    return `<h3>Girdi hataları</h3><ul class="errors">${((a && a.errors) || []).map((e) => `<li>${esc(e)}</li>`).join('')}</ul>`;
  }
    const t = a.totals;
    const maxShare = Math.max(...a.materials.map((m) => m.share));
    return `
      ${a.warnings.length ? `<ul class="warnings">${a.warnings.map((w) => `<li>${esc(w)}</li>`).join('')}</ul>` : ''}
      <h3>Boyut analizi</h3>
      <dl>
        <dt>Toplam uzunluk</dt><dd>${fmt(t.length, 2)} m</dd>
        <dt>Maks. gövde çapı</dt><dd>${fmt(t.maxDiameter, 2)} m</dd>
        <dt>Kanat uçları arası</dt><dd>${t.finSpan ? `${fmt(t.finSpan, 2)} m` : '–'}</dd>
        <dt>İncelik oranı (L/D)</dt><dd>${fmt(t.fineness, 1)}</dd>
        <dt>Islak yüzey alanı</dt><dd>${fmt(t.wettedArea, 1)} m²</dd>
        <dt>Toplam tank hacmi</dt><dd>${fmt(t.tankVolume, 2)} m³</dd>
      </dl>
      <h3>Ham madde</h3>
      <table class="mats">
        <thead><tr><th>Malzeme</th><th>Kütle</th><th>Hacim</th><th>Pay</th><th>Maliyet*</th></tr></thead>
        <tbody>${a.materials.map((m) => `<tr>
          <td><span class="swatch" style="background:rgb(${materials[m.id].color.map((c) => Math.round(c * 255)).join(',')})"></span>${esc(m.name)}</td>
          <td>${kg(m.mass)}</td><td>${fmt(m.volume, 3)} m³</td>
          <td><span class="bar" style="width:${Math.round((m.share / maxShare) * 36)}px"></span> %${fmt(m.share * 100, 1)}</td>
          <td>$${fmt(m.cost)}</td></tr>`).join('')}</tbody>
        <tfoot><tr><td>Toplam yapı</td><td>${kg(t.dryMass)}</td><td></td><td></td><td>$${fmt(t.rawCost)}</td></tr></tfoot>
      </table>
      ${a.propellants.length ? `<table class="mats"><thead><tr><th>Yakıt</th><th>Kütle</th><th>Hacim</th></tr></thead>
        <tbody>${a.propellants.map((p) => `<tr><td>${esc(p.name)}</td><td>${kg(p.mass)}</td><td>${fmt(p.volume, 2)} m³</td></tr>`).join('')}</tbody></table>` : ''}
      <p class="note">* Yalnızca ham madde fiyatı, yaklaşık örnek değerler (<code>src/design/materials.js</code>). İşçilik ve motor üretimi dahil değil.</p>
      <h3>Kütle özellikleri</h3>
      <dl>
        <dt>Yapı (kuru) kütlesi</dt><dd>${kg(t.dryMass)}</dd>
        <dt>Faydalı yük</dt><dd>${kg(t.payloadMass)}</dd>
        <dt>Yakıt</dt><dd>${kg(t.propMass)}</dd>
        <dt>Kalkış kütlesi</dt><dd>${kg(t.totalMass)}</dd>
        <dt>Yapısal oran</dt><dd>%${fmt(t.structuralFraction * 100, 1)}</dd>
        <dt>Ağırlık merkezi</dt><dd>tabandan ${fmt(t.cmX, 2)} m · burundan ${fmt(t.cmFromNose, 2)} m</dd>
        <dt>Eylemsizlik I<sub>xx</sub> / I<sub>yy</sub></dt><dd>${fmt(t.Ixx)} / ${fmt(t.Iyy)} kg·m²</dd>
      </dl>
      <h3>Kademeler (ideal tahmin)</h3>
      <table class="mats">
        <thead><tr><th>Kademe</th><th>m₀</th><th>m<sub>f</sub></th><th>T/W</th><th>Yanma</th><th>Δv</th></tr></thead>
        <tbody>${a.stages.map((s) => `<tr><td>${s.stage}</td><td>${kg(s.m0)}</td><td>${kg(s.mf)}</td>
          <td>${fmt(s.tw, 2)}</td><td>${fmt(s.burnTime)} s</td><td>${fmt(s.dv / 1000, 2)} km/s</td></tr>`).join('')}</tbody>
        <tfoot><tr><td colspan="5">Toplam ideal Δv</td><td>${fmt(t.dvTotal / 1000, 2)} km/s</td></tr></tfoot>
      </table>
      <p class="note">Tsiolkovsky, kayıpsız (yerçekimi/sürükleme kaybı yok). Uçuş benzetimi fizik motoruyla yapılacak.</p>`;
}

export function downloadJson(name, obj) {
  const url = URL.createObjectURL(new Blob([JSON.stringify(obj, null, 2)], { type: 'application/json' }));
  const a = Object.assign(document.createElement('a'), { href: url, download: name });
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

// host: an element; the badge, its tooltip and its popover are put in it.
export function createFaultBadge(host) {
  host.classList.add('fault-wrap');
  host.innerHTML = `<button type="button" class="fault-badge" hidden aria-haspopup="dialog" aria-expanded="false"
      aria-controls="fault-pop" aria-describedby="fault-tip"></button>
    <span class="fault-tip" id="fault-tip" role="tooltip" hidden></span>
    <div class="fault-pop" id="fault-pop" role="dialog" aria-label="Tasarım hataları" hidden></div>`;
  const $ = (s) => host.querySelector(s);
  const badge = $('.fault-badge'), tip = $('.fault-tip'), pop = $('.fault-pop');
  let findings = [];
  const SEV = { critical: 'Kritik', warning: 'Uyarı' };
  const SRC = { design: 'Tasarım kontrolü', flight: 'Uçuş', input: 'Girdi' };
  const setPopOpen = (open) => {
    pop.hidden = !open || !findings.length;
    badge.setAttribute('aria-expanded', String(!pop.hidden));
    if (!pop.hidden) tip.hidden = true;
  };
  const showTip = (on) => { tip.hidden = !on || !findings.length || !pop.hidden; };
  badge.addEventListener('click', (e) => { e.stopPropagation(); setPopOpen(pop.hidden); });
  badge.addEventListener('mouseenter', () => showTip(true));
  badge.addEventListener('mouseleave', () => showTip(false));
  badge.addEventListener('focus', () => showTip(true));
  badge.addEventListener('blur', () => showTip(false));
  pop.addEventListener('click', (e) => {
    if (e.target.closest('[data-act=close-pop]')) setPopOpen(false);
    e.stopPropagation();
  });
  document.addEventListener('click', () => setPopOpen(false));
  window.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && !pop.hidden) { setPopOpen(false); badge.focus(); }
  });
  const paramText = (p) => Object.entries(p || {}).filter(([, v]) => v !== null && v !== undefined)
    .map(([k, v]) => `<code>${esc(k)}</code> ${esc(typeof v === 'number' ? fmt(v, Math.abs(v) < 10 ? 2 : 0) : v)}`).join(' · ');

  // findings: [{code, severity, title, message, components, params, fix, source}]
  function setFindings(list) {
    findings = (list || []).slice().sort((a, b) => (a.severity === b.severity ? 0 : a.severity === 'critical' ? -1 : 1));
    const crit = findings.filter((f) => f.severity === 'critical').length;
    badge.hidden = !findings.length;
    badge.className = `fault-badge ${crit ? 'critical' : 'warning'}`;
    badge.textContent = `${crit ? '⛔' : '⚠'} ${findings.length}`;
    badge.setAttribute('aria-label', `${findings.length} tasarım bulgusu${crit ? `, ${crit} kritik` : ''}: ayrıntı için tıklayın`);
    tip.innerHTML = findings.slice(0, 3).map((f) => `<div class="${f.severity}">${esc(f.title)}</div>`).join('') +
      (findings.length > 3 ? `<div class="more">+${findings.length - 3} bulgu daha</div>` : '') +
      '<div class="hint">Ayrıntı ve çözüm için tıklayın</div>';
    pop.innerHTML = `<header><strong>${crit ? `${crit} kritik hata` : 'Uyarılar'}${crit ? ': fırlatma engellendi' : ''}</strong>
        <button type="button" data-act="close-pop" aria-label="Kapat">✕</button></header>
      <ol>${findings.map((f) => `<li class="${f.severity}">
        <div class="ft"><span class="sev">${SEV[f.severity] || f.severity}</span>${esc(f.title)}
          <small>${SRC[f.source] || ''}</small></div>
        <p>${esc(f.message)}</p>
        ${f.components && f.components.filter(Boolean).length ? `<p class="comps">Etkilenen: ${f.components.filter(Boolean).map((c) => `<b>${esc(c)}</b>`).join(', ')}</p>` : ''}
        ${Object.keys(f.params || {}).length ? `<p class="params">${paramText(f.params)}</p>` : ''}
        ${f.fix ? `<p class="fix">Çözüm: ${esc(f.fix)}</p>` : ''}</li>`).join('')}</ol>`;
    if (!findings.length) setPopOpen(false);
    else if (!pop.hidden) setPopOpen(true);
  }

  return { setFindings, close: () => setPopOpen(false), get open() { return !pop.hidden; }, get findings() { return findings; } };
}
