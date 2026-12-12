// Vehicle design panel: edit components (dimensions, materials, propellant, engines) and read the
// live analysis (dimensions, raw materials, mass properties, stages, warnings). Exports the design
// and a physics-ready part list as JSON. Plain DOM, no framework.

import { materials, propellants, componentTypes } from '../design/materials.js';

// Editable fields per component type: [key, label, unit, kind] (kind: num | int | material | propellant)
export const FIELDS = {
  nose: [['length', 'Uzunluk', 'm'], ['diameter', 'Taban çapı', 'm'], ['wall', 'Et kalınlığı', 'mm'], ['material', 'Malzeme', '', 'material']],
  payload: [['length', 'Uzunluk', 'm'], ['diameter', 'Çap', 'm'], ['mass', 'Kütle', 'kg'], ['overlap', 'Bindirme', 'm']],
  tank: [['length', 'Uzunluk', 'm'], ['diameter', 'Çap', 'm'], ['wall', 'Et kalınlığı', 'mm'], ['material', 'Malzeme', '', 'material'],
    ['propellant', 'Yakıt', '', 'propellant'], ['fill', 'Doluluk', '%'], ['pressureBar', 'Tank basıncı', 'bar']],
  body: [['length', 'Uzunluk', 'm'], ['diameter', 'Çap', 'm'], ['wall', 'Et kalınlığı', 'mm'], ['material', 'Malzeme', '', 'material'], ['overlap', 'Bindirme', 'm']],
  engine: [['length', 'Uzunluk', 'm'], ['diameter', 'Lüle çıkış çapı', 'm'], ['mass', 'Kütle', 'kg'], ['material', 'Malzeme', '', 'material'],
    ['thrust', 'İtki', 'kN'], ['isp', 'Isp', 's']],
  fins: [['count', 'Adet', '', 'int'], ['root', 'Kök veter', 'm'], ['tip', 'Uç veter', 'm'], ['span', 'Açıklık', 'm'],
    ['thickness', 'Kalınlık', 'mm'], ['material', 'Malzeme', '', 'material']],
};

export const DEFAULTS = {
  nose: { length: 2, diameter: 1.2, wall: 3, material: 'cfrp' },
  payload: { length: 1, diameter: 1.2, mass: 100 },
  tank: { length: 5, diameter: 1.2, wall: 4, material: 'al2219', propellant: 'lox-rp1', fill: 95, pressureBar: 3 },
  body: { length: 1, diameter: 1.2, wall: 3, material: 'cfrp' },
  engine: { length: 1.2, diameter: 0.9, mass: 150, material: 'inconel718', thrust: 100, isp: 300 },
  fins: { count: 4, root: 1, tip: 0.4, span: 0.6, thickness: 10, material: 'al2219' },
};

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const fmt = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d }) : '–');
const kg = (v) => (v >= 10000 ? `${fmt(v / 1000, 2)} t` : `${fmt(v, 1)} kg`);

export function createDesignPanel(root, { getDesign, setDesign, onChange, presets }) {
  root.innerHTML = `
    <header>
      <button type="button" class="collapse" aria-expanded="true" title="Paneli aç/kapat (T)">Araç tasarımı</button>
      <span class="fault-wrap">
        <button type="button" class="fault-badge" hidden aria-haspopup="dialog" aria-expanded="false"
          aria-controls="fault-pop" aria-describedby="fault-tip"></button>
        <span class="fault-tip" id="fault-tip" role="tooltip" hidden></span>
      </span>
      <div class="summary" aria-live="polite"></div>
    </header>
    <div class="fault-pop" id="fault-pop" role="dialog" aria-label="Tasarım hataları" hidden></div>
    <div class="body">
      <div class="row">
        <label>Ad <input type="text" data-k="name" maxlength="40"></label>
        <label>Şablon <select data-k="preset">${Object.keys(presets).map((k) => `<option value="${k}">${esc(presets[k].name)} (${k})</option>`).join('')}</select></label>
        <button type="button" data-act="load-preset">Yükle</button>
      </div>
      <div class="tabs" role="tablist">
        <button type="button" role="tab" data-tab="components" aria-selected="true">Bileşenler</button>
        <button type="button" role="tab" data-tab="analysis" aria-selected="false">Analiz</button>
        <button type="button" role="tab" data-tab="export" aria-selected="false">Dışa aktar</button>
      </div>
      <section data-pane="components"></section>
      <section data-pane="analysis" hidden></section>
      <section data-pane="export" hidden>
        <p class="note">Tasarım ve fizik motoruna hazır parça listesi (physics/ <code>Part</code> / <code>Engine</code> biçimi:
        kütle kg, ağırlık merkezi m, eylemsizlik kg·m², itki N; gövde ekseni +x burna doğru, orijin taban).</p>
        <div class="row">
          <button type="button" data-act="dl-design">Tasarımı indir (JSON)</button>
          <button type="button" data-act="dl-physics">Fizik parçalarını indir (JSON)</button>
        </div>
        <label class="block">Tasarım içe aktar (JSON yapıştır)
          <textarea data-k="import" rows="5" spellcheck="false"></textarea></label>
        <div class="row"><button type="button" data-act="import">İçe aktar</button><span class="import-msg" role="status"></span></div>
      </section>
    </div>`;

  const $ = (s) => root.querySelector(s);
  const compPane = $('[data-pane=components]'), anaPane = $('[data-pane=analysis]');
  const nameInput = $('[data-k=name]');
  let lastAnalysis = null;

  // --- collapse & tabs ---
  const collapseBtn = $('.collapse');
  const setCollapsed = (c) => {
    root.classList.toggle('collapsed', c);
    root.hidden = c; // closed: the HUD's "Tasarım" button (or T) opens it
    document.body.classList.toggle('design-open', !c);
    collapseBtn.setAttribute('aria-expanded', String(!c));
  };
  const toggle = () => setCollapsed(!root.classList.contains('collapsed'));
  collapseBtn.addEventListener('click', toggle);
  setCollapsed(true); // the scene first; the panel is one click away
  root.querySelectorAll('[data-tab]').forEach((tab) => tab.addEventListener('click', () => {
    root.querySelectorAll('[data-tab]').forEach((t) => t.setAttribute('aria-selected', String(t === tab)));
    root.querySelectorAll('[data-pane]').forEach((p) => (p.hidden = p.dataset.pane !== tab.dataset.tab));
  }));

  // --- design editing ---
  nameInput.addEventListener('input', () => {
    getDesign().name = nameInput.value.trim() || 'Araç';
    onChange();
  });
  $('[data-act=load-preset]').addEventListener('click', () => {
    setDesign(structuredClone(presets[$('[data-k=preset]').value]));
    renderComponents();
    onChange();
  });

  function fieldHtml(c, i, [key, label, unit, kind]) {
    const id = `f-${i}-${key}`;
    let input;
    if (kind === 'material') {
      input = `<select id="${id}" data-i="${i}" data-key="${key}">${Object.entries(materials).map(([k, m]) =>
        `<option value="${k}"${c[key] === k ? ' selected' : ''}>${esc(m.name)}</option>`).join('')}</select>`;
    } else if (kind === 'propellant') {
      input = `<select id="${id}" data-i="${i}" data-key="${key}">${Object.entries(propellants).map(([k, p]) =>
        `<option value="${k}"${c[key] === k ? ' selected' : ''}>${esc(p.name)}</option>`).join('')}</select>`;
    } else {
      input = `<input id="${id}" type="number" inputmode="decimal" step="any" min="0" data-i="${i}" data-key="${key}" data-kind="${kind || 'num'}" value="${c[key] ?? ''}">`;
    }
    return `<label for="${id}">${label}${unit ? ` <small>${unit}</small>` : ''}</label>${input}`;
  }

  function renderComponents() {
    const d = getDesign();
    nameInput.value = d.name;
    compPane.innerHTML = d.components.map((c, i) => `
      <article class="comp" data-type="${c.type}">
        <div class="comp-head">
          <span class="idx">${i + 1}</span>
          <input type="text" aria-label="Bileşen adı" data-i="${i}" data-key="name" value="${esc(c.name)}">
          <label class="stage">Kademe <input type="number" min="1" step="1" data-i="${i}" data-key="stage" data-kind="int" value="${c.stage}"></label>
          <button type="button" data-move="-1" data-i="${i}" aria-label="Yukarı taşı" ${i === 0 ? 'disabled' : ''}>↑</button>
          <button type="button" data-move="1" data-i="${i}" aria-label="Aşağı taşı" ${i === d.components.length - 1 ? 'disabled' : ''}>↓</button>
          <button type="button" data-del="${i}" aria-label="Sil">✕</button>
        </div>
        <div class="comp-type">${componentTypes[c.type]}</div>
        <div class="fields">${FIELDS[c.type].map((f) => fieldHtml(c, i, f)).join('')}</div>
        <div class="comp-stats" data-stats="${i}"></div>
      </article>`).join('') + `
      <div class="row add">
        <select data-k="new-type" aria-label="Eklenecek bileşen türü">${Object.entries(componentTypes).map(([k, n]) => `<option value="${k}">${n}</option>`).join('')}</select>
        <button type="button" data-act="add">Bileşen ekle (en alta)</button>
      </div>
      <p class="note">Sıra burundan kuyruğa doğrudur. Kademe 1 ilk yanan (en alttaki) kademedir.</p>`;
    if (lastAnalysis) renderComponentStats(lastAnalysis);
  }

  compPane.addEventListener('input', (e) => {
    const el = e.target, i = Number(el.dataset.i), key = el.dataset.key;
    if (!key || Number.isNaN(i)) return;
    const c = getDesign().components[i];
    if (el.tagName === 'SELECT' || key === 'name') c[key] = el.value;
    else {
      const v = el.value === '' ? undefined : Number(el.value);
      c[key] = el.dataset.kind === 'int' && v !== undefined ? Math.round(v) : v;
    }
    onChange();
  });
  compPane.addEventListener('click', (e) => {
    const t = e.target.closest('button');
    if (!t) return;
    const comps = getDesign().components;
    if (t.dataset.move) {
      const i = Number(t.dataset.i), j = i + Number(t.dataset.move);
      [comps[i], comps[j]] = [comps[j], comps[i]];
    } else if (t.dataset.del !== undefined) {
      comps.splice(Number(t.dataset.del), 1);
    } else if (t.dataset.act === 'add') {
      const type = compPane.querySelector('[data-k=new-type]').value;
      const stage = comps.length ? comps[comps.length - 1].stage : 1;
      comps.push({ type, name: componentTypes[type], stage, ...structuredClone(DEFAULTS[type]) });
    } else return;
    renderComponents();
    onChange();
  });

  // --- export / import ---
  const download = (name, obj) => {
    const url = URL.createObjectURL(new Blob([JSON.stringify(obj, null, 2)], { type: 'application/json' }));
    const a = Object.assign(document.createElement('a'), { href: url, download: name });
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  };
  const slug = () => (getDesign().name || 'arac').toLowerCase().replace(/[^a-z0-9]+/g, '-');
  $('[data-act=dl-design]').addEventListener('click', () => download(`${slug()}-tasarim.json`, getDesign()));
  $('[data-act=dl-physics]').addEventListener('click', () => {
    if (lastAnalysis && lastAnalysis.ok) download(`${slug()}-fizik.json`, lastAnalysis.physics);
  });
  $('[data-act=import]').addEventListener('click', () => {
    const msg = $('.import-msg');
    try {
      const d = JSON.parse($('[data-k=import]').value);
      if (!d || !Array.isArray(d.components)) throw new Error('"components" dizisi yok');
      setDesign({ name: String(d.name || 'Araç'), components: d.components });
      renderComponents();
      onChange();
      msg.textContent = 'İçe aktarıldı.';
    } catch (err) {
      msg.textContent = `Geçersiz JSON: ${err.message}`;
    }
  });

  // --- analysis rendering ---
  function renderComponentStats(a) {
    if (!a.ok) return;
    a.components.forEach((p, i) => {
      const el = compPane.querySelector(`[data-stats="${i}"]`);
      if (!el) return;
      const bits = [];
      if (p.structMass) bits.push(`Yapı ${kg(p.structMass)}`);
      if (p.payloadMass) bits.push(`Yük ${kg(p.payloadMass)}`);
      if (p.prop) bits.push(`Yakıt ${kg(p.prop.mass)}`);
      if (p.type !== 'fins') bits.push(`x ${fmt(p.xBase, 2)}–${fmt(p.xTop, 2)} m`);
      if (p.hoop) bits.push(`<span class="${p.hoop.safety < 1.5 ? 'bad' : ''}">Çember gerilmesi ${fmt(p.hoop.stressMPa)} MPa · SF ${fmt(p.hoop.safety, 2)}</span>`);
      el.innerHTML = bits.join(' · ');
    });
  }

  function renderAnalysis(a) {
    lastAnalysis = a;
    const summary = $('.summary');
    if (!a.ok) {
      summary.innerHTML = `<span class="bad">${a.errors.length} hata</span>`;
      anaPane.innerHTML = `<h3>Girdi hataları</h3><ul class="errors">${a.errors.map((e) => `<li>${esc(e)}</li>`).join('')}</ul>`;
      return;
    }
    const t = a.totals;
    summary.innerHTML = `${fmt(t.length, 1)} m · ${kg(t.totalMass)} · Δv ${fmt(t.dvTotal / 1000, 2)} km/s`;
    const maxShare = Math.max(...a.materials.map((m) => m.share));
    anaPane.innerHTML = `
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
    renderComponentStats(a);
  }

  // --- design fault badge: hover = short summary, click = full findings (diagnostics/design_check.py) ---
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

  window.addEventListener('keydown', (e) => {
    if (e.code === 'KeyT' && !(e.target instanceof HTMLInputElement || e.target instanceof HTMLTextAreaElement || e.target instanceof HTMLSelectElement)) {
      toggle();
    }
  });

  renderComponents();
  return { renderAnalysis, renderComponents, setCollapsed, toggle, setFindings, get findings() { return findings; } };
}
