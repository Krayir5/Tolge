// Start screen ("Görev kurulumu"): the type of vehicle to fly (the physics engine's designs),
// environment (weather, gravity), target orbit, vehicle summary and a go/no-go pre-flight check.
// There is one launch site, the main base (mission/sites.js), so the screen has no site list.
// Inputs are built once; derived numbers are refreshed in update() so typing never loses focus.
// Plain DOM, no framework.

import { orbitPresets, siteOf, applyOrbitPreset, minInclination } from '../mission/sites.js';
import { assessMission } from '../mission/environment.js';
import { createFlightLink } from '../bridge/flightLink.js';
import { DESIGN_KEY, DESIGN_NAMES } from './flightPanel.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const fmt = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d }) : '–');
const STATUS = { go: 'UYGUN', warn: 'DİKKAT', nogo: 'UYGUN DEĞİL' };
const COMPASS = ['K', 'KD', 'D', 'GD', 'G', 'GB', 'B', 'KB'];
const compass = (deg) => COMPASS[Math.round((((deg % 360) + 360) % 360) / 45) % 8];

// Vehicle types: the engine's designs (GET /api/designs) in Turkish; this list stands in when the
// page runs without visuals/server.py.
const VEHICLES = [
  { name: 'high_school_rocket', text: 'Okul yarışması model roketi, ~1 km irtifa.' },
  { name: 'high_school_model_rocket', text: 'Lise model roketi: tepe noktasında sürüklenme, 250 m\'de ana paraşüt; elle de açılır.' },
  { name: 'university_rocket', text: 'Öğrenci yarışma roketi, birkaç km irtifa, paraşütle iniş.' },
  { name: 'sounding_rocket', text: 'Bilimsel sonda roketi: atmosferin üstüne çıkıp düşer.' },
  { name: 'sounding_rocket_heavy_payload', text: 'Aynı sonda roketi, ağır faydalı yükle: daha alçak, daha yavaş.' },
  { name: 'crewed_hop', text: 'İki yolculu kısa uçuş: kabin G yükü, paraşütle iniş.' },
  { name: 'liquid_sounding_rocket', text: 'Sıvı yakıtlı (LOX/RP-1) sonda roketi: ayrı tanklar, gaz kısma, yakıt çalkantısı.' },
  { name: 'university_rocket_apcp', text: 'Üniversite roketi, motoru yanan APCP yakıt çubuğu olarak modellenmiş.' },
];
// The drone: not a rocket design, flown live from the main base's UAV pad (main.js startUav).
export const UAV_KIND = 'uav';
const UAV_CARD = { name: UAV_KIND, label: 'İHA / drone (kumandalı)',
  text: 'Ana üsteki İHA pistinden kalkar; klavye ya da ekran çubuklarıyla uçar. Tasarım: Üretim → İHA / Drone.' };
const storedVehicle = () => {
  try {
    return localStorage.getItem(DESIGN_KEY) || 'sounding_rocket';
  } catch {
    return 'sounding_rocket';
  }
};

// Number input bound to a path inside the mission object.
const num = (path, label, unit, attrs = '') =>
  `<label class="field"><span>${label}${unit ? ` <small>${unit}</small>` : ''}</span>
    <input type="number" inputmode="decimal" step="any" data-path="${path}" ${attrs}></label>`;

export function createStartScreen(root, { getMission, getAnalysis, getDesign, onChange, onLaunch, onClose = onLaunch, onEditDesign,
  getFindings = () => [], onVehicle = () => {} }) {
  let vehicle = storedVehicle();
  root.innerHTML = `
    <div class="start-inner" role="dialog" aria-modal="true" aria-labelledby="start-title">
      <header>
        <div>
          <p class="eyebrow">TÖLGE · Uçuş benzetimi</p>
          <h1 id="start-title">Görev kurulumu</h1>
        </div>
        <div class="status" data-out="status" aria-live="polite"></div>
      </header>
      <div class="grid">
        <section aria-labelledby="h-kind">
          <h2 id="h-kind"><span class="step">1</span> Araç cinsi</h2>
          <div class="kinds" role="radiogroup" aria-label="Uçacak araç" data-out="kinds"></div>
          <p class="summary-line">Tek fırlatma yeri: Ana üs. Bütün uçuşlar oradaki ana rampadan kalkar; uçuş koşulları üssün iklimine göre gelir.</p>
        </section>

        <section aria-labelledby="h-env">
          <h2 id="h-env"><span class="step">2</span> Hava ve yörünge</h2>
          ${num('environment.temperatureC', 'Sıcaklık', '°C', 'min="-60" max="60"')}
          ${num('environment.windSpeed', 'Rüzgâr', 'm/s', 'min="0"')}
          ${num('environment.windFromDeg', 'Rüzgâr yönü', '°', 'min="0" max="360"')}
          <label class="field"><span>Hedef yörünge</span>
            <select data-k="orbit-preset">
              ${Object.entries(orbitPresets).map(([k, p]) => `<option value="${k}">${esc(p.name)}</option>`).join('')}
              <option value="custom">Özel</option>
            </select></label>
          ${num('orbit.perigeeKm', 'İrtifa', 'km', 'min="0"')}
          ${num('orbit.inclinationDeg', 'Eğim', '°', 'min="0" max="180"')}
          <p class="summary-line" data-out="orbit"></p>
          <details class="advanced">
            <summary>Gelişmiş ayarlar</summary>
            ${num('environment.gustSpeed', 'Rüzgâr hamlesi', 'm/s', 'min="0"')}
            ${num('environment.upperWindSpeed', 'Üst rüzgâr (~12 km)', 'm/s', 'min="0"')}
            <label class="check"><input type="checkbox" data-path="environment.precipitation"> Yağış / yıldırım</label>
            ${num('orbit.apogeeKm', 'Yeröte irtifası', 'km', 'min="0"')}
            ${num('pitchKickDeg', 'Pitch kick', '°', 'min="0" max="10"')}
            <label class="field"><span>Yerçekimi modeli</span>
              <select data-path="environment.gravityModel">
                <option value="j2">Ters kare + J2</option>
                <option value="two_body">Ters kare</option>
                <option value="none">Kapalı</option>
              </select></label>
            <label class="check"><input type="checkbox" data-path="environment.earthRotation"> Dünya'nın dönüşü</label>
          </details>
        </section>

        <section aria-labelledby="h-vehicle">
          <h2 id="h-vehicle"><span class="step">3</span> Araç ve hazırlık</h2>
          <dl class="facts" data-out="vehicle"></dl>
          <button type="button" class="secondary" data-act="edit-design" title="Aracı Üretim atölyesinde kur">Üretim’de düzenle</button>
          <div class="budget" data-out="budget"></div>
          <ul class="checks" data-out="checks"></ul>
        </section>
      </div>
      <footer>
        <p class="note">Ön analiz; uçuşun kendisi fizik motoru bağlanınca benzetilecek.</p>
        <div class="actions">
          <button type="button" class="secondary" data-act="export">Görev dosyasını indir</button>
          <button type="button" class="primary" data-act="launch">Sahneye geç</button>
        </div>
      </footer>
    </div>`;

  const $ = (s) => root.querySelector(s);
  const out = (k) => root.querySelector(`[data-out=${k}]`);
  const presetSel = $('[data-k=orbit-preset]');
  let last = null;

  const getPath = (o, path) => path.split('.').reduce((v, k) => v[k], o);
  const setPath = (o, path, v) => {
    const keys = path.split('.'), end = keys.pop();
    keys.reduce((x, k) => x[k], o)[end] = v;
  };

  // Fill every bound input from the mission (on open, preset, site change).
  function syncInputs() {
    const m = getMission();
    root.querySelectorAll('[data-path]').forEach((el) => {
      const v = getPath(m, el.dataset.path);
      if (el.type === 'checkbox') el.checked = !!v;
      else el.value = v;
    });
    presetSel.value = m.orbitPreset || 'custom';
  }

  root.addEventListener('input', (e) => {
    const el = e.target, m = getMission();
    if (el.name === 'vehicle') {
      vehicle = el.value;
      try {
        localStorage.setItem(DESIGN_KEY, vehicle);
      } catch { /* private mode: this visit only */ }
      onVehicle(vehicle);
      return;
    } else if (el === presetSel) {
      if (el.value !== 'custom') applyOrbitPreset(m, el.value);
      else m.orbitPreset = 'custom';
      syncInputs();
    } else if (el.dataset.path) {
      if (el.type === 'checkbox') setPath(m, el.dataset.path, el.checked);
      else if (el.tagName === 'SELECT') setPath(m, el.dataset.path, el.value);
      else {
        if (el.value === '' || !Number.isFinite(Number(el.value))) return; // keep the last valid number while typing
        const wasCircular = m.orbit.apogeeKm === m.orbit.perigeeKm;
        setPath(m, el.dataset.path, Number(el.value));
        if (el.dataset.path === 'orbit.perigeeKm' && (wasCircular || m.orbit.apogeeKm < m.orbit.perigeeKm)) {
          m.orbit.apogeeKm = m.orbit.perigeeKm; // "İrtifa" keeps a circular orbit circular
          root.querySelector('[data-path="orbit.apogeeKm"]').value = m.orbit.apogeeKm;
        }
        if (el.dataset.path.startsWith('orbit.')) {
          m.orbitPreset = 'custom';
          presetSel.value = 'custom';
        }
      }
    }
    onChange();
    update();
  });

  // Vehicle cards: the static list first, the engine's own list (and labels) once it answers.
  function renderKinds(designs) {
    const byName = new Map(designs.map((d) => [d.name, d]));
    const list = [...(designs.length ? designs.map((d) => ({ name: d.name, text: (VEHICLES.find((v) => v.name === d.name) || {}).text || d.description || '' })) : VEHICLES), UAV_CARD];
    if (!list.some((v) => v.name === vehicle)) vehicle = list[0].name;
    out('kinds').innerHTML = list.map((v) => {
      const d = byName.get(v.name);
      const label = v.label || DESIGN_NAMES[v.name] || (d && d.label) || v.name;
      return `<label class="site"><input type="radio" name="vehicle" value="${esc(v.name)}"${v.name === vehicle ? ' checked' : ''}>
        <span><b>${esc(label)}</b><small>${esc(v.text)}</small></span></label>`;
    }).join('');
  }
  renderKinds([]);
  createFlightLink({}).designs().then((d) => d && d.length && renderKinds(d)).catch(() => {});

  $('[data-act=edit-design]').addEventListener('click', () => onEditDesign());
  $('[data-act=launch]').addEventListener('click', () => onLaunch());
  $('[data-act=export]').addEventListener('click', () => {
    const m = getMission(), site = siteOf(m), a = getAnalysis();
    const file = {
      format: 'mergen.mission.v1',
      mission: m,
      site,
      // Same keys as physics/: scenario.DesignParams and vehicle.Dynamics.
      physics: {
        launch_lat_deg: site.lat, pitch_kick_deg: m.pitchKickDeg, gravity: m.environment.gravityModel,
        vehicle: a.ok ? a.physics : null,
      },
      preflight: last && { status: last.status, checks: last.checks, dv: last.dv, launchAzimuthDeg: last.azimuth && last.azimuth.groundDeg },
      design: getDesign(),
    };
    const url = URL.createObjectURL(new Blob([JSON.stringify(file, null, 2)], { type: 'application/json' }));
    Object.assign(document.createElement('a'), { href: url, download: 'tolge-gorev.json' }).click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });
  root.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') onClose(); // just close: launching is the button's job
  });

  const dl = (rows) => rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');

  function update() {
    const m = getMission(), site = siteOf(m), a = getAnalysis();
    const r = assessMission(m, site, a);
    // design faults (diagnostics/design_check.py via main.js): critical ones block the launch
    const design = (a.ok ? getFindings() : []).filter((f) => f.source === 'design');
    r.checks = [...design.map((f) => ({ status: f.severity === 'critical' ? 'nogo' : 'warn', label: f.title,
      detail: f.fix || f.message })), ...r.checks];
    if (design.some((f) => f.severity === 'critical')) r.status = 'nogo';
    else if (design.length && r.status === 'go') r.status = 'warn';
    last = r;

    out('status').innerHTML = `<span class="pill ${r.status}">${STATUS[r.status]}</span>`;
    const launchBtn = $('[data-act=launch]');
    launchBtn.textContent = r.status === 'nogo' ? 'Yine de sahneye geç' : 'Görevi başlat';

    out('orbit').innerHTML = r.azimuth
      ? `Tur ${fmt(r.orbit.period / 60)} dk · fırlatma yönü ${fmt(r.azimuth.groundDeg)}° (${compass(r.azimuth.groundDeg)})`
      : `Bu üsten en düşük eğim ${fmt(minInclination(site), 1)}°`;
    out('vehicle').innerHTML = a.ok ? dl([
      ['Araç', esc(getDesign().name)],
      ['Kütle', `${fmt(a.totals.totalMass / 1000, 1)} t`],
      ['Boy', `${fmt(a.totals.length, 1)} m`],
    ]) : `<p class="bad">${a.errors.length} tasarım hatası. Önce tasarımı düzelt.</p>`;

    // Δv: needed (orbit speed + losses − Earth's rotation) against what the vehicle has.
    const need = r.dv.required, have = r.dv.available, top = Math.max(need, have, 1);
    out('budget').innerHTML = `
      <div class="bar-row"><span>Gerekli Δv</span><div class="track"><div class="fill need" style="width:${(need / top) * 100}%"></div></div><b>${fmt(need / 1000, 1)} km/s</b></div>
      <div class="bar-row"><span>Araç Δv</span><div class="track"><div class="fill have ${have >= need ? '' : 'short'}" style="width:${(have / top) * 100}%"></div></div><b>${fmt(have / 1000, 1)} km/s</b></div>`;
    // Only what needs attention; a clean run is one line.
    const issues = r.checks.filter((c) => c.status !== 'go');
    out('checks').innerHTML = issues.length
      ? issues.map((c) => `<li class="${c.status}"><span class="tag">${STATUS[c.status]}</span><b>${esc(c.label)}</b><small>${esc(c.detail)}</small></li>`).join('')
      : '<li class="go"><span class="tag">UYGUN</span><b>Tüm denetimler geçti</b><small>Rüzgâr, sıcaklık, yörünge ve Δv uygun.</small></li>';
  }

  return {
    open() {
      syncInputs();
      update();
      root.hidden = false;
      document.body.classList.add('start-open'); // hide HUD and design panel behind the screen
      $('[data-act=launch]').focus();
    },
    close() {
      root.hidden = true;
      document.body.classList.remove('start-open');
    },
    get isOpen() { return !root.hidden; },
    get vehicle() { return vehicle; },
    update() { if (!root.hidden) update(); },
    assessment: () => last,
  };
}
