// Start screen ("Görev kurulumu"): launch site, environment (weather, gravity), target orbit,
// vehicle summary and a go/no-go pre-flight check. Inputs are built once; derived numbers are
// refreshed in update() so typing never loses focus. Plain DOM, no framework.

import { sites, orbitPresets, siteOf, applyOrbitPreset, minInclination } from '../mission/sites.js';
import { assessMission } from '../mission/environment.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const fmt = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d }) : '–');
const STATUS = { go: 'UYGUN', warn: 'DİKKAT', nogo: 'UYGUN DEĞİL' };
const COMPASS = ['K', 'KD', 'D', 'GD', 'G', 'GB', 'B', 'KB'];
const compass = (deg) => COMPASS[Math.round((((deg % 360) + 360) % 360) / 45) % 8];

// Number input bound to a path inside the mission object.
const num = (path, label, unit, attrs = '') =>
  `<label class="field"><span>${label}${unit ? ` <small>${unit}</small>` : ''}</span>
    <input type="number" inputmode="decimal" step="any" data-path="${path}" ${attrs}></label>`;

export function createStartScreen(root, { getMission, getAnalysis, getDesign, onChange, onLaunch, onClose = onLaunch, onEditDesign,
  getFindings = () => [] }) {
  root.innerHTML = `
    <div class="start-inner" role="dialog" aria-modal="true" aria-labelledby="start-title">
      <header>
        <div>
          <p class="eyebrow">MERGEN · Uçuş benzetimi</p>
          <h1 id="start-title">Görev kurulumu</h1>
        </div>
        <div class="status" data-out="status" aria-live="polite"></div>
      </header>
      <div class="grid">
        <section aria-labelledby="h-site">
          <h2 id="h-site"><span class="step">1</span> Nereden?</h2>
          <canvas class="map" width="720" height="360" aria-label="Fırlatma üsleri haritası. Tıklayarak özel konum seçilir."></canvas>
          <div class="sites" role="radiogroup" aria-label="Fırlatma üssü">
            ${sites.map((s) => `<label class="site"><input type="radio" name="site" value="${s.id}">
              <span><b>${esc(s.name.replace(/ \(.*\)$/, ''))}</b><small>${esc(s.country)}</small></span></label>`).join('')}
            <label class="site"><input type="radio" name="site" value="custom"><span><b>Özel konum</b><small>haritaya tıkla</small></span></label>
          </div>
          <div class="custom" hidden>
            ${num('customSite.lat', 'Enlem', '°', 'min="-89" max="89"')}
            ${num('customSite.lon', 'Boylam', '°', 'min="-180" max="180"')}
            ${num('customSite.elevationM', 'Rakım', 'm')}
          </div>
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
          <button type="button" class="secondary" data-act="edit-design">Tasarımı düzenle</button>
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
  const map = $('.map'), ctx = map.getContext('2d');
  const customBox = $('.custom'), presetSel = $('[data-k=orbit-preset]');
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
    root.querySelectorAll('[name=site]').forEach((r) => (r.checked = r.value === m.siteId));
    customBox.hidden = m.siteId !== 'custom';
    presetSel.value = m.orbitPreset || 'custom';
  }

  root.addEventListener('input', (e) => {
    const el = e.target, m = getMission();
    if (el.name === 'site') {
      m.siteId = el.value;
      customBox.hidden = m.siteId !== 'custom';
      if (m.orbitPreset && m.orbitPreset !== 'custom') applyOrbitPreset(m, m.orbitPreset);
      syncInputs();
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

  // Clicking the map picks a custom location.
  map.addEventListener('click', (e) => {
    const r = map.getBoundingClientRect(), m = getMission();
    m.customSite.lon = Math.round(((e.clientX - r.left) / r.width) * 360 - 180);
    m.customSite.lat = Math.round(90 - ((e.clientY - r.top) / r.height) * 180);
    m.customSite.lat = Math.max(-89, Math.min(89, m.customSite.lat));
    m.siteId = 'custom';
    syncInputs();
    onChange();
    update();
  });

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
    Object.assign(document.createElement('a'), { href: url, download: 'mergen-gorev.json' }).click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });
  root.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') onClose(); // just close: launching is the button's job
  });

  function drawMap(site, az) {
    const W = map.width, H = map.height;
    const X = (lon) => ((lon + 180) / 360) * W, Y = (lat) => ((90 - lat) / 180) * H;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#0b1424';
    ctx.fillRect(0, 0, W, H);
    ctx.lineWidth = 1;
    for (let lon = -180; lon <= 180; lon += 30) {
      ctx.strokeStyle = lon === 0 ? 'rgba(160,190,240,0.35)' : 'rgba(160,190,240,0.12)';
      ctx.beginPath(); ctx.moveTo(X(lon) + 0.5, 0); ctx.lineTo(X(lon) + 0.5, H); ctx.stroke();
    }
    for (let lat = -60; lat <= 60; lat += 30) {
      ctx.strokeStyle = lat === 0 ? 'rgba(160,190,240,0.4)' : 'rgba(160,190,240,0.12)';
      ctx.beginPath(); ctx.moveTo(0, Y(lat) + 0.5); ctx.lineTo(W, Y(lat) + 0.5); ctx.stroke();
    }
    ctx.font = '20px system-ui, sans-serif';
    ctx.fillStyle = 'rgba(160,190,240,0.5)';
    ctx.fillText('Ekvator', 8, Y(0) - 6);
    // Reachable-inclination band: a site at latitude φ reaches every orbit with i ≥ |φ|.
    ctx.fillStyle = 'rgba(122,167,255,0.06)';
    const band = Math.abs(site.lat);
    ctx.fillRect(0, Y(band), W, Y(-band) - Y(band));
    const all = [...sites, ...(site.id === 'custom' ? [site] : [])];
    for (const s of all) {
      const sel = s.id === site.id;
      ctx.beginPath();
      ctx.arc(X(s.lon), Y(s.lat), sel ? 9 : 5, 0, Math.PI * 2);
      ctx.fillStyle = sel ? '#ffd27a' : 'rgba(220,230,250,0.7)';
      ctx.fill();
    }
    if (az) {
      // Launch direction: short arrow along the ground azimuth (map-local, not a great circle).
      const a = (az.groundDeg * Math.PI) / 180, L = 70;
      const x0 = X(site.lon), y0 = Y(site.lat);
      const x1 = x0 + (L * Math.sin(a)) / Math.max(Math.cos((site.lat * Math.PI) / 180), 0.3), y1 = y0 - L * Math.cos(a);
      ctx.strokeStyle = '#ffd27a';
      ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
      const h = Math.atan2(y1 - y0, x1 - x0);
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x1 - 14 * Math.cos(h - 0.45), y1 - 14 * Math.sin(h - 0.45));
      ctx.lineTo(x1 - 14 * Math.cos(h + 0.45), y1 - 14 * Math.sin(h + 0.45));
      ctx.closePath();
      ctx.fillStyle = '#ffd27a';
      ctx.fill();
    }
  }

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
    drawMap(site, r.azimuth);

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
    update() { if (!root.hidden) update(); },
    assessment: () => last,
  };
}
