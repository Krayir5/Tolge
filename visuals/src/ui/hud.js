// HTML overlay: view buttons, time controls, toggles and body labels. No framework.

// drop: { vehicles: [{ value, label }], onToggle(open), onVehicle(value), onToOrbit() } —
// "Araç bırak": pick a vehicle, then click the ground to stand it there.
export function createHud(root, { views, state, onView, onToggleMode, onMission, drop }) {
  root.innerHTML = `
    <nav class="views" aria-label="Kamera görünümleri"></nav>
    <div class="controls">
      <button type="button" data-act="mission" title="Görev kurulumu (M)">Görev</button>
      <button type="button" data-act="mode" aria-pressed="false" title="Kamera modu (C)">Serbest uçuş</button>
      <button type="button" data-act="drop" aria-pressed="false" title="Aracı yeryüzüne bırak (B)">Araç bırak</button>
      <button type="button" data-act="pause" aria-pressed="false">Duraklat</button>
      <label>Zaman <input type="range" min="-3" max="3" step="0.1" value="0" data-act="speed" aria-label="Zaman hızı (log)"></label>
      <output data-out="speed"></output>
      <label><input type="checkbox" data-act="labels"> Etiketler</label>
      <label><input type="checkbox" data-act="orbits"> Yörüngeler</label>
    </div>
    <div class="drop" role="group" aria-label="Araç bırakma" hidden>
      <label>Araç <select data-act="drop-vehicle">
        ${drop.vehicles.map((v) => `<option value="${v.value}">${v.label}</option>`).join('')}
      </select></label>
      <span class="hint" data-out="drop-hint" aria-live="polite"></span>
      <button type="button" data-act="drop-orbit" hidden>Yörüngeye al</button>
      <button type="button" data-act="drop-close">Kapat</button>
    </div>
    <div class="info" aria-live="polite"></div>
    <div class="labels" aria-hidden="true"></div>`;
  const nav = root.querySelector('.views');
  const buttons = views.map((v, i) => {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = `${(i + 1) % 10} · ${v.label}`;
    b.addEventListener('click', () => onView(v.id));
    nav.appendChild(b);
    return [v.id, b];
  });
  const $ = (sel) => root.querySelector(sel);
  const pause = $('[data-act=pause]');
  const modeBtn = $('[data-act=mode]');
  modeBtn.addEventListener('click', () => onToggleMode());
  $('[data-act=mission]').addEventListener('click', () => onMission());
  const dropBtn = $('[data-act=drop]'), dropBar = $('.drop');
  dropBtn.addEventListener('click', () => drop.onToggle(dropBar.hidden));
  $('[data-act=drop-close]').addEventListener('click', () => drop.onToggle(false));
  $('[data-act=drop-orbit]').addEventListener('click', () => drop.onToOrbit());
  $('[data-act=drop-vehicle]').addEventListener('change', (e) => drop.onVehicle(e.target.value));
  const speed = $('[data-act=speed]');
  const speedOut = $('[data-out=speed]');
  const labelsBox = $('[data-act=labels]');
  const orbitsBox = $('[data-act=orbits]');
  const labelLayer = $('.labels');
  const info = $('.info');
  labelsBox.checked = state.showLabels;
  orbitsBox.checked = state.showOrbits;

  const baseSpeed = state.timeScale;
  const syncSpeed = () => {
    state.timeScale = baseSpeed * 10 ** Number(speed.value);
    speedOut.textContent = `${state.timeScale.toPrecision(2)} gün/s`;
  };
  const syncPause = () => {
    pause.textContent = state.paused ? 'Devam' : 'Duraklat';
    pause.setAttribute('aria-pressed', String(state.paused));
  };
  syncSpeed();
  pause.addEventListener('click', () => {
    state.paused = !state.paused;
    syncPause();
  });
  speed.addEventListener('input', syncSpeed);
  labelsBox.addEventListener('change', () => (state.showLabels = labelsBox.checked));
  orbitsBox.addEventListener('change', () => (state.showOrbits = orbitsBox.checked));

  window.addEventListener('keydown', (e) => {
    // Typing in a form field (design panel, sliders) must not switch views or modes.
    if (e.target instanceof HTMLElement && e.target.closest('input, select, textarea')) return;
    const n = e.key === '0' ? 10 : Number(e.key);
    if (n >= 1 && n <= views.length) onView(views[n - 1].id);
    else if (e.key === ' ') {
      e.preventDefault();
      state.paused = !state.paused;
      syncPause();
    } else if (e.key === 'l' || e.key === 'L') labelsBox.click();
    else if (e.key === 'o' || e.key === 'O') orbitsBox.click();
    else if (e.code === 'KeyC') onToggleMode();
    else if (e.code === 'KeyM') onMission();
    else if (e.code === 'KeyB') drop.onToggle(dropBar.hidden);
    else if (e.key === 'Escape' && !dropBar.hidden) drop.onToggle(false);
  });

  const labelEls = new Map();
  return {
    setMode(mode) {
      modeBtn.setAttribute('aria-pressed', String(mode === 'fly'));
      modeBtn.classList.toggle('active', mode === 'fly');
      modeBtn.textContent = mode === 'fly' ? 'Yörünge kamerası' : 'Serbest uçuş';
    },
    setActive(viewId) {
      for (const [id, b] of buttons) b.classList.toggle('active', id === viewId);
    },
    setInfo(html) {
      info.innerHTML = html;
    },
    // open: bar visible; grounded: vehicle stands on the ground; hint: status line.
    setDrop({ open, grounded, hint, vehicle }) {
      dropBar.hidden = !open;
      dropBtn.setAttribute('aria-pressed', String(open));
      dropBtn.classList.toggle('active', open);
      $('[data-act=drop-orbit]').hidden = !grounded;
      if (hint !== undefined) $('[data-out=drop-hint]').textContent = hint;
      if (vehicle !== undefined) $('[data-act=drop-vehicle]').value = vehicle;
    },
    // items: [{ id, name, screen: [x, y] | null }]
    updateLabels(items) {
      labelLayer.hidden = !state.showLabels;
      if (!state.showLabels) return;
      for (const it of items) {
        let el = labelEls.get(it.id);
        if (!el) {
          el = document.createElement('span');
          el.textContent = it.name;
          labelLayer.appendChild(el);
          labelEls.set(it.id, el);
        }
        el.hidden = !it.screen;
        if (it.screen) el.style.transform = `translate(${it.screen[0] + 8}px, ${it.screen[1] - 8}px)`;
      }
    },
  };
}
