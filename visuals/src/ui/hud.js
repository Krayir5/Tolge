// HTML overlay: view buttons, time controls, toggles and body labels. No framework.

// place: { onToggle(open) } — "Yerleştir": the placement panel (ui/placePanel.js fills
// hud.placeRoot) for vehicles and components on the ground.
export function createHud(root, { views, state, onView, onToggleMode, onMission, place }) {
  root.innerHTML = `
    <nav class="views" aria-label="Kamera görünümleri"></nav>
    <div class="controls">
      <button type="button" data-act="mission" title="Görev kurulumu (M)">Görev</button>
      <button type="button" data-act="mode" aria-pressed="false" title="Kamera modu (C)">Serbest uçuş</button>
      <button type="button" data-act="place" aria-pressed="false" title="Araç ve rüzgâr yerleştir (B)">Yerleştir</button>
      <button type="button" data-act="pause" aria-pressed="false">Duraklat</button>
      <label>Zaman <input type="range" min="-3" max="3" step="0.1" value="0" data-act="speed" aria-label="Zaman hızı (log)"></label>
      <output data-out="speed"></output>
      <label><input type="checkbox" data-act="labels"> Etiketler</label>
      <label><input type="checkbox" data-act="orbits"> Yörüngeler</label>
    </div>
    <section class="place" aria-label="Yerleştir" hidden></section>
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
  const placeBtn = $('[data-act=place]'), placeRoot = $('.place');
  placeBtn.addEventListener('click', () => place.onToggle(placeRoot.hidden));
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
    else if (e.code === 'KeyB') place.onToggle(placeRoot.hidden);
    else if (e.key === 'Escape' && !placeRoot.hidden) place.onToggle(false);
  });

  const labelEls = new Map();
  return {
    placeRoot,
    setMode(mode) {
      modeBtn.setAttribute('aria-pressed', String(mode === 'fly'));
      modeBtn.classList.toggle('active', mode === 'fly');
      modeBtn.textContent = mode === 'fly' ? 'Yörünge kamerası' : 'Serbest uçuş';
    },
    setActive(viewId) {
      for (const [id, b] of buttons) b.classList.toggle('active', id === viewId);
    },
    setPaused(paused) {
      state.paused = paused;
      syncPause();
    },
    setInfo(html) {
      info.innerHTML = html;
    },
    setPlaceOpen(open) {
      placeRoot.hidden = !open;
      placeBtn.setAttribute('aria-pressed', String(open));
      placeBtn.classList.toggle('active', open);
    },
    // items: [{ id, name, screen: [x, y] | null }]; labels of nodes no longer listed are removed.
    updateLabels(items) {
      labelLayer.hidden = !state.showLabels;
      if (!state.showLabels) return;
      const seen = new Set();
      for (const it of items) {
        seen.add(it.id);
        let el = labelEls.get(it.id);
        if (!el) {
          el = document.createElement('span');
          labelLayer.appendChild(el);
          labelEls.set(it.id, el);
        }
        if (el.textContent !== it.name) el.textContent = it.name; // placed things rename as they are edited
        el.hidden = !it.screen;
        if (it.screen) el.style.transform = `translate(${it.screen[0] + 8}px, ${it.screen[1] - 8}px)`;
      }
      for (const [id, el] of labelEls) {
        if (seen.has(id)) continue;
        el.remove();
        labelEls.delete(id);
      }
    },
  };
}
