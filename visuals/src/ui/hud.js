// HTML overlay: one tool bar on top (view, mission, design, placement, camera mode), a small
// time bar at the bottom (pause, speed, layers), the info card and body labels. No framework.

// place: { onToggle(open) } — "Yerleştir": the placement panel (ui/placePanel.js fills
// hud.placeRoot) for vehicles and components on the ground. onDesign(): open/close the design
// panel (its state shows as body.design-open). hud.flightRoot: for ui/flightPanel.js.
export function createHud(root, { views, state, onView, onToggleMode, onMission, onDesign, place }) {
  root.innerHTML = `
    <div class="stack">
    <div class="bar top" role="toolbar" aria-label="Sahne">
      <label class="view">Görünüm <select data-act="view" aria-label="Kamera görünümü (1–0)"></select></label>
      <button type="button" data-act="mission" title="Görev kurulumu (M)">Görev</button>
      <button type="button" data-act="design" title="Araç tasarımı (T)">Tasarım</button>
      <button type="button" data-act="place" aria-pressed="false" title="Araç ve rüzgâr yerleştir, fizikle uçur (B)">Yerleştir</button>
      <button type="button" data-act="mode" aria-pressed="false" title="Kamera modu (C)">Serbest uçuş</button>
    </div>
    <div class="info" aria-live="polite"></div>
    </div>
    <div class="bar time" role="toolbar" aria-label="Zaman">
      <button type="button" data-act="pause" class="icon" aria-pressed="false"></button>
      <input type="range" min="-3" max="3" step="0.1" value="0" data-act="speed" aria-label="Zaman hızı (log)">
      <output data-out="speed"></output>
      <details class="layers"><summary>Katmanlar</summary>
        <label><input type="checkbox" data-act="labels"> Etiketler <kbd>L</kbd></label>
        <label><input type="checkbox" data-act="orbits"> Yörüngeler ve uçuş izleri <kbd>O</kbd></label>
        <label><input type="checkbox" data-act="atmo"> Atmosfer katmanları <kbd>K</kbd></label>
        <label><input type="checkbox" data-act="contours"> Eş yükselti çizgileri</label>
      </details>
    </div>
    <section class="place" aria-label="Yerleştir" hidden></section>
    <section class="flight" aria-label="Fizik uçuşu" hidden></section>
    <div class="labels" aria-hidden="true"></div>`;
  const $ = (sel) => root.querySelector(sel);
  const viewSel = $('[data-act=view]');
  viewSel.innerHTML = views.map((v, i) => `<option value="${v.id}">${(i + 1) % 10} · ${v.label}</option>`).join('');
  viewSel.addEventListener('change', () => {
    onView(viewSel.value);
    viewSel.blur(); // number keys go back to switching views
  });
  const pause = $('[data-act=pause]');
  const modeBtn = $('[data-act=mode]');
  modeBtn.addEventListener('click', () => onToggleMode());
  $('[data-act=mission]').addEventListener('click', () => onMission());
  $('[data-act=design]').addEventListener('click', () => onDesign());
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
  const atmoBox = $('[data-act=atmo]');
  atmoBox.checked = state.showAtmoLayers;
  atmoBox.addEventListener('change', () => (state.showAtmoLayers = atmoBox.checked));
  const contourBox = $('[data-act=contours]');
  contourBox.checked = state.showContours !== false;
  contourBox.addEventListener('change', () => (state.showContours = contourBox.checked));

  const baseSpeed = state.timeScale;
  const syncSpeed = () => {
    state.timeScale = baseSpeed * 10 ** Number(speed.value);
    speedOut.textContent = `${state.timeScale.toPrecision(2)} gün/s`;
  };
  const syncPause = () => {
    pause.textContent = state.paused ? '▶' : '❚❚';
    pause.setAttribute('aria-label', state.paused ? 'Devam (boşluk)' : 'Duraklat (boşluk)');
    pause.title = pause.getAttribute('aria-label');
    pause.setAttribute('aria-pressed', String(state.paused));
  };
  syncSpeed();
  syncPause();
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
    else if (e.code === 'KeyK') atmoBox.click();
    else if (e.code === 'KeyC') onToggleMode();
    else if (e.code === 'KeyM') onMission();
    else if (e.code === 'KeyB') place.onToggle(placeRoot.hidden);
    else if (e.key === 'Escape' && !placeRoot.hidden) place.onToggle(false);
  });

  const labelEls = new Map();
  return {
    placeRoot,
    flightRoot: $('.flight'),
    setMode(mode) {
      modeBtn.setAttribute('aria-pressed', String(mode === 'fly'));
      modeBtn.classList.toggle('active', mode === 'fly');
      modeBtn.textContent = mode === 'fly' ? 'Yörünge kamerası' : 'Serbest uçuş';
    },
    setActive(viewId) {
      if (views.some((v) => v.id === viewId)) viewSel.value = viewId;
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
