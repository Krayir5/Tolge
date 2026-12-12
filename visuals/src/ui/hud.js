// HTML overlay: one tool bar on top (view, mission, workshop, placement, camera mode), a small
// time bar at the bottom (pause, speed, layers), the info card and body labels. No framework.

// place: { onToggle(open) } — "Yerleştir": the placement panel (ui/placePanel.js fills
// hud.placeRoot) for vehicles and components on the ground. The vehicle is built only in the
// "Üretim" workshop (onWorkshop, U). hud.flightRoot: for ui/flightPanel.js.
// Sims-style time control: ❚❚/▶ and 1× 2× 3× ⏩. onPause() / onRate(rate) (rate 1, 2, 3 or 'auto')
// and isPaused() come from main.js: during a flight they drive the physics clock (pause holds
// everything at t_sim), otherwise the scene clock. The log slider sets the scene's day speed.
export function createHud(root, { views, state, onView, onToggleMode, onMission, onWorkshop, onUav, place, onPause, onRate, onSpeedSlider, isPaused }) {
  root.innerHTML = `
    <div class="stack">
    <div class="bar top" role="toolbar" aria-label="Sahne">
      <label class="view">Görünüm <select data-act="view" aria-label="Kamera görünümü (1–0)"></select></label>
      <button type="button" data-act="mission" title="Görev kurulumu (M)">Görev</button>
      <button type="button" data-act="workshop" title="Üretim: aracı parça parça boyutlandırarak kur (U)">Üretim</button>
      <button type="button" data-act="place" aria-pressed="false" title="Araç ve rüzgâr yerleştir, fizikle uçur (B)">Yerleştir</button>
      <button type="button" data-act="uav" title="İHA / drone: ana üsteki İHA pistinden kumandayla uçur (tasarım: Üretim → İHA)">İHA 🚁</button>
      <button type="button" data-act="mode" aria-pressed="false" title="Kamera modu (C)">Serbest uçuş</button>
    </div>
    <div class="info" aria-live="polite"></div>
    </div>
    <div class="bar time" role="toolbar" aria-label="Zaman">
      <button type="button" data-act="pause" class="icon" aria-pressed="false"></button>
      <span class="rates" role="group" aria-label="Benzetim hızı">
        <button type="button" data-rate="1" title="Gerçek zaman (1×)">1×</button>
        <button type="button" data-rate="2" title="İki kat (2×)">2×</button>
        <button type="button" data-rate="3" title="Üç kat (3×)">3×</button>
        <button type="button" data-rate="auto" title="Hızlı: uçuşu ~90 saniyede oynatır">⏩</button>
      </span>
      <input type="range" min="-3" max="3" step="0.1" value="0" data-act="speed" aria-label="Zaman hızı (log)">
      <output data-out="speed"></output>
      <details class="layers"><summary>Katmanlar</summary>
        <label><input type="checkbox" data-act="labels"> Etiketler <kbd>L</kbd></label>
        <label><input type="checkbox" data-act="orbits"> Yörüngeler ve uçuş izleri <kbd>O</kbd></label>
        <label><input type="checkbox" data-act="atmo"> Atmosfer katmanları <kbd>K</kbd></label>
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
  $('[data-act=workshop]').addEventListener('click', () => onWorkshop());
  $('[data-act=uav]').addEventListener('click', (e) => { e.currentTarget.blur(); if (onUav) onUav(); });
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

  const baseSpeed = state.timeScale;
  const syncSpeed = () => {
    state.timeScale = baseSpeed * 10 ** Number(speed.value);
    // 1×/2×/3× run real time; the slider's days per second is the ⏩ rate
    speedOut.textContent = state.simRate === 'auto' ? `${state.timeScale.toPrecision(2)} gün/s` : `${state.simRate}× gerçek zaman`;
    speed.classList.toggle('idle', state.simRate !== 'auto');
  };
  const paused = () => (isPaused ? isPaused() : state.paused);
  const syncPause = () => {
    const p = paused();
    pause.textContent = p ? '▶' : '❚❚';
    pause.setAttribute('aria-label', p ? 'Devam (boşluk)' : 'Duraklat (boşluk)');
    pause.title = pause.getAttribute('aria-label');
    pause.setAttribute('aria-pressed', String(p));
    pause.classList.toggle('active', p);
  };
  const togglePause = () => {
    if (onPause) onPause();
    else state.paused = !state.paused;
    syncPause();
  };
  const rateBtns = [...root.querySelectorAll('[data-rate]')];
  const syncRate = () => {
    for (const b of rateBtns) {
      const on = String(state.simRate) === b.dataset.rate;
      b.classList.toggle('active', on);
      b.setAttribute('aria-pressed', String(on));
    }
    syncSpeed();
  };
  for (const b of rateBtns) {
    b.addEventListener('click', () => {
      const r = b.dataset.rate === 'auto' ? 'auto' : Number(b.dataset.rate);
      if (onRate) onRate(r);
      else state.simRate = r;
      syncRate();
      syncPause();
    });
  }
  syncSpeed();
  syncPause();
  syncRate();
  pause.addEventListener('click', togglePause);
  speed.addEventListener('input', () => {
    if (onSpeedSlider) onSpeedSlider();
    syncSpeed();
    syncRate();
  });
  labelsBox.addEventListener('change', () => (state.showLabels = labelsBox.checked));
  orbitsBox.addEventListener('change', () => (state.showOrbits = orbitsBox.checked));

  window.addEventListener('keydown', (e) => {
    // Typing in a form field (design panel, sliders) must not switch views or modes.
    if (e.target instanceof HTMLElement && e.target.closest('input, select, textarea')) return;
    const n = e.key === '0' ? 10 : Number(e.key);
    if (n >= 1 && n <= views.length) onView(views[n - 1].id);
    else if (e.key === ' ') {
      e.preventDefault();
      togglePause();
    } else if (e.key === 'l' || e.key === 'L') labelsBox.click();
    else if (e.key === 'o' || e.key === 'O') orbitsBox.click();
    else if (e.code === 'KeyK') atmoBox.click();
    else if (e.code === 'KeyC') onToggleMode();
    else if (e.code === 'KeyM') onMission();
    else if (e.code === 'KeyU') onWorkshop();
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
    refreshTime() {          // the flight's clock changed (pause, speed, launch, end)
      syncPause();
      syncRate();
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
