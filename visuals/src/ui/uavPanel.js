// Compact UAV / drone cockpit: telemetry, mode and takeoff / land buttons, two on-screen sticks
// (left: throttle ↕ and yaw ↔, right: pitch ↕ and roll ↔) for touch and mouse, a bird-strike
// button and the end button. Keyboard (main.js): W/S, A/D, arrows, T takeoff, G land, V mode.
//
// createUavPanel(root, { onSticks(s), onMode(m), onCommand(cmd), onBird(), onEnd() })
//   -> { show(), hide(), update(frame), setStatus(text), pad (the sticks' current values) }

import { MODE_TR, MODES } from '../scene/uav.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const num = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { maximumFractionDigits: d, minimumFractionDigits: d }) : '–');
const COMPASS = ['K', 'KD', 'D', 'GD', 'G', 'GB', 'B', 'KB'];
export const compass = (deg) => COMPASS[Math.round((((deg % 360) + 360) % 360) / 45) % 8];

export function createUavPanel(root, { onSticks, onMode, onCommand, onBird, onEnd }) {
  const pad = { throttle: 0, yaw: 0, pitch: 0, roll: 0 };
  root.innerHTML = `
    <header><b>İHA</b><span data-out="name"></span><button type="button" class="end" data-act="end" title="Oturumu bitir">Bitir ✕</button></header>
    <div class="uav-tele" data-out="tele"></div>
    <div class="uav-modes" role="group" aria-label="Uçuş modu">${MODES.map((m) => `<button type="button" data-mode="${m}" aria-pressed="false">${esc(MODE_TR[m])}</button>`).join('')}</div>
    <div class="uav-cmds">
      <button type="button" data-cmd="takeoff" title="Kalk ve 15 m'de bekle (T)">Kalkış ⬆</button>
      <button type="button" data-cmd="land" title="Olduğun yere in (G)">İniş ⬇</button>
      <button type="button" data-act="bird" title="Alçak irtifada kuş çarpması">Kuş 🐦</button>
    </div>
    <div class="uav-sticks">
      <div class="stick" data-stick="left" title="Gaz ↕ (W/S) · dönüş ↔ (A/D)"><i></i><small>gaz · dönüş</small></div>
      <div class="stick" data-stick="right" title="İleri/geri ↕ (oklar) · yana ↔"><i></i><small>ileri · yana</small></div>
    </div>
    <p class="uav-keys">W/S gaz · A/D dönüş · oklar yön · T kalkış · G iniş · V mod · Shift tam</p>
    <p class="uav-status" data-out="status" aria-live="polite"></p>
    <div class="flog uav-log" data-out="log" role="log" aria-label="İHA günlüğü"></div>`;
  const $ = (k) => root.querySelector(`[data-out=${k}]`);
  root.addEventListener('click', (ev) => {
    const b = ev.target.closest('button');
    if (!b) return;
    if (b.dataset.mode) onMode(b.dataset.mode);
    else if (b.dataset.cmd) onCommand(b.dataset.cmd);
    else if (b.dataset.act === 'bird') onBird();
    else if (b.dataset.act === 'end') onEnd();
  });
  // on-screen sticks: drag inside the circle, spring back to centre on release
  for (const el of root.querySelectorAll('.stick')) {
    const knob = el.querySelector('i');
    const [vAxis, hAxis] = el.dataset.stick === 'left' ? ['throttle', 'yaw'] : ['pitch', 'roll'];
    let id = null;
    const move = (ev) => {
      const r = el.getBoundingClientRect();
      const x = Math.max(-1, Math.min(1, ((ev.clientX - r.left) / r.width) * 2 - 1));
      const y = Math.max(-1, Math.min(1, -(((ev.clientY - r.top) / r.height) * 2 - 1)));
      pad[hAxis] = Math.round(x * 100) / 100;
      pad[vAxis] = Math.round(y * 100) / 100;
      knob.style.transform = `translate(${x * 40}%, ${-y * 40}%)`;
      onSticks(pad);
    };
    el.addEventListener('pointerdown', (ev) => { id = ev.pointerId; el.setPointerCapture(id); move(ev); });
    el.addEventListener('pointermove', (ev) => { if (ev.pointerId === id) move(ev); });
    const up = (ev) => {
      if (ev.pointerId !== id) return;
      id = null;
      pad[hAxis] = pad[vAxis] = 0;
      knob.style.transform = '';
      onSticks(pad);
    };
    el.addEventListener('pointerup', up);
    el.addEventListener('pointercancel', up);
  }
  let teleKey = '';
  return {
    pad,
    show() { root.hidden = false; },
    hide() { root.hidden = true; },
    setName(n) { $('name').textContent = n || ''; },
    setStatus(t) { if ($('status').textContent !== (t || '')) $('status').textContent = t || ''; },
    setLog(html) {
      $('log').innerHTML = html;
      const ol = $('log').querySelector('.flog-lines');
      if (ol) ol.scrollTop = ol.scrollHeight;
    },
    update(f) {
      if (!f) return;
      for (const b of root.querySelectorAll('[data-mode]')) b.setAttribute('aria-pressed', String(b.dataset.mode === f.mode));
      const bt = f.battery || {}, env = f.env || {}, a = f.att || {};
      const soc = Math.round((bt.soc || 0) * 100);
      const vz = f.vel ? f.vel[2] : 0, gs = f.vel ? Math.hypot(f.vel[0], f.vel[1]) : 0;
      const html = `<span><small>İrtifa</small><b>${num(f.alt, 1)} m</b></span>
        <span><small>Dikey</small><b>${num(vz, 1)} m/s</b></span>
        <span><small>Yer hızı</small><b>${num(gs, 1)} m/s</b></span>
        <span><small>Yön</small><b>${num(a.heading)}° ${compass(a.heading || 0)}</b></span>
        <span class="${soc < 15 ? 'bad' : soc < 30 ? 'warn' : ''}"><small>Batarya</small><b>%${soc}${f.armed ? ` · ${num(Math.min(bt.minutes_left, 999))} dk` : ''}</b></span>
        <span><small>Rüzgâr</small><b>${num(env.wind_mps, 1)} m/s</b></span>
        <span><small>Hava</small><b>${num(env.temp_c)} °C${env.rain_mmh > 0 ? ` · ${num(env.rain_mmh)} mm/sa` : ''}</b></span>
        <span><small>Motor</small><b>${f.armed ? `${num(f.motor_temp_c)} °C` : 'durdu'}</b></span>`;
      if (html !== teleKey) { teleKey = html; $('tele').innerHTML = html; }
      root.classList.toggle('crashed', f.terminal === 'crash');
    },
  };
}
