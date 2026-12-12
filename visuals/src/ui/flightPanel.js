// "Fizik uçuşu" panel: flies the selected placed vehicle with the physics engine
// (visuals/server.py, bridge/flightLink.js) and shows it: big readouts, a compass with the
// direction of travel, the nose and the wind, live disturbances (bird, debris, part loss; any
// part, with their parameters), the event log and the diagnosis. The 3D effects come from
// scene/flightFx.js (one state per flight, drawn by renderer._drawFx).
//
// deps: {
//   target(): { id, name, design, analysis } | null   the vehicle to show (selected, or flying)
//   placement(id): placement | undefined, nodeOf(id): scene node | undefined
//   siteWeather(placement): { weather, lines, place, continent, placed } — the launch site's
//                           climate (scene/climate.js) with the placed winds over the pad
//   onStart(id), onReset(id)                            focus / redraw around a flight
//   setLostFins(id, Set)                                rebuild the mesh without fins that came off
//   setWreck(id, damage, lostFins)                      after touchdown: draw the wreck (design/rocketMesh.js)
//   onVisual(id, visual) -> { design, analysis } | null the flown engine design's own model
//   lowPower: boolean
// }

import { createFlightLink } from '../bridge/flightLink.js';
import { createFlightFx, fxFrame, fxEvent, fxPose, heading, setWreck, vehicleGeom } from '../scene/flightFx.js';
import { assessDamage, damageColor, fuelLeftIn } from '../scene/damage.js';
import { layerAt, airAt } from '../scene/atmosphereLayers.js';

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const tr = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { maximumFractionDigits: d, minimumFractionDigits: d }) : '–');

// Turkish names for the engine's preset designs and weathers (others keep the file's label).
export const DESIGN_NAMES = {
  sounding_rocket: 'Sonda roketi (2,9 t)', crewed_hop: 'İnsanlı roket (2 yolcu)', high_school_rocket: 'Lise roketi (3,2 kg)',
  university_rocket: 'Üniversite roketi (25 kg)', sounding_rocket_heavy_payload: 'Sonda roketi + ağır yük',
  liquid_sounding_rocket: 'Sıvı yakıtlı sonda roketi (LOX/RP-1)', university_rocket_apcp: 'Üniversite roketi, APCP yakıt modeli',
};
const WEATHER_NAMES = {
  calm: 'Sakin, açık', cold_dense_day: 'Soğuk, yoğun hava', crosswind: 'Kuvvetli yan rüzgâr', hot_day: 'Sıcak, ince hava',
  icing: 'Buzlanma bulutu', moderate_crosswind: 'Orta yan rüzgâr', storm_gusts: 'Fırtına: hamle, yağmur',
  wind_shear: 'Jet akımı + rüzgâr kesmesi', desert_dust_wind: 'Çöl: sıcak, hamleli', freezing_drizzle: 'Donan çisenti',
  gust_front_downburst: 'Ani hava çöküşü', sea_breeze_afternoon: 'Deniz meltemi', winter_jet_core: 'Kış jet akımı',
};
const SEVERITY = { ok: 'iyi', injury: 'yaralanma', fatal: 'ölümcül' };
const ON_SCREEN_S = 90; // a flight plays at least 4x real time, its design mission time in ~90 s

// Live disturbances: physics/scenario.py EVENT_TYPES and their fields.
// field: [key, label, unit, min, max, step, default, factor to SI]
const EVENTS = {
  bird: { label: 'Kuş çarpması', fins: false, fields: [['mass', 'Kuş kütlesi', 'kg', 0.1, 6, 0.1, 1.8]] },
  debris: { label: 'Enkaz çarpması', fins: false, fields: [['mass', 'Parça kütlesi', 'g', 1, 500, 1, 5, 0.001],
    ['speed', 'Bağıl hız', 'm/s', 100, 8000, 100, 3000], ['angle_deg', 'Sıyırma açısı', '°', 2, 60, 1, 10]] },
  detach: { label: 'Parça kopması', fins: true, fields: [] },
};

// The vehicle type picked on the start screen (startScreen.js) or here, kept across visits.
export const DESIGN_KEY = 'mergen.flightDesign';
function storedDesign() {
  try {
    return localStorage.getItem(DESIGN_KEY) || 'sounding_rocket';
  } catch {
    return 'sounding_rocket';
  }
}

export function createFlightPanel(root, deps) {
  const st = {
    config: null, designs: [], weathers: [], design: storedDesign(), weather: 'scene',
    id: null, fx: null, last: null, events: [], status: '', report: '', landed: '', partAngles: {}, parts: [],
    evType: 'bird', evPart: null, hidden: false, shownId: null,
  };
  const link = createFlightLink({
    frame, event,
    done(d) {
      st.status = `${st.landed || (d.stopped ? 'Durduruldu' : 'Uçuş bitti')}, teşhis hesaplanıyor…`;
      update();
    },
    report(r) {
      st.report = r.text || '';
      st.status = `${st.landed || 'Uçuş bitti'}${r.anomaly ? ': sapma bulundu' : ''}`;
    },
    error(e) {
      st.status = `Hata: ${e.reason}`;
    },
    end: () => render(),
  });
  Promise.all([link.config(), link.designs(), link.weathers()]).then(([c, designs, weathers]) => {
    Object.assign(st, { config: c, designs, weathers });
    if (designs.length && !designs.some((d) => d.name === st.design)) st.design = designs[0].name;
    render();
  });

  // ------------------------------------------------------------ stream handlers
  function frame(f) {
    if (!st.id || st.landed) return; // reset, or down: later frames are dropped
    if (f.t > 1 && f.enu[2] <= 0) {
      // Designs without recovery have no ground contact in physics/ (they fly on below the
      // surface): stop at touchdown. Recovery designs stop there themselves (touchdown event).
      f.enu[2] = 0;
      f.alt = 0;
      const td = st.events.find((e) => e.kind === 'proximity' && e.event === 'touchdown'); // logged before this frame
      st.landed = td ? `Yere indi (${tr(f.t, 1)} s, ${tr(td.speed, 1)} m/s)` : `Yere düştü (${tr(f.t, 1)} s)`;
      if (!td) link.stop();
      st.status = st.landed;
    }
    st.last = f;
    fxFrame(st.fx, f, performance.now() / 1000);
    if (f.parts && f.parts.join() !== st.parts.join()) {
      st.parts = f.parts; // first frame, or a part came off: the target list changes
      render();
    }
    if (st.status === 'Fizik motoru hesaplıyor…') st.status = 'Uçuyor';
  }

  function event(e) {
    st.events.push(e);
    const lost = st.fx ? fxEvent(st.fx, e, performance.now() / 1000) : null;
    if (lost !== null) deps.setLostFins(st.id, st.fx.lostFins);
    if (e.kind === 'proximity' && e.event === 'touchdown' && st.fx && st.vehicle && !st.damage) {
      const now = performance.now() / 1000, pose = fxPose(st.fx, now);
      st.damage = assessDamage({ design: st.vehicle.design, analysis: st.vehicle.analysis, events: st.events,
        nose: pose ? pose.nose : [0, 0, 1], fuelLeft: fuelLeftIn(st.last), finParts: Object.keys(st.partAngles) });
      if (st.damage) {
        setWreck(st.fx, st.damage, now);
        deps.setWreck(st.id, st.damage, st.fx.lostFins.size ? st.fx.lostFins : null);
        render();
        return;
      }
    }
    renderLog();
  }

  // ------------------------------------------------------------ actions
  function windFrom(weather) {
    if (weather && typeof weather === 'object') return weather.wind_from_deg;
    const w = st.weathers.find((x) => x.name === weather), v = w && w.values;
    return v && (v.surface_wind_mps > 0 || v.jet_mps > 0) ? v.wind_from_deg ?? 270 : null;
  }

  function weatherFor(p) {
    return st.weather === 'scene' ? deps.siteWeather(p).weather : st.weather;
  }

  async function launch(t) {
    const p = deps.placement(t.id);
    if (!p) return;
    const weather = weatherFor(p);
    reset();
    const cfg = await link.config(st.design);
    st.partAngles = Object.fromEntries(((cfg && cfg.fins) || []).map((f) => [f.name, Math.atan2(f.z, f.y)]));
    st.id = t.id;
    const v = (cfg && cfg.visual && deps.onVisual(t.id, cfg.visual)) || t;
    st.vehicle = v; // the drawn vehicle: its components carry the damage
    st.fx = createFlightFx(vehicleGeom(v.design, v.analysis), st.partAngles, windFrom(weather));
    st.status = 'Fizik motoru hesaplıyor…';
    st.evPart = null;
    deps.onStart(t.id);
    render();
    const lat = Math.max(-89, Math.min(89, (Math.asin(p.dir[1]) * 180) / Math.PI)); // pad frame undefined at the poles
    try {
      // Fly until it is back on the ground (physics/ground.py ends the run at touchdown, so the
      // damage report has something to report); play at the pace of the design's own mission time.
      const tDesign = Math.min((cfg && cfg.t_end) || 120, (cfg && cfg.max_t_end) || 900), tEnd = (cfg && cfg.max_t_end) || 900;
      await link.start({ design: st.design, params: { launch_lat_deg: lat }, t_end: tEnd, speed: Math.max(4, tDesign / ON_SCREEN_S),
        weather, low_power: deps.lowPower });
    } catch (err) {
      st.status = `Hata: ${err.message}`;
    }
    render();
  }

  // Latitude [deg] of a placement (the tropopause height depends on it).
  function latOf(id) {
    const p = deps.placement(id);
    return p ? (Math.asin(Math.max(-1, Math.min(1, p.dir[1]))) * 180) / Math.PI : 45;
  }

  function reset() {
    if (link.running) link.stop();
    const id = st.id;
    Object.assign(st, { id: null, fx: null, last: null, events: [], status: '', report: '', landed: '', parts: [],
      damage: null, vehicle: null });
    if (id) deps.onReset(id);
  }

  async function trigger() {
    const spec = EVENTS[st.evType], params = {};
    for (const [key, , , min, max, , def, factor] of spec.fields) {
      const el = root.querySelector(`[data-ev="${key}"]`), v = Number(el && el.value);
      params[key] = (Number.isFinite(v) ? Math.min(Math.max(v, min), max) : def) * (factor || 1);
    }
    const part = st.evPart || (targets()[0] || [])[0];
    if (!part) return;
    const r = await link.trigger(st.evType, part, params);
    if (r && r.error) {
      st.status = `Olay eklenemedi: ${r.error}`;
      update();
    }
  }

  // Targets for the chosen event: the fins still on (named by angle) and, except for detach, the nose.
  function targets() {
    const fins = st.parts.filter((n) => n in st.partAngles).map((n) => [n, `Kanatçık ${angleOf(n)}°`]);
    return EVENTS[st.evType].fins ? fins : [...fins, [st.config ? st.config.core : 'core', 'Burun / gövde']];
  }
  const angleOf = (n) => Math.round(((st.partAngles[n] * 180) / Math.PI + 360) % 360);

  // ------------------------------------------------------------ rendering
  const live = () => Boolean(st.id) && link.running;

  function render() {
    const t = deps.target();
    if (t && st.shownId !== t.id) st.hidden = false;
    const show = Boolean(t) && !st.hidden;
    root.hidden = !show;
    if (!show) return;
    st.shownId = t.id;
    if (!st.config) {
      root.innerHTML = `${head(t)}<p class="muted">Fizik motoruyla uçurmak için sayfayı <code>.venv/bin/python visuals/server.py</code> ile aç.</p>`;
      return;
    }
    const mine = st.id === t.id;
    const opt = (items, cur) => items.map(([v, l]) => `<option value="${esc(v)}"${v === cur ? ' selected' : ''}>${esc(l)}</option>`).join('');
    let html = head(t);
    if (!live()) {
      const site = st.weather === 'scene' ? deps.siteWeather(deps.placement(t.id) || { dir: [0, 1, 0] }) : null;
      const note = site ? `<div class="site"><b>${esc(site.place)}</b>${site.continent && site.place !== site.continent.name ? ` · ${esc(site.continent.name)}` : ''}
        <ul>${site.lines.map((l) => `<li>${esc(l)}</li>`).join('')}</ul>
        <small>${site.placed ? 'Yerleştirdiğin rüzgâr iklim rüzgârının yerine geçti.' : 'Kendi rüzgârını çizmek için Yerleştir → Rüzgâr, sonra zeminde sürükle.'}</small></div>` : '';
      html += `<div class="setup">
        <label>Araç <select data-k="design">${opt(st.designs.map((d) => [d.name, DESIGN_NAMES[d.name] || d.label]), st.design)}</select></label>
        <label>Hava <select data-k="weather">${opt([['scene', 'Konuma göre'], ...st.weathers.map((x) => [x.name, WEATHER_NAMES[x.name] || x.label])], st.weather)}</select></label>
        ${note}
        <div class="cmds"><button type="button" class="primary" data-act="launch">${mine && st.fx ? 'Yeniden fırlat' : 'Fırlat'}</button>
        ${mine && st.fx ? '<button type="button" data-act="reset">Rampaya al</button>' : ''}</div></div>`;
    }
    if (mine && st.fx) {
      html += `<p class="status" data-out="status"></p>
        <div class="gauges" data-out="gauges"></div>
        <div class="dir"><svg viewBox="-60 -60 120 120" aria-hidden="true" data-out="compass"></svg><div data-out="dirtext"></div></div>`;
      if (st.damage) html += damageCard(st.damage, st.vehicle);
      if (live()) {
        const spec = EVENTS[st.evType], parts = targets();
        if (!parts.some(([v]) => v === st.evPart)) st.evPart = parts.length ? parts[0][0] : null;
        html += `<div class="events"><h4>Olay ekle</h4>
          <div class="ev-row"><select data-k="evType" aria-label="Olay türü">${opt(Object.entries(EVENTS).map(([k, v]) => [k, v.label]), st.evType)}</select>
          <select data-k="evPart" aria-label="Hedef parça">${parts.length ? opt(parts, st.evPart) : '<option>kanatçık kalmadı</option>'}</select></div>
          ${spec.fields.map(([key, label, unit, min, max, step, def]) => `<label class="ev-field">${esc(label)}
            <span><input type="number" data-ev="${key}" min="${min}" max="${max}" step="${step}" value="${def}"> ${esc(unit)}</span></label>`).join('')}
          <div class="cmds"><button type="button" class="warn" data-act="trigger"${parts.length ? '' : ' disabled'}>Uygula</button>
          <button type="button" data-act="stop">Durdur</button></div></div>`;
      }
      html += '<ol class="log" data-out="log"></ol><p class="report" data-out="report"></p>';
    }
    root.innerHTML = html;
    update();
    renderLog();
  }

  // "Hasar raporu": verdict, impact numbers, a side view coloured by each part's damage, the list.
  function damageCard(d, v) {
    const integrity = 100 * (1 - d.parts.reduce((a, q) => a + q.level, 0) / d.parts.length);
    const rows = d.parts.map((q) => {
      const [r, g, b] = damageColor(q.level);
      return `<li><span class="nm">${esc(q.name)}</span><span class="chip ${q.tone}">${q.state}</span>
        <span class="bar"><i style="width:${Math.round(q.level * 100)}%;background:rgb(${r},${g},${b})"></i></span>
        <small>${esc(q.cause)}${q.fire ? ' 🔥' : ''}</small></li>`;
    }).join('');
    return `<section class="damage ${d.tone}" aria-label="Hasar raporu"><h4>Hasar raporu</h4>
      <p class="verdict">${esc(d.verdict)}</p>
      <p class="muted">Çarpma hızı <b>${tr(d.speed, 1)} m/s</b> · enerji <b>${tr(d.energyKJ, d.energyKJ < 10 ? 1 : 0)} kJ</b> ·
        temas: <b>${d.contactName}</b>${d.lostInFlight ? ` · uçuşta ${d.lostInFlight} parça koptu` : ''} · sağlamlık <b>%${tr(integrity, 0)}</b></p>
      ${damageView(d, v)}
      <ul class="dparts">${rows}</ul></section>`;
  }

  // Side view of the vehicle, nose to the right, each component filled by its damage colour;
  // broken parts dashed and pulled apart, a star where it hit the ground.
  function damageView(d, v) {
    const an = v.analysis, L = an.totals.length, span = Math.max(an.totals.finSpan, an.totals.maxDiameter);
    const W = 300, sc = Math.min((W - 30) / L, 70 / span), H = span * sc + 30, cy = H / 2;
    const X = (x) => 15 + x * sc, Y = (r) => cy - r * sc;
    const shapes = [[], []]; // fins behind, hulls in front
    v.design.components.forEach((c, i) => {
      const q = d.parts[i], p = an.layout[i], [r, g, b] = damageColor(q.level);
      const broken = q.state === 'Parçalandı', dy = broken ? (i % 2 ? 5 : -5) : 0;
      const attr = `fill="rgb(${r},${g},${b})" stroke="#0b0f18" stroke-width="1"${broken ? ' stroke-dasharray="3 2"' : ''} transform="translate(0 ${dy})"`;
      const poly = (pts) => `<polygon points="${pts.map(([x, y]) => `${X(x).toFixed(1)},${y.toFixed(1)}`).join(' ')}" ${attr}><title>${esc(q.name)}: ${q.state}</title></polygon>`;
      const rr = (c.diameter || 0) / 2;
      if (c.type === 'fins') {
        const r0 = p.hostRadius || 0, xb = p.xBase;
        shapes[0].push(poly([[xb, Y(r0)], [xb + c.root, Y(r0)], [xb + (c.tip || 0), Y(r0 + c.span)], [xb, Y(r0 + c.span)]]));
        shapes[0].push(poly([[xb, Y(-r0)], [xb + c.root, Y(-r0)], [xb + (c.tip || 0), Y(-r0 - c.span)], [xb, Y(-r0 - c.span)]]));
      } else if (c.type === 'nose') shapes[1].push(poly([[p.xBase, Y(rr)], [p.xBase + c.length * 0.55, Y(rr * 0.75)], [p.xTop, cy], [p.xBase + c.length * 0.55, Y(-rr * 0.75)], [p.xBase, Y(-rr)]]));
      else if (c.type === 'engine') shapes[1].push(poly([[p.xBase, Y(rr)], [p.xTop, Y(rr * 0.5)], [p.xTop, Y(-rr * 0.5)], [p.xBase, Y(-rr)]]));
      else shapes[1].push(poly([[p.xBase, Y(rr)], [p.xTop, Y(rr)], [p.xTop, Y(-rr)], [p.xBase, Y(-rr)]]));
    });
    const hx = d.contact === 'tail' ? X(0) - 6 : d.contact === 'nose' ? X(L) + 6 : X(L / 2);
    const hy = d.contact === 'side' ? H - 6 : cy;
    const star = [...Array(8)].map((_, k) => {
      const a = (k / 8) * 2 * Math.PI, r1 = k % 2 ? 4 : 8;
      return `<line x1="${hx.toFixed(1)}" y1="${hy.toFixed(1)}" x2="${(hx + r1 * Math.cos(a)).toFixed(1)}" y2="${(hy + r1 * Math.sin(a)).toFixed(1)}"/>`;
    }).join('');
    return `<svg class="dview" viewBox="0 0 ${W} ${H.toFixed(0)}" role="img" aria-label="Parçalara göre hasar">
      ${shapes[0].join('')}${shapes[1].join('')}<g class="hit">${star}</g></svg>
      <p class="legend"><i style="background:rgb(${damageColor(0)})"></i>sağlam <i style="background:rgb(${damageColor(0.5)})"></i>hasarlı
        <i style="background:rgb(${damageColor(1)})"></i>parçalandı · ✶ yere çarptığı yer</p>`;
  }

  function head(t) {
    return `<header><span class="dot${live() ? ' on' : ''}"></span><strong>Fizik uçuşu</strong><span class="who">${esc(st.fx && st.id === t.id ? DESIGN_NAMES[st.design] || st.design : t.name)}</span>
      <button type="button" class="close" data-act="hide" aria-label="Paneli kapat">×</button></header>`;
  }

  // Readouts, status, compass: text updates at most 10/s (frames arrive faster), structure stays.
  let lastUpdate = 0;
  function update(force = true) {
    const now = performance.now();
    if (!force && now - lastUpdate < 100) return;
    lastUpdate = now;
    const out = (k) => root.querySelector(`[data-out="${k}"]`);
    if (out('status')) out('status').textContent = st.status;
    if (out('report')) out('report').textContent = st.report ? st.report.split('\n')[0] : '';
    const f = st.last, fx = st.fx;
    if (!f || !fx || !out('gauges')) return;
    const alt = f.alt >= 1000 ? `${tr(f.alt / 1000, 2)} <small>km</small>` : `${tr(f.alt, 0)} <small>m</small>`;
    const cell = (label, value, cls = '') => `<div class="${cls}"><span>${label}</span><b>${value}</b></div>`;
    const c = f.crew;
    out('gauges').innerHTML = cell('Zaman', `${tr(f.t, 1)} <small>s</small>`) + cell('İrtifa', alt) +
      cell('Hız', `${tr(f.speed, 0)} <small>m/s</small>`) +
      cell('İtki', `${tr(f.thrust_kn, 1)} <small>kN</small>`, f.thrust_kn > 0 ? 'hot' : '') +
      cell('Kütle', `${tr(f.mass, f.mass < 100 ? 1 : 0)} <small>kg</small>`) +
      cell('Hücum açısı', `${tr(f.aoa_deg, 1)}°`, f.aoa_deg > 15 ? 'bad' : '') +
      cell('Katman', layerAt(f.alt, latOf(st.id)).name) + cell('Dış hava', `${tr(airAt(f.alt).T - 273.15, 0)} <small>°C</small>`) +
      (f.wind != null ? cell('Rüzgâr', `${tr(f.wind, 1)} <small>m/s</small>`) : '') +
      (c ? cell('Yolcu yükü', `${tr(c.g, 1)} <small>g</small>`, c.worst !== 'ok' ? 'bad' : '') +
        cell('Paraşüt', c.chute > 0 ? 'açık' : 'kapalı', c.chute > 0 ? 'ok' : '') : '');
    // Direction: travel (velocity), nose and wind on a compass, north up.
    const pose = fxPose(fx, now / 1000) || { nose: f.axes_enu[0] };
    const v = fx.vel, hv = Math.hypot(v[0], v[1]), go = heading(v), nose = heading(pose.nose);
    const climb = (Math.atan2(v[2], hv) * 180) / Math.PI, windDeg = fx.windFromDeg;
    const P = (deg, r) => [Math.sin((deg * Math.PI) / 180) * r, -Math.cos((deg * Math.PI) / 180) * r];
    const arrow = (deg, r0, r1, cls) => {
      const [x0, y0] = P(deg, r0), [x1, y1] = P(deg, r1), [ax, ay] = P(deg + 150, 9), [bx, by] = P(deg - 150, 9);
      return `<g class="${cls}"><line x1="${x0}" y1="${y0}" x2="${x1}" y2="${y1}"/><polygon points="${x1},${y1} ${x1 + ax},${y1 + ay} ${x1 + bx},${y1 + by}"/></g>`;
    };
    out('compass').innerHTML = '<circle r="52" class="rim"/>' +
      Array.from({ length: 16 }, (_, k) => {
        const [x0, y0] = P(k * 22.5, k % 4 ? 48 : 44), [x1, y1] = P(k * 22.5, 52);
        return `<line class="tick" x1="${x0}" y1="${y0}" x2="${x1}" y2="${y1}"/>`;
      }).join('') +
      [['K', 0], ['D', 90], ['G', 180], ['B', 270]].map(([l, d]) => {
        const [x, y] = P(d, 36);
        return `<text x="${x}" y="${y + 4}"${l === 'K' ? ' class="north"' : ''}>${l}</text>`;
      }).join('') +
      // Wind drawn as blowing across the dial toward where it goes.
      (windDeg !== null && fx.wind > 0.3 ? arrow((windDeg + 180) % 360, -40, 40, 'wind') : '') +
      (Math.hypot(pose.nose[0], pose.nose[1]) > 0.02 ? arrow(nose.deg, 0, 30, 'nose') : '<circle r="4" class="nose-up"/>') +
      (hv > 0.5 ? arrow(go.deg, 0, 46, 'go') : '');
    out('dirtext').innerHTML =
      `<p><i class="go"></i>Gidiş <b>${hv > 0.5 ? `${Math.round(go.deg)}° ${go.point}` : 'dikey'}</b><br><small>${climb >= 0 ? 'tırmanış' : 'iniş'} ${tr(Math.abs(climb), 0)}°</small></p>` +
      `<p><i class="nose"></i>Burun <b>${Math.round(nose.deg)}° ${nose.point}</b><br><small>ufka ${tr(f.elev_deg, 0)}°</small></p>` +
      (windDeg !== null ? `<p><i class="wind"></i>Rüzgâr <b>${Math.round(windDeg)}°'den</b></p>` : '') +
      `<p class="muted">Rampadan ${tr(Math.hypot(f.enu[0], f.enu[1]), 0)} m, ${heading([f.enu[0], f.enu[1], 0]).point} yönünde</p>`;
  }

  function eventText(e) {
    switch (e.kind) {
      case 'impact': return [/bird/.test(e.label) ? 'Kuş çarpması' : 'Enkaz çarpması', `${partName(e.part)}${e.fractured ? ', kırıldı' : ''}`, 'bad'];
      case 'detach': return ['Parça koptu', partName(e.part), 'bad'];
      case 'aero_overload': return ['Aşırı yükle koptu', partName(e.part), 'bad'];
      case 'rail_exit': return ['Rampadan çıkış', `${tr(e.speed, 1)} m/s, rüzgâr ${tr(e.wind_mps, 1)} m/s, hücum ${tr(e.aoa_deg, 0)}°`, ''];
      case 'crew': return [`Yolcu: ${SEVERITY[e.severity] || e.severity}`, `${e.passenger} (${e.cause})`, e.severity === 'ok' ? '' : 'bad'];
      case 'recovery': return ['Paraşüt açıldı', `${e.stage}, ${tr(e.alt / 1000, 2)} km`, 'ok'];
      case 'icing': return ['Buzlanma', `${tr(e.ice_kg, 2)} kg buz`, ''];
      case 'proximity':
        if (e.event === 'touchdown') {
          return e.outcome === 'crash' ? ['Yere çakıldı', `${tr(e.speed, 1)} m/s`, 'bad']
            : e.outcome === 'hard landing' ? ['Sert iniş', `${tr(e.speed, 1)} m/s`, 'bad'] : ['Yere indi', `${tr(e.speed, 1)} m/s`, 'ok'];
        }
        return e.event === 'collision' ? ['Çarpışma', e.hazard || '', 'bad'] : ['Yakın geçiş', e.hazard || '', ''];
      default: return [e.label || e.kind, '', ''];
    }
  }
  const partName = (n) => (!n ? '' : n in st.partAngles ? `kanatçık ${angleOf(n)}°` : 'burun / gövde');
  function renderLog() {
    const log = root.querySelector('[data-out="log"]');
    if (!log) return;
    log.innerHTML = st.events.slice(-6).reverse().map((e) => {
      const [title, detail, cls] = eventText(e);
      return `<li class="${cls}"><span>${tr(e.t, 1)} s</span><b>${esc(title)}</b> ${esc(detail)}</li>`;
    }).join('');
  }

  // ------------------------------------------------------------ input
  root.addEventListener('change', (e) => {
    const k = e.target.dataset && e.target.dataset.k;
    if (!k) return;
    st[k] = e.target.value;
    if (k === 'design') saveDesign(st.design);
    render();
  });
  root.addEventListener('click', (e) => {
    const b = e.target.closest('button[data-act]');
    if (!b) return;
    const t = deps.target(), act = b.dataset.act;
    if (act === 'launch' && t) launch(t);
    else if (act === 'reset') {
      reset();
      render();
    } else if (act === 'stop') link.stop();
    else if (act === 'trigger') trigger();
    else if (act === 'hide') {
      st.hidden = true;
      render();
    }
  });

  function saveDesign(name) {
    try {
      localStorage.setItem(DESIGN_KEY, name);
    } catch { /* private mode: keep it for this visit only */ }
  }

  return {
    render,
    // Fly the current target (the selected vehicle) now. false: nothing flyable selected.
    launchTarget() {
      const t = deps.target();
      if (!t || !st.config) return false;
      st.hidden = false;
      launch(t);
      return true;
    },
    designName: () => DESIGN_NAMES[st.design] || st.design,
    // Vehicle type chosen elsewhere (start screen).
    setDesign(name) {
      st.design = name;
      saveDesign(name);
      render();
    },
    show() {
      st.hidden = false;
      render();
    },
    // Each animation frame: the flying vehicle's pose (eased between frames) with its effects.
    tick(nowS) {
      if (!st.id || !st.fx) return;
      const node = deps.nodeOf(st.id), pose = fxPose(st.fx, nowS);
      if (node && node.cfg.ground && pose) node.cfg.ground.flight = { ...pose, fx: st.fx };
      update(false);
    },
    // ground.flight for a placement's node (kept when the scene nodes are rebuilt), or null.
    groundFlight(id) {
      if (id !== st.id || !st.fx) return null;
      const pose = fxPose(st.fx, performance.now() / 1000);
      return pose ? { ...pose, fx: st.fx } : null;
    },
    lostFins: (id) => (id === st.id && st.fx && st.fx.lostFins.size ? st.fx.lostFins : null),
    flyingId: () => st.id,
    resetIf(id) {
      if (st.id === id) {
        reset();
        render();
      }
    },
  };
}
