// Spacecraft that stay in orbit after a launch: the satellite and the space-station module.
//
// The physics run ends a few seconds after the payload is released (physics/separation.py keeps a
// live run inside its wall budget). Its "done" message carries the deployed spacecraft
// (visuals/server.py _done_extra → physics/orbiter.py): the handoff state in the pad's
// East/North/Up axes (frozen to the Earth at the handoff time, inertial velocity, like a frame's
// `kep`), its kind, power model and one orbit followed by the physics (eclipses, battery).
// From then on the browser keeps it flying on the scene clock: two-body Kepler propagation
// (scene/trajectory.js propagate, exact and ~10 Newton steps per frame), a closed orbit ring fixed
// in space, the Earth's shadow from the scene's Sun and the battery charged in sunlight and
// drained in eclipse. Low-end friendly: no meshes, a marker and a ribbon per spacecraft. J2 drift
// and the slow drag decay (lifetime of years at 400 km) are left to the physics summary.
//
// Pure functions (node tests import this file); main.js keeps the list, the scene nodes and the
// panel (ui/orbiterPanel.js). Coordinates: metres in pad ENU axes; the scene's Earth-frame units
// come from an affine pad map { o, ax } (main.js padAffine).

import { propagate, elementsOf, turnWithEarth, MU_EARTH, R_EARTH } from './trajectory.js';

export const ORBITERS_KEY = 'mergen.orbiters';
export const MAX_ORBITERS = 8;
export const KIND_TR = { satellite: 'Uydu', station: 'Uzay istasyonu modülü' };
export const KIND_COLOR = { satellite: [0.55, 0.85, 1], station: [0.75, 1, 0.55] };
const DAY = 86400;

const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const finite3 = (a) => Array.isArray(a) && a.length === 3 && a.every(Number.isFinite);

// pad ENU offset [m] -> Earth-frame scene units
export const mapAffine = (A, e) => [0, 1, 2].map((i) => A.o[i] + A.ax[0][i] * e[0] + A.ax[1][i] * e[1] + A.ax[2][i] * e[2]);

// msg: the done message's `orbiter`; at: { id, day0 (scene day of the handoff), axis (Earth spin
// axis in the pad ENU axes), affine (main.js padAffine) }. null when the state is not usable.
export function createOrbiter(msg, { id, day0, axis, affine, flight = null }) {
  if (!msg || !msg.kep || !finite3(msg.kep.r) || !finite3(msg.kep.v) || !Number.isFinite(day0)) return null;
  const el = elementsOf(msg.kep.r, msg.kep.v, axis, MU_EARTH);
  if (!el.bound || !(el.rp > R_EARTH + 120e3)) return null;            // not in orbit: nothing stays
  const kind = msg.kind === 'station' ? 'station' : 'satellite';
  const spec = msg.spec || {};
  return {
    id, kind, flight,
    name: msg.name || KIND_TR[kind],
    mass: Number(msg.mass) || 0,
    r: msg.kep.r.slice(), v: msg.kep.v.slice(), day0, axis: axis.slice(), affine,
    spec: { arrayW: Number(spec.array_w) || 600, loadW: Number(spec.load_w) || 300, batteryWh: Number(spec.battery_wh) || 1000 },
    orbit: msg.orbit || null,
    lifetimeDays: Number.isFinite(msg.lifetime_days) ? msg.lifetime_days : null,
    soc: 1, socDay: day0,
  };
}

// State at scene day tDays: inertial position/velocity in the handoff's ENU axes, altitude, speed.
export function orbiterAt(o, tDays) {
  const dtS = (tDays - o.day0) * DAY;
  const s = propagate(o.r, o.v, dtS, MU_EARTH);
  const rn = norm(s.r);
  return { dtS, r: s.r, v: s.v, altM: rn - R_EARTH, speed: norm(s.v) };
}

// Earth-frame scene point of the spacecraft at scene day tDays (turned with the Earth since day0).
export function scenePos(o, tDays, st = orbiterAt(o, tDays)) {
  const p = mapAffine(o.affine, [st.r[0], st.r[1], st.r[2] - R_EARTH]);
  return turnWithEarth([p], st.dtS)[0];
}

// The closed orbit (n points, in space), Earth-frame at day0; cached on the orbiter.
export function orbitRing(o, n = 128) {
  if (o._ring && o._ring.length === n + 1) return o._ring;
  const el = elementsOf(o.r, o.v, o.axis, MU_EARTH);
  const pts = [];
  for (let k = 0; k <= n; k++) {
    const p = propagate(o.r, o.v, (el.period * (k % n)) / n, MU_EARTH).r;
    pts.push(mapAffine(o.affine, [p[0], p[1], p[2] - R_EARTH]));
  }
  Object.defineProperty(o, '_ring', { value: pts, writable: true, enumerable: false, configurable: true });
  return pts;
}
// The ring as seen at scene day tDays.
export const sceneRing = (o, tDays) => turnWithEarth(orbitRing(o), (tDays - o.day0) * DAY);

export function elementsNow(o) {
  const el = elementsOf(o.r, o.v, o.axis, MU_EARTH);
  return { periodS: el.period, perigeeKm: (el.rp - R_EARTH) / 1000, apogeeKm: (el.ra - R_EARTH) / 1000, e: el.e };
}

// Battery between socDay and tDays. lit: 0..1 in sunlight now. A long step (fast-forward) uses the
// physics' orbit-average sunlit fraction instead of the instantaneous light.
export function stepPower(o, tDays, lit) {
  const dt = (tDays - o.socDay) * DAY;
  o.socDay = tDays;
  if (!(dt > 0)) return o.soc;
  const per = elementsNow(o).periodS;
  const frac = dt > per / 20 && o.orbit && Number.isFinite(o.orbit.sunlit_fraction) ? o.orbit.sunlit_fraction : lit;
  const p = frac * o.spec.arrayW - o.spec.loadW;
  o.soc = Math.min(1, Math.max(0, o.soc + (p * dt) / (o.spec.batteryWh * 3600)));
  return o.soc;
}

// Past its physics lifetime the drag has brought it down: it no longer stays.
export const reentered = (o, tDays) => o.lifetimeDays != null && tDays - o.day0 > o.lifetimeDays;

// Persisted list (localStorage): plain numbers only, the ring is rebuilt.
export function saveOrbiters(list) {
  return JSON.stringify(list.slice(-MAX_ORBITERS).map(({ _ring, ...o }) => o));
}
export function loadOrbiters(text) {
  let raw;
  try { raw = JSON.parse(text || '[]'); } catch { return []; }
  if (!Array.isArray(raw)) return [];
  return raw.filter((o) => o && typeof o.id === 'string' && finite3(o.r) && finite3(o.v) && finite3(o.axis)
    && Number.isFinite(o.day0) && o.affine && finite3(o.affine.o) && Array.isArray(o.affine.ax)
    && o.affine.ax.length === 3 && o.affine.ax.every(finite3) && o.spec).slice(-MAX_ORBITERS)
    .map((o) => ({ ...o, soc: Number.isFinite(o.soc) ? o.soc : 1, socDay: Number.isFinite(o.socDay) ? o.socDay : o.day0 }));
}

// One line per orbiter for the panel, and the info card's HTML.
export function orbiterSummary(o, tDays, lit) {
  const st = orbiterAt(o, tDays), el = elementsNow(o);
  return { altKm: st.altM / 1000, speedKms: st.speed / 1000, periodMin: el.periodS / 60, perigeeKm: el.perigeeKm,
    apogeeKm: el.apogeeKm, lit: lit >= 0.5, soc: o.soc, ageS: st.dtS, ok: [st.altM, st.speed].every(Number.isFinite) };
}
