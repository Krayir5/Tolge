// Free-fall prediction for the flown vehicle: osculating orbit elements and the path it will
// follow if the engine stays off (two-body Kepler, no drag, no J2), from one telemetry state.
//
// Coordinates: metres, Earth-centred, axes frozen to the Earth at the frame's time (the pad's
// East/North/Up axes, visuals/server.py kepler_state); velocity is inertial. `axis` is Earth's
// spin axis in those axes ([0, cos lat, sin lat] for a pad at latitude lat).
//
// Two views of the same prediction:
//   inertial: the orbit itself (a closed ellipse for an orbit), what an orbit line shows;
//   fixed:    where the vehicle will be over the turning Earth, for the ground track and the
//             impact point of a suborbital hop.
// Universal-variable propagation (Curtis, Orbital Mechanics, alg. 3.3/3.4): exact for ellipses,
// parabolas and hyperbolas alike, ~10 Newton steps per point.

export const MU_EARTH = 3.986004418e14;
export const OMEGA_EARTH = 7.2921159e-5;
export const R_EARTH = 6378137; // physics/constants.py: the physics Earth (the scene draws 6371 km)

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const lin = (a, ka, b, kb) => [a[0] * ka + b[0] * kb, a[1] * ka + b[1] * kb, a[2] * ka + b[2] * kb];

// Osculating elements: a [m], e, rp/ra [m from the centre] (ra Infinity when unbound), inclination
// [deg] to the equator, period [s] (Infinity when unbound), h and the eccentricity vector.
export function elementsOf(r, v, axis, mu = MU_EARTH) {
  const rn = norm(r), h = cross(r, v), hn = norm(h);
  const energy = dot(v, v) / 2 - mu / rn;
  const ev = lin(cross(v, h), 1 / mu, r, -1 / rn);
  const e = norm(ev);
  const a = Math.abs(energy) < 1e-9 ? Infinity : -mu / (2 * energy);
  const rp = hn * hn / (mu * (1 + e));
  const bound = e < 1 && energy < 0;
  const ra = bound ? a * (1 + e) : Infinity;
  const inc = hn > 0 ? (Math.acos(Math.max(-1, Math.min(1, dot(h, axis) / hn))) * 180) / Math.PI : 0;
  return { a, e, rp, ra, inc, h, ev, bound, period: bound ? 2 * Math.PI * Math.sqrt(a ** 3 / mu) : Infinity };
}

function stumpff(z) {
  if (z > 1e-6) {
    const s = Math.sqrt(z);
    return [(1 - Math.cos(s)) / z, (s - Math.sin(s)) / (s * z)];
  }
  if (z < -1e-6) {
    const s = Math.sqrt(-z);
    return [(Math.cosh(s) - 1) / -z, (Math.sinh(s) - s) / (s * -z)];
  }
  return [1 / 2 - z / 24, 1 / 6 - z / 120];
}

// State after dt seconds of free fall: { r, v }.
export function propagate(r0, v0, dt, mu = MU_EARTH) {
  if (dt === 0) return { r: [...r0], v: [...v0] };
  const r0n = norm(r0), vr0 = dot(r0, v0) / r0n, sm = Math.sqrt(mu);
  const alpha = 2 / r0n - dot(v0, v0) / mu;
  let chi = Math.abs(alpha) > 1e-12 ? sm * Math.abs(alpha) * dt : (sm * dt) / r0n;
  for (let k = 0; k < 60; k++) {
    const z = alpha * chi * chi, [C, S] = stumpff(z);
    const F = ((r0n * vr0) / sm) * chi * chi * C + (1 - alpha * r0n) * chi ** 3 * S + r0n * chi - sm * dt;
    const dF = ((r0n * vr0) / sm) * chi * (1 - z * S) + (1 - alpha * r0n) * chi * chi * C + r0n;
    const step = F / dF;
    chi -= step;
    if (!Number.isFinite(chi)) break;
    if (Math.abs(step) < 1e-9 * Math.max(1, Math.abs(chi))) break;
  }
  const z = alpha * chi * chi, [C, S] = stumpff(z);
  const f = 1 - ((chi * chi) / r0n) * C, g = dt - (chi ** 3 / sm) * S;
  const r = lin(r0, f, v0, g), rn = norm(r);
  const fd = (sm / (rn * r0n)) * (z * S - 1) * chi, gd = 1 - ((chi * chi) / rn) * C;
  return { r, v: lin(r0, fd, v0, gd) };
}

// p turned by angle [rad] about the unit axis (Rodrigues).
export function rotateAbout(p, axis, angle) {
  const c = Math.cos(angle), s = Math.sin(angle), k = dot(axis, p) * (1 - c), x = cross(axis, p);
  return [p[0] * c + x[0] * s + axis[0] * k, p[1] * c + x[1] * s + axis[1] * k, p[2] * c + x[2] * s + axis[2] * k];
}

// The prediction. opts: { axis, R (surface radius [m]), n (points), maxS (horizon), orbitAltM
// (periapsis height that counts as an orbit) }. Returns
//   { el, orbit (bool), inertial: [r...], fixed: [r...], times: [s...],
//     impact: { t, r (fixed) } | null, apo: { r, altM } | null, peri: { r, altM } | null }
// An orbit (periapsis above orbitAltM) samples one full period; anything else runs to the impact
// (first sample below R, refined by bisection) or the horizon. Apsides: an orbit's from its
// eccentricity vector (inertial); a hop's apogee only while it is still ahead (fixed, interpolated).
export function predictPath(r, v, opts = {}) {
  const { axis = [0, 0, 1], R = R_EARTH, n = 180, maxS = 3 * 3600, orbitAltM = 100e3, mu = MU_EARTH, omega = OMEGA_EARTH } = opts;
  const el = elementsOf(r, v, axis, mu);
  const orbit = el.bound && el.rp > R + orbitAltM;
  const horizon = orbit ? el.period : Math.min(maxS, el.bound ? el.period : maxS);
  const inertial = [], fixed = [], times = [];
  let impact = null;
  const at = (t) => propagate(r, v, t, mu).r;
  for (let k = 0; k <= n; k++) {
    const t = (horizon * k) / n;
    const p = at(t);
    if (!orbit && k > 0 && norm(p) <= R) {
      let lo = times[times.length - 1], hi = t;
      for (let i = 0; i < 30; i++) {
        const mid = (lo + hi) / 2;
        if (norm(at(mid)) > R) lo = mid;
        else hi = mid;
      }
      // re-sample evenly up to the impact: a short hop gets as many points as a long one
      inertial.length = fixed.length = times.length = 0;
      for (let j = 0; j <= n; j++) {
        const tj = (hi * j) / n, pj = j === n ? at(hi) : at(tj);
        inertial.push(pj);
        fixed.push(rotateAbout(pj, axis, -omega * tj));
        times.push(tj);
      }
      impact = { t: hi, r: fixed[fixed.length - 1] };
      break;
    }
    inertial.push(p);
    fixed.push(rotateAbout(p, axis, -omega * t));
    times.push(t);
  }
  let apo = null, peri = null;
  if (orbit && el.e > 1e-4) {
    const u = lin(el.ev, 1 / el.e, el.ev, 0);
    peri = { r: lin(u, el.rp, u, 0), altM: el.rp - R };
    apo = { r: lin(u, -el.ra, u, 0), altM: el.ra - R };
  } else if (!orbit && dot(r, v) > 0 && fixed.length > 2) {
    let best = 0;
    for (let k = 1; k < fixed.length; k++) if (norm(fixed[k]) > norm(fixed[best])) best = k;
    if (best > 0 && best < fixed.length - 1) {
      let a = times[best - 1], b = times[best + 1];       // refine between the neighbours (golden section on |r|)
      for (let i = 0; i < 40; i++) {
        const m1 = b - (b - a) / 1.618, m2 = a + (b - a) / 1.618;
        if (norm(at(m1)) > norm(at(m2))) b = m2;
        else a = m1;
      }
      const tm = (a + b) / 2;
      const pr = rotateAbout(at(tm), axis, -omega * tm);
      apo = { r: pr, altM: norm(pr) - R, t: tm };
    }
  }
  return { el, orbit, inertial, fixed, times, impact, apo, peri };
}

// Point straight below p on a sphere of radius R (same direction).
export const groundBelow = (p, R) => lin(p, R / norm(p), p, 0);

// --- one clock with the physics (physics/clock.py) ----------------------------------------------
export const SIDEREAL_DAY_S = (2 * Math.PI) / OMEGA_EARTH;
// The scene day during a flight: the launch-time scene day plus the physics time, so the Earth's
// spin and the Sun follow t_sim exactly (no separate scene clock running at its own rate).
export const flightDays = (tDays0, tSimS) => tDays0 + tSimS / 86400;
// The scene clock between flights, on the same controls as a flight (hud ❚❚ 1× 2× 3× ⏩):
// paused 0; 1×/2×/3× real time × the rate, so Earth's spin, the Sun and the weather move as they
// would in a flight at that rate; ⏩ ('auto') the fast "gün/s" slider. Scene days per wall second.
export function sceneDayRate({ paused, simRate, timeScale }) {
  if (paused) return 0;
  if (simRate === 'auto') return Number.isFinite(timeScale) && timeScale > 0 ? timeScale : 0;
  const r = Number(simRate);
  return Number.isFinite(r) && r > 0 ? r / 86400 : 0;
}
// Visual motion (plumes, wind streaks) per wall second: the same pause and rate, at most 3×
// (a fast-forwarded scene keeps natural-looking flicker).
export function fxRate({ paused, simRate }) {
  if (paused) return 0;
  const r = Number(simRate);
  return simRate === 'auto' ? 1 : Number.isFinite(r) && r > 0 ? Math.min(r, 3) : 0;
}
// Points fixed in space (an orbit, its apsides), given in the Earth's own frame (pole +y, as the
// scene spins it) at some moment, seen dtS later from the turned Earth: rotated by −ω·dtS.
export function turnWithEarth(points, dtS) {
  const a = -OMEGA_EARTH * dtS, c = Math.cos(a), s = Math.sin(a);
  return points.map((p) => [p[0] * c + p[2] * s, p[1], -p[0] * s + p[2] * c]);
}

// How far an Earth-fixed position r is from a prediction made dt seconds ago [m] (Infinity past
// its horizon). One interpolation in its samples: the browser calls it every frame to decide
// whether the cached prediction still holds, instead of predicting again.
export function predictionDrift(pred, dt, r) {
  const { times, fixed } = pred;
  if (!(dt >= 0) || dt > times[times.length - 1]) return Infinity;
  let i = 1;
  while (i < times.length - 1 && times[i] < dt) i++;
  const s = Math.min(Math.max((dt - times[i - 1]) / Math.max(times[i] - times[i - 1], 1e-9), 0), 1);
  // between samples: the chord, pushed back out to the interpolated radius (a chord of an orbit
  // sampled 180 times sags ~1 km below it; this leaves metres)
  const a = fixed[i - 1], b = fixed[i], c = lin(a, 1 - s, b, s), rc = norm(a) * (1 - s) + norm(b) * s;
  const q = lin(c, rc / norm(c), c, 0);
  return Math.hypot(r[0] - q[0], r[1] - q[1], r[2] - q[2]);
}

// --- terminal states: the drawn trajectory is locked, never extended -------------------------------
// A flight ends in one of these. From then on the paths (main.js updatePaths) are frozen at the
// last valid state: no new track points, no prediction re-computed from a wreck, debris or a
// stopped run (those sent stray segments to odd places after the end). A new launch or a
// parameter change starts fresh paths (main.js resetFlight).
export const TERMINAL_KINDS = ['landed', 'hard_impact', 'impact', 'structural_breakup', 'mission_complete', 'aborted', 'ended'];
// events: the flight's events so far; done: the run's end message (or null), orbit: the orbit
// event (or null). -> one of TERMINAL_KINDS, or null while the flight goes on.
export function terminalOf(events, done = null, orbit = null) {
  const td = (events || []).find((e) => e.kind === 'proximity' && e.event === 'touchdown');
  // physics/crew.py, physics/ground.py: terminal landed | hard_impact (above the safe touchdown
  // speed); a crash outcome is the wreck ('impact')
  if (td) return td.outcome === 'crash' ? 'impact' : td.terminal === 'hard_impact' || td.outcome === 'hard landing' ? 'hard_impact' : 'landed';
  if ((events || []).some((e) => e.kind === 'breakup')) return 'structural_breakup';
  if (!done) return null;
  if (done.stopped) return 'aborted';
  return orbit ? 'mission_complete' : 'ended';
}
// Lock paths P (main.js updatePaths' object) at a terminal state. A closed orbit stays, fixed in
// space: ringDay0 is the scene day [d] its points were given at, so frozenFuture() keeps turning
// it back as the Earth turns, even after the scene clock takes over again. Anything else that
// looked ahead (the arc to an impact, its ground track, the altitude line) is dropped.
export function freezePaths(P, kind, ringDay0) {
  if (!P || P.frozen) return P;
  P.frozen = kind;
  if (kind === 'mission_complete' && P.ring && Number.isFinite(ringDay0)) {
    P.ringDay0 = ringDay0;
    P.markers = (P.ringMarks || []).slice();
  } else {
    P.ring = P.ringMarks = null;
    P.future = null;
    P.markers = (P.markers || []).filter((m) => m.id !== 'impact' && m.id !== 'apo' && m.id !== 'peri');
  }
  P.futureGround = null;
  P.pred = null;
  P.drop = null;
  return P;
}
// The frozen orbit ring at scene day tDays (null: nothing ahead to draw).
export function frozenFuture(P, tDays) {
  if (!P || !P.frozen || !P.ring || !Number.isFinite(P.ringDay0)) return null;
  const dt = (tDays - P.ringDay0) * 86400;
  return { future: turnWithEarth(P.ring, dt), markers: P.ringMarks ? P.ringMarks.map((k, j) => ({ ...k, p: turnWithEarth([k.p], dt)[0] })) : [] };
}

// --- sphere of influence (physics/soi.py, patched conics) ------------------------------------------
// Laplace SOI radius of a body of mass (or mu) m on an orbit of radius a about a body of mass M.
export const soiRadius = (a, m, M) => a * (m / M) ** 0.4;
// The dominant gravitating body after the flight's events: the last SOI transition's target.
// Everything this file predicts is an Earth-centred conic, valid only while this is 'earth'.
export function soiBodyOf(events) {
  let body = 'earth';
  for (const e of events || []) if (e && e.kind === 'soi' && e.to) body = e.to;
  return body;
}
