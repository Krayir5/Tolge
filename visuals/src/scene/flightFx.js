// Effects around a vehicle flown by the physics engine (visuals/server.py frames and events):
// flight path (flown and nominal), velocity and wind arrows, a compass on the pad, the exhaust
// flame, the parachute, impact flashes with the impactor's direction, feathers / sparks / ice,
// parts that come off and tumble away, and after touchdown the wreck site (scorch mark, crater
// rim, smoke, fire: setWreck). Pure geometry, no GL: everything is built in metres
// in the pad's East/North/Up frame; renderer.js (_drawFx) turns it into lines and triangles.
//
// Body frame (physics and the rocket mesh alike): +x nose, +y starboard, +z = x × y; the base of
// the vehicle (nozzle exit) sits at the frame's `enuM`.

const G = 9.81;
const MAX_TRAIL = 1500;

// ---------------------------------------------------------------- vehicle geometry

// Geometry of the drawn rocket (design + analysis): length, body radius and each fin.
export function vehicleGeom(design, analysis) {
  let radius = 0;
  const fins = [];
  design.components.forEach((c, i) => {
    const p = analysis.layout[i];
    if (c.type !== 'fins') {
      radius = Math.max(radius, (c.diameter || 0) / 2);
      return;
    }
    const r0 = p.hostRadius || 0;
    for (let k = 0; k < c.count; k++) {
      fins.push({ index: fins.length, angle: (2 * Math.PI * k) / c.count, xTE: p.xBase, xLE: p.xBase + c.root,
        tip: c.tip || 0, rIn: r0, rOut: r0 + c.span });
    }
  });
  return { length: analysis.totals.length, radius: radius || 0.1, fins };
}

// The drawn fin nearest to a physics fin at angle `a` (atan2(z, y) of its position).
export function finNear(geom, a) {
  let best = null, bd = Infinity;
  for (const f of geom.fins) {
    const d = Math.abs(Math.atan2(Math.sin(f.angle - a), Math.cos(f.angle - a)));
    if (d < bd) [best, bd] = [f, d];
  }
  return best;
}

// Where a physics part is on the drawn rocket: fin leading edge (half span) or the nose tip.
// partAngles: { name: angle } of the physics fins. Returns { point: [x,y,z], normal, fin }.
export function partPoint(geom, part, partAngles) {
  const a = partAngles && partAngles[part];
  const fin = a === undefined ? null : finNear(geom, a);
  if (!fin) return { point: [geom.length, 0, 0], normal: [1, 0, 0], fin: null };
  const r = (fin.rIn + fin.rOut) / 2, c = Math.cos(fin.angle), s = Math.sin(fin.angle);
  return { point: [fin.xLE, r * c, r * s], normal: [0, -s, c], fin }; // normal: across the fin plate
}

// ---------------------------------------------------------------- small vector helpers

const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const unit = (a) => {
  const l = len(a);
  return l > 1e-12 ? mul(a, 1 / l) : [0, 0, 1];
};
const lerp = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);

// Body point -> pad ENU for a pose { enuM, nose, side }.
export function bodyToEnu(pose, p) {
  const z = cross(pose.nose, pose.side);
  return add(add(add(pose.enuM, mul(pose.nose, p[0])), mul(pose.side, p[1])), mul(z, p[2]));
}
const bodyDir = (pose, d) => add(add(mul(pose.nose, d[0]), mul(pose.side, d[1])), mul(cross(pose.nose, pose.side), d[2]));

// Seeded random numbers, so an event always scatters the same way.
function rng(seed) {
  let s = (seed * 2654435761) >>> 0 || 1;
  return () => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296);
}

// Compass direction of an ENU vector: degrees clockwise from north, and its Turkish point.
const POINTS = ['K', 'KKD', 'KD', 'DKD', 'D', 'DGD', 'GD', 'GGD', 'G', 'GGB', 'GB', 'BGB', 'B', 'BKB', 'KB', 'KKB'];
export function heading(v) {
  const deg = ((Math.atan2(v[0], v[1]) * 180) / Math.PI + 360) % 360;
  return { deg, point: POINTS[Math.round(deg / 22.5) % 16] };
}

// ---------------------------------------------------------------- state

// geom: vehicleGeom(); partAngles: physics fin angles; windFromDeg: weather "from" direction or null.
export function createFlightFx(geom, partAngles = {}, windFromDeg = null) {
  return {
    geom, partAngles, windFromDeg,
    frames: [], // last two { wallS, t, pose } for smooth motion between frames
    trail: [], // { p, powered }
    nominal: [],
    vel: [0, 0, 0], speed: 0, thrust: 0, maxThrust: 0, chute: 0, wind: 0,
    bursts: [], // flashes and impactor arrows, fixed to the vehicle
    particles: [], // feathers, sparks, ice, chips: free in the air
    pieces: [], // parts that came off
    lostFins: new Set(), // drawn fin indices to hide on the mesh
    wreck: null, // after touchdown: { pose, severity, fire, crash, t0 } (setWreck)
    smoke: [], // wreck smoke puffs
    lastS: null,
  };
}

// A telemetry frame arrived (wallS: performance.now() / 1000).
export function fxFrame(fx, f, wallS) {
  if (fx.wreck) return; // down: the wreck stays where it lies
  const enu = f.enu3 || f.enu; // enu3: straight-line offset (visuals/server.py), right far downrange
  const pose = { enuM: enu, nose: f.axes_enu[0], side: f.axes_enu[1] };
  const prev = fx.frames[fx.frames.length - 1];
  if (prev && f.t > prev.t) {
    const v = mul(sub(enu, prev.pose.enuM), 1 / (f.t - prev.t));
    fx.vel = prev.t > 0 ? lerp(fx.vel, v, 0.5) : v;
    fx.speed = len(fx.vel);
  }
  fx.frames = [...fx.frames.slice(-1), { wallS, t: f.t, pose }];
  fx.maxThrust = Math.max(fx.maxThrust, f.thrust_kn || 0);
  fx.thrust = fx.maxThrust > 0 ? (f.thrust_kn || 0) / fx.maxThrust : 0;
  fx.chute = f.chute || (f.crew && f.crew.chute) || 0;     // canopy C_D·A [m²]: any recovery, crewed or not
  fx.wind = f.wind || 0;
  const last = fx.trail[fx.trail.length - 1], step = Math.max(fx.geom.length * 0.25, 0.5);
  if (!last || len(sub(enu, last.p)) >= step) fx.trail.push({ p: enu, powered: fx.thrust > 0.02 });
  if (fx.trail.length > MAX_TRAIL) fx.trail.splice(0, fx.trail.length - MAX_TRAIL);
  if (f.enu_nom) {
    const ln = fx.nominal[fx.nominal.length - 1];
    if (!ln || len(sub(f.enu_nom, ln)) >= step) fx.nominal.push(f.enu_nom);
    if (fx.nominal.length > MAX_TRAIL) fx.nominal.splice(0, fx.nominal.length - MAX_TRAIL);
  }
}

// Pose to draw now: eased between the last two frames (lags one frame interval, no jumps).
export function fxPose(fx, wallS) {
  if (fx.wreck) return fx.wreck.pose;
  const [a, b] = fx.frames.length > 1 ? fx.frames : [fx.frames[0], fx.frames[0]];
  if (!b) return null;
  const span = b.wallS - a.wallS;
  const k = span > 1e-3 ? Math.min(Math.max((wallS - b.wallS) / span, 0), 1) : 1;
  const nose = unit(lerp(a.pose.nose, b.pose.nose, k));
  const s0 = lerp(a.pose.side, b.pose.side, k);
  return { enuM: lerp(a.pose.enuM, b.pose.enuM, k), nose, side: unit(sub(s0, mul(nose, dot(nose, s0)))) };
}

// A physics event (ui/server.py event_summary). Returns the drawn fin index that came off, or null.
export function fxEvent(fx, e, wallS) {
  const pose = fxPose(fx, wallS);
  if (!pose) return null;
  const geom = fx.geom, L = geom.length, r = rng(Math.round((e.t || 0) * 1000) + (e.part || '').length);
  const at = (p, n, kind, speed, life, spread = 1) => {
    for (let i = 0; i < n; i++) {
      const d = unit([r() * 2 - 1, r() * 2 - 1, (r() * 2 - 1) * spread]);
      fx.particles.push({ p, v: mul(d, speed * (0.4 + r() * 0.8)), t0: wallS, life: life * (0.6 + r() * 0.6), kind });
    }
  };
  if (e.kind === 'impact') {
    const { point, normal } = partPoint(geom, e.part, fx.partAngles);
    const bird = /bird/.test(e.label || '');
    // Bird: still air hitting the leading edge (comes from ahead). Debris: grazing at ~10° to the plate.
    const inDir = bird ? [-1, 0, 0] : unit(add([-Math.cos(0.17), 0, 0], mul(normal, -Math.sin(0.17))));
    fx.bursts.push({ kind: bird ? 'bird' : 'debris', point, inDir, t0: wallS });
    const w = bodyToEnu(pose, point);
    if (bird) at(w, 36, 'feather', 6, 6);
    else at(w, 40, 'spark', 40, 0.9);
    return null;
  }
  if (e.kind === 'detach' || e.kind === 'aero_overload') {
    const { point, fin } = partPoint(geom, e.part, fx.partAngles);
    fx.bursts.push({ kind: 'detach', point, inDir: null, t0: wallS });
    if (!fin || fx.lostFins.has(fin.index)) return null;
    fx.lostFins.add(fin.index);
    const c = Math.cos(fin.angle), s = Math.sin(fin.angle), rm = (fin.rIn + fin.rOut) / 2;
    const centre = bodyToEnu(pose, [(fin.xTE + fin.xLE) / 2, rm * c, rm * s]);
    const out = bodyDir(pose, [0, c, s]);
    fx.pieces.push({ fin, p: centre, v: add(fx.vel, mul(out, 6)), nose: pose.nose, out,
      spinAxis: unit([r() - 0.5, r() - 0.5, r() - 0.5]), spin: 4 + r() * 8, t0: wallS, life: 14 });
    at(centre, 14, 'chip', 8, 2);
    return fin.index;
  }
  const nose = bodyToEnu(pose, [L, 0, 0]);
  if (e.kind === 'icing') at(nose, 24, 'ice', 3, 3);
  if (e.kind === 'recovery') at(nose, 30, 'puff', 5, 2.5);
  if (e.kind === 'rail_exit') fx.bursts.push({ kind: 'ring', centre: pose.enuM, t0: wallS });
  if (e.kind === 'proximity' && e.event === 'touchdown') {
    fx.bursts.push({ kind: 'ring', centre: pose.enuM, t0: wallS });
    const hard = e.outcome === 'crash' ? 3 : e.outcome === 'hard landing' ? 1.6 : 1;
    at(pose.enuM, Math.round(30 * hard), 'dust', 4 * hard, 3 * hard, 0.3);
    if (hard > 1) at(pose.enuM, Math.round(25 * hard), 'chip', 6 * hard, 2.5, 0.5);
    if (hard > 2) at(pose.enuM, 50, 'spark', 30, 1.2);
  }
  return null;
}

// The flight ended on the ground (scene/damage.js assessDamage): the vehicle lies on its side
// where it came down, along its last horizontal direction of travel (body +z up, so the wreck
// mesh's thrown pieces rest on the ground), half sunk in a crash.
export function setWreck(fx, damage, wallS) {
  const last = fxPose(fx, wallS);
  if (!last || !damage) return;
  const hv = [fx.vel[0], fx.vel[1], 0], hn = [last.nose[0], last.nose[1], 0];
  const nose = unit(len(hv) > 0.5 ? hv : len(hn) > 1e-3 ? hn : [1, 0, 0]);
  const side = unit(cross([0, 0, 1], nose));
  const crash = damage.outcome === 'crash', R = fx.geom.radius;
  fx.wreck = { pose: { enuM: [last.enuM[0], last.enuM[1], R * (crash ? 0.7 : 1)], nose, side },
    severity: damage.severity, fire: damage.fire, crash, t0: wallS };
  fx.speed = 0;
  fx.thrust = 0;
  fx.chute = 0;
}

// Wreck site: dark scorch disc, crater rim, rising smoke (crossed quads), flickering fire.
function wreckPrimitives(fx, wallS, dt, prim) {
  const w = fx.wreck, L = fx.geom.length, pose = w.pose;
  const mid = add([pose.enuM[0], pose.enuM[1], 0.15], mul(pose.nose, L / 2));
  const disc = (r, z) => {
    const tris = [];
    for (let k = 0; k < 28; k++) {
      const a0 = (k / 28) * 2 * Math.PI, a1 = ((k + 1) / 28) * 2 * Math.PI;
      const wob = (a) => r * (0.85 + 0.15 * Math.sin(a * 5 + 1.3) * Math.cos(a * 3));
      tris.push(...add(mid, [0, 0, z]), ...add(mid, [wob(a0) * Math.cos(a0), wob(a0) * Math.sin(a0), z]),
        ...add(mid, [wob(a1) * Math.cos(a1), wob(a1) * Math.sin(a1), z]));
    }
    return tris;
  };
  const sev = w.severity;
  if (sev > 0.2) prim('tris', [0.05, 0.04, 0.03, Math.min(0.75, 0.25 + sev * 0.6)], disc(L * (0.35 + 1.1 * sev), 0.05));
  if (w.crash) {
    const rim = [], rr = L * 0.45;
    for (let k = 0; k < 40; k++) {
      const a0 = (k / 40) * 2 * Math.PI, a1 = ((k + 1) / 40) * 2 * Math.PI;
      rim.push(...add(mid, [rr * Math.cos(a0), rr * Math.sin(a0), 0.3]), ...add(mid, [rr * Math.cos(a1), rr * Math.sin(a1), 0.3]));
    }
    prim('lines', [0.45, 0.33, 0.22, 0.9], rim);
  }
  // Smoke: more and darker for a crash or a fire; drifts with the wind, grows and fades.
  const rate = (w.fire ? 9 : 0) + (sev > 0.3 ? 5 * sev : 0);
  w.acc = (w.acc || 0) + rate * dt;
  const r = rng(Math.round(wallS * 1000));
  const drift = fx.windFromDeg !== null ? mul([-Math.sin((fx.windFromDeg * Math.PI) / 180), -Math.cos((fx.windFromDeg * Math.PI) / 180), 0], Math.min(fx.wind, 15) * 0.4) : [0, 0, 0];
  while (w.acc >= 1 && fx.smoke.length < 160) {
    w.acc -= 1;
    const along = (r() - 0.5) * L;
    fx.smoke.push({ p: add(add(mid, mul(pose.nose, along)), [0, 0, L * 0.1]), v: add(drift, [0, 0, 2 + r() * 3 + (w.fire ? 3 : 0)]),
      t0: wallS, life: 6 + r() * 6, size: L * (0.12 + r() * 0.1), dark: w.fire ? 0.12 : 0.35 });
  }
  fx.smoke = fx.smoke.filter((q) => wallS - q.t0 < q.life);
  const byShade = new Map();
  for (const q of fx.smoke) {
    const age = (wallS - q.t0) / q.life;
    q.p = add(q.p, mul(q.v, dt));
    const sz = q.size * (1 + age * 3);
    const shade = Math.round((q.dark + age * 0.4) * 10) / 10, a = Math.round((1 - age) * 5) / 5;
    const key = `${shade}|${a}`;
    if (!byShade.has(key)) byShade.set(key, { shade, a, tris: [] });
    const tris = byShade.get(key).tris;
    for (let k = 0; k < 3; k++) { // three vertical octagons at 60°: a round puff from every side
      const ang = (k * Math.PI) / 3, ex = [Math.cos(ang), Math.sin(ang), 0];
      for (let m = 0; m < 8; m++) {
        const b0 = (m / 8) * 2 * Math.PI, b1 = ((m + 1) / 8) * 2 * Math.PI;
        tris.push(...q.p, ...add(q.p, add(mul(ex, Math.cos(b0) * sz), [0, 0, Math.sin(b0) * sz])),
          ...add(q.p, add(mul(ex, Math.cos(b1) * sz), [0, 0, Math.sin(b1) * sz])));
      }
    }
  }
  for (const { shade, a, tris } of byShade.values()) prim('tris', [shade, shade, shade * 1.02, 0.16 * a], tris);
  // Fire: many thin flickering tongues along the hull, additive and faint so they glow together.
  if (w.fire) {
    const outer = [], inner = [], R = fx.geom.radius;
    for (let j = 0; j < 16; j++) {
      const h1 = ((j * 0.618) % 1), h2 = ((j * 0.371 + 0.2) % 1);
      const base = add(add(mid, mul(pose.nose, (h1 - 0.5) * L * 0.85)), mul(pose.side, (h2 - 0.5) * R * 3));
      const flick = 0.65 + 0.35 * Math.sin(wallS * (7 + j * 1.3) + j) * Math.sin(wallS * (3.1 + j * 0.7));
      const hgt = L * (0.05 + 0.1 * h2) * (0.6 + sev * 0.6) * flick, rad = R * (0.5 + 0.6 * h1);
      const sway = [Math.sin(wallS * 2.3 + j) * hgt * 0.25, Math.cos(wallS * 1.9 + j) * hgt * 0.25, hgt];
      const cone = (list, k0, hk, rk) => {
        const tip = add(base, mul(sway, hk));
        for (let k = 0; k < 6; k++) {
          const a0 = (k / 6) * 2 * Math.PI + k0, a1 = ((k + 1) / 6) * 2 * Math.PI + k0;
          list.push(...tip, ...add(base, [rad * rk * Math.cos(a0), rad * rk * Math.sin(a0), 0]),
            ...add(base, [rad * rk * Math.cos(a1), rad * rk * Math.sin(a1), 0]));
        }
      };
      cone(outer, j, 1, 1);
      cone(inner, j + 0.5, 0.55, 0.5);
    }
    prim('tris', [1, 0.32, 0.06, 0.22], outer, true);
    prim('tris', [1, 0.78, 0.35, 0.3], inner, true);
    if (r() < dt * 40) fx.particles.push({ p: add(mid, [(r() - 0.5) * L * 0.6, (r() - 0.5) * L * 0.3, L * 0.05]), v: [r() - 0.5, r() - 0.5, 3 + r() * 5], t0: wallS, life: 1.5, kind: 'spark' });
  }
}

// ---------------------------------------------------------------- primitives

// Everything to draw now, as [{ mode: 'lines' | 'tris', additive, color: [r,g,b,a], verts }]
// with verts flat ENU metres. Advances the particles and pieces (wallS: seconds).
export function fxPrimitives(fx, wallS) {
  const pose = fxPose(fx, wallS);
  if (!pose) return [];
  const dt = fx.lastS === null ? 0 : Math.min(Math.max(wallS - fx.lastS, 0), 0.1);
  fx.lastS = wallS;
  const out = [], geom = fx.geom, L = geom.length;
  const prim = (mode, color, verts, additive = false) => verts.length && out.push({ mode, color, verts, additive });
  const seg = (a, b, list) => list.push(...a, ...b);
  const up = [0, 0, 1];
  const arrow = (from, to, list) => {
    seg(from, to, list);
    const d = sub(to, from), l = len(d);
    if (l < 1e-6) return;
    const side = Math.abs(dot(unit(d), up)) > 0.95 ? [1, 0, 0] : unit(cross(d, up)), h = l * 0.18;
    seg(to, add(sub(to, mul(d, 0.18)), mul(side, h * 0.6)), list);
    seg(to, sub(sub(to, mul(d, 0.18)), mul(side, h * 0.6)), list);
  };
  const cm = bodyToEnu(pose, [L / 2, 0, 0]);
  if (fx.wreck) wreckPrimitives(fx, wallS, dt, prim);

  // Flight path: smoke while the motor burns, thin grey after; the nominal path dashed.
  const powered = [], coast = [], nominal = [];
  for (let i = 1; i < fx.trail.length; i++) seg(fx.trail[i - 1].p, fx.trail[i].p, fx.trail[i].powered ? powered : coast);
  if (fx.trail.length) seg(fx.trail[fx.trail.length - 1].p, pose.enuM, fx.thrust > 0.02 ? powered : coast);
  for (let i = 1; i < fx.nominal.length; i += 2) seg(fx.nominal[i - 1], fx.nominal[i], nominal);
  prim('lines', [0.95, 0.93, 0.88, 0.85], powered);
  prim('lines', [0.7, 0.72, 0.78, 0.6], coast);
  prim('lines', [0.35, 0.85, 1, 0.55], nominal);

  // Direction: velocity arrow from the CM (green), wind arrow beside the vehicle (blue).
  const arrows = [];
  if (fx.speed > 0.5) arrow(cm, add(cm, mul(unit(fx.vel), L * 2.2)), arrows);
  prim('lines', [0.45, 1, 0.55, 0.95], arrows);
  if (fx.windFromDeg !== null && fx.wind > 0.3) {
    const a = (fx.windFromDeg * Math.PI) / 180, toward = [-Math.sin(a), -Math.cos(a), 0];
    const beside = add(cm, mul(unit(cross(up, toward)), L * 0.9));
    const half = mul(toward, L * (0.35 + Math.min(fx.wind / 20, 1) * 0.65));
    const w = [];
    arrow(sub(beside, half), add(beside, half), w);
    prim('lines', [0.5, 0.75, 1, 0.95], w);
  }

  // Compass on the pad: north arm red and longest (fx.noCompass: main.js draws its own pad).
  if (!fx.noCompass) {
    const C = Math.max(L * 2.5, 12), comp = [], north = [];
    for (const [e, n] of [[1, 0], [-1, 0], [0, -1]]) seg([e * C * 0.15, n * C * 0.15, 0.3], [e * C * 0.6, n * C * 0.6, 0.3], comp);
    arrow([0, C * 0.15, 0.3], [0, C, 0.3], north);
    prim('lines', [1, 1, 1, 0.45], comp);
    prim('lines', [1, 0.35, 0.3, 0.9], north);
  }

  // Exhaust flame: two cones behind the nozzle, flickering with the thrust.
  if (fx.thrust > 0.02) {
    const flick = 1 + 0.12 * Math.sin(wallS * 37) + 0.06 * Math.sin(wallS * 91);
    const cone = (lengthM, radius) => {
      const tris = [], tip = bodyToEnu(pose, [-lengthM * flick, 0, 0]);
      for (let k = 0; k < 14; k++) {
        const a0 = (k / 14) * 2 * Math.PI, a1 = ((k + 1) / 14) * 2 * Math.PI;
        tris.push(...tip, ...bodyToEnu(pose, [0, radius * Math.cos(a0), radius * Math.sin(a0)]),
          ...bodyToEnu(pose, [0, radius * Math.cos(a1), radius * Math.sin(a1)]));
      }
      return tris;
    };
    const R = geom.radius * 0.75, F = L * (0.25 + 0.45 * fx.thrust);
    prim('tris', [1, 0.42, 0.12, 0.45], cone(F, R), true);
    prim('tris', [1, 0.85, 0.55, 0.75], cone(F * 0.55, R * 0.55), true);
  }

  // Parachute: a dome above the nose, against the direction of travel, with its lines.
  if (fx.chute > 0) {
    const r = Math.max(Math.sqrt(fx.chute / Math.PI), L * 0.25);
    const axis = fx.speed > 1 ? mul(unit(fx.vel), -1) : up;
    const tip = bodyToEnu(pose, [L, 0, 0]), centre = add(tip, mul(axis, r * 2.6));
    const u = unit(cross(axis, Math.abs(axis[2]) < 0.9 ? up : [1, 0, 0])), v = cross(axis, u);
    const P = (ring, k) => {
      const el = (ring / 4) * (Math.PI / 2), az = (k / 12) * 2 * Math.PI;
      return add(centre, add(mul(axis, Math.sin(el) * r * 0.6), mul(add(mul(u, Math.cos(az)), mul(v, Math.sin(az))), Math.cos(el) * r)));
    };
    const gores = [[], []], lines = [];
    for (let k = 0; k < 12; k++) {
      for (let ring = 0; ring < 4; ring++) {
        gores[k % 2].push(...P(ring, k), ...P(ring, k + 1), ...P(ring + 1, k + 1), ...P(ring, k), ...P(ring + 1, k + 1), ...P(ring + 1, k));
      }
      seg(P(0, k), tip, lines);
    }
    prim('tris', [1, 0.5, 0.15, 0.85], gores[0]);
    prim('tris', [0.95, 0.95, 0.92, 0.85], gores[1]);
    prim('lines', [0.85, 0.85, 0.85, 0.7], lines);
  }

  // Impact flashes (stars on the vehicle) and the impactor's path as a red arrow.
  fx.bursts = fx.bursts.filter((b) => wallS - b.t0 < 5);
  for (const b of fx.bursts) {
    const age = wallS - b.t0;
    if (b.kind === 'ring') {
      const ring = [], rr = L * (0.5 + age * 1.5);
      for (let k = 0; k < 32; k++) {
        const a0 = (k / 32) * 2 * Math.PI, a1 = ((k + 1) / 32) * 2 * Math.PI;
        seg(add(b.centre, [rr * Math.cos(a0), rr * Math.sin(a0), 0.4]), add(b.centre, [rr * Math.cos(a1), rr * Math.sin(a1), 0.4]), ring);
      }
      prim('lines', [0.6, 0.85, 1, Math.max(0, 0.8 - age * 0.35)], ring);
      continue;
    }
    const p = bodyToEnu(pose, b.point);
    if (age < 1.6) {
      const star = [], rs = L * 0.12 * (1 + age * 3);
      for (let k = 0; k < 10; k++) {
        const d = unit([Math.sin(k * 2.4), Math.cos(k * 1.7), Math.sin(k * 3.1)]);
        seg(add(p, mul(d, rs * 0.2)), add(p, mul(d, rs)), star);
      }
      const col = b.kind === 'detach' ? [1, 0.35, 0.25] : b.kind === 'bird' ? [1, 0.95, 0.7] : [1, 0.8, 0.3];
      prim('lines', [...col, 1 - age / 1.6], star, true);
    }
    if (b.inDir) {
      const d = unit(bodyDir(pose, b.inDir)), a = [];
      arrow(sub(p, mul(d, L * 0.9)), sub(p, mul(d, L * 0.05)), a);
      prim('lines', [1, 0.3, 0.25, Math.max(0, 1 - age / 5)], a);
    }
  }

  // Free particles: integrate, then draw as short streaks.
  const COL = { feather: [0.95, 0.93, 0.88], spark: [1, 0.75, 0.25], chip: [0.75, 0.75, 0.78], ice: [0.7, 0.9, 1],
    puff: [0.95, 0.95, 0.95], dust: [0.65, 0.55, 0.42] };
  const byKind = {};
  fx.particles = fx.particles.filter((q) => wallS - q.t0 < q.life);
  for (const q of fx.particles) {
    const light = q.kind !== 'spark' && q.kind !== 'chip';
    q.v = add(mul(q.v, Math.exp(-(light ? 1.2 : 0.4) * dt)), [0, 0, -G * (light ? 0.08 : 1) * dt]);
    q.p = add(q.p, mul(q.v, dt));
    if (q.p[2] < 0.2) q.p = [q.p[0], q.p[1], 0.2];
    const tail = q.kind === 'spark' ? mul(q.v, 0.03) : mul(unit(add(q.v, [0.3, 0.2, 0.5])), L * 0.04);
    (byKind[q.kind] ||= []).push(...q.p, ...sub(q.p, tail));
  }
  for (const [k, verts] of Object.entries(byKind)) prim('lines', [...COL[k], 0.9], verts, k === 'spark');

  // Parts that came off: the fin plate tumbling down (falls, slows, spins).
  fx.pieces = fx.pieces.filter((q) => wallS - q.t0 < q.life);
  for (const q of fx.pieces) {
    q.v = add(mul(q.v, Math.exp(-0.25 * dt)), [0, 0, -G * dt]);
    q.p = add(q.p, mul(q.v, dt));
    const grounded = q.p[2] <= 0.3;
    if (grounded) {
      q.p = [q.p[0], q.p[1], 0.3];
      q.v = [0, 0, 0];
    } else q.ang = (q.ang || 0) + q.spin * dt;
    const k = q.spinAxis, c = Math.cos(q.ang || 0), s = Math.sin(q.ang || 0);
    const rot = (d) => add(add(mul(d, c), mul(cross(k, d), s)), mul(k, dot(k, d) * (1 - c))); // Rodrigues
    const f = q.fin, chord = f.xLE - f.xTE, span = f.rOut - f.rIn;
    const X = rot(q.nose), Y = rot(q.out);
    const P = (x, y) => add(q.p, add(mul(X, x - chord / 2), mul(Y, y - span / 2)));
    const quad = [P(0, 0), P(chord, 0), P(f.tip, span), P(0, span)];
    prim('tris', [0.55, 0.58, 0.62, 0.95], [...quad[0], ...quad[1], ...quad[2], ...quad[0], ...quad[2], ...quad[3]]);
    const edge = [];
    for (let e = 0; e < 4; e++) seg(quad[e], quad[(e + 1) % 4], edge);
    prim('lines', [1, 0.45, 0.3, 0.9], edge);
  }
  return out;
}
