// The player's bird strike, drawn: a bird flies into the rocket, gets hit, and tumbles away.
//
// The player picks a zone (nose, body, fin, engine) and presses "Kuş çarpması". A bird appears
// ahead of the vehicle and flies into that zone; when it gets there (BIRD_APPROACH_S of animation
// time: it stops with Pause and runs at 1x/2x/3x) birdDue() hands the strike to main.js, which asks
// the physics engine for it (physics/birds.py: zone, energy, severity, cause). The impact event
// then knocks the bird off the hull (birdHit): carried along a moment, then limp and falling.
// Only a few triangles each: nothing for a low-end PC. Drawn larger than life (a real bird beside
// a 10 m rocket would be a dot): BIRD_SPAN_K × the vehicle length, at least BIRD_SPAN_MIN_M.
//
// Pure geometry in the pad's East/North/Up frame (metres), no DOM / GL: renderer.js _drawFx draws
// the primitives, node tests import it. Body frame as scene/flightFx.js: +x nose, the base at enuM.
import { bodyToEnu, finNear } from './flightFx.js';

export const BIRD_APPROACH_S = 0.7;
export const BIRD_SPAN_K = 0.09, BIRD_SPAN_MIN_M = 0.6;
export const BIRD_FALL_S = 6;
export const BIRD_LOST_S = 3;          // no hit came back this long after contact: the bird leaves
const G = 9.81;
const BIRD_RGB = [0.93, 0.91, 0.86];   // a light gull: reads on the night sky and on green ground

const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const unit = (a) => {
  const l = len(a);
  return l > 1e-12 ? mul(a, 1 / l) : [0, 0, 1];
};

export const birdSpan = (geom) => Math.max(BIRD_SPAN_MIN_M, BIRD_SPAN_K * (geom.length || 1));

// Physics fin names → their angle around the body (atan2(z, y) of the fin position).
const FIN_ANGLE = { py: 0, pz: Math.PI / 2, my: Math.PI, mz: -Math.PI / 2 };
function finAngle(part) {
  const m = /(py|pz|my|mz)$/.exec(String(part || ''));
  return m ? FIN_ANGLE[m[1]] : 0;
}

// Contact point (body frame) of a zone on the drawn vehicle (flightFx vehicleGeom).
export function zonePoint(geom, zone, part = '') {
  const L = geom.length, r = geom.radius || 0.1;
  if (zone === 'fin') {
    const f = geom.fins && geom.fins.length ? finNear(geom, finAngle(part)) : null;
    if (f) {
      const rm = (f.rIn + f.rOut) / 2;
      return [f.xLE, rm * Math.cos(f.angle), rm * Math.sin(f.angle)];
    }
    return [0.1 * L, r, 0];
  }
  if (zone === 'body') return [0.72 * L, 0, r];
  if (zone === 'engine') return [0.08 * L, 0, r];
  return [L, 0, 0];
}

export function createBirdStrike(geom) {
  return { geom, incoming: null, hit: [], lastS: null };
}

// Start a bird toward the vehicle. false: one is already on its way.
export function birdIncoming(bs, { zone = 'nose', part = '' } = {}, nowS) {
  if (!bs || bs.incoming) return false;
  bs.incoming = { zone, part, t0: nowS, sent: false };
  return true;
}

// The incoming bird reached its zone: { zone, part } once (trigger the physics now), else null.
export function birdDue(bs, nowS) {
  const b = bs && bs.incoming;
  if (!b || b.sent || nowS - b.t0 < BIRD_APPROACH_S - 1e-9) return null;
  b.sent = true;
  return { zone: b.zone, part: b.part };
}

// Where the incoming bird is (pad ENU) for the vehicle pose { enuM, nose, side }, or null.
// u: 0 when it appears, 1 at contact. eye: the camera position in the same ENU frame (optional):
// the bird then comes in from the side of the screen, never along the line of sight.
export function incomingPos(bs, pose, nowS, eye = null) {
  const b = bs && bs.incoming;
  if (!b || !pose) return null;
  const u = Math.min(Math.max((nowS - b.t0) / BIRD_APPROACH_S, 0), 1);
  const c = zonePoint(bs.geom, b.zone, b.part);
  // from the side and a little ahead of its zone, closing in: a camera that frames the whole vehicle
  // sees it coming (straight ahead of the nose would be off the top of the screen)
  const D = Math.max(0.6 * bs.geom.length, 4), d = D * (1 - u), hit = bodyToEnu(pose, c);
  let lat = cross(pose.nose, pose.side);                    // body +z without a camera
  if (eye && eye.every(Number.isFinite)) {
    const across = cross(pose.nose, sub(eye, hit));          // across the screen
    if (len(across) > 1e-6) lat = unit(across);
  }
  const at = (k) => add(hit, add(mul(pose.nose, 0.1 * k), mul(lat, k)));
  return { p: at(d), u, dir: unit(sub(hit, at(D))) };
}

// The physics impact event of a bird strike (ui/server.py event_summary, zone from physics/birds.py):
// knock the bird off the hull at its zone. vel: the vehicle velocity in ENU [m/s] (or null).
export function birdHit(bs, e, pose, nowS, vel = null) {
  if (!bs || !pose) return null;
  const zone = e.zone || (bs.incoming && bs.incoming.zone) || 'nose';
  const p = bodyToEnu(pose, zonePoint(bs.geom, zone, e.part || (bs.incoming && bs.incoming.part)));
  const z = cross(pose.nose, pose.side);
  const kick = unit(add(mul(z, 0.8), mul(pose.side, 0.5)));
  // nearly the vehicle's speed at first, so it is seen sliding down the hull before it drops behind
  const v = add(vel ? mul(vel, 0.97) : [0, 0, 0], mul(kick, 14));
  const q = { p, v, t0: nowS, spin: 7 };
  bs.hit.push(q);
  if (bs.hit.length > 4) bs.hit.shift();
  bs.incoming = null;
  return q;
}

// A low-poly bird: two flapping wings and a body, centred at c, flying along fwd. -> triangle verts.
// face: toward the camera (optional): the wings are then spread across the view, not seen edge-on.
export function birdTris(c, fwd, span, phase, roll = 0, face = null) {
  const f = unit(fwd);
  let ref = Math.abs(f[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1];
  if (face && len(cross(f, face)) > 1e-6 * len(face)) ref = face;
  let side = unit(cross(f, ref)), up = cross(side, f);
  if (roll) {
    const cr = Math.cos(roll), sr = Math.sin(roll);
    [side, up] = [add(mul(side, cr), mul(up, sr)), sub(mul(up, cr), mul(side, sr))];
  }
  // seen from above: a body with a head and a tail, two broad swept wings whose tips sweep
  // forward and back as it flaps (and lift a little out of the plane)
  const h = span / 2, sw = Math.sin(phase), lift = 0.25 * h * sw;
  const P = (x, y, z) => add(c, add(mul(f, x), add(mul(side, y), mul(up, z))));
  const head = P(0.5 * h, 0, 0), tail = P(-0.42 * h, 0, 0), l = P(0.05 * h, -0.1 * h, 0), r = P(0.05 * h, 0.1 * h, 0);
  const fanL = P(-0.6 * h, -0.14 * h, 0), fanR = P(-0.6 * h, 0.14 * h, 0);
  const out = [...head, ...l, ...tail, ...head, ...tail, ...r, ...tail, ...fanL, ...fanR];
  for (const s of [-1, 1]) {
    const rootF = P(0.18 * h, s * 0.08 * h, 0), rootB = P(-0.2 * h, s * 0.08 * h, 0);
    const elbow = P(0.05 * h + 0.12 * h * sw, s * 0.55 * h, lift * 0.5), tip = P(-0.3 * h + 0.3 * h * sw, s * h, lift);
    out.push(...rootF, ...elbow, ...rootB, ...elbow, ...tip, ...rootB);
  }
  return out;
}

// Primitives for renderer._drawFx: [{ mode: 'tris', color, verts }] (empty when nothing to draw).
export function birdPrimitives(bs, pose, nowS, eye = null) {
  if (!bs) return [];
  const dt = bs.lastS === null ? 0 : Math.min(Math.max(nowS - bs.lastS, 0), 0.1);   // 0 while paused
  bs.lastS = nowS;
  const span = birdSpan(bs.geom), verts = [];
  const inc = incomingPos(bs, pose, nowS, eye);
  const face = (p) => (eye ? sub(eye, p) : null);
  if (inc && !bs.incoming.sent) verts.push(...birdTris(inc.p, inc.dir, span, nowS * 14, 0, face(inc.p)));
  else if (bs.incoming && nowS - bs.incoming.t0 > BIRD_APPROACH_S + BIRD_LOST_S) bs.incoming = null;
  else if (inc) verts.push(...birdTris(inc.p, inc.dir, span, 0.4, 0, face(inc.p)));   // at the hull, waiting for the hit
  bs.hit = bs.hit.filter((q) => nowS - q.t0 < BIRD_FALL_S);
  for (const q of bs.hit) {
    q.v = add(mul(q.v, Math.exp(-0.5 * dt)), [0, 0, -G * dt]);
    q.p = add(q.p, mul(q.v, dt));
    if (q.p[2] < 0.2) {
      q.p = [q.p[0], q.p[1], 0.2];
      q.v = [0, 0, 0];
    }
    verts.push(...birdTris(q.p, len(q.v) > 0.1 ? q.v : [1, 0, 0], span, 0.6, (nowS - q.t0) * q.spin, face(q.p)));
  }
  return verts.length && verts.every(Number.isFinite) ? [{ mode: 'tris', color: [...BIRD_RGB, 1], verts }] : [];
}
