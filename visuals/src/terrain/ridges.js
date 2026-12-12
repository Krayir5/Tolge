// Lightweight mountain ranges on the horizon: two rings of ridge silhouettes (about 22 km and
// 38 km out) around the main base, the single launch site (ridgeAnchor); none elsewhere. In the terrain mesh format (surfacePatch.js), so renderer.js draws them with the
// ground's own shader, haze and night floor. A few thousand vertices, no heavy 3D terrain mesh.
// Anchored to the pad, they stay put through a launch: the rocket climbs away from them, they do
// not follow it or vanish. A low-frequency mask breaks each ring into separate ranges with
// valleys between, so from altitude they read as ranges, not as a circular wall.
//
// Visual only: physics/ground.py knows nothing of them (as the trees and rocks of scatter.js).
// The profile is a function of the world direction of each crest point, so a rebuild around a
// nearby point draws nearly the same horizon. Ridges flatten over the sea and near launch pads.
//
// buildRidges(terrain, center, R, opts) -> { positions, normals, colors, indices, origin, center,
//   crest: Float32Array (line pairs, metres relative to origin) } | null (nothing on land around)

import { add, sub, scale, cross, dot, normalize } from '../core/math.js';

export const RIDGE_LAYERS = [
  { distM: 22000, halfM: 5000, baseM: 500, ampM: 1700, seed: 1 },
  { distM: 38000, halfM: 8000, baseM: 900, ampM: 2600, seed: 7 },
];
export const SNOW_M = 2600;          // crests above this height above sea level turn white
export const PAD_CLEAR_M = 9000;     // no ridge within this distance of a launch pad
export const ANCHOR_RANGE_M = 300000; // a pad within this distance of the camera's ground point anchors the ranges
export const RANGE_COVER = 0.45;      // about this share of each ring is mountains, the rest valleys
const ROCK = [0.44, 0.41, 0.37], SNOW = [0.86, 0.88, 0.92];

// Smooth deterministic value noise on the unit sphere (0..1), four octaves.
function hash3(x, y, z, s) {
  const h = Math.sin(x * 127.1 + y * 311.7 + z * 74.7 + s * 19.19) * 43758.5453;
  return h - Math.floor(h);
}
function vnoise(x, y, z, s) {
  const xi = Math.floor(x), yi = Math.floor(y), zi = Math.floor(z);
  const f = (t) => t * t * (3 - 2 * t);
  const fx = f(x - xi), fy = f(y - yi), fz = f(z - zi);
  const l = (a, b, t) => a + (b - a) * t;
  const c = (dx, dy, dz) => hash3(xi + dx, yi + dy, zi + dz, s);
  return l(l(l(c(0, 0, 0), c(1, 0, 0), fx), l(c(0, 1, 0), c(1, 1, 0), fx), fy),
    l(l(c(0, 0, 1), c(1, 0, 1), fx), l(c(0, 1, 1), c(1, 1, 1), fx), fy), fz);
}
export function ridgeNoise(d, seed = 0) {
  let s = 0, w = 0, a = 1, k = 1400;  // ~28 km, ~11 km, ~4 km, ~1.8 km features on Earth
  for (let i = 0; i < 4; i++, a *= 0.5, k *= 2.5) {
    s += a * vnoise(d[0] * k, d[1] * k, d[2] * k, seed + i);
    w += a;
  }
  const n = s / w;
  return Math.pow(1 - Math.abs(n * 2 - 1), 1.6);   // folded: sharp peaks, broad valleys
}

// Unit direction at angular distance th from c along azimuth ph (east, north: tangent frame).
const along = (c, east, north, th, ph) =>
  add(scale(c, Math.cos(th)), scale(add(scale(east, Math.cos(ph)), scale(north, Math.sin(ph))), Math.sin(th)));

export function buildRidges(terrain, center, R, { segments = 256, pads = [], layers = RIDGE_LAYERS } = {}) {
  const c = normalize(center);
  const ref = Math.abs(c[1]) < 0.99 ? [0, 1, 0] : [1, 0, 0];
  const east = normalize(cross(ref, c)), north = cross(c, east);
  const origin = scale(c, R);
  const padDirs = pads.map((p) => normalize(p.dir || p));
  const P = [], N = [], C = [], idx = [], crest = [];
  let any = false;
  for (const L of layers) {
    // Crest height above the local ground, per azimuth: zero over the sea and near pads,
    // then a 3-tap smoothing so a coast does not cut a cliff into the range.
    const raw = [], ground = [];
    // Range mask: ~25 km cells of noise, thresholded at this ring's own percentile so about
    // RANGE_COVER of it stands up wherever it is (no site gets an empty or a full ring).
    const dirs = [], mv = [];
    for (let j = 0; j < segments; j++) {
      const d = along(c, east, north, L.distM / R, (2 * Math.PI * j) / segments);
      dirs.push(d);
      mv.push(vnoise(d[0] * 250, d[1] * 250, d[2] * 250, L.seed + 50));
    }
    const lo = [...mv].sort((a, b) => a - b)[Math.floor(segments * (1 - RANGE_COVER))] - 0.06;
    for (let j = 0; j < segments; j++) {
      const d = dirs[j];
      const mask = Math.min(1, Math.max(0, (mv[j] - lo) / 0.12));
      const s = terrain.sample(d[0], d[1], d[2]);
      const g = s.water ? 0 : Math.max(s.heightM, 0);
      let w = s.water ? 0 : 1;
      for (const q of padDirs) {
        const dist = Math.acos(Math.min(1, Math.max(-1, dot(q, d)))) * R;
        w *= Math.min(1, Math.max(0, (dist - PAD_CLEAR_M) / PAD_CLEAR_M));
      }
      raw.push(w * mask * mask * (3 - 2 * mask) * (L.baseM + L.ampM * ridgeNoise(d, L.seed)));
      ground.push(g);
    }
    const H = raw.map((h, j) => (raw[(j + segments - 1) % segments] + 2 * h + raw[(j + 1) % segments]) / 4);
    if (H.some((h) => h > 50)) any = true;
    const base = P.length;
    for (let j = 0; j < segments; j++) {
      const ph = (2 * Math.PI * j) / segments;
      const g = ground[j], h = H[j];
      // Cross-section: front foot, crest, back foot (the feet sink 60 m so no gap shows).
      const rows = [[L.distM - L.halfM, g - 60], [L.distM, g + h], [L.distM + L.halfM, g - 60]];
      for (const [dm, hm] of rows) {
        const d = along(c, east, north, dm / R, ph);
        P.push(sub(scale(d, R + hm), origin));
        const alt = hm;
        const snow = Math.min(1, Math.max(0, (alt - SNOW_M) / 500));
        C.push([...ROCK.map((v, q) => v + (SNOW[q] - v) * snow), 0]);
      }
      const k = base + j * 3, k1 = base + ((j + 1) % segments) * 3;
      idx.push(k, k1, k + 1, k1, k1 + 1, k + 1, k + 1, k1 + 1, k + 2, k1 + 1, k1 + 2, k + 2);
      if (h > 50 || H[(j + 1) % segments] > 50) crest.push(...P[k + 1], ...sub(scale(along(c, east, north, L.distM / R, (2 * Math.PI * (j + 1)) / segments), R + ground[(j + 1) % segments] + H[(j + 1) % segments]), origin));
    }
    // Normals: across (foot to foot) × along the ring, turned to face up.
    for (let j = 0; j < segments; j++) {
      const k = base + j * 3, kp = base + ((j + 1) % segments) * 3, km = base + ((j + segments - 1) % segments) * 3;
      for (let r = 0; r < 3; r++) {
        const alongV = sub(P[kp + r], P[km + r]);
        const across = r === 1 ? sub(P[k + 2], P[k]) : r === 0 ? sub(P[k + 1], P[k]) : sub(P[k + 2], P[k + 1]);
        let n = normalize(cross(across, alongV));
        const up = normalize(add(P[k + r], origin));
        if (!n.every(Number.isFinite)) n = up;
        if (dot(n, up) < 0) n = scale(n, -1);
        N[k + r] = n;
      }
    }
  }
  if (!any) return null;
  const positions = new Float32Array(P.length * 3), normals = new Float32Array(P.length * 3), colors = new Float32Array(P.length * 4);
  P.forEach((p, k) => {
    positions.set(p, k * 3);
    normals.set(N[k], k * 3);
    colors.set(C[k], k * 4);
  });
  return { positions, normals, colors, indices: new Uint16Array(idx), origin, center: c, crest: new Float32Array(crest) };
}

// Where the main base's surroundings (ranges, trees) stand: the nearest launch pad within
// ANCHOR_RANGE_M of the point below the camera, fixed through a whole launch; null when the
// camera is away from the base (the ground there stays plain: no props around other points).
export function ridgeAnchor(below, pads, R) {
  const b = normalize(below);
  let best = null, bestM = ANCHOR_RANGE_M;
  for (const p of pads) {
    const d = normalize(p.dir || p);
    const m = Math.acos(Math.min(1, Math.max(-1, dot(d, b)))) * R;
    if (m <= bestM) [best, bestM] = [d, m];
  }
  return best;
}

// Rebuild when the anchor has moved more than ~4 km (the base moved).
export function ridgesAreStale(ridges, anchor, R, moveM = 4000) {
  if (!ridges) return true;
  return Math.acos(Math.min(1, dot(ridges.center, normalize(anchor)))) * R > moveM;
}
