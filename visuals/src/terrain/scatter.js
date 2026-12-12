// Trees and rocks on the ground near the camera, as low-poly meshes in the terrain format
// (positions/normals/colors/indices, metres, relative to the sea-level point below `center`), so
// the renderer draws them with the terrain program, haze and lighting included. Split into
// chunks of < 65k vertices (Uint16 indices); cells are filled nearest first.
//
// Placement is fixed to the planet: a latitude/longitude grid of `cellM` cells, each row spaced
// for its own latitude, and a hash of the cell index decides what grows there. Rebuilding around
// a new centre puts every tree back in the same spot. Green, moist land grows forest (cones at
// altitude, round crowns lower down); high or dry ground gets rocks; snow and water get nothing.

import { add, sub, scale, cross, normalize, dot } from '../core/math.js';

const clamp01 = (x) => (x < 0 ? 0 : x > 1 ? 1 : x);
const smooth = (a, b, x) => {
  const t = clamp01((x - a) / (b - a));
  return t * t * (3 - 2 * t);
};
// Integer cell hash -> [0, 1). k picks independent values from the same cell.
function hash(i, j, k) {
  let h = Math.imul(i | 0, 374761393) ^ Math.imul(j | 0, 668265263) ^ Math.imul(k, 2246822519);
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
}

const MAX_VERTS = 65000; // per chunk (Uint16 indices)
const TRUNK = [0.32, 0.24, 0.16];
const ROCK = [0.42, 0.4, 0.37];

// terrain: createEarthTerrain(); center: unit direction (body frame); R: radius [m].
// opts: { radiusM, cellM, maxTrees, clear: [{ dir, radiusM }] (open ground kept free, e.g. around
// placed rockets) }. Returns { chunks: [{ positions, normals, colors, indices }],
// origin, center, radiusM, trees }, or null when nothing grows (open sea, ice).
export function buildScatter(terrain, center, R, opts = {}) {
  const radiusM = opts.radiusM ?? 1400, cell = opts.cellM ?? 22, maxTrees = opts.maxTrees ?? 7000;
  const c = normalize(center), origin = scale(c, R);
  const lat0 = Math.asin(Math.max(-1, Math.min(1, c[1]))), lon0 = Math.atan2(c[0], c[2]);
  const dLat = cell / R, n = Math.ceil(radiusM / cell), maxAngle = radiusM / R;
  const clear = (opts.clear || []).map((k) => ({ dir: normalize(k.dir), cos: Math.cos(k.radiusM / R) }));
  const chunks = [];
  let pos = [], nrm = [], col = [], idx = [];
  const flush = () => {
    if (idx.length) {
      chunks.push({ positions: new Float32Array(pos), normals: new Float32Array(nrm), colors: new Float32Array(col), indices: new Uint16Array(idx) });
    }
    pos = []; nrm = []; col = []; idx = [];
  };
  let trees = 0;

  const vert = (p, nn, rgb) => {
    pos.push(p[0], p[1], p[2]);
    nrm.push(nn[0], nn[1], nn[2]);
    col.push(rgb[0], rgb[1], rgb[2], 0);
    return pos.length / 3 - 1;
  };
  // Ring of k vertices at height y around the local up axis, radius r.
  const ring = (base, up, e, nth, y, r, k, rgb, slope, phase) => {
    const first = pos.length / 3;
    for (let q = 0; q < k; q++) {
      const a = phase + (2 * Math.PI * q) / k;
      const out = add(scale(e, Math.cos(a)), scale(nth, Math.sin(a)));
      vert(add(base, add(scale(up, y), scale(out, r))), normalize(add(out, scale(up, slope))), rgb);
    }
    return first;
  };
  const fan = (ringStart, k, apex) => {
    for (let q = 0; q < k; q++) idx.push(ringStart + q, ringStart + ((q + 1) % k), apex);
  };
  const band = (a0, a1, k) => {
    for (let q = 0; q < k; q++) {
      const q1 = (q + 1) % k;
      idx.push(a0 + q, a0 + q1, a1 + q, a1 + q, a0 + q1, a1 + q1);
    }
  };

  // Candidate cells inside the radius, nearest first (so a tree cap thins the far edge only).
  const cells = [];
  for (let i = Math.round(lat0 / dLat) - n; i <= Math.round(lat0 / dLat) + n; i++) {
    const rowLat = i * dLat;
    const dLon = cell / (R * Math.max(Math.cos(rowLat), 1e-3));
    const m = Math.min(Math.ceil(radiusM / (R * dLon)) + 1, 4 * n);
    const jc = Math.round(lon0 / dLon);
    for (let j = jc - m; j <= jc + m; j++) {
      if (hash(i, j, 3) > 0.92) continue; // cheap early out: most cells stay empty at the densest
      const lat = rowLat + (hash(i, j, 1) - 0.5) * dLat, lon = (j + hash(i, j, 2) - 0.5) * dLon;
      const d = [Math.cos(lat) * Math.sin(lon), Math.sin(lat), Math.cos(lat) * Math.cos(lon)];
      const ang = Math.acos(Math.min(1, dot(d, c)));
      if (ang <= maxAngle && !clear.some((k) => dot(d, k.dir) > k.cos)) cells.push({ i, j, d, ang });
    }
  }
  cells.sort((a, b) => a.ang - b.ang);

  for (const { i, j, d, ang } of cells) {
    {
      const roll = hash(i, j, 3);
      const s = terrain.sample(d[0], d[1], d[2]);
      if (s.water) continue;
      const k = s.color;
      if (k[0] > 0.8 && k[1] > 0.8 && k[2] > 0.8) continue; // snow and ice
      const green = clamp01((k[1] - k[0]) * 6 + (s.patchy || 0) * 2.5) * smooth(0.25, 0.5, s.moist ?? 0.5);
      const pTree = 0.85 * green * (1 - smooth(1900, 2900, s.heightM));
      const pRock = 0.02 + 0.12 * smooth(1000, 3000, s.heightM) + 0.06 * (1 - green);
      const isTree = roll < pTree && trees < maxTrees;
      if (!isTree && roll > pTree + pRock) continue;
      if (pos.length / 3 > MAX_VERTS - 40) flush();

      const up = d;
      const ref = Math.abs(up[1]) < 0.99 ? [0, 1, 0] : [1, 0, 0];
      const e = normalize(cross(ref, up)), nth = cross(up, e);
      // Far trees sit on a coarser mesh: sink the base a little so none float above it.
      const sink = 1 + ang * R * 0.004;
      const base = sub(scale(d, R + s.heightM - sink), origin);
      const size = 0.6 + hash(i, j, 4) * 0.8, phase = hash(i, j, 5) * 6.283;
      const shade = 0.75 + hash(i, j, 6) * 0.5;
      if (isTree) {
        trees++;
        const conifer = s.heightM > 900 || hash(i, j, 7) < 0.35;
        const leaf = conifer ? [0.1 * shade, 0.2 * shade, 0.09 * shade] : [0.16 * shade, 0.27 * shade, 0.1 * shade];
        const H = (conifer ? 16 : 11) * size;
        const t0 = ring(base, up, e, nth, 0, 0.35 * size, 4, TRUNK, 0, phase);
        const t1 = ring(base, up, e, nth, sink + H * 0.35, 0.3 * size, 4, TRUNK, 0, phase);
        band(t0, t1, 4);
        if (conifer) {
          // Two stacked cones.
          for (const [y0, h, r] of [[0.25, 0.5, 0.32], [0.55, 0.45, 0.22]]) {
            const rs = ring(base, up, e, nth, sink + H * y0, H * r, 6, leaf, 0.5, phase);
            fan(rs, 6, vert(add(base, scale(up, sink + H * (y0 + h))), up, leaf));
          }
        } else {
          // Round crown: two rings between a bottom and a top point.
          const y = sink + H * 0.6, r = H * 0.36;
          const lo = ring(base, up, e, nth, y - r * 0.45, r * 0.9, 6, leaf, -0.6, phase);
          const hi = ring(base, up, e, nth, y + r * 0.35, r * 0.85, 6, leaf, 0.6, phase + 0.5);
          band(lo, hi, 6);
          const bottom = vert(add(base, scale(up, y - r)), scale(up, -1), leaf), top = vert(add(base, scale(up, y + r)), up, leaf);
          for (let q = 0; q < 6; q++) idx.push(lo + ((q + 1) % 6), lo + q, bottom);
          fan(hi, 6, top);
        }
      } else {
        // Rock: a low lump with an uneven outline (ring radii and heights jittered per vertex).
        const r = (0.5 + size * 1.4) * (1 + smooth(1500, 3000, s.heightM));
        const rgb = ROCK.map((v) => v * shade);
        const first = pos.length / 3;
        for (let q = 0; q < 7; q++) {
          const a = phase + (2 * Math.PI * q) / 7, rq = r * (0.6 + 0.7 * hash(i, j, 10 + q));
          const out = add(scale(e, Math.cos(a)), scale(nth, Math.sin(a)));
          vert(add(base, add(scale(up, sink + r * 0.2 * hash(i, j, 20 + q)), scale(out, rq))), normalize(add(out, scale(up, 0.8))), rgb);
        }
        const top = add(scale(e, (hash(i, j, 8) - 0.5) * r), scale(nth, (hash(i, j, 9) - 0.5) * r));
        fan(first, 7, vert(add(base, add(scale(up, sink + r * (0.4 + 0.3 * size)), scale(top, 0.4))), up, rgb));
      }
    }
  }
  flush();
  if (!chunks.length) return null;
  return { chunks, origin, center: c, radiusM, trees };
}

// Rebuild after moving a quarter of the radius.
export function scatterIsStale(sc, center, R) {
  if (!sc) return true;
  return Math.acos(Math.min(1, dot(sc.center, normalize(center)))) * R > sc.radiusM * 0.25;
}
