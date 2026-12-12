// Procedural equirectangular textures, baked once on the CPU at startup.
// Output: { width, height, data: Uint8Array RGBA, meta }.
//   RGB = albedo (sRGB-ish), A = height (0..1) for bump shading,
//   except "clouds" where A = coverage (alpha).
// Row 0 is the south pole (v = 0), matching core/geometry.js createSphere().
//
// To add a new look: write a recipe function below and register it in `recipes`.
// To use an image instead, set `texture.url` in the body config (see render/renderer.js).

import { createNoise3, mulberry32 } from './noise.js';
import { geoAt } from '../terrain/continents.js';

const clamp01 = (x) => (x < 0 ? 0 : x > 1 ? 1 : x);
const smoothstep = (a, b, x) => {
  const t = clamp01((x - a) / (b - a));
  return t * t * (3 - 2 * t);
};
const mix3 = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];

// Unit direction for every pixel centre.
export function sphereDirections(w, h) {
  const dirs = new Float32Array(w * h * 3);
  for (let j = 0; j < h; j++) {
    const lat = -Math.PI / 2 + ((j + 0.5) / h) * Math.PI;
    const cl = Math.cos(lat), sl = Math.sin(lat);
    for (let i = 0; i < w; i++) {
      const lon = -Math.PI + ((i + 0.5) / w) * 2 * Math.PI;
      const k = (j * w + i) * 3;
      dirs[k] = cl * Math.sin(lon);
      dirs[k + 1] = sl;
      dirs[k + 2] = cl * Math.cos(lon);
    }
  }
  return dirs;
}

// Approximate quantile via a 1024-bin histogram (fast, good enough for thresholds).
export function quantile(arr, q) {
  let lo = Infinity, hi = -Infinity;
  for (const v of arr) {
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  if (hi === lo) return lo;
  const bins = new Uint32Array(1024);
  const s = 1023 / (hi - lo);
  for (const v of arr) bins[Math.floor((v - lo) * s)]++;
  const target = q * arr.length;
  let acc = 0;
  for (let b = 0; b < 1024; b++) {
    acc += bins[b];
    if (acc >= target) return lo + b / s;
  }
  return hi;
}

function normalizeInPlace(arr) {
  let lo = Infinity, hi = -Infinity;
  for (const v of arr) {
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  const s = hi > lo ? 1 / (hi - lo) : 0;
  for (let i = 0; i < arr.length; i++) arr[i] = (arr[i] - lo) * s;
}

// Stamps impact craters into `height` and brightens fresh ejecta in `bright`.
// Radii are angular (radians); the power-law draw makes most craters small.
export function addCraters(height, bright, dirs, w, h, rand, opts) {
  const { count, minRadius, maxRadius, depth = 1, freshFraction = 0.15 } = opts;
  for (let n = 0; n < count; n++) {
    const z = 2 * rand() - 1, t = 2 * Math.PI * rand(), rr = Math.sqrt(1 - z * z);
    const c = [rr * Math.sin(t), z, rr * Math.cos(t)];
    const r = minRadius * Math.pow(maxRadius / minRadius, Math.pow(rand(), 3));
    const fresh = rand() < freshFraction;
    const reach = r * (fresh ? 2.6 : 1.6);
    const cosReach = Math.cos(reach);
    const craterDepth = 0.4 * r * depth;
    const floor = r > 0.04 ? -0.7 : -1; // big craters get flat floors
    const lat0 = Math.asin(c[1]), lon0 = Math.atan2(c[0], c[2]);
    const j0 = Math.max(0, Math.floor(((lat0 - reach + Math.PI / 2) / Math.PI) * h));
    const j1 = Math.min(h - 1, Math.ceil(((lat0 + reach + Math.PI / 2) / Math.PI) * h));
    for (let j = j0; j <= j1; j++) {
      const lat = -Math.PI / 2 + ((j + 0.5) / h) * Math.PI;
      const dLon = reach / Math.max(Math.cos(lat), 1e-3);
      let i0 = 0, i1 = w - 1;
      if (dLon < Math.PI) {
        i0 = Math.floor(((lon0 - dLon + Math.PI) / (2 * Math.PI)) * w);
        i1 = Math.ceil(((lon0 + dLon + Math.PI) / (2 * Math.PI)) * w);
      }
      for (let ii = i0; ii <= i1; ii++) {
        const i = ((ii % w) + w) % w;
        const p = j * w + i, k = p * 3;
        const cd = dirs[k] * c[0] + dirs[k + 1] * c[1] + dirs[k + 2] * c[2];
        if (cd < cosReach) continue;
        const x = Math.acos(Math.min(1, cd)) / r;
        let dh;
        if (x < 1) dh = Math.max(x * x - 1, floor);
        else dh = 0.25 * Math.exp(-(x - 1) * 3);
        dh += 0.35 * Math.exp(-(((x - 1) / 0.22) ** 2)); // raised rim
        height[p] += dh * craterDepth;
        if (fresh) bright[p] += 0.22 * Math.exp(-((x / 1.9) ** 2));
      }
    }
  }
}

function pack(w, h, rgb, alpha) {
  const data = new Uint8Array(w * h * 4);
  for (let p = 0; p < w * h; p++) {
    data[p * 4] = clamp01(rgb[p * 3]) * 255;
    data[p * 4 + 1] = clamp01(rgb[p * 3 + 1]) * 255;
    data[p * 4 + 2] = clamp01(rgb[p * 3 + 2]) * 255;
    data[p * 4 + 3] = clamp01(alpha[p]) * 255;
  }
  return data;
}

function moon(w, h, o) {
  const {
    seed = 3, craters = 1400, mariaAmount = 0.3, nearSideBias = 0.6,
    highlandColor = [0.66, 0.64, 0.6], mariaColor = [0.3, 0.3, 0.31], craterDepth = 1.6, maxCraterRadius = 0.07,
  } = o;
  const N = createNoise3(seed), rand = mulberry32(seed * 7 + 1);
  const dirs = sphereDirections(w, h), n = w * h;
  const base = new Float32Array(n), maria = new Float32Array(n), height = new Float32Array(n);
  const bright = new Float32Array(n);
  for (let p = 0; p < n; p++) {
    const x = dirs[p * 3], y = dirs[p * 3 + 1], z = dirs[p * 3 + 2];
    base[p] = N.fbm(x * 3, y * 3, z * 3, 5);
    // Maria cluster on the near side (+z faces the parent planet when tidally locked).
    maria[p] = N.fbm(x * 1.4 + 5, y * 1.4 + 1, z * 1.4 + 2, 4) + nearSideBias * 0.12 * z;
  }
  const mThreshold = quantile(maria, 1 - mariaAmount);
  const rgb = new Float32Array(n * 3);
  for (let p = 0; p < n; p++) {
    const x = dirs[p * 3], y = dirs[p * 3 + 1], z = dirs[p * 3 + 2];
    const m = smoothstep(mThreshold - 0.015, mThreshold + 0.035, maria[p]);
    const fine = N.fbm(x * 14, y * 14, z * 14, 3);
    height[p] = base[p] * 0.35 + fine * 0.08 - m * 0.06;
    maria[p] = m;
  }
  addCraters(height, bright, dirs, w, h, rand, {
    count: craters, minRadius: 0.003, maxRadius: maxCraterRadius, depth: craterDepth, freshFraction: 0.12,
  });
  for (let p = 0; p < n; p++) {
    const shade = 0.82 + (base[p] - 0.5) * 0.9;
    const c = mix3(highlandColor, mariaColor, maria[p]);
    const b = bright[p] * (1 - maria[p] * 0.4);
    rgb[p * 3] = c[0] * shade + b;
    rgb[p * 3 + 1] = c[1] * shade + b;
    rgb[p * 3 + 2] = c[2] * shade + b;
  }
  normalizeInPlace(height);
  return { data: pack(w, h, rgb, height), meta: {} };
}

// Earth's large-scale fields at a unit direction: elevation (sea level at EARTH_SEA_E), moisture
// (0..1), ice cover (0..1) and relief (0..~1.2: mountains and plateaus, ×~6.5 km on the ground). The real continents and their landforms (terrain/continents.js)
// set the shape; noise breaks up coastlines and adds relief. Shared with terrain/earthTerrain.js
// so close-up terrain matches the baked texture.
export const EARTH_SEA_E = 0.5;
export function earthFields(N, x, y, z) {
  const g = geoAt(x, y, z);
  const n = N.fbm(x * 3 + 9, y * 3, z * 3, 6) - 0.5; // ~±0.15
  const r = N.fbm(x * 14 + 2, y * 14 + 5, z * 14 + 8, 4); // splits ranges into massifs and valleys
  const land = smoothstep(0.5, 0.65, g.shore);
  const relief = land * g.mount * (0.6 + 0.6 * r);
  const elev = EARTH_SEA_E + (g.shore - 0.5) * 0.16 + (g.wide - 0.5) * 0.12 + n * 0.12 // coast, shelf, breakup
    + relief * 0.55 + land * (Math.max(n, 0) * 0.15 + g.wide * 0.03); // ranges, hills, inland rise
  // Climate zones read with a noise-warped lookup (~5°) so deserts and forests get ragged edges.
  const wx = (N.fbm(x * 4 + 1, y * 4, z * 4, 4) - 0.5) * 0.3, wz = (N.fbm(x * 4, y * 4 + 3, z * 4, 4) - 0.5) * 0.3;
  const qx = x + wx, qy = y + wz * 0.5, qz = z + wz, ql = Math.hypot(qx, qy, qz);
  const z2 = geoAt(qx / ql, qy / ql, qz / ql);
  g.dry = z2.dry;
  g.wet = z2.wet;
  const nm = N.fbm(x * 2.3 + 3, y * 2.3 + 7, z * 2.3 + 1, 4) + (N.fbm(x * 9 + 4, y * 9, z * 9 + 6, 4) - 0.5) * 0.6;
  const moist = clamp01(0.55 + (nm - 0.5) * 0.6 + g.wet * 0.4 - g.dry * 0.7);
  return { elev, moist, ice: g.ice, relief };
}

export const EARTH_SEA_H = 0.3; // stored alpha at the coastline; the shader uses it as the ocean mask

// Albedo and stored height for one point. t = { sea, top, bottom } elevation thresholds;
// absLat in radians. Returns [r, g, b, height01].
// iceCover (0..1): ice sheets from the geography, on top of the polar caps by latitude.
export function earthColor(e, moist, absLat, t, iceLat, iceCover = 0) {
  const SEA_H = EARTH_SEA_H;
  let c, hh;
  if (e < t.sea) {
    const d = clamp01((t.sea - e) / (t.sea - t.bottom));
    c = mix3([0.07, 0.27, 0.42], [0.02, 0.06, 0.18], Math.sqrt(d));
    hh = SEA_H * (1 - d);
  } else {
    const a = clamp01((e - t.sea) / (t.top - t.sea));
    const dryBelt = Math.exp(-(((absLat - 0.42) / 0.16) ** 2)) * 0.12;
    const wet = smoothstep(0.4, 0.6, moist - dryBelt + 0.05);
    c = mix3([0.6, 0.5, 0.32], [0.14, 0.3, 0.11], wet);
    c = mix3(c, [0.42, 0.36, 0.3], smoothstep(0.35, 0.7, a));
    c = mix3(c, [0.92, 0.93, 0.95], smoothstep(0.8, 0.95, a));
    hh = SEA_H + 0.02 + (1 - SEA_H - 0.02) * a;
  }
  const ice = Math.max(iceCover, smoothstep(iceLat - 0.05, iceLat + 0.05, absLat + (moist - 0.5) * 0.25));
  if (ice > 0) {
    c = mix3(c, [0.93, 0.95, 0.98], ice);
    if (e < t.sea) hh = SEA_H + 0.01 * ice; // sea ice is not shiny
  }
  return [c[0], c[1], c[2], hh];
}

function earth(w, h, o) {
  const { seed = 7, iceLatitudeDeg = 68 } = o;
  const N = createNoise3(seed);
  const dirs = sphereDirections(w, h), n = w * h;
  const elev = new Float32Array(n), moist = new Float32Array(n), iceC = new Float32Array(n);
  for (let p = 0; p < n; p++) {
    const f = earthFields(N, dirs[p * 3], dirs[p * 3 + 1], dirs[p * 3 + 2]);
    elev[p] = f.elev;
    moist[p] = f.moist;
    iceC[p] = f.ice;
  }
  // Sea level is fixed by the coastlines (terrain/continents.js), ~71 % ocean like the real Earth.
  const thresholds = { sea: EARTH_SEA_E, top: quantile(elev, 0.9995), bottom: quantile(elev, 0.001) };
  const rgb = new Float32Array(n * 3), height = new Float32Array(n);
  const iceLat = (iceLatitudeDeg * Math.PI) / 180;
  for (let p = 0; p < n; p++) {
    const c = earthColor(elev[p], moist[p], Math.abs(Math.asin(dirs[p * 3 + 1])), thresholds, iceLat, iceC[p]);
    rgb[p * 3] = c[0];
    rgb[p * 3 + 1] = c[1];
    rgb[p * 3 + 2] = c[2];
    height[p] = c[3];
  }
  return { data: pack(w, h, rgb, height), meta: { seaLevel: EARTH_SEA_H, thresholds } };
}

function clouds(w, h, o) {
  const { seed = 11, coverage = 0.45 } = o;
  const N = createNoise3(seed);
  const dirs = sphereDirections(w, h), n = w * h;
  const raw = new Float32Array(n);
  for (let p = 0; p < n; p++) {
    const x = dirs[p * 3], y = dirs[p * 3 + 1], z = dirs[p * 3 + 2];
    const warp = N.fbm(x * 3, y * 3, z * 3, 3) - 0.5;
    // Stretch along longitude a little so clouds look wind-sheared.
    raw[p] = N.fbm(x * 2.5 + warp * 2, y * 5 + warp, z * 2.5 - warp * 2, 6);
  }
  const t0 = quantile(raw, 1 - coverage), t1 = quantile(raw, 0.97);
  const rgb = new Float32Array(n * 3).fill(0.96);
  const alpha = raw.map((v) => smoothstep(t0, t1, v) * 0.9);
  return { data: pack(w, h, rgb, alpha), meta: {} };
}

function mars(w, h, o) {
  const { seed = 17, craters = 300 } = o;
  const N = createNoise3(seed), rand = mulberry32(seed * 3);
  const dirs = sphereDirections(w, h), n = w * h;
  const dark = new Float32Array(n), height = new Float32Array(n), bright = new Float32Array(n);
  for (let p = 0; p < n; p++) {
    const x = dirs[p * 3], y = dirs[p * 3 + 1], z = dirs[p * 3 + 2];
    dark[p] = N.fbm(x * 1.8 + 4, y * 1.8, z * 1.8, 5);
    height[p] = N.fbm(x * 2.5, y * 2.5 + 3, z * 2.5, 6) * 0.5;
  }
  const t = quantile(dark, 0.68);
  addCraters(height, bright, dirs, w, h, rand, { count: craters, minRadius: 0.004, maxRadius: 0.08, depth: 1 });
  const rgb = new Float32Array(n * 3);
  for (let p = 0; p < n; p++) {
    const lat = Math.abs(Math.asin(dirs[p * 3 + 1]));
    let c = mix3([0.74, 0.4, 0.21], [0.36, 0.2, 0.13], smoothstep(t - 0.02, t + 0.05, dark[p]));
    c = mix3(c, [0.93, 0.9, 0.86], smoothstep(1.3, 1.38, lat + (dark[p] - 0.5) * 0.3));
    rgb.set(c.map((v) => v + bright[p] * 0.3), p * 3);
  }
  normalizeInPlace(height);
  return { data: pack(w, h, rgb, height), meta: {} };
}

function venus(w, h, o) {
  const { seed = 23 } = o;
  const N = createNoise3(seed);
  const dirs = sphereDirections(w, h), n = w * h;
  const rgb = new Float32Array(n * 3), height = new Float32Array(n).fill(0.5);
  for (let p = 0; p < n; p++) {
    const x = dirs[p * 3], y = dirs[p * 3 + 1], z = dirs[p * 3 + 2];
    const swirl = N.fbm(x * 3, y * 3, z * 3, 3) - 0.5;
    const band = N.fbm(x * 1.5 + swirl, y * 7, z * 1.5 - swirl, 5);
    rgb.set(mix3([0.72, 0.55, 0.32], [0.95, 0.85, 0.62], smoothstep(0.35, 0.65, band)), p * 3);
  }
  return { data: pack(w, h, rgb, height), meta: {} };
}

function rocky(w, h, o) {
  const { seed = 21, craters = 160, color = [0.45, 0.4, 0.35] } = o;
  const N = createNoise3(seed), rand = mulberry32(seed * 5);
  const dirs = sphereDirections(w, h), n = w * h;
  const height = new Float32Array(n), bright = new Float32Array(n), rgb = new Float32Array(n * 3);
  for (let p = 0; p < n; p++) {
    const x = dirs[p * 3], y = dirs[p * 3 + 1], z = dirs[p * 3 + 2];
    height[p] = N.fbm(x * 4, y * 4, z * 4, 5) * 0.4;
  }
  addCraters(height, bright, dirs, w, h, rand, { count: craters, minRadius: 0.02, maxRadius: 0.35, depth: 0.8 });
  for (let p = 0; p < n; p++) {
    const s = 0.8 + height[p] * 0.6 + bright[p];
    rgb.set(color.map((v) => v * s), p * 3);
  }
  normalizeInPlace(height);
  return { data: pack(w, h, rgb, height), meta: {} };
}

export const recipes = { moon, earth, clouds, mars, venus, rocky };

// `spec` is a body's `texture` config ({ type, ...params }); width is 2 x height.
export function bakeTexture(spec, height) {
  const recipe = recipes[spec.type];
  if (!recipe) throw new Error(`unknown texture type "${spec.type}"`);
  const width = height * 2;
  const { data, meta } = recipe(width, height, spec);
  return { width, height, data, meta };
}

// Seamless square detail tile (RGBA, A = height) repeated many times over a body when the
// camera is close, so the surface stays sharp below the resolution of the global texture.
// Value noise on a lattice that wraps every `cells`, plus small craters, both periodic.
export function bakeDetailTile(size = 256, seed = 31) {
  const rand = mulberry32(seed);
  const height = new Float32Array(size * size);
  for (let o = 0, cells = 8, amp = 1; o < 5; o++, cells *= 2, amp *= 0.5) {
    const lattice = Float32Array.from({ length: cells * cells }, () => rand());
    const at = (x, y) => lattice[((y % cells) * cells) + (x % cells)];
    for (let j = 0; j < size; j++) {
      for (let i = 0; i < size; i++) {
        const fx = (i / size) * cells, fy = (j / size) * cells;
        const x0 = Math.floor(fx), y0 = Math.floor(fy);
        const tx = smoothstep(0, 1, fx - x0), ty = smoothstep(0, 1, fy - y0);
        const a = at(x0, y0) + (at(x0 + 1, y0) - at(x0, y0)) * tx;
        const b = at(x0, y0 + 1) + (at(x0 + 1, y0 + 1) - at(x0, y0 + 1)) * tx;
        height[j * size + i] += (a + (b - a) * ty) * amp;
      }
    }
  }
  for (let n = 0; n < 40; n++) {
    const cx = rand() * size, cy = rand() * size, r = size * (0.01 + 0.06 * rand() ** 2);
    const depth = r / size * 6;
    for (let dy = -2 * r; dy <= 2 * r; dy++) {
      for (let dx = -2 * r; dx <= 2 * r; dx++) {
        const x = Math.hypot(dx, dy) / r;
        if (x > 2) continue;
        const i = ((Math.round(cx + dx) % size) + size) % size, j = ((Math.round(cy + dy) % size) + size) % size;
        height[j * size + i] += (x < 1 ? x * x - 1 : 0) * depth + 0.4 * depth * Math.exp(-(((x - 1) / 0.25) ** 2));
      }
    }
  }
  normalizeInPlace(height);
  const data = new Uint8Array(size * size * 4);
  for (let p = 0; p < size * size; p++) {
    const v = 0.85 + 0.3 * height[p]; // albedo multiplier around 1 (stored / 2 so 1.0 = 128)
    data[p * 4] = data[p * 4 + 1] = data[p * 4 + 2] = clamp01(v / 2) * 255;
    data[p * 4 + 3] = height[p] * 255;
  }
  return { width: size, height: size, data };
}
