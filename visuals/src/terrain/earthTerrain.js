// Close-up Earth terrain: height [m] and colour at any unit direction (body frame), continuous
// down to tens of metres. The large scale is the same noise as the baked Earth texture
// (textures/procedural.js earthFields/earthColor), so continents seen from orbit and the ground
// under the camera agree. Finer octaves add coastline detail, ridges and ground roughness.

import { createNoise3 } from '../textures/noise.js';
import { earthFields, earthColor } from '../textures/procedural.js';

const clamp01 = (x) => (x < 0 ? 0 : x > 1 ? 1 : x);
const smooth = (t) => t * t * (3 - 2 * t);

// opts: the body's texture config ({ seed, iceLatitudeDeg }) plus terrain config:
//   { maxHeightM, detailOctaves } ; thresholds: texture meta.thresholds { sea, top, bottom }.
export function createEarthTerrain(opts, thresholds) {
  const N = createNoise3(opts.seed ?? 7);
  const D = createNoise3((opts.seed ?? 7) + 101); // independent detail noise
  const maxH = opts.maxHeightM ?? 6000;
  const octaves = opts.detailOctaves ?? 11; // finest wavelength ~ 6371 km / (100 * 2^11) ≈ 30 m
  const iceLat = ((opts.iceLatitudeDeg ?? 68) * Math.PI) / 180;
  const t = thresholds;

  // Graded ground under launch pads: flat at the pad's height out to radiusM, blended back to the
  // natural ground over the next blendM. Without it the camera-centred patch's triangles rise and
  // fall through the slab as they are rebuilt (flicker on sloped sites such as Baikonur).
  let pads = [];
  function setPads(list) {
    pads = list.map((p) => {
      const m = Math.hypot(p.dir[0], p.dir[1], p.dir[2]) || 1;
      return { x: p.dir[0] / m, y: p.dir[1] / m, z: p.dir[2] / m, h: p.heightM, r: p.radiusM, b: p.blendM, R: p.planetM, t: p.treeFreeM ?? Infinity, lush: p.lushM || 0 };
    });
  }
  function sample(x, y, z) {
    const s = natural(x, y, z);
    for (const p of pads) {
      const d = Math.acos(Math.min(1, x * p.x + y * p.y + z * p.z)) * p.R;
      if (p.lush && d < p.lush && !s.water) greenUp(s, 1 - smooth(Math.max(0, (d - 0.6 * p.lush) / (0.4 * p.lush))));
      if (d >= p.r + p.b) continue;
      const w = d <= p.r ? 1 : 1 - smooth((d - p.r) / p.b);
      s.heightM = s.heightM + (p.h - s.heightM) * w;
      if (s.water && w >= 0.5) greenUp(s, 1);   // graded out of the sea: land, not a blue floor
      s.water = s.water && w < 0.5;
      if (w > 0.5 && d < p.t) s.moist = 0;      // no trees on the pad (a base keeps its own: treeFreeM)
    }
    return s;
  }
  // The main base's surroundings (pads with lushM): green grass and moist ground so the trees of
  // scatter.js grow in groves, whatever the climate there (a desert site still gets a green oasis
  // around its base). k: 0..1 blend. Snow-capped high ground and the sea are left alone.
  function greenUp(s, k) {
    if (k <= 0 || s.heightM > 2600) return;
    const p = s.patchy || 0, g = [0.2 + 0.05 * p, 0.38 + 0.12 * p, 0.13];   // grass, patchy fields
    for (let i = 0; i < 3; i++) s.color[i] += (g[i] - s.color[i]) * 0.85 * k;
    s.moist = Math.max(s.moist ?? 0, 0.85 * k);   // the patchy noise keeps fields between the groves
  }

  // Returns { heightM, color: [r,g,b], water, moist, patchy } for a unit direction. moist (0..1)
  // and patchy (about -0.5..0.5, fields vs forest) drive the tree/rock scatter (scatter.js).
  function natural(x, y, z) {
    const f = earthFields(N, x, y, z);
    // Detail below the texture's resolution: ~100 km down to ~30 m wavelengths.
    const det = D.fbm(x * 100, y * 100, z * 100, octaves, 2, 0.52) - 0.5;
    const ridge = 1 - Math.abs(D.fbm(x * 40 + 5, y * 40, z * 40, 6) * 2 - 1); // sharp crests
    // Detail moves the coastline a little, so it stays fractal at every zoom.
    const e = f.elev + det * 0.035;
    const absLat = Math.abs(Math.asin(Math.max(-1, Math.min(1, y))));
    const c = earthColor(e, f.moist, absLat, t, iceLat, f.ice);
    if (e < t.sea) return { heightM: 0, color: [c[0], c[1], c[2]], water: c[3] < 0.3, moist: f.moist, patchy: 0 };
    const a = clamp01((e - t.sea) / (t.top - t.sea));
    // Fields, forest and bare patches (~20 km down to ~1 km) so the ground is not one flat tint.
    const patchy = D.fbm(x * 600 + 11, y * 600, z * 600, 5) - 0.5;
    const shade = 1 + patchy * 0.7;
    const green = Math.max(0, patchy) * (1 - a) * 0.6;
    c[0] = c[0] * shade * (1 - green * 0.5);
    c[1] = c[1] * shade * (1 + green * 0.2);
    c[2] = c[2] * shade * (1 - green * 0.4);
    // Lowlands from the elevation without the mountains (mostly under ~600 m), then the ranges
    // and plateaus of terrain/continents.js in metres (Tibet ~4.5 km, Everest ~9 km at most);
    // ridges and rough detail only where there is relief.
    const low = clamp01((e - f.relief * 0.55 - t.sea) / 0.35);
    const heightM = 900 * low * low + f.relief * (maxH - 1500) + ridge * ridge * 1500 * f.relief + det * (60 + 1400 * f.relief);
    return { heightM: Math.max(heightM, 1), color: [c[0], c[1], c[2]], water: false, moist: f.moist, patchy };
  }

  // sampleNatural: the land without the grading (where a base is graded to, mainBase.js).
  return { sample, sampleNatural: natural, setPads, maxHeightM: maxH + 2200 + 700 };
}
