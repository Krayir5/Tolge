// Close-up Earth terrain: height [m] and colour at any unit direction (body frame), continuous
// down to tens of metres. The large scale is the same noise as the baked Earth texture
// (textures/procedural.js earthFields/earthColor), so continents seen from orbit and the ground
// under the camera agree. Finer octaves add coastline detail, ridges and ground roughness.

import { createNoise3 } from '../textures/noise.js';
import { earthFields, earthColor } from '../textures/procedural.js';

const clamp01 = (x) => (x < 0 ? 0 : x > 1 ? 1 : x);

// opts: the body's texture config ({ seed, iceLatitudeDeg }) plus terrain config:
//   { maxHeightM, detailOctaves } ; thresholds: texture meta.thresholds { sea, top, bottom }.
export function createEarthTerrain(opts, thresholds) {
  const N = createNoise3(opts.seed ?? 7);
  const D = createNoise3((opts.seed ?? 7) + 101); // independent detail noise
  const maxH = opts.maxHeightM ?? 6000;
  const octaves = opts.detailOctaves ?? 11; // finest wavelength ~ 6371 km / (100 * 2^11) ≈ 30 m
  const iceLat = ((opts.iceLatitudeDeg ?? 68) * Math.PI) / 180;
  const t = thresholds;

  // Returns { heightM, color: [r,g,b], water, moist, patchy } for a unit direction. moist (0..1)
  // and patchy (about -0.5..0.5, fields vs forest) drive the tree/rock scatter (scatter.js).
  function sample(x, y, z) {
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

  return { sample, maxHeightM: maxH + 1500 + 700 };
}
