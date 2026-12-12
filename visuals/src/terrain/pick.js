// Ray / terrain intersection for picking a spot on the ground with the mouse.
// Works in the planet's own frame, in metres from its centre. Steps along the ray by half the
// current height above the ground (safe for slopes below ~60°), then bisects the crossing.

import { add, scale, normalize, length, dot } from '../core/math.js';

// terrain.sample(x,y,z) -> { heightM, water }, terrain.maxHeightM; eye [m], dir (unit), R planet
// radius [m]. From far away (orbit) the ray first jumps to the sphere of the highest mountain.
// maxDistanceM limits the search from there.
// Returns { dir: unit surface direction, heightM, water, distanceM } or null (sky / no hit).
export function pickTerrain(terrain, eye, dir, R, maxDistanceM = 3e6) {
  const d = normalize(dir);
  const above = (t) => {
    const p = add(eye, scale(d, t)), r = length(p), u = scale(p, 1 / r);
    const s = terrain.sample(u[0], u[1], u[2]);
    return { f: r - R - Math.max(s.heightM, 0), u, s };
  };
  const top = R + (terrain.maxHeightM ?? 9000);
  const b0 = dot(eye, d), c0 = dot(eye, eye) - top * top;
  let start = 0;
  if (c0 > 0) {
    // Outside the mountain sphere: enter it, or miss the planet entirely.
    const disc = b0 * b0 - c0;
    if (b0 >= 0 || disc < 0) return null;
    start = -b0 - Math.sqrt(disc);
  }
  let t0 = start, a = above(start);
  if (a.f <= 0) return null; // eye under the ground
  for (let i = 0; i < 600 && t0 - start < maxDistanceM; i++) {
    const t1 = t0 + Math.max(a.f * 0.5, 0.25);
    const b = above(t1);
    if (b.f <= 0) {
      let lo = t0, hi = t1, hit = b;
      for (let k = 0; k < 30; k++) {
        const mid = (lo + hi) / 2, m = above(mid);
        if (m.f > 0) lo = mid;
        else {
          hi = mid;
          hit = m;
        }
      }
      return { dir: hit.u, heightM: Math.max(hit.s.heightM, 0), water: hit.s.water, distanceM: hi };
    }
    t0 = t1;
    a = b;
  }
  return null;
}
