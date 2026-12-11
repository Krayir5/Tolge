// Background stars on the unit sphere (rendered at infinity). A share of them cluster along a
// tilted great circle so the sky has a faint Milky Way band. Deterministic for a given seed.

import { mulberry32 } from '../textures/noise.js';
import { DEG } from '../core/math.js';

// Rough black-body tints from hot (blue-white) to cool (orange).
const TINTS = [
  [0.7, 0.8, 1.0], [0.85, 0.9, 1.0], [1.0, 1.0, 1.0], [1.0, 0.95, 0.85], [1.0, 0.85, 0.65], [1.0, 0.72, 0.5],
];

// `shell: [rMin, rMax]` places the stars at finite distances (world units) for parallax;
// without it they sit on the unit sphere and are drawn at infinity.
export function createStarfield({ count, seed, galacticTiltDeg = 60, brightness = 1, shell = null }) {
  const rand = mulberry32(seed);
  const positions = new Float32Array(count * 3);
  const colors = new Float32Array(count * 3);
  const sizes = new Float32Array(count);
  const tilt = galacticTiltDeg * DEG;
  for (let i = 0; i < count; i++) {
    let x, y, z;
    if (rand() < 0.35) {
      // In the band: random longitude, small gaussian-ish latitude, then tilt about x.
      const lon = rand() * 2 * Math.PI;
      const lat = (rand() + rand() + rand() - 1.5) * 0.18;
      const bx = Math.cos(lat) * Math.cos(lon), by = Math.sin(lat), bz = Math.cos(lat) * Math.sin(lon);
      x = bx;
      y = by * Math.cos(tilt) - bz * Math.sin(tilt);
      z = by * Math.sin(tilt) + bz * Math.cos(tilt);
    } else {
      z = 2 * rand() - 1;
      const t = 2 * Math.PI * rand(), r = Math.sqrt(1 - z * z);
      x = r * Math.cos(t);
      y = r * Math.sin(t);
    }
    const r = shell ? shell[0] + (shell[1] - shell[0]) * Math.cbrt(rand()) : 1;
    positions.set([x * r, y * r, z * r], i * 3);
    // Magnitude-like distribution: many faint stars, few bright ones.
    const m = Math.pow(rand(), 6);
    const b = (0.25 + 0.75 * m) * brightness;
    const tint = TINTS[Math.floor(rand() * TINTS.length)];
    colors.set([tint[0] * b, tint[1] * b, tint[2] * b], i * 3);
    sizes[i] = 1.2 + 3.3 * m;
  }
  return { positions, colors, sizes };
}

// Faint dust specks in the unit cube [0, 1)^3; the star shader wraps them around the eye.
export function createDust({ count, seed, brightness = 0.25 }) {
  const rand = mulberry32(seed);
  const positions = new Float32Array(count * 3);
  const colors = new Float32Array(count * 3);
  const sizes = new Float32Array(count);
  for (let i = 0; i < count; i++) {
    positions.set([rand(), rand(), rand()], i * 3);
    const b = brightness * (0.4 + 0.6 * rand());
    colors.set([b, b * 0.97, b * 0.93], i * 3);
    sizes[i] = 1 + rand() * 1.5;
  }
  return { positions, colors, sizes };
}
