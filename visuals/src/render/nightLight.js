// Night / eclipse visibility shared by the planet, the ground and the mountain ridges (visual
// only: the physics' solar power and heating still see the true eclipse).
//
// Where the Sun does not reach (nightMask of N·L), surfaces get a floor light, albedo ×
// sceneConfig.nightFloor, plus a dim "moonlight" from a fixed direction tilted from the local
// vertical toward the north, so slopes and ridge crests stay readable instead of a flat grey.
// The shaders (render/shaders.js bodyFrag, terrainFrag) do the same per pixel; these mirror them
// for the renderer's uniforms and the tests.

import { add, sub, scale, dot, normalize, length } from '../core/math.js';

const smoothstep = (a, b, x) => {
  const t = Math.min(1, Math.max(0, (x - a) / (b - a)));
  return t * t * (3 - 2 * t);
};

// 1 on the night side, 0 in sunlight, a soft band across the terminator (shaders: same numbers).
export const nightMask = (ndl) => 1 - smoothstep(-0.05, 0.3, ndl);

// Moonlight direction (world frame) at a point with local vertical `up` on a body whose spin
// axis is `axis`: 48° from the vertical toward the north (toward east near the poles).
export function moonDir(up, axis) {
  const u = normalize(up);
  let t = sub(axis, scale(u, dot(axis, u)));
  if (length(t) < 1e-3) t = sub([1, 0, 0], scale(u, u[0]));
  return normalize(add(scale(u, 0.67), scale(normalize(t), 0.74)));
}

// Fog / haze colour: by day the sky's, by night never darker than the night haze, so distant
// ground and ridges fade to a dim blue instead of to black.
export const fogColor = (day, nightFog) =>
  [0.6, 0.68, 0.78].map((v, i) => Math.max(v * (0.06 + 0.74 * day), nightFog[i]));

// Lit colour of a ground point at night (the terrain shader's night terms), for the tests.
export function nightGround(albedo, ndl, n, cfg, moon) {
  const k = nightMask(ndl);
  const m = Math.max(dot(n, moon), 0);
  return albedo.map((a, i) => a * (cfg.ambient[i] + k * (cfg.nightFloor[i] + cfg.moonlight[i] * m)));
}
