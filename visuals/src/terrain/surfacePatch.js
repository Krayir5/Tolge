// Ground patch under the camera: a polar grid centred on the point straight below the eye,
// with ring spacing that grows geometrically (fine at the feet, coarse toward the horizon).
// Built in the body frame, in metres, relative to the sea-level point below the camera, so it
// stays precise in Float32 even though the planet is millions of metres across.
// Reaches just past the horizon of the highest mountain, so the coarse global sphere behind it
// is never seen up close.

import { add, sub, scale, cross, dot, normalize, length } from '../core/math.js';

const smooth = (a, b, x) => {
  const t = Math.min(Math.max((x - a) / (b - a), 0), 1);
  return t * t * (3 - 2 * t);
};

// Angular radius [rad] the patch must cover from altitude h [m] on a planet of radius R [m].
export function patchAngle(R, h, maxTerrainM) {
  const horizon = Math.sqrt(2 * R * Math.max(h, 1)) + Math.sqrt(2 * R * maxTerrainM);
  return Math.min(horizon / R, 0.6);
}

// terrain: { sample(x,y,z) -> { heightM, color, water }, maxHeightM }
// center: unit direction below the camera (body frame); altitudeM: camera height above sea level;
// aglM: height above the ground under it (sets the finest ring: a camera 5 m above a 500 m hill
// needs metre-sized triangles, or the mesh rises above the eye).
export function buildPatch(terrain, center, altitudeM, R, rings = 56, segments = 96, aglM = altitudeM) {
  const c = normalize(center);
  const ref = Math.abs(c[1]) < 0.99 ? [0, 1, 0] : [1, 0, 0];
  const east = normalize(cross(ref, c)), north = cross(c, east); // east x north = up: CCW from above
  const thMin = Math.max(aglM * 0.04, 1.5) / R;
  const thMax = Math.max(patchAngle(R, altitudeM, terrain.maxHeightM), thMin * 4);
  const origin = scale(c, R); // sea level below the camera; vertices are stored relative to it

  const count = 1 + rings * segments;
  const P = new Array(count), dirs = new Array(count);
  const colors = new Float32Array(count * 4);
  const put = (k, d) => {
    const s = terrain.sample(d[0], d[1], d[2]);
    dirs[k] = d;
    P[k] = sub(scale(d, R + s.heightM), origin);
    colors.set([s.color[0], s.color[1], s.color[2], s.water ? 1 : 0], k * 4);
  };
  put(0, c);
  for (let i = 0; i < rings; i++) {
    const th = thMin * (thMax / thMin) ** (i / (rings - 1));
    const ct = Math.cos(th), st = Math.sin(th);
    for (let j = 0; j < segments; j++) {
      const ph = (2 * Math.PI * j) / segments;
      const t = add(scale(east, Math.cos(ph)), scale(north, Math.sin(ph)));
      put(1 + i * segments + j, add(scale(c, ct), scale(t, st)));
    }
  }

  // Normals from neighbours (central differences along the ring and across rings).
  const id = (i, j) => 1 + i * segments + (((j % segments) + segments) % segments);
  const normals = new Float32Array(count * 3);
  normals.set(c, 0);
  for (let i = 0; i < rings; i++) {
    for (let j = 0; j < segments; j++) {
      const k = id(i, j);
      const along = sub(P[id(i, j + 1)], P[id(i, j - 1)]);
      const across = sub(P[i + 1 < rings ? id(i + 1, j) : k], i > 0 ? P[id(i - 1, j)] : P[0]);
      let n = normalize(cross(across, along));
      if (!n.every(Number.isFinite) || length(n) === 0) n = dirs[k];
      if (dot(n, dirs[k]) < 0) n = scale(n, -1);
      normals.set(n, k * 3);
      // Steep land shows bare rock whatever the texture says.
      const up = dot(n, dirs[k]);
      if (colors[k * 4 + 3] < 0.5) {
        const r = smooth(0.93, 0.78, up);
        for (let q = 0; q < 3; q++) colors[k * 4 + q] += ([0.36, 0.33, 0.3][q] - colors[k * 4 + q]) * r;
      }
    }
  }

  const positions = new Float32Array(count * 3);
  P.forEach((p, k) => positions.set(p, k * 3));
  const indices = new Uint16Array(segments * 3 + (rings - 1) * segments * 6);
  let n = 0;
  for (let j = 0; j < segments; j++) indices.set([0, id(0, j), id(0, j + 1)], (n += 3) - 3);
  for (let i = 0; i < rings - 1; i++) {
    for (let j = 0; j < segments; j++) {
      const a = id(i, j), b = id(i, j + 1), cc = id(i + 1, j + 1), d = id(i + 1, j);
      indices.set([a, d, b, b, d, cc], n);
      n += 6;
    }
  }
  return { positions, normals, colors, indices, origin, center: c, altitudeM, aglM, angle: thMax };
}

// Rebuild when the camera has moved a good part of its height above the ground sideways, or
// climbed/descended a lot (aglM: height above the ground, defaults to the sea-level altitude).
export function patchIsStale(patch, center, altitudeM, R, aglM = altitudeM) {
  if (!patch) return true;
  const moved = Math.acos(Math.min(1, dot(patch.center, normalize(center)))) * R;
  const ratio = Math.max(aglM, 1) / Math.max(patch.aglM, 1);
  return moved > Math.max(aglM, 20) * 0.25 || ratio > 1.4 || ratio < 0.7;
}
