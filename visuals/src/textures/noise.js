// Seeded random numbers and 3D value noise. Sampling noise on the sphere direction (not on u, v)
// keeps procedural textures free of seams and pole pinching.

export function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function createNoise3(seed) {
  const rand = mulberry32(seed);
  const perm = new Uint8Array(512);
  const values = new Float32Array(256);
  const p = Array.from({ length: 256 }, (_, i) => i);
  for (let i = 255; i > 0; i--) {
    const j = Math.floor(rand() * (i + 1));
    [p[i], p[j]] = [p[j], p[i]];
  }
  for (let i = 0; i < 512; i++) perm[i] = p[i & 255];
  for (let i = 0; i < 256; i++) values[i] = rand();

  const hash = (x, y, z) => values[perm[perm[perm[x & 255] + (y & 255)] + (z & 255)]];
  const fade = (t) => t * t * (3 - 2 * t);

  // Value noise in [0, 1].
  function noise(x, y, z) {
    const xi = Math.floor(x), yi = Math.floor(y), zi = Math.floor(z);
    const xf = fade(x - xi), yf = fade(y - yi), zf = fade(z - zi);
    const l = (a, b, t) => a + (b - a) * t;
    const x0 = l(hash(xi, yi, zi), hash(xi + 1, yi, zi), xf);
    const x1 = l(hash(xi, yi + 1, zi), hash(xi + 1, yi + 1, zi), xf);
    const x2 = l(hash(xi, yi, zi + 1), hash(xi + 1, yi, zi + 1), xf);
    const x3 = l(hash(xi, yi + 1, zi + 1), hash(xi + 1, yi + 1, zi + 1), xf);
    return l(l(x0, x1, yf), l(x2, x3, yf), zf);
  }

  // Fractal sum normalised back to roughly [0, 1].
  function fbm(x, y, z, octaves = 5, lacunarity = 2, gain = 0.5) {
    let sum = 0, amp = 1, norm = 0, f = 1;
    for (let o = 0; o < octaves; o++) {
      sum += amp * noise(x * f + o * 17.1, y * f, z * f);
      norm += amp;
      amp *= gain;
      f *= lacunarity;
    }
    return sum / norm;
  }

  return { noise, fbm };
}
