// Mesh data generators. All return { positions, normals, uvs, indices } as typed arrays.

// UV sphere matching the equirectangular texture layout used in textures/procedural.js:
//   p = (cos(lat) sin(lon), sin(lat), cos(lat) cos(lon)),  u = (lon + PI) / 2PI,  v = (lat + PI/2) / PI
// Seam vertices are duplicated so u runs 0..1 without wrapping.
export function createSphere(latSegments, lonSegments) {
  const count = (latSegments + 1) * (lonSegments + 1);
  if (count > 65535) throw new Error(`sphere too dense for 16-bit indices: ${count}`);
  const positions = new Float32Array(count * 3);
  const uvs = new Float32Array(count * 2);
  let k = 0;
  for (let j = 0; j <= latSegments; j++) {
    const v = j / latSegments;
    const lat = -Math.PI / 2 + Math.PI * v;
    for (let i = 0; i <= lonSegments; i++) {
      const u = i / lonSegments;
      const lon = -Math.PI + 2 * Math.PI * u;
      positions[k * 3] = Math.cos(lat) * Math.sin(lon);
      positions[k * 3 + 1] = Math.sin(lat);
      positions[k * 3 + 2] = Math.cos(lat) * Math.cos(lon);
      uvs[k * 2] = u;
      uvs[k * 2 + 1] = v;
      k++;
    }
  }
  const indices = new Uint16Array(latSegments * lonSegments * 6);
  let n = 0;
  const row = lonSegments + 1;
  for (let j = 0; j < latSegments; j++) {
    for (let i = 0; i < lonSegments; i++) {
      const a = j * row + i, b = a + 1, c = a + row + 1, d = a + row;
      indices.set([a, b, c, a, c, d], n);
      n += 6;
    }
  }
  return { positions, normals: positions.slice(), uvs, indices };
}

// Axis-aligned boxes merged into one mesh. Each box: { size: [x, y, z], offset: [x, y, z] }.
export function createBoxes(boxes) {
  const positions = [], normals = [], uvs = [], indices = [];
  const faces = [
    // normal, u axis, v axis with cross(u, v) = normal so corners wind CCW seen from outside
    [[1, 0, 0], [0, 0, -1], [0, 1, 0]],
    [[-1, 0, 0], [0, 0, 1], [0, 1, 0]],
    [[0, 1, 0], [1, 0, 0], [0, 0, -1]],
    [[0, -1, 0], [1, 0, 0], [0, 0, 1]],
    [[0, 0, 1], [1, 0, 0], [0, 1, 0]],
    [[0, 0, -1], [-1, 0, 0], [0, 1, 0]],
  ];
  for (const { size, offset = [0, 0, 0] } of boxes) {
    const h = size.map((s) => s / 2);
    for (const [nrm, ua, va] of faces) {
      const base = positions.length / 3;
      for (const [su, sv] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) {
        for (let c = 0; c < 3; c++) {
          positions.push(offset[c] + (nrm[c] + ua[c] * su + va[c] * sv) * h[c]);
        }
        normals.push(...nrm);
        uvs.push((su + 1) / 2, (sv + 1) / 2);
      }
      indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
    }
  }
  return {
    positions: new Float32Array(positions),
    normals: new Float32Array(normals),
    uvs: new Float32Array(uvs),
    indices: new Uint16Array(indices),
  };
}

// Unit circle in the XZ plane (orbit path before the orbit's own rotation is applied).
export function createCircle(segments) {
  const positions = new Float32Array(segments * 3);
  for (let i = 0; i < segments; i++) {
    const a = (i / segments) * Math.PI * 2;
    positions[i * 3] = Math.cos(a);
    positions[i * 3 + 2] = -Math.sin(a);
  }
  return positions;
}
