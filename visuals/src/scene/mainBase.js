// The main base (`main_base`): the single launch site. The rocket only ever stands on its main
// pad (main.js pins every vehicle there; nothing is placed by hand). Around the pad a coastal
// launch complex in the spirit of the big real ones, drawn as a few thousand low-poly vertices:
//   - the main pad's hardstand, flame trench, three lightning masts, a water tower for sound
//     suppression and the oxidiser / fuel spheres with their pipes;
//   - a crawlerway (two gravel lanes) to the tall vehicle assembly building, with the launch
//     control centre, hangars, offices and parking beside it;
//   - smaller spots around: a second (idle) pad, a landing zone, two sounding-rocket rails;
//   - a runway with its apron, and the roads between them.
// The whole complex is graded flat (BASE_LEVEL_M, then blended back to the land over
// BASE_BLEND_M): earthTerrain setPads. Trees still grow on the open ground between the buildings;
// every building, road and pad has a clearing (baseClearings).
//
// Pure (no DOM / GL): node tests import it. Visual only: physics/ground.py knows nothing of it.
//
// Frame of the meshes (the 'base' scene node, a 'pad' kind, scene.js groundPose with heading 0):
// origin on the graded ground below the main pad's centre, +x up, +y north, +z west.
// Layout coordinates below are metres east (e) and north (n) of the main pad.

export const BASE_ID = 'main_base';
export const BASE_LEVEL_M = 3200;   // graded flat out to here around the main pad
export const BASE_BLEND_M = 2000;   // then back to the natural land over this distance
export const MIN_BASE_HEIGHT_M = 3; // a base on a procedural sea becomes a low island
export const BASE_LUSH_M = 9000;    // green grass and groves around the base out to here (fading over the outer 40 %)

const MAT = {
  concrete: { color: [0.62, 0.62, 0.6], spec: 0.08 },
  asphalt: { color: [0.17, 0.17, 0.18], spec: 0.05 },
  gravel: { color: [0.6, 0.55, 0.46], spec: 0.03 },
  building: { color: [0.84, 0.85, 0.86], spec: 0.15 },
  shed: { color: [0.56, 0.58, 0.59], spec: 0.12 },
  dark: { color: [0.19, 0.2, 0.22], spec: 0.1 },
  accent: { color: [0.13, 0.25, 0.52], spec: 0.15 },
  steel: { color: [0.62, 0.24, 0.18], spec: 0.3 },
  mast: { color: [0.72, 0.73, 0.74], spec: 0.4 },
  tank: { color: [0.92, 0.92, 0.9], spec: 0.35 },
  paint: { color: [0.93, 0.93, 0.9], spec: 0.05 },
  yellow: { color: [0.92, 0.72, 0.12], spec: 0.05 },
};

// Heights of the flat layers above the graded ground (tops), so overlapping ones never fight
// (≥ 0.15 m apart: well above the depth buffer's resolution at a few km).
const TOP = { road: 0.25, concrete: 0.45, paint: 0.6 };
// The main pad stands on the hardstand: its deck (where the pad mesh starts, design/padMesh.js
// padRiseM above it) is the hardstand's top, never below it. One datum for the pad, the vehicle
// and the physics' launch elevation: graded ground + PAD_DECK_M + padRiseM(length).
export const PAD_DECK_M = TOP.concrete;
const FLAT_DEPTH = 1.2;           // flats reach this far down: no gap where the ground curves away

// Named spots (also for the README and labels): metres east / north of the main pad.
export const BASE_SPOTS = [
  { id: 'pad-a', name: 'Ana rampa', e: 0, n: 0, r: 140 },
  { id: 'pad-b', name: 'Rampa B (boşta)', e: 1600, n: 900, r: 70 },
  { id: 'lz-1', name: 'İniş alanı', e: 1100, n: -1200, r: 55 },
  { id: 'rail-1', name: 'Sonda rampası 1', e: 480, n: 1300, r: 12 },
  { id: 'rail-2', name: 'Sonda rampası 2', e: 560, n: 1370, r: 12 },
  { id: 'vab', name: 'Araç montaj binası', e: -1900, n: -800, r: 140 },
  { id: 'lcc', name: 'Fırlatma kontrol merkezi', e: -1700, n: -1010, r: 60 },
  { id: 'runway', name: 'Pist', e: -900, n: -2200, r: 60 },
  { id: 'uav', name: 'İHA pisti ve hangarı', e: -650, n: 650, r: 45 },
];
// The UAV / drone pad (its H's centre, metres east / north of the rocket pad): the drone takes off
// here (main.js, physics/uav.py local frame). Same deck height as the rocket pad (PAD_DECK_M).
export const UAV_PAD = { e: -650, n: 650, size: 30 };
export const UAV_HANGAR = { e: -650 + 42, n: 650, w: 18, d: 26, h: 8 };

// --- Mesh accumulator: one mesh per material, Uint16 indices -----------------------------------
function createAcc() {
  const mats = new Map();
  const get = (m) => {
    if (!mats.has(m)) mats.set(m, { pos: [], nrm: [], idx: [] });
    return mats.get(m);
  };
  // Triangle with the winding fixed so its face points along n (back faces are culled).
  function tri(g, a, b, c, n) {
    const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    const cx = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    if (cx[0] * n[0] + cx[1] * n[1] + cx[2] * n[2] < 0) [b, c] = [c, b];
    const i = g.pos.length / 3;
    for (const p of [a, b, c]) g.pos.push(p[0], p[1], p[2]);
    for (let k = 0; k < 3; k++) g.nrm.push(n[0], n[1], n[2]);
    g.idx.push(i, i + 1, i + 2);
  }
  return { mats, get, tri };
}
const P = (e, n, up) => [up, n, -e];          // layout (east, north, up) -> mesh frame

// Ground drop of the curved planet below the tangent plane at (e, n): flats and buildings sit on
// the graded (curved) ground, not on a plane floating above it 0.7 m at 3 km.
const dropAt = (e, n, R) => (e * e + n * n) / (2 * R);

// Convex polygon [[e, n], ...] extruded from `bottom` to `top` (metres above the graded ground).
function prism(acc, mat, poly, bottom, top, R) {
  const g = acc.get(mat);
  const ce = poly.reduce((s, p) => s + p[0], 0) / poly.length, cn = poly.reduce((s, p) => s + p[1], 0) / poly.length;
  const d = dropAt(ce, cn, R), lo = bottom - d, hi = top - d;
  const c = P(ce, cn, hi);
  for (let i = 0; i < poly.length; i++) {
    const [e0, n0] = poly[i], [e1, n1] = poly[(i + 1) % poly.length];
    acc.tri(g, c, P(e0, n0, hi), P(e1, n1, hi), [1, 0, 0]);               // top
    const len = Math.hypot(e1 - e0, n1 - n0) || 1;
    let oe = (n1 - n0) / len, on = -(e1 - e0) / len;                       // outward: away from the centre
    if (oe * ((e0 + e1) / 2 - ce) + on * ((n0 + n1) / 2 - cn) < 0) [oe, on] = [-oe, -on];
    const nn = [0, on, -oe];
    acc.tri(g, P(e0, n0, lo), P(e1, n1, lo), P(e1, n1, hi), nn);
    acc.tri(g, P(e0, n0, lo), P(e1, n1, hi), P(e0, n0, hi), nn);
  }
}
const rect = (e, n, w, d) => [[e - w / 2, n - d / 2], [e + w / 2, n - d / 2], [e + w / 2, n + d / 2], [e - w / 2, n + d / 2]];
const ngon = (e, n, r, k, phase = 0) => Array.from({ length: k }, (_, i) => {
  const a = phase + (2 * Math.PI * i) / k;
  return [e + r * Math.cos(a), n + r * Math.sin(a)];
});
// Box standing on the ground: footprint w (east-west) × d (north-south), height h, sunk 1 m.
const block = (acc, mat, e, n, w, d, h, R, base = 0) => prism(acc, mat, rect(e, n, w, d), base - 1, base + h, R);
// Flat strip (road, runway, marking) from (e0, n0) to (e1, n1), `width` wide, top at `top`,
// in pieces of at most 150 m so it follows the curved ground.
function strip(acc, mat, e0, n0, e1, n1, width, top, R) {
  const len = Math.hypot(e1 - e0, n1 - n0);
  if (len < 1e-6) return;
  const ue = (e1 - e0) / len, un = (n1 - n0) / len, se = -un * width / 2, sn = ue * width / 2;
  const k = Math.max(1, Math.ceil(len / 150));
  for (let i = 0; i < k; i++) {
    const a = (len * i) / k, b = (len * (i + 1)) / k;
    const ea = e0 + ue * a, na = n0 + un * a, eb = e0 + ue * b, nb = n0 + un * b;
    prism(acc, mat, [[ea + se, na + sn], [ea - se, na - sn], [eb - se, nb - sn], [eb + se, nb + sn]], top - FLAT_DEPTH, top, R);
  }
}
function path(acc, mat, pts, width, top, R) {
  for (let i = 1; i < pts.length; i++) strip(acc, mat, pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1], width, top, R);
}
// Low-poly sphere (radius r, centre `up` metres above the ground at e, n).
function sphere(acc, mat, e, n, up, r, R, lat = 6, lon = 10) {
  const g = acc.get(mat), u0 = up - dropAt(e, n, R);
  const at = (i, j) => {
    const th = (Math.PI * i) / lat, ph = (2 * Math.PI * j) / lon;
    const d = [Math.cos(th), Math.sin(th) * Math.cos(ph), Math.sin(th) * Math.sin(ph)];  // up, north, west
    return { p: [u0 + r * d[0], n + r * d[1], -e + r * d[2]], d };
  };
  for (let i = 0; i < lat; i++) {
    for (let j = 0; j < lon; j++) {
      const a = at(i, j), b = at(i + 1, j), c = at(i + 1, j + 1), d = at(i, j + 1);
      const mid = (q) => [q.reduce((s, x) => s + x.d[0], 0), q.reduce((s, x) => s + x.d[1], 0), q.reduce((s, x) => s + x.d[2], 0)];
      if (i > 0) acc.tri(g, a.p, b.p, d.p, mid([a, b, d]));
      if (i < lat - 1) acc.tri(g, b.p, c.p, d.p, mid([b, c, d]));
    }
  }
}
// Lattice tower: four corner legs and a platform every `step` metres.
function tower(acc, mat, e, n, h, half, R, step = 10) {
  for (const [de, dn] of [[-1, -1], [-1, 1], [1, -1], [1, 1]]) block(acc, mat, e + de * half, n + dn * half, 0.5, 0.5, h, R);
  for (let x = step; x < h; x += step) prism(acc, mat, rect(e, n, 2 * half + 0.6, 2 * half + 0.6), x - 0.15, x + 0.15, R);
}

// The layout, written once. R: planet radius [m] (for the ground's curvature).
function layout(acc, R) {
  // Main pad: hardstand, flame trench running north, lightning masts, water tower, propellants.
  prism(acc, 'concrete', ngon(0, 0, 140, 8, Math.PI / 8), TOP.concrete - FLAT_DEPTH, TOP.concrete, R);
  strip(acc, 'dark', 0, 18, 0, 175, 22, TOP.paint, R);
  // Markings: a yellow safety ring around the pad, the pad's number on the hardstand, edge lines
  // where the crawlerway arrives.
  const safe = ngon(0, 0, 60, 32);
  for (let i = 0; i < safe.length; i++) {
    const a = safe[i], b = safe[(i + 1) % safe.length];
    if (a[1] > 15 && b[1] > 15 && Math.abs(a[0]) < 16) continue;            // gap over the flame trench
    strip(acc, 'yellow', a[0], a[1], b[0], b[1], 1.5, TOP.paint, R);
  }
  for (const de of [-26, 26]) strip(acc, 'yellow', de, -70, de, -135, 1, TOP.paint, R);
  strip(acc, 'paint', -100, -40, -100, -10, 3, TOP.paint, R);                // "1"
  strip(acc, 'paint', -104, -16, -100, -10, 3, TOP.paint + 0.02, R);
  for (const deg of [30, 150, 270]) {
    const a = (deg * Math.PI) / 180, e = 115 * Math.cos(a), n = 115 * Math.sin(a);
    block(acc, 'mast', e, n, 1.6, 1.6, 110, R);
    block(acc, 'mast', e, n, 3, 3, 2, R, 110);
  }
  tower(acc, 'mast', -210, 150, 50, 6, R, 12.5);
  sphere(acc, 'tank', -210, 150, 60, 10, R);
  block(acc, 'concrete', 170, -170, 40, 40, 0.6, R);
  sphere(acc, 'tank', 170, -170, 13, 11, R);
  block(acc, 'shed', 170, -170, 4, 4, 3, R);
  block(acc, 'concrete', -180, -160, 36, 36, 0.6, R);
  sphere(acc, 'tank', -180, -160, 11, 9, R);
  block(acc, 'shed', -180, -160, 4, 4, 3, R);
  block(acc, 'shed', 170, -88, 1.2, 164, 1.2, R, 1);         // pipes along the ground to the pad
  block(acc, 'shed', 92, -8, 156, 1.2, 1.2, R, 1);
  block(acc, 'shed', -180, -84, 1.2, 152, 1.2, R, 1);
  block(acc, 'shed', -97, -8, 166, 1.2, 1.2, R, 1);
  block(acc, 'shed', 95, 115, 30, 20, 8, R);                  // pad service building
  block(acc, 'dark', 95, 115, 31, 21, 0.6, R, 8);

  // Crawlerway: two gravel lanes from the pad to the assembly building's door.
  for (const off of [-13, 13]) path(acc, 'gravel', [[off, -135], [-700 + off, -800 + off], [-1810, -800 + off]], 12, TOP.road, R);

  // Vehicle assembly building: tall hall, low bay, tall doors and a blue band facing the pad.
  block(acc, 'building', -1900, -800, 160, 210, 160, R);
  block(acc, 'building', -1900, -945, 160, 80, 64, R);
  for (const dn of [-45, 45]) prism(acc, 'dark', rect(-1819.5, -800 + dn, 1.4, 32), 0, 140, R);
  prism(acc, 'accent', rect(-1819.6, -800, 1.2, 60), 118, 150, R);
  // Launch control centre, hangars, offices, parking.
  block(acc, 'building', -1700, -1010, 60, 110, 24, R);
  block(acc, 'dark', -1700, -1010, 62, 112, 1, R, 24);
  for (const n of [-560, -660, -760]) {
    block(acc, 'shed', -2260, n, 60, 50, 20, R);
    block(acc, 'dark', -2260, n, 61, 51, 1, R, 20);
  }
  block(acc, 'shed', -1520, -1190, 60, 30, 14, R);
  prism(acc, 'asphalt', rect(-1640, -1180, 120, 60), TOP.road - FLAT_DEPTH, TOP.road, R);
  for (let e = -1690; e <= -1590; e += 10) strip(acc, 'paint', e, -1200, e, -1186, 0.4, TOP.paint, R);

  // Runway (2.4 km), apron and hangar; centreline dashes and threshold bars.
  const rw = { e0: -2100, e1: 300, n: -2200, w: 60 };
  strip(acc, 'asphalt', rw.e0, rw.n, rw.e1, rw.n, rw.w, TOP.road, R);
  for (let e = rw.e0 + 120; e < rw.e1 - 120; e += 60) strip(acc, 'paint', e, rw.n, e + 30, rw.n, 1.5, TOP.paint, R);
  for (const e of [rw.e0 + 10, rw.e1 - 50]) {
    for (let k = -3; k <= 3; k++) strip(acc, 'paint', e, rw.n + k * 7, e + 40, rw.n + k * 7, 3, TOP.paint, R);
  }
  prism(acc, 'asphalt', rect(-1700, -2060, 200, 120), TOP.road - FLAT_DEPTH, TOP.road, R);
  block(acc, 'shed', -1700, -1975, 80, 50, 22, R);

  // Roads (asphalt, 10 m).
  path(acc, 'asphalt', [[-1650, -1065], [-1650, -2000]], 10, TOP.road, R);            // LCC -> apron
  path(acc, 'asphalt', [[-1980, -905], [-2200, -905], [-2200, -560], [-2230, -560]], 10, TOP.road, R); // VAB -> hangars
  path(acc, 'asphalt', [[100, 100], [1550, 880]], 10, TOP.road, R);                    // -> pad B
  path(acc, 'asphalt', [[100, -100], [1060, -1170]], 10, TOP.road, R);                 // -> landing zone
  path(acc, 'asphalt', [[30, 138], [480, 1290], [560, 1360]], 8, TOP.road, R);         // -> rails
  path(acc, 'asphalt', [[-120, -70], [-1650, -1065]], 10, TOP.road, R);                // pad -> LCC

  // Pad B (idle): hardstand, slab, a small service tower and a mast.
  prism(acc, 'concrete', ngon(1600, 900, 70, 8, Math.PI / 8), TOP.concrete - FLAT_DEPTH, TOP.concrete, R);
  block(acc, 'concrete', 1600, 900, 24, 24, 0.8, R);
  tower(acc, 'steel', 1620, 900, 45, 2.5, R, 9);
  block(acc, 'mast', 1550, 950, 1.2, 1.2, 70, R);

  // Landing zone: concrete disc, painted ring and cross.
  prism(acc, 'concrete', ngon(1100, -1200, 55, 24), TOP.concrete - FLAT_DEPTH, TOP.concrete, R);
  const ring = ngon(1100, -1200, 40, 24);
  for (let i = 0; i < ring.length; i++) {
    const a = ring[i], b = ring[(i + 1) % ring.length];
    strip(acc, 'paint', a[0], a[1], b[0], b[1], 2.5, TOP.paint, R);
  }
  strip(acc, 'paint', 1100 - 18, -1200, 1100 + 18, -1200, 3, TOP.paint + 0.02, R);
  strip(acc, 'paint', 1100, -1200 - 18, 1100, -1200 + 18, 3, TOP.paint + 0.02, R);

  // UAV / drone facility (north-west, away from the rocket pad's hazard area): a square concrete
  // pad with a painted H in a circle, a low hangar with a dark door, a windsock mast and a road.
  {
    const { e, n, size } = UAV_PAD, hg = UAV_HANGAR;
    prism(acc, 'concrete', rect(e, n, size, size), TOP.concrete - FLAT_DEPTH, TOP.concrete, R);
    const circ = ngon(e, n, 11, 20);
    for (let i = 0; i < circ.length; i++) {
      const a = circ[i], b = circ[(i + 1) % circ.length];
      strip(acc, 'yellow', a[0], a[1], b[0], b[1], 0.8, TOP.paint, R);
    }
    for (const de of [-4, 4]) strip(acc, 'paint', e + de, n - 6, e + de, n + 6, 1.4, TOP.paint, R);   // H
    strip(acc, 'paint', e - 4, n, e + 4, n, 1.4, TOP.paint + 0.02, R);
    prism(acc, 'concrete', rect(hg.e - 2, hg.n, hg.w + 10, hg.d + 4), TOP.concrete - FLAT_DEPTH, TOP.concrete, R);  // apron
    block(acc, 'shed', hg.e, hg.n, hg.w, hg.d, hg.h, R, TOP.concrete);
    block(acc, 'dark', hg.e - hg.w / 2 - 0.05, hg.n, 0.3, hg.d * 0.7, hg.h * 0.8, R, TOP.concrete);       // door
    block(acc, 'accent', hg.e, hg.n, hg.w + 0.4, hg.d + 0.4, 0.6, R, TOP.concrete + hg.h);                 // roof band
    block(acc, 'mast', e + 18, n + 14, 0.25, 0.25, 7, R, TOP.concrete);                                     // windsock
    prism(acc, 'yellow', rect(e + 18.9, n + 14, 1.6, 0.5), TOP.concrete + 6.2, TOP.concrete + 6.7, R);
    path(acc, 'asphalt', [[-150, 90], [e + 15, n - 15]], 8, TOP.road, R);                                  // road to the pad
  }

  // Sounding-rocket rails: small slabs with a launch rail each.
  for (const [e, n] of [[480, 1300], [560, 1370]]) {
    block(acc, 'concrete', e, n, 12, 12, 0.5, R);
    block(acc, 'mast', e, n, 0.4, 0.4, 14, R, 0.5);
    block(acc, 'shed', e + 9, n, 4, 3, 2.6, R);
  }
}

// -> [{ name, stage: 0, color, spec, mesh: { positions, normals, uvs, indices } }] (one per
// material), the format of renderer.setVehicle. R: planet radius [m].
export function buildBaseMesh(R = 6371000) {
  const acc = createAcc();
  layout(acc, R);
  const parts = [];
  for (const [name, g] of acc.mats) {
    if (g.pos.length / 3 > 65535) throw new Error(`base mesh "${name}" over 65k vertices`);
    parts.push({
      name: `base-${name}`, stage: 0, color: MAT[name].color, spec: MAT[name].spec,
      mesh: { positions: new Float32Array(g.pos), normals: new Float32Array(g.nrm), uvs: new Float32Array((g.pos.length / 3) * 2), indices: new Uint16Array(g.idx) },
    });
  }
  return parts;
}

// --- Placement on the planet ---------------------------------------------------------------------
// Unit direction `eM` east and `nM` north of the unit direction `dir` (body frame, +y the pole).
export function offsetDir(dir, eM, nM, R) {
  const m = Math.hypot(dir[0], dir[1], dir[2]) || 1, c = [dir[0] / m, dir[1] / m, dir[2] / m];
  let east = [c[2], 0, -c[0]];                     // [0,1,0] × c
  const el = Math.hypot(east[0], east[2]);
  east = el > 1e-9 ? [east[0] / el, 0, east[2] / el] : [1, 0, 0];
  const north = [c[1] * east[2] - c[2] * east[1], c[2] * east[0] - c[0] * east[2], c[0] * east[1] - c[1] * east[0]];
  const v = [0, 1, 2].map((i) => c[i] + (east[i] * eM + north[i] * nM) / R);
  const l = Math.hypot(...v);
  return v.map((x) => x / l);
}

// Height of the graded base [m]: the median natural ground over the base, so the grading cuts and
// fills about equally; never below MIN_BASE_HEIGHT_M (a base on the sea becomes an island).
// sample(x, y, z) -> { heightM, water } without the grading (earthTerrain sampleNatural).
export function baseGroundM(sample, dir, R) {
  const pts = [[0, 0]];
  for (const r of [800, 1600, 2400]) for (let k = 0; k < 8; k++) pts.push([r * Math.cos(k * Math.PI / 4), r * Math.sin(k * Math.PI / 4)]);
  const hs = pts.map(([e, n]) => {
    const s = sample(...offsetDir(dir, e, n, R));
    return s.water ? 0 : s.heightM;
  }).filter(Number.isFinite).sort((a, b) => a - b);
  const mid = hs.length ? hs[Math.floor(hs.length / 2)] : 0;
  return Math.max(mid, MIN_BASE_HEIGHT_M);
}

// Clearings for the tree scatter (terrain/scatter.js opts.clear): every building, pad and road.
export function baseClearings(dir, R) {
  const out = [];
  const at = (e, n, r) => out.push({ dir: offsetDir(dir, e, n, R), radiusM: r });
  for (const s of BASE_SPOTS) at(s.e, s.n, s.r + 25);
  const line = (pts, r) => {
    for (let i = 1; i < pts.length; i++) {
      const [e0, n0] = pts[i - 1], [e1, n1] = pts[i], k = Math.max(1, Math.ceil(Math.hypot(e1 - e0, n1 - n0) / (r * 1.2)));
      for (let j = 0; j <= k; j++) at(e0 + ((e1 - e0) * j) / k, n0 + ((n1 - n0) * j) / k, r);
    }
  };
  line([[0, -135], [-700, -800], [-1810, -800]], 40);                  // crawlerway
  line([[-2100, -2200], [300, -2200]], 60);                            // runway
  line([[-1700, -2060], [-1700, -1975]], 90);                          // apron, hangar
  line([[-1650, -1065], [-1650, -2000]], 18);
  line([[-1980, -905], [-2200, -905], [-2200, -560]], 30);             // hangars
  line([[-1640, -1180], [-1520, -1190]], 60);                          // parking, offices
  line([[100, 100], [1550, 880]], 18);
  line([[100, -100], [1060, -1170]], 18);
  line([[30, 138], [480, 1290], [560, 1370]], 18);
  line([[-120, -70], [-1650, -1065]], 18);
  line([[-210, 150], [170, -170], [-180, -160]], 30);                  // water tower, spheres
  line([[-150, 90], [UAV_PAD.e + 15, UAV_PAD.n - 15]], 18);            // road to the UAV pad
  at(UAV_HANGAR.e, UAV_HANGAR.n, 40);                                  // UAV hangar
  return out;
}
