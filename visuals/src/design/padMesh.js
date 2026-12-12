// Launch pad under the active rocket, sized to it. Frame: +x up (the standing rocket's axis),
// origin at the rocket's base = the pad's top surface. The ground around is levelled PAD_RISE_M
// below that (renderer: earthTerrain setPads), so the pad stands proud of it. A few boxes only.
//   length ≥ 6 m: concrete slab with a steel flame deflector under the engines and a service tower
//                 with platforms and an umbilical arm;
//   smaller:      a base plate and a launch rail (hobby rockets fly off rails).
import { createBoxes } from '../core/geometry.js';

const CONCRETE = [0.56, 0.56, 0.54];
const STEEL = [0.62, 0.24, 0.18];
const RAIL = [0.7, 0.71, 0.74];
export const padRiseM = (length) => (length < 6 ? 0.08 : 0.4);   // pad top above the levelled ground

export function buildPadMesh({ length = 10, diameter = 1, railM = 0 } = {}) {
  const D = Math.max(diameter, 0.05);
  if (length < 6) {
    const rail = Math.max(railM || 1.5 * length, 1.0);
    const plate = Math.max(4 * D, 0.8);
    return [
      // top at the rocket's base, footing 0.5 m into the ground
      { name: 'pad', stage: 0, color: CONCRETE, spec: 0.1, mesh: createBoxes([{ size: [0.6, plate, plate], offset: [-0.3, 0, 0] }]) },
      { name: 'rail', stage: 0, color: RAIL, spec: 0.6, mesh: createBoxes([
        { size: [rail, 0.03, 0.03], offset: [rail / 2, D / 2 + 0.02, 0] },
        { size: [0.4, 0.06, 0.06], offset: [0.2, D / 2 + 0.05, 0] },
      ]) },
    ];
  }
  const S = Math.max(12, 4 * D + 10);        // slab half-size
  const h = D / 2 + 1.2;                     // flame deflector half-size (under the engines)
  const top = 0, th = 3.4, cx = top - th / 2;     // top at the rocket's base, 3 m foundation
  const slab = createBoxes([{ size: [th, 2 * S, 2 * S], offset: [cx, 0, 0] }]);
  const deflector = createBoxes([{ size: [0.12, 2 * h, 2 * h], offset: [top + 0.04, 0, 0] }]);   // 10 cm proud: no z-fight
  const H = length + 4, ty = h + 3;          // tower height and its distance from the axis
  const tower = [];
  for (const [dy, dz] of [[-1, -1], [-1, 1], [1, -1], [1, 1]]) {
    tower.push({ size: [H, 0.3, 0.3], offset: [top + H / 2, ty + dy, dz] });
  }
  for (let x = top + 4; x < top + H; x += 4) tower.push({ size: [0.15, 2.4, 2.4], offset: [x, ty, 0] });
  const armX = top + 0.8 * length, armLen = ty - 1 - D / 2;
  tower.push({ size: [0.35, armLen, 0.35], offset: [armX, D / 2 + armLen / 2, 0] });
  return [
    { name: 'pad', stage: 0, color: CONCRETE, spec: 0.08, mesh: slab },
    { name: 'deflector', stage: 0, color: [0.22, 0.21, 0.2], spec: 0.2, mesh: deflector },
    { name: 'tower', stage: 0, color: STEEL, spec: 0.3, mesh: createBoxes(tower) },
  ];
}
