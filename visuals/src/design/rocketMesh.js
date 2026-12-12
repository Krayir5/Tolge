// Builds the 3D rocket from a design + its analysis. Geometry is in metres in the body frame
// (+x toward the nose), shifted so the origin is the centre of mass: the scene can then place
// and rotate the vehicle about its CM, which is what the physics state will describe later.
// Returns one mesh per component: [{ name, stage, mesh, color, spec, doubleSided }].

import { materials as defaultMaterials } from './materials.js';
import { hash } from '../scene/damage.js';

const SEG = 40; // segments around the axis

function builder() {
  const positions = [], normals = [], indices = [];
  return {
    positions, normals, indices,
    vertex(p, n) {
      positions.push(p[0], p[1], p[2]);
      normals.push(n[0], n[1], n[2]);
      return positions.length / 3 - 1;
    },
    done() {
      return {
        positions: new Float32Array(positions), normals: new Float32Array(normals),
        uvs: new Float32Array((positions.length / 3) * 2), indices: new Uint16Array(indices),
      };
    },
  };
}

// Surface of revolution between two profile points (x, r), outward normals, CCW from outside.
function band(b, x0, r0, x1, r1) {
  const dx = x1 - x0, dr = r1 - r0, l = Math.hypot(dx, dr) || 1;
  const nx = -dr / l, nr = dx / l; // profile normal (x, radial)
  const base = b.positions.length / 3;
  for (let j = 0; j <= SEG; j++) {
    const a = (j / SEG) * 2 * Math.PI, c = Math.cos(a), s = Math.sin(a);
    b.vertex([x0, r0 * c, r0 * s], [nx, nr * c, nr * s]);
    b.vertex([x1, r1 * c, r1 * s], [nx, nr * c, nr * s]);
  }
  for (let j = 0; j < SEG; j++) {
    const a0 = base + j * 2, a1 = a0 + 1, b0 = a0 + 2, b1 = a0 + 3;
    b.indices.push(a0, b0, b1, a0, b1, a1);
  }
}

// Flat disc at x facing +x (dir = 1) or -x (dir = -1).
function cap(b, x, r, dir) {
  if (r <= 0) return;
  const centre = b.vertex([x, 0, 0], [dir, 0, 0]);
  const ring = [];
  for (let j = 0; j <= SEG; j++) {
    const a = (j / SEG) * 2 * Math.PI;
    ring.push(b.vertex([x, r * Math.cos(a), r * Math.sin(a)], [dir, 0, 0]));
  }
  for (let j = 0; j < SEG; j++) {
    if (dir > 0) b.indices.push(centre, ring[j], ring[j + 1]);
    else b.indices.push(centre, ring[j + 1], ring[j]);
  }
}

// Planar quad with its normal turned away from `inside`.
function quad(b, p, inside) {
  const u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
  const v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
  let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
  const l = Math.hypot(...n) || 1;
  n = n.map((x) => x / l);
  const c = [0, 1, 2].map((k) => (p[0][k] + p[1][k] + p[2][k] + p[3][k]) / 4 - inside[k]);
  let order = [0, 1, 2, 3];
  if (n[0] * c[0] + n[1] * c[1] + n[2] * c[2] < 0) {
    n = n.map((x) => -x);
    order = [0, 3, 2, 1];
  }
  const ids = order.map((k) => b.vertex(p[k], n));
  b.indices.push(ids[0], ids[1], ids[2], ids[0], ids[2], ids[3]);
}

// Tangent-ogive nose profile from base radius r over length L (tip at xTop).
function ogive(xBase, L, r, steps = 12) {
  const rho = (r * r + L * L) / (2 * r);
  const pts = [];
  for (let i = 0; i <= steps; i++) {
    const fromTip = L - (L * i) / steps; // distance from the tip
    const y = Math.sqrt(Math.max(rho * rho - (L - fromTip) ** 2, 0)) + r - rho;
    pts.push([xBase + L - fromTip, Math.max(y, 0)]);
  }
  return pts; // from base (x = xBase, r) to tip (x = xBase + L, 0)
}

// lib.skipFins: Set of fin indices (counted over all fin sets, in order) left out: fins that came off.
export function buildRocketMesh(design, analysis, lib = {}) {
  const mats = lib.materials || defaultMaterials, skip = lib.skipFins || new Set();
  let finIndex = 0;
  const shift = analysis.totals.cmX;
  const out = [];
  design.components.forEach((c, i) => {
    const pos = analysis.layout[i];
    const b = builder();
    const x0 = pos.xBase - shift, x1 = pos.xTop - shift, r = (c.diameter || 0) / 2;
    let color = mats[c.material] ? mats[c.material].color : [0.9, 0.9, 0.9];
    let spec = 0.35, doubleSided = false;
    if (c.type === 'nose') {
      const prof = ogive(x0, c.length, r);
      for (let k = 0; k < prof.length - 1; k++) band(b, prof[k][0], prof[k][1], prof[k + 1][0], prof[k + 1][1]);
      cap(b, x0, r, -1);
    } else if (c.type === 'tank' || c.type === 'body' || c.type === 'payload' || c.type === 'recovery') {
      band(b, x0, r, x1, r);
      cap(b, x0, r, -1);
      cap(b, x1, r, 1);
      if (c.type === 'payload') color = [0.93, 0.93, 0.92];
      if (c.type === 'body' || c.type === 'recovery') spec = 0.2;
      if (c.type === 'recovery') color = [0.95, 0.47, 0.13];   // the recovery bay: safety orange
    } else if (c.type === 'engine') {
      // Bell nozzle -> throat -> combustion chamber -> top plate; open exit, so draw both sides.
      const L = c.length, xt = x0 + 0.62 * L, rt = 0.3 * r, rc = 0.48 * r;
      const bell = [[x0, r], [x0 + 0.2 * L, 0.8 * r], [x0 + 0.42 * L, 0.52 * r], [xt, rt]];
      for (let k = 0; k < bell.length - 1; k++) band(b, bell[k][0], bell[k][1], bell[k + 1][0], bell[k + 1][1]);
      band(b, xt, rt, xt + 0.08 * L, rc);
      band(b, xt + 0.08 * L, rc, x1, rc);
      cap(b, x1, rc, 1);
      doubleSided = true;
      spec = 0.6;
    } else if (c.type === 'fins') {
      const r0 = (pos.hostRadius || 0) * 0.98, t = c.thickness / 2000, xb = pos.xBase - shift;
      for (let k = 0; k < c.count; k++) {
        if (skip.has(finIndex++)) continue;
        const a = (2 * Math.PI * k) / c.count, ca = Math.cos(a), sa = Math.sin(a);
        // 2D outline in (x, radial): clipped delta, straight trailing edge at the base.
        const outline = [[xb, r0], [xb + c.root, r0], [xb + (c.tip || 0), r0 + c.span], [xb, r0 + c.span]];
        const P = (pt, side) => [pt[0], pt[1] * ca - side * t * sa, pt[1] * sa + side * t * ca];
        const top = outline.map((pt) => P(pt, 1)), bot = outline.map((pt) => P(pt, -1));
        const inside = P([xb + c.root / 3, r0 + c.span / 3], 0);
        quad(b, top, inside);
        quad(b, bot, inside);
        for (let e = 0; e < 4; e++) {
          const n = (e + 1) % 4;
          quad(b, [top[e], top[n], bot[n], bot[e]], inside);
        }
      }
    }
    out.push({ name: c.name, stage: c.stage, mesh: b.done(), color, spec, doubleSided });
  });
  return out;
}

// The wreck after a flight (scene/damage.js assessDamage): the same meshes, crumpled at the end
// that hit the ground, dented by each part's damage level, scorched, and — in a crash — the parts
// that broke apart (state "Parçalandı") thrown beside the hull. Drawn lying on the ground: body
// +z is up and the ground is at z = -R (the largest hull radius), see flightPanel's wreck pose.
export function buildWreckMesh(design, analysis, damage, lib = {}) {
  const meshes = buildRocketMesh(design, analysis, lib);
  const shift = analysis.totals.cmX, L = analysis.totals.length, s = damage.severity;
  const hulls = design.components.map((c, i) => [c, i]).filter(([c]) => c.type !== 'fins');
  const R = Math.max(...hulls.map(([c]) => c.diameter / 2));
  const keep = hulls.reduce((a, b) => (analysis.components[b[1]].structMass > analysis.components[a[1]].structMass ? b : a))[1];
  const end = damage.contact === 'tail' ? -shift : damage.contact === 'nose' ? L - shift : null;
  const sign = damage.contact === 'tail' ? 1 : -1; // from the contact end into the vehicle
  const D = 0.35 * L * s, squeeze = 0.55 * s; // crumple depth and how much of it is lost
  const CHAR = [0.09, 0.08, 0.07];
  return meshes.map((m, i) => {
    const c = design.components[i], q = damage.parts[i], pos = analysis.layout[i];
    const broken = damage.outcome === 'crash' && q.level >= 0.7 && i !== keep;
    const xc = (c.type === 'fins' ? pos.xBase + c.root / 2 : (pos.xBase + pos.xTop) / 2) - shift;
    const rest = -R + (c.type === 'fins' ? c.span / 2 : c.diameter / 2); // centre height of a thrown piece
    const ang = (hash(i, 3) - 0.5) * 2.6, ca = Math.cos(ang), sa = Math.sin(ang);
    const off = [(hash(i, 1) - 0.5) * L * 0.5, (hash(i, 7) < 0.5 ? -1 : 1) * (R * 3 + L * 0.3 * hash(i, 2)), 0];
    const r0 = (pos.hostRadius || 0) * 0.98;
    const P = m.mesh.positions.slice(), N = m.mesh.normals.slice();
    for (let v = 0; v < P.length; v += 3) {
      let x = P[v], y = P[v + 1], z = P[v + 2];
      const rr = Math.hypot(y, z), a = Math.atan2(z, y);
      if (end !== null) { // crumple zone
        const dist = (x - end) * sign;
        if (dist < D) {
          x = end + sign * dist * (1 - squeeze);
          const bulge = 1 + 0.3 * s * (1 - dist / D) * (0.5 + hash(Math.round(a * 4), Math.round(dist * 5)));
          y *= bulge;
          z *= bulge;
        } else x -= sign * D * squeeze;
      }
      if (c.type === 'fins') { // bent sideways, more toward the tip
        const bend = q.level * 0.5 * Math.max(rr - r0, 0);
        y -= Math.sin(a) * bend;
        z += Math.cos(a) * bend;
      } else if (rr > 1e-6) { // dents
        const k = 1 - 0.22 * q.level * hash(Math.round(x * 3 / Math.max(R, 0.05)), Math.round(a * 3));
        y *= k;
        z *= k;
      }
      if (broken) { // rigid: turn about the vertical through its centre, then lay it beside the hull
        const dx = x - xc;
        [x, y] = [xc + dx * ca - y * sa + off[0], dx * sa + y * ca + off[1]];
        z += rest;
        const nx = N[v], ny = N[v + 1];
        N[v] = nx * ca - ny * sa;
        N[v + 1] = nx * sa + ny * ca;
      }
      P[v] = x;
      P[v + 1] = y;
      P[v + 2] = z;
    }
    const k = Math.min(0.85, q.level * 0.8 + (q.fire ? 0.3 : 0));
    const color = m.color.map((v, j) => v + (CHAR[j] - v) * k);
    return { ...m, color, spec: m.spec * (1 - k), mesh: { ...m.mesh, positions: P, normals: N } };
  });
}
