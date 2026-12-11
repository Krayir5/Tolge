// Scene graph: turns config/bodies.js into world positions and orientations for a given time.
// This "ambient motion" is decorative (circular orbits, constant spin). When the simulation
// bridge supplies a state for a body, that state wins (see bridge/simBridge.js).

import { DEG, add, sub, quatFromAxisAngle, quatMultiply, quatRotate, quatIdentity, quatLookRotation } from '../core/math.js';

const Y = [0, 1, 0];

// Orientation of an orbit plane: node rotation about +y, then inclination about +x.
// equatorTiltDeg first tilts the reference plane about +z (the parent's axial tilt), so the
// inclination is measured from the parent's equator instead of the ecliptic.
export function orbitFrame(orbit) {
  const q = quatMultiply(
    quatFromAxisAngle(Y, (orbit.nodeDeg || 0) * DEG),
    quatFromAxisAngle([1, 0, 0], (orbit.inclinationDeg || 0) * DEG),
  );
  return orbit.equatorTiltDeg ? quatMultiply(quatFromAxisAngle([0, 0, 1], orbit.equatorTiltDeg * DEG), q) : q;
}

// Position relative to the parent. Counter-clockwise seen from +y (the ecliptic north).
export function orbitPosition(orbit, tDays) {
  const a = (2 * Math.PI * tDays) / orbit.periodDays + (orbit.phaseDeg || 0) * DEG;
  return quatRotate(orbitFrame(orbit), [orbit.radius * Math.cos(a), 0, -orbit.radius * Math.sin(a)]);
}

export function spinRotation(cfg, tDays, position, parentPosition) {
  const spin = cfg.spin;
  if (!spin) return quatIdentity();
  if (spin.prograde && cfg.orbit) {
    // Body +x (the rocket's nose) along the orbital velocity, body +y radially outward.
    const a = orbitPosition(cfg.orbit, tDays), b = orbitPosition(cfg.orbit, tDays + 1e-4);
    return quatMultiply(quatLookRotation(sub(b, a), a), quatFromAxisAngle(Y, Math.PI / 2));
  }
  if (spin.lockedToParent && parentPosition) {
    // Local +z faces the parent (near side of the Moon, nadir side of a satellite).
    const d = sub(parentPosition, position);
    return quatFromAxisAngle(Y, Math.atan2(d[0], d[2]));
  }
  const tilt = quatFromAxisAngle([0, 0, 1], (spin.tiltDeg || 0) * DEG);
  const angle = (2 * Math.PI * tDays) / spin.periodDays + (spin.phaseDeg || 0) * DEG;
  return quatMultiply(tilt, quatFromAxisAngle(Y, angle));
}

// Parents before children so one pass can resolve world positions.
export function sortByParent(bodies) {
  const byId = new Map(bodies.map((b) => [b.id, b]));
  const out = [], state = new Map();
  const visit = (b) => {
    if (state.get(b.id) === 'done') return;
    if (state.get(b.id) === 'visiting') throw new Error(`parent cycle at "${b.id}"`);
    state.set(b.id, 'visiting');
    if (b.parent) {
      const p = byId.get(b.parent);
      if (!p) throw new Error(`"${b.id}" has unknown parent "${b.parent}"`);
      visit(p);
    }
    state.set(b.id, 'done');
    out.push(b);
  };
  bodies.forEach(visit);
  return out;
}

export function createScene(bodies) {
  const nodes = sortByParent(bodies).map((cfg) => ({
    cfg,
    position: [0, 0, 0],
    rotation: quatIdentity(),
    external: false, // true while the bridge drives this node
  }));
  return { nodes, byId: new Map(nodes.map((n) => [n.cfg.id, n])) };
}

// overrides: Map id -> { position?: [x,y,z] world units, quaternion?: [x,y,z,w] }
export function updateScene(scene, tDays, overrides) {
  for (const node of scene.nodes) {
    const { cfg } = node;
    const parent = cfg.parent ? scene.byId.get(cfg.parent) : null;
    const ov = overrides && overrides.get(cfg.id);
    if (ov && ov.position) node.position = ov.position;
    else if (parent && cfg.orbit) node.position = add(parent.position, orbitPosition(cfg.orbit, tDays));
    else node.position = cfg.position || (parent ? parent.position : [0, 0, 0]);
    node.rotation = ov && ov.quaternion ? ov.quaternion : spinRotation(cfg, tDays, node.position, parent && parent.position);
    node.external = Boolean(ov);
  }
}
