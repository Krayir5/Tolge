// The only seam between the visuals and the simulation. The visuals never import physics code;
// a simulation (Python engine via ui/ SSE, a replay file, a test script...) pushes states here.
//
//   const { bridge } = window.mergenVisuals;
//   bridge.setState('lunar-orbiter', {
//     positionM: [x, y, z],        // metres, relative to `relativeTo` body centre, scene axes
//     relativeTo: 'moon',
//     quaternion: [qx, qy, qz, qw] // optional body attitude
//   });
//   bridge.clear('lunar-orbiter');  // back to the decorative orbit
//
// Or give `position` directly in visual units (world frame) if you already converted it.

import { add, scale } from '../core/math.js';

export class SimBridge {
  constructor(bodies) {
    this.bodies = new Map(bodies.map((b) => [b.id, b]));
    this.states = new Map(); // id -> raw state as pushed
  }

  setState(id, state) {
    if (!this.bodies.has(id)) throw new Error(`unknown body "${id}"`);
    if (state.positionM && !state.relativeTo) throw new Error('positionM needs relativeTo');
    this.states.set(id, state);
  }

  clear(id) {
    if (id === undefined) this.states.clear();
    else this.states.delete(id);
  }

  // Visual units per metre near `bodyId`: the body's visual radius / its real radius.
  unitsPerMetre(bodyId) {
    const b = this.bodies.get(bodyId);
    if (!b || !b.realRadiusKm) throw new Error(`"${bodyId}" needs realRadiusKm for metre conversion`);
    return b.radius / (b.realRadiusKm * 1000);
  }

  // Resolves pushed states into world-space overrides for scene.updateScene().
  // `scene` supplies current world positions of reference bodies.
  resolve(scene) {
    const out = new Map();
    for (const [id, s] of this.states) {
      const o = {};
      if (s.position) o.position = s.position;
      else if (s.positionM) {
        const ref = scene.byId.get(s.relativeTo);
        if (!ref) continue;
        o.position = add(ref.position, scale(s.positionM, this.unitsPerMetre(s.relativeTo)));
      }
      if (s.quaternion) o.quaternion = s.quaternion;
      out.set(id, o);
    }
    return out;
  }
}
