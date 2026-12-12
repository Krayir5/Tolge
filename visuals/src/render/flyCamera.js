// First-person "floating in space" camera: 360-degree look (pointer lock or drag), 6-DOF
// movement with damping, roll, and speed that scales with the distance to the nearest surface
// (slow drift next to the Moon, fast cruise between planets).
//
// The camera rides along with the nearest body (its "anchor"), so it hovers in place next to
// the Moon even though the Moon itself is moving around the Earth.
//
// Controls: W/S forward/back, A/D strafe, R/F up/down, Q/E roll, Shift boost,
// mouse wheel = speed multiplier, drag = look (the cursor is never hidden).

import {
  add, sub, scale, dot, length, normalize, lerp, quatMultiply, quatFromAxisAngle, quatRotate,
  quatNormalize, quatLookRotation, quatConjugate,
} from '../core/math.js';

const MOVE_KEYS = {
  KeyW: [0, 0, -1], KeyS: [0, 0, 1], KeyA: [-1, 0, 0], KeyD: [1, 0, 0], KeyR: [0, 1, 0], KeyF: [0, -1, 0],
  ArrowUp: [0, 0, -1], ArrowDown: [0, 0, 1], ArrowLeft: [-1, 0, 0], ArrowRight: [1, 0, 0],
};

// Radius of the bounding sphere of a body (ellipsoids use their largest axis).
export const bodyRadius = (cfg) => (cfg.radius || 0) * Math.max(...(cfg.shape || [1]));

// Nearest natural body (craft and vehicles ignored) by surface distance.
export function nearestBody(scene, point) {
  let best = null, bestD = Infinity;
  for (const n of scene.nodes) {
    if (n.cfg.kind === 'craft' || n.cfg.kind === 'vehicle' || n.cfg.kind === 'wind' || n.cfg.kind === 'pad') continue;
    const d = length(sub(point, n.position)) - bodyRadius(n.cfg);
    if (d < bestD) {
      bestD = d;
      best = n;
    }
  }
  return { node: best, surfaceDistance: bestD };
}

export class FlyCamera {
  constructor(element, options = {}) {
    this.enabled = false;
    this.lookSensitivity = options.lookSensitivity || 0.0022;
    this.rollSpeed = options.rollSpeed || 1.2; // rad/s
    this.damping = options.damping || 4; // 1/s, higher = snappier
    this.speedFactor = options.speedFactor || 0.8; // speed = factor x surface distance per second
    this.speedMul = 1;
    this.anchorId = null;
    this.rel = [0, 0, 10]; // position relative to the anchor body
    this.orientation = [0, 0, 0, 1];
    this.velocity = [0, 0, 0];
    this.pendingLook = [0, 0]; // mouse movement not yet applied (smoothed)
    this.keys = new Set();
    this.eye = [0, 0, 10];
    this.forward = [0, 0, -1];
    this.up = [0, 1, 0];
    this.scaleHint = 10;
    this.surfaceDistance = Infinity;
    this._anchorRot = null; // anchor's rotation last frame (to ride along with its spin)
    this.speed = 0;

    // Optional terrain: (node, unitDirWorld) -> ground height [m] above the body's radius, or null.
    this.groundHeight = null;
    if (element) this._attach(element);
  }

  // Place the camera at a world position looking at a world point.
  setPose(scene, eye, lookAt, upHint = [0, 1, 0]) {
    const { node } = nearestBody(scene, eye);
    this.anchorId = node ? node.cfg.id : null;
    this.rel = node ? sub(eye, node.position) : eye;
    this.orientation = quatLookRotation(sub(lookAt, eye), upHint);
    this.velocity = [0, 0, 0];
    this.pendingLook = [0, 0];
    this._anchorRot = node ? node.rotation : null;
    this._sync(scene);
  }

  _anchorPos(scene) {
    const a = this.anchorId && scene.byId.get(this.anchorId);
    return a ? a.position : [0, 0, 0];
  }

  _sync(scene) {
    this.eye = add(this._anchorPos(scene), this.rel);
    this.forward = quatRotate(this.orientation, [0, 0, -1]);
    this.up = quatRotate(this.orientation, [0, 1, 0]);
  }

  update(dt, scene) {
    // Re-anchor to whichever body is now nearest, keeping the world position.
    const world = add(this._anchorPos(scene), this.rel);
    const near = nearestBody(scene, world);
    if (near.node && near.node.cfg.id !== this.anchorId) {
      this.anchorId = near.node.cfg.id;
      this.rel = sub(world, near.node.position);
      this._anchorRot = null;
    }
    // Terrain bodies: turn with the planet when low (fully below 500 km, none above 3000 km),
    // so the ground does not slide past at the spin speed (18°/s at the default time scale).
    if (near.node) {
      const c = near.node.cfg, rot = near.node.rotation;
      if (c.terrain && c.realRadiusKm && this._anchorRot) {
        const altKm = (length(this.rel) / bodyRadius(c) - 1) * c.realRadiusKm;
        const ride = Math.min(Math.max((3000 - altKm) / 2500, 0), 1);
        let dq = quatMultiply(rot, quatConjugate(this._anchorRot));
        if (dq[3] < 0) dq = dq.map((v) => -v);
        const sinH = length([dq[0], dq[1], dq[2]]);
        if (ride > 0 && sinH > 1e-12) {
          const step = quatFromAxisAngle(scale([dq[0], dq[1], dq[2]], 1 / sinH), 2 * Math.acos(Math.min(1, dq[3])) * ride);
          this.rel = quatRotate(step, this.rel);
          this.velocity = quatRotate(step, this.velocity);
          this.orientation = quatNormalize(quatMultiply(step, this.orientation));
        }
      }
      this._anchorRot = rot;
    }
    // Terrain bodies: measure to the ground under the camera, not to the bare sphere.
    let groundUnits = 0;
    if (near.node && this.groundHeight && near.node.cfg.realRadiusKm) {
      const rel = sub(world, near.node.position);
      const h = this.groundHeight(near.node, normalize(rel));
      if (h != null) groundUnits = (h / (near.node.cfg.realRadiusKm * 1000)) * bodyRadius(near.node.cfg);
    }
    near.surfaceDistance -= groundUnits;
    this.surfaceDistance = near.surfaceDistance;

    // Look: apply a share of the pending mouse movement each frame (smooth, no overshoot).
    const k = 1 - Math.exp(-dt * 18);
    const [dx, dy] = this.pendingLook.map((v) => v * k);
    this.pendingLook = [this.pendingLook[0] - dx, this.pendingLook[1] - dy];
    let roll = 0;
    if (this.keys.has('KeyQ')) roll += 1;
    if (this.keys.has('KeyE')) roll -= 1;
    let q = this.orientation;
    q = quatMultiply(q, quatFromAxisAngle([0, 1, 0], -dx * this.lookSensitivity));
    q = quatMultiply(q, quatFromAxisAngle([1, 0, 0], -dy * this.lookSensitivity));
    q = quatMultiply(q, quatFromAxisAngle([0, 0, 1], roll * this.rollSpeed * dt));
    this.orientation = quatNormalize(q);

    // Move: target velocity in world space, eased with exponential damping.
    let local = [0, 0, 0];
    for (const code of this.keys) if (MOVE_KEYS[code]) local = add(local, MOVE_KEYS[code]);
    const boost = this.keys.has('ShiftLeft') || this.keys.has('ShiftRight') ? 6 : 1;
    const base = Math.min(Math.max(near.surfaceDistance * this.speedFactor, 1e-6), 4000);
    this.speed = base * this.speedMul * boost;
    const target = length(local) > 0 ? scale(quatRotate(this.orientation, normalize(local)), this.speed) : [0, 0, 0];
    this.velocity = lerp(this.velocity, target, 1 - Math.exp(-dt * this.damping));
    this.rel = add(this.rel, scale(this.velocity, dt));

    // Never enter a body: push back out to a thin skin above the surface.
    if (near.node) {
      const r = bodyRadius(near.node.cfg);
      // Terrain bodies: stand ~2 m above the ground; others keep a thin skin above the sphere.
      const minD = groundUnits || this.groundHeight && near.node.cfg.terrain
        ? r + groundUnits + (2 / (near.node.cfg.realRadiusKm * 1000)) * r
        : r + Math.max(0.002, r * 0.002);
      const d = length(this.rel);
      if (d < minD) {
        const n = normalize(this.rel);
        this.rel = scale(n, minD);
        const vn = dot(this.velocity, n);
        if (vn < 0) this.velocity = sub(this.velocity, scale(n, vn));
      }
      this.scaleHint = length(this.rel);
    }
    this._sync(scene);
  }

  _attach(el) {
    const doc = el.ownerDocument, win = doc.defaultView;
    let dragging = false;
    el.addEventListener('pointerdown', (e) => {
      if (!this.enabled) return;
      dragging = true; // drag to look; the cursor stays visible (no pointer lock)
    });
    win.addEventListener('pointerup', () => (dragging = false));
    win.addEventListener('pointermove', (e) => {
      if (!this.enabled || !dragging) return;
      this.pendingLook[0] += e.movementX || 0;
      this.pendingLook[1] += e.movementY || 0;
    });
    el.addEventListener('wheel', (e) => {
      if (!this.enabled) return;
      e.preventDefault();
      this.speedMul = Math.min(Math.max(this.speedMul * Math.exp(-e.deltaY * 0.0015), 0.02), 50);
    }, { passive: false });
    win.addEventListener('keydown', (e) => {
      if (!this.enabled || (e.target && e.target.closest && e.target.closest('input, select, textarea'))) return;
      if (MOVE_KEYS[e.code] || e.code === 'KeyQ' || e.code === 'KeyE' || e.code.startsWith('Shift')) {
        this.keys.add(e.code);
        if (e.code.startsWith('Arrow')) e.preventDefault();
      }
    });
    win.addEventListener('keyup', (e) => this.keys.delete(e.code));
    win.addEventListener('blur', () => this.keys.clear());
  }

  release() {
    this.keys.clear();
    this.velocity = [0, 0, 0];
  }
}
