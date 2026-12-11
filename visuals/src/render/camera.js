// Orbit camera that follows a (moving) target body. Drag to rotate, wheel / pinch to zoom.
// Switching views eases position and distance instead of jumping.

import { DEG, add, sub, scale, normalize, lerp, quatRotate } from '../core/math.js';

const PITCH_LIMIT = 89 * DEG;

export class OrbitCamera {
  constructor(element) {
    this.enabled = true;
    this.forward = [0, 0, -1];
    this.up = [0, 1, 0];
    this.yaw = 0;
    this.pitch = 0.2;
    this.distance = 5;
    this.targetDistance = 5;
    this.minDistance = 0.01;
    // Surface radius of the target: zoom and easing act on the height above it, so the wheel
    // keeps the same feel from orbit down to a few hundred metres (0 = zoom on centre distance).
    this.floor = 0;
    // 0..1: near the ground the view turns from the planet's centre toward the horizon.
    this.horizonTilt = 0;
    this.followId = null;
    this.offset = [0, 0, 0]; // eases to zero after a view switch
    this.target = [0, 0, 0];
    this.eye = [0, 0, 5];
    this._angleGoal = null;
    this._attach(element);
  }

  // view: { target, distance, yawDeg?, pitchDeg? }; currentTarget: world pos of the new target.
  setView(view, currentTarget, minDistance) {
    this.offset = [
      this.target[0] - currentTarget[0],
      this.target[1] - currentTarget[1],
      this.target[2] - currentTarget[2],
    ];
    this.followId = view.target;
    this.minDistance = minDistance;
    this.targetDistance = Math.max(view.distance, minDistance);
    this._angleGoal = view.yawDeg === undefined ? null : [view.yawDeg * DEG, (view.pitchDeg || 0) * DEG];
  }

  // frame (optional quaternion): yaw/pitch are taken in that frame instead of world axes, so a
  // chase view keeps its angle on a vehicle (body +y = radially out) as it goes round its orbit.
  update(dt, followPosition, frame = null) {
    const k = 1 - Math.exp(-dt * 4);
    this.offset = scale(this.offset, 1 - k);
    this.target = add(followPosition, this.offset);
    const f = Math.min(this.floor, this.minDistance * 0.999);
    const h = Math.max(this.distance - f, 1e-9), ht = Math.max(this.targetDistance - f, 1e-9);
    this.distance = Math.max(f + Math.exp(Math.log(h) + (Math.log(ht) - Math.log(h)) * k), this.minDistance);
    if (this._angleGoal) {
      const dy = Math.atan2(Math.sin(this._angleGoal[0] - this.yaw), Math.cos(this._angleGoal[0] - this.yaw));
      this.yaw += dy * k;
      this.pitch += (this._angleGoal[1] - this.pitch) * k;
      if (Math.abs(dy) < 1e-3 && Math.abs(this._angleGoal[1] - this.pitch) < 1e-3) this._angleGoal = null;
    }
    const cp = Math.cos(this.pitch);
    let dir = [cp * Math.sin(this.yaw), Math.sin(this.pitch), cp * Math.cos(this.yaw)];
    if (frame) dir = quatRotate(frame, dir);
    this.up = frame ? quatRotate(frame, [0, 1, 0]) : [0, 1, 0];
    this.eye = add(this.target, scale(dir, this.distance));
    this.forward = normalize(sub(this.target, this.eye));
    if (this.horizonTilt > 0) {
      // Tangent along increasing pitch: always defined, it is "ahead" on the screen.
      const sp = Math.sin(this.pitch);
      let ahead = [-sp * Math.sin(this.yaw), cp, -sp * Math.cos(this.yaw)];
      if (frame) ahead = quatRotate(frame, ahead);
      const t = this.horizonTilt;
      this.forward = normalize(lerp(this.forward, ahead, t * 0.95));
      this.up = normalize(lerp(this.up, dir, t));
    }
    this.scaleHint = this.distance;
  }

  _zoom(factor) {
    const f = Math.min(this.floor, this.minDistance * 0.999);
    this.targetDistance = Math.min(Math.max(f + (this.targetDistance - f) * factor, this.minDistance), 20000);
  }

  _attach(el) {
    const pointers = new Map();
    let pinch = 0;
    el.addEventListener('pointerdown', (e) => {
      if (!this.enabled) return;
      el.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, [e.clientX, e.clientY]);
    });
    const end = (e) => {
      pointers.delete(e.pointerId);
      pinch = 0;
    };
    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
    el.addEventListener('pointermove', (e) => {
      const prev = pointers.get(e.pointerId);
      if (!prev) return;
      pointers.set(e.pointerId, [e.clientX, e.clientY]);
      if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        const d = Math.hypot(a[0] - b[0], a[1] - b[1]);
        if (pinch) this._zoom(pinch / d);
        pinch = d;
        return;
      }
      this._angleGoal = null;
      this.yaw -= (e.clientX - prev[0]) * 0.005;
      this.pitch = Math.min(Math.max(this.pitch + (e.clientY - prev[1]) * 0.005, -PITCH_LIMIT), PITCH_LIMIT);
    });
    el.addEventListener(
      'wheel',
      (e) => {
        if (!this.enabled) return;
        e.preventDefault();
        this._zoom(Math.exp(e.deltaY * 0.0025)); // ~22 % per notch: orbit to ground in ~50 notches
      },
      { passive: false },
    );
  }
}

