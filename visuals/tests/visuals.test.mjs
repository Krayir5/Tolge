// Run: cd visuals && node --test tests/
import test from 'node:test';
import assert from 'node:assert/strict';
import * as M from '../src/core/math.js';
import { createSphere, createBoxes } from '../src/core/geometry.js';
import { bakeTexture } from '../src/textures/procedural.js';
import { createScene, updateScene, orbitPosition, sortByParent } from '../src/scene/scene.js';
import { SimBridge } from '../src/bridge/simBridge.js';
import { bodies } from '../src/config/bodies.js';
import { cameraViews } from '../src/config/scene.js';

const close = (a, b, eps = 1e-5) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < eps, `${a} vs ${b}`));

test('quaternion rotates +x to +y about z by 90 deg', () => {
  close(M.quatRotate(M.quatFromAxisAngle([0, 0, 1], Math.PI / 2), [1, 0, 0]), [0, 1, 0]);
});

test('lookAt + perspective puts the target at screen centre', () => {
  const vp = M.mat4Multiply(M.mat4Perspective(1, 1.5, 0.1, 100), M.mat4LookAt([3, 2, 5], [1, 0, -1], [0, 1, 0]));
  const p = M.transformPoint(vp, [1, 0, -1]);
  close([p[0], p[1]], [0, 0]);
  assert.ok(p[3] > 0);
});

test('normal matrix keeps normals perpendicular on a stretched ellipsoid', () => {
  const m = M.mat4Compose([0, 0, 0], M.quatFromAxisAngle([0, 1, 0], 0.7), [2, 1, 0.5]);
  const n = M.mat3Normal(m);
  // Tangent (1,-1,0) of the unit sphere at (1,1,0)/sqrt2, transformed like positions.
  const t = M.transformPoint(m, [1, -1, 0]).slice(0, 3);
  const nn = [0, 1, 2].map((r) => n[r] + n[3 + r]); // column-major mat3 times (1,1,0)
  assert.ok(Math.abs(M.dot(t, nn)) < 1e-5);
});

test('sphere mesh: unit normals, uv in range, indices in bounds', () => {
  const s = createSphere(24, 48);
  for (let i = 0; i < s.normals.length; i += 3) assert.ok(Math.abs(M.length([...s.normals.slice(i, i + 3)]) - 1) < 1e-5);
  assert.ok(s.uvs.every((v) => v >= 0 && v <= 1));
  assert.ok(s.indices.every((i) => i < s.positions.length / 3));
});

test('box faces wind counter-clockwise when seen from outside', () => {
  const b = createBoxes([{ size: [1, 2, 3] }]);
  for (let f = 0; f < b.indices.length; f += 3) {
    const [a, c, d] = [0, 1, 2].map((k) => [...b.positions.slice(b.indices[f + k] * 3, b.indices[f + k] * 3 + 3)]);
    const n = M.cross(M.sub(c, a), M.sub(d, a));
    const centre = M.scale(M.add(M.add(a, c), d), 1 / 3);
    assert.ok(M.dot(n, centre) > 0);
  }
});

test('procedural textures are deterministic and fill alpha', () => {
  for (const type of ['moon', 'earth', 'clouds', 'mars', 'venus', 'rocky']) {
    const a = bakeTexture({ type, seed: 4 }, 64), b = bakeTexture({ type, seed: 4 }, 64);
    assert.equal(a.width, 128);
    assert.deepEqual(a.data, b.data);
  }
  const moon = bakeTexture({ type: 'moon' }, 64);
  let lo = 255, hi = 0;
  for (let i = 3; i < moon.data.length; i += 4) {
    lo = Math.min(lo, moon.data[i]);
    hi = Math.max(hi, moon.data[i]);
  }
  assert.equal(lo, 0);
  assert.equal(hi, 255);
});

test('orbit closes after one period', () => {
  const o = { radius: 5, periodDays: 2, inclinationDeg: 30, phaseDeg: 10 };
  close(orbitPosition(o, 0.3), orbitPosition(o, 2.3), 1e-5);
  assert.ok(Math.abs(M.length(orbitPosition(o, 0.7)) - 5) < 1e-5);
});

test('config: parents first, unique ids, every view targets a real body', () => {
  const sorted = sortByParent(bodies);
  const seen = new Set();
  for (const b of sorted) {
    assert.ok(!seen.has(b.id), `duplicate id ${b.id}`);
    if (b.parent) assert.ok(seen.has(b.parent));
    seen.add(b.id);
  }
  for (const v of cameraViews) {
    const ids = v.mode === 'fly' ? [v.anchor, v.lookAt] : [v.target];
    for (const id of ids) assert.ok(seen.has(id), `${v.id} -> ${id}`);
  }
  assert.ok(cameraViews.length <= 10, 'keys 1..9 and 0 reach at most 10 views');
});

test('tidally locked Moon keeps local +z pointed at Earth', () => {
  const scene = createScene(bodies);
  for (const t of [0, 3.1, 11.7]) {
    updateScene(scene, t);
    const moon = scene.byId.get('moon'), earth = scene.byId.get('earth');
    const facing = M.quatRotate(moon.rotation, [0, 0, 1]);
    const toEarth = M.normalize(M.sub(earth.position, moon.position));
    // Lock is about the spin axis only, so compare in the orbital (x-z) plane.
    const flat = M.normalize([toEarth[0], 0, toEarth[2]]);
    assert.ok(M.dot(facing, flat) > 0.999);
  }
});

test('bridge override places a craft in metres relative to the Moon', () => {
  const scene = createScene(bodies);
  const bridge = new SimBridge(bodies);
  updateScene(scene, 1);
  bridge.setState('lunar-orbiter', { positionM: [1737400 * 2, 0, 0], relativeTo: 'moon' });
  updateScene(scene, 1, bridge.resolve(scene));
  const rel = M.sub(scene.byId.get('lunar-orbiter').position, scene.byId.get('moon').position);
  close(rel, [2, 0, 0], 1e-9);
  assert.throws(() => bridge.setState('nope', {}));
});

import { FlyCamera, nearestBody } from '../src/render/flyCamera.js';
import { bakeDetailTile } from '../src/textures/procedural.js';
import { createDust, createStarfield } from '../src/scene/starfield.js';

test('quatLookRotation points local -z along forward and keeps up hint', () => {
  for (const fwd of [[1, 0, 0], [0.3, -0.5, -0.8], [0, 0, 1]]) {
    const q = M.quatLookRotation(fwd, [0, 1, 0]);
    close(M.quatRotate(q, [0, 0, -1]), M.normalize(fwd));
    assert.ok(M.quatRotate(q, [0, 1, 0])[1] > 0);
  }
  // Degenerate: forward parallel to the up hint must still give a valid rotation.
  const q = M.quatLookRotation([0, 1, 0], [0, 1, 0]);
  close(M.quatRotate(q, [0, 0, -1]), [0, 1, 0]);
});

test('fly camera moves forward with damping, rides its anchor and never enters a body', () => {
  const scene = createScene(bodies);
  updateScene(scene, 0);
  const cam = new FlyCamera(null);
  const moon = scene.byId.get('moon');
  cam.setPose(scene, M.add(moon.position, [0, 0, 3]), moon.position);
  assert.equal(cam.anchorId, 'moon');
  cam.keys.add('KeyW');
  let prevSpeed = 0;
  for (let i = 0; i < 600; i++) {
    cam.update(1 / 60, scene);
    if (i === 2) assert.ok(cam.speed > 0 && M.length(cam.velocity) > prevSpeed);
    prevSpeed = M.length(cam.velocity);
  }
  const d = M.length(M.sub(cam.eye, moon.position));
  assert.ok(d >= 1 && d < 1.01, `distance ${d}`);
  // Anchor follows the Moon's motion: same relative offset after time passes.
  cam.keys.clear();
  for (let i = 0; i < 120; i++) cam.update(1 / 60, scene); // let velocity decay
  const rel = M.sub(cam.eye, moon.position);
  updateScene(scene, 2);
  cam.update(0, scene);
  close(M.sub(cam.eye, scene.byId.get('moon').position), rel, 1e-6);
  assert.ok(cam.eye.every(Number.isFinite));
});

test('nearestBody ignores craft and measures from the surface', () => {
  const scene = createScene(bodies);
  updateScene(scene, 0);
  const earth = scene.byId.get('earth');
  const { node, surfaceDistance } = nearestBody(scene, M.add(earth.position, [0, 5, 0]));
  assert.equal(node.cfg.id, 'earth');
  assert.ok(Math.abs(surfaceDistance - (5 - 3.67)) < 1e-6);
});

test('detail tile wraps seamlessly and point layers are well formed', () => {
  const t = bakeDetailTile(64, 3);
  const h = (i, j) => t.data[(j * 64 + i) * 4 + 3];
  let edge = 0, inner = 0;
  for (let j = 0; j < 64; j++) {
    edge += Math.abs(h(0, j) - h(63, j));
    inner += Math.abs(h(31, j) - h(32, j));
  }
  assert.ok(edge < inner * 3 + 64, `edge jump ${edge} vs inner ${inner}`);
  const dust = createDust({ count: 100, seed: 1 });
  assert.ok(dust.positions.every((v) => v >= 0 && v < 1));
  const shell = createStarfield({ count: 100, seed: 2, shell: [10, 20] });
  for (let i = 0; i < 100; i++) {
    const r = M.length([...shell.positions.slice(i * 3, i * 3 + 3)]);
    assert.ok(r >= 10 - 1e-3 && r <= 20 + 1e-3);
  }
});
