// Run: cd visuals && node --test tests/
import test from 'node:test';
import assert from 'node:assert/strict';
import * as M from '../src/core/math.js';
import { createSphere, createBoxes } from '../src/core/geometry.js';
import { bakeTexture } from '../src/textures/procedural.js';
import { createScene, updateScene, orbitPosition, sortByParent } from '../src/scene/scene.js';
import { SimBridge } from '../src/bridge/simBridge.js';
import { bodies } from '../src/config/bodies.js';
import { cameraViews, sceneConfig } from '../src/config/scene.js';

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
    const ids = v.ground ? [v.ground] : v.mode === 'fly' ? [v.anchor, v.lookAt] : [v.target];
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

// --- Vehicle design: analysis, mesh, prograde attitude ---
import { analyzeDesign, layoutStack, G0 } from '../src/design/analysis.js';
import { buildRocketMesh } from '../src/design/rocketMesh.js';
import { presets } from '../src/design/presets.js';
import { materials, propellants } from '../src/design/materials.js';
import { spinRotation } from '../src/scene/scene.js';

const near = (a, b, rel = 1e-9) => assert.ok(Math.abs(a - b) <= rel * Math.max(1, Math.abs(b)), `${a} != ${b}`);

test('tank analysis: shell + bulkhead mass, propellant, hoop stress, CM and Tsiolkovsky dv', () => {
  const d = { name: 't', components: [
    { type: 'tank', name: 'T', stage: 1, length: 10, diameter: 2, wall: 5, material: 'al2219', propellant: 'lox-rp1', fill: 50, pressureBar: 4 },
    { type: 'engine', name: 'E', stage: 1, length: 1, diameter: 1, mass: 500, material: 'inconel718', thrust: 400, isp: 300 },
  ] };
  const a = analyzeDesign(d);
  assert.ok(a.ok, a.errors.join());
  const r = 1, t = 0.005, rho = materials.al2219.density;
  const shell = (Math.PI * 2 * 10 + 2 * Math.PI * r * r) * t * rho;
  near(a.components[0].structMass, shell);
  const prop = Math.PI * (r - t) ** 2 * 10 * 0.5 * propellants['lox-rp1'].density;
  near(a.totals.propMass, prop);
  near(a.components[0].hoop.stressMPa, (4e5 * r) / t / 1e6); // 80 MPa
  // layout: engine at the base (x 0..1), tank above it (x 1..11); settled propellant fills x 1..6
  assert.deepEqual(layoutStack(d.components).map((p) => [p.xBase, p.xTop]), [[1, 11], [0, 1]]);
  const m = [shell, prop, 500], x = [6, 3.5, 0.6];
  near(a.totals.cmX, m.reduce((s, v, i) => s + v * x[i], 0) / (shell + prop + 500));
  const m0 = shell + prop + 500, mf = shell + 500;
  near(a.stages[0].dv, 300 * G0 * Math.log(m0 / mf));
  near(a.stages[0].tw, 400e3 / (m0 * G0));
  near(a.totals.rawCost, shell * materials.al2219.pricePerKg + 500 * materials.inconel718.pricePerKg);
  // physics export: masses add up, engine nozzle at the base, thrust in newtons
  near(a.physics.parts.reduce((s, p) => s + p.mass, 0), a.totals.totalMass);
  assert.deepEqual(a.physics.engines[0].nozzle, [0, 0, 0]);
  assert.equal(a.physics.engines[0].thrust, 400e3);
});

test('presets analyse cleanly; staging, overlap and invalid input are handled', () => {
  for (const [id, p] of Object.entries(presets)) {
    const a = analyzeDesign(p);
    assert.ok(a.ok, `${id}: ${a.errors.join()}`);
    assert.ok(a.totals.totalMass > a.totals.dryMass && a.totals.Iyy > a.totals.Ixx && a.totals.dvTotal > 0, id);
    near(a.materials.reduce((s, m) => s + m.share, 0), 1);
  }
  const a = analyzeDesign(presets['iki-kademe']);
  assert.equal(a.stages.length, 2);
  assert.ok(a.stages[1].m0 < a.stages[0].mf, 'upper stage starts lighter than the spent lower stage');
  const inter = presets['iki-kademe'].components.findIndex((c) => c.overlap);
  assert.equal(a.layout[inter - 1].xBase, a.layout[inter].xTop - presets['iki-kademe'].components[inter].overlap);
  const bad = analyzeDesign({ name: 'x', components: [{ type: 'tank', name: 'T', stage: 1, length: -1, diameter: 1, wall: 900, material: 'nope', propellant: 'lox-rp1', fill: 120, pressureBar: 1 }] });
  assert.equal(bad.ok, false);
  assert.ok(bad.errors.length >= 3);
});

test('rocket mesh: indices in range, winding matches normals, centred on the CM', () => {
  const d = presets['iki-kademe'], a = analyzeDesign(d);
  const parts = buildRocketMesh(d, a);
  assert.equal(parts.length, d.components.length);
  let minX = Infinity, maxX = -Infinity;
  for (const { mesh } of parts) {
    const P = mesh.positions, N = mesh.normals, I = mesh.indices;
    assert.ok(I.every((i) => i < P.length / 3));
    for (let k = 0; k < I.length; k += 3) {
      const v = [0, 1, 2].map((j) => [P[I[k + j] * 3], P[I[k + j] * 3 + 1], P[I[k + j] * 3 + 2]]);
      const n = M.cross(M.sub(v[1], v[0]), M.sub(v[2], v[0]));
      if (M.length(n) < 1e-9) continue;
      assert.ok(M.dot(n, [N[I[k] * 3], N[I[k] * 3 + 1], N[I[k] * 3 + 2]]) > 0, 'triangle wound against its normal');
    }
    for (let k = 0; k < P.length; k += 3) { minX = Math.min(minX, P[k]); maxX = Math.max(maxX, P[k]); }
  }
  near(minX, -a.totals.cmX, 1e-5);
  near(maxX, a.totals.length - a.totals.cmX, 1e-5);
});

test('vehicle flies nose first (body +x along velocity) and is ignored by nearestBody', () => {
  const cfg = bodies.find((b) => b.id === 'vehicle');
  const tDays = 0.3, p0 = orbitPosition(cfg.orbit, tDays), p1 = orbitPosition(cfg.orbit, tDays + 1e-5);
  const q = spinRotation(cfg, tDays, p0, [0, 0, 0]);
  const nose = M.quatRotate(q, [1, 0, 0]), vel = M.normalize(M.sub(p1, p0));
  assert.ok(M.dot(nose, vel) > 0.999);
  assert.ok(Math.abs(M.dot(M.quatRotate(q, [0, 1, 0]), M.normalize(p0))) > 0.99, 'body +y radial');
  const scene = createScene(bodies);
  updateScene(scene, tDays);
  const v = scene.byId.get('vehicle');
  assert.notEqual(nearestBody(scene, v.position).node.cfg.id, 'vehicle');
});

// --- Mission pre-flight: atmosphere, gravity, orbit, azimuth, go/no-go ---
import { isa, localGravity, orbitElements, launchAzimuth, windComponents, assessMission } from '../src/mission/environment.js';
import { sites, defaultMission, siteOf, applyOrbitPreset } from '../src/mission/sites.js';

test('ISA, WGS-84 gravity and orbit elements match reference values', () => {
  const s = isa(0);
  near(s.T, 288.15); near(s.p, 101325); near(s.rho, 1.225, 1e-4); near(s.a, 340.29, 1e-4);
  near(isa(11000).T, 216.65); near(isa(11000).p, 22632, 1e-3);
  near(isa(0, 10).rho, 101325 / (287.05287 * 298.15)); // ISA+10: same pressure, warmer, thinner
  near(localGravity(0), 9.7803253359); near(localGravity(90), 9.8321849, 1e-6);
  near(localGravity(45, 1000), localGravity(45) - 3.086e-3);
  const o = orbitElements(400, 400);
  near(o.period / 60, 92.56, 1e-3); near(o.vPerigee, 7668.6, 1e-3); near(o.e, 0);
  const gto = orbitElements(200, 35786);
  assert.ok(gto.e > 0.7 && gto.vPerigee > o.vPerigee);
});

test('launch azimuth: due east at i = latitude, polar branches, unreachable below latitude', () => {
  const v = 7800;
  near(launchAzimuth(28.6, 28.6, v).inertialDeg, 90, 1e-6);
  assert.equal(launchAzimuth(28.6, 20, v), null);
  near(launchAzimuth(10, 90, v).inertialDeg, 0, 1e-9); // polar: due north (inertial)
  const south = launchAzimuth(34.6, 97.8, v, [140, 210]);
  assert.ok(south.groundDeg > 180 && south.groundDeg < 200, `${south.groundDeg}`);
  const w = windComponents(10, 90, 90); // wind from the east while flying east: pure headwind
  near(w.head, 10); near(w.cross, 0, 1e-9);
});

test('mission assessment: default is go; gusts, low perigee and site corridor give no-go', () => {
  const v = analyzeDesign(presets['iki-kademe']);
  const m = structuredClone(defaultMission);
  const ok = assessMission(m, siteOf(m), v);
  assert.equal(ok.status, 'go', ok.checks.filter((c) => c.status !== 'go').map((c) => c.detail).join('; '));
  assert.ok(ok.dv.rotationGain > 350 && ok.dv.margin > 0);
  const gust = structuredClone(m); gust.environment.gustSpeed = 20;
  assert.equal(assessMission(gust, siteOf(gust), v).status, 'nogo');
  const low = structuredClone(m); low.orbit.perigeeKm = 120;
  assert.equal(assessMission(low, siteOf(low), v).status, 'nogo');
  const vsfb = applyOrbitPreset({ ...structuredClone(m), siteId: 'vsfb' }, 'iss'); // NE launch from Vandenberg
  assert.ok(assessMission(vsfb, siteOf(vsfb), v).checks.some((c) => c.label === 'Fırlatma yönü' && c.status === 'nogo'));
  const sso = applyOrbitPreset({ ...structuredClone(m), siteId: 'vsfb' }, 'sso');
  assert.equal(assessMission(sso, siteOf(sso), v).checks.find((c) => c.label === 'Fırlatma yönü').status, 'go');
  for (const s of sites) assert.ok(Math.abs(s.lat) < 90 && Math.abs(s.lon) <= 180, s.id);
});

// ---- Earth surface (terrain/) ----
import { createEarthTerrain } from '../src/terrain/earthTerrain.js';
import { buildPatch, patchIsStale, patchAngle } from '../src/terrain/surfacePatch.js';
import { cross as vcross, sub as vsub, dot as vdot } from '../src/core/math.js';
import { sphereDirections } from '../src/textures/procedural.js';

test('terrain matches the baked texture: same land/sea at texel centres, finite heights', () => {
  const tex = bakeTexture({ type: 'earth', seed: 7 }, 64);
  const T = createEarthTerrain({ seed: 7, detailOctaves: 4 }, tex.meta.thresholds);
  const dirs = sphereDirections(tex.width, tex.height);
  let agree = 0, n = 0, land = 0, area = 0; // land share weighted by cos(lat): the grid oversamples the poles
  for (let p = 0; p < tex.width * tex.height; p += 7) {
    const s = T.sample(dirs[p * 3], dirs[p * 3 + 1], dirs[p * 3 + 2]);
    assert.ok(Number.isFinite(s.heightM) && s.heightM >= 0 && s.heightM < T.maxHeightM);
    const texSea = tex.data[p * 4 + 3] / 255 < 0.3 - 1e-3;
    if (texSea === s.water) agree++;
    const w = Math.sqrt(1 - dirs[p * 3 + 1] ** 2);
    if (!s.water && s.heightM > 0) land += w;
    area += w;
    n++;
  }
  assert.ok(agree / n > 0.9, `land/sea agreement ${agree / n}`);
  assert.ok(land / area > 0.2 && land / area < 0.45, `land fraction ${land / area}`);
});

test('surface patch: centred under the camera, outward winding, reaches past the horizon, rebuilds on move', () => {
  const tex = bakeTexture({ type: 'earth', seed: 7 }, 64);
  const T = createEarthTerrain({ seed: 7, detailOctaves: 4 }, tex.meta.thresholds);
  const R = 6371000, c = [0.3, 0.5, 0.81];
  const p = buildPatch(T, c, 2000, R, 16, 24);
  const P = (i) => [p.positions[i * 3], p.positions[i * 3 + 1], p.positions[i * 3 + 2]];
  for (let k = 0; k < p.indices.length; k += 3) {
    const [a, b, d] = [P(p.indices[k]), P(p.indices[k + 1]), P(p.indices[k + 2])];
    const n = vcross(vsub(b, a), vsub(d, a));
    assert.ok(vdot(n, p.center) > 0, `triangle ${k / 3} faces down`);
  }
  assert.ok(p.angle * R > Math.sqrt(2 * R * 2000), 'patch covers the horizon');
  near(patchAngle(R, 2000, 0) * R, Math.sqrt(2 * R * 2000), 1e-6);
  assert.equal(patchIsStale(p, c, 2000, R), false);
  assert.equal(patchIsStale(p, c, 4000, R), true);
  assert.equal(patchIsStale(p, [0.31, 0.5, 0.81], 2000, R), true);
});

test('surface patch near the ground on a hill: fine rings, mesh stays below an eye 5 m up', () => {
  const tex = bakeTexture({ type: 'earth', seed: 7 }, 64);
  const T = createEarthTerrain({ seed: 7 }, tex.meta.thresholds);
  const R = 6371000;
  // A hill: first land point above 300 m on a coarse lat/lon scan.
  let c = null, h = 0;
  for (let la = -50; la <= 50 && !c; la += 2) {
    for (let lo = -180; lo < 180 && !c; lo += 2) {
      const d = [Math.cos(la * Math.PI / 180) * Math.sin(lo * Math.PI / 180), Math.sin(la * Math.PI / 180), Math.cos(la * Math.PI / 180) * Math.cos(lo * Math.PI / 180)];
      const s = T.sample(...d);
      if (!s.water && s.heightM > 300) [c, h] = [d, s.heightM];
    }
  }
  assert.ok(c, 'found a hill');
  const p = buildPatch(T, c, h + 5, R, 56, 96, 5);
  assert.ok(p.positions[3] !== undefined);
  // Vertices within 10 m of the centre are below the eye (h + 5 m above sea level).
  for (let k = 0; k < p.positions.length / 3; k++) {
    const v = [p.positions[k * 3], p.positions[k * 3 + 1], p.positions[k * 3 + 2]];
    const up = vdot(v, p.center), side = Math.hypot(v[0] - p.center[0] * up, v[1] - p.center[1] * up, v[2] - p.center[2] * up);
    if (side < 10) assert.ok(up < h + 5, `vertex ${k} at ${up.toFixed(1)} m is above the eye`);
  }
  assert.equal(patchIsStale(p, c, h + 5, R, 5), false);
  assert.equal(patchIsStale(p, c, h + 5, R, 50), true); // climbed well above the hill: rebuild
});

// --- Placement: vehicles and wind on the ground, tree scatter, far picking ---
import { groundPose } from '../src/scene/scene.js';
import { windVectorENU, windAt, sanitizePlacements, newPlacement, setField } from '../src/scene/placements.js';
import { buildScatter } from '../src/terrain/scatter.js';
import { pickTerrain as pickT } from '../src/terrain/pick.js';
import { createEarthTerrain as makeTerrain } from '../src/terrain/earthTerrain.js';

const earthTerrain = (() => {
  let t = null;
  return () => (t ||= makeTerrain({ seed: 7 }, bakeTexture({ type: 'earth', seed: 7 }, 64).meta.thresholds));
})();
const latLon = (la, lo) => {
  const D = Math.PI / 180;
  return [Math.cos(la * D) * Math.sin(lo * D), Math.sin(la * D), Math.cos(la * D) * Math.cos(lo * D)];
};

test('wind vector: weather convention (from), vertical angle, sum with fade-out', () => {
  close(windVectorENU({ fromDeg: 270, speedMs: 10, elevationDeg: 0 }), [10, 0, 0]); // westerly blows east
  close(windVectorENU({ fromDeg: 0, speedMs: 10, elevationDeg: 0 }), [0, -10, 0]); // northerly blows south
  close(windVectorENU({ fromDeg: 90, speedMs: 10, elevationDeg: 30 }), [-10 * Math.cos(Math.PI / 6), 0, 5]);
  const R = 6371000, c = latLon(10, 20);
  const w = { ...newPlacement('wind', { dir: c, heightM: 0 }), fromDeg: 270, speedMs: 10, elevationDeg: 0, radiusM: 1000, topM: 500 };
  close(windAt([w], c, 100, R), [10, 0, 0]);
  close(windAt([w], latLon(10, 20.05), 100, R), [0, 0, 0]); // ~5.5 km away: outside
  close(windAt([w], c, 600, R), [0, 0, 0]); // above the top
  close(windAt([w, w], c, 100, R), [20, 0, 0]); // components add up
});

test('placements: saved list is cleaned, fields are clamped', () => {
  const ok = newPlacement('vehicle', { dir: [0, 2, 0], heightM: 12 }, { vehicle: 'current' });
  setField(ok, 'tiltDeg', 200);
  assert.equal(ok.tiltDeg, 90);
  close(ok.dir, [0, 1, 0]);
  const out = sanitizePlacements([ok, { id: 'x', type: 'ufo', dir: [1, 0, 0] }, { id: 'y', type: 'wind', dir: [NaN, 0, 0] },
    { id: 'z', type: 'wind', dir: [1, 0, 0], speedMs: 'fast' }, null]);
  assert.deepEqual(out.map((p) => p.id), [ok.id, 'z']);
  assert.equal(out[1].speedMs, 8); // bad value -> default
});

test('groundPose: heading and tilt lean the nose from the base, camera frame stays level', () => {
  const scene = createScene(bodies);
  updateScene(scene, 0);
  const earth = scene.byId.get('earth'), upm = earth.cfg.radius / (earth.cfg.realRadiusKm * 1000);
  const dir = latLon(0, 0), up = M.quatRotate(earth.rotation, dir);
  const g = { body: 'earth', dir, heightM: 100, liftM: 10, headingDeg: 90, tiltDeg: 30 };
  const p = groundPose({ ground: g }, earth);
  const nose = M.quatRotate(p.rotation, [1, 0, 0]);
  assert.ok(Math.abs(M.dot(nose, up) - Math.cos(Math.PI / 6)) < 1e-6, 'tilted 30 deg from vertical');
  const axis = M.quatRotate(earth.rotation, [0, 1, 0]);
  const north = M.normalize(M.sub(axis, M.scale(up, M.dot(axis, up)))), east = M.cross(north, up);
  assert.ok(M.dot(nose, east) > 0.49 && Math.abs(M.dot(nose, north)) < 1e-6, 'leans east (heading 90)');
  // Base on the ground: position minus lift along the nose sits 100 m above sea level.
  const base = M.sub(p.position, M.scale(nose, 10 * upm));
  assert.ok(Math.abs(M.length(M.sub(base, earth.position)) / upm - 6371000 - 100) < 1e-3);
  close(M.quatRotate(p.cameraFrame, [0, 1, 0]), up, 1e-6); // chase camera stays level
});

test('tree scatter: fixed to the ground, nothing in clearings, chunks fit Uint16', () => {
  const T = earthTerrain(), R = 6371000;
  const c = latLon(-3.5, -62); // Amazon rainforest
  const a = buildScatter(T, c, R, { radiusM: 400 });
  assert.ok(a && a.trees > 50, 'forest grows trees');
  for (const ch of a.chunks) assert.ok(ch.positions.length / 3 < 65536 && ch.indices.every((i) => i < ch.positions.length / 3));
  // Rebuilt around a point 100 m away: the tree nearest the first centre is still there.
  const first = a.chunks[0].positions.slice(0, 3), world = M.add(a.origin, Array.from(first));
  const c2 = M.normalize(M.add(c, M.scale(M.normalize(M.cross([0, 1, 0], c)), 100 / R)));
  const b = buildScatter(T, c2, R, { radiusM: 400 });
  let best = Infinity;
  for (const ch of b.chunks) {
    for (let k = 0; k < ch.positions.length; k += 3) {
      best = Math.min(best, M.length(M.sub(M.add(b.origin, [ch.positions[k], ch.positions[k + 1], ch.positions[k + 2]]), world)));
    }
  }
  assert.ok(best < 0.5, `same tree after rebuild (off by ${best} m)`);
  // A clearing of 60 m around the centre: no vertex closer than ~55 m sideways.
  const cl = buildScatter(T, c, R, { radiusM: 400, clear: [{ dir: c, radiusM: 60 }] });
  for (const ch of cl.chunks) {
    for (let k = 0; k < ch.positions.length; k += 3) {
      const p = M.add(cl.origin, [ch.positions[k], ch.positions[k + 1], ch.positions[k + 2]]);
      assert.ok(Math.acos(Math.min(1, M.dot(M.normalize(p), c))) * R > 50);
    }
  }
});

test('pickTerrain hits the ground from far out in space and misses beside the planet', () => {
  const T = earthTerrain(), R = 6371000;
  const eye = [0, 0, 20000e3]; // 20 000 km out on +z
  const hit = pickT(T, eye, [0, 0, -1], R);
  assert.ok(hit && Math.abs(M.dot(hit.dir, [0, 0, 1]) - 1) < 1e-6);
  assert.equal(pickT(T, eye, M.normalize([0.5, 0, -1]), R), null);
});

test('groundPose in flight: physics ENU offset and axes move the vehicle off its pad', () => {
  const scene = createScene(bodies);
  updateScene(scene, 0);
  const earth = scene.byId.get('earth'), upm = earth.cfg.radius / (earth.cfg.realRadiusKm * 1000);
  const dir = latLon(30, 40), up = M.quatRotate(earth.rotation, dir);
  const axis = M.quatRotate(earth.rotation, [0, 1, 0]);
  const north = M.normalize(M.sub(axis, M.scale(up, M.dot(axis, up)))), east = M.cross(north, up);
  const ground = { body: 'earth', dir, heightM: 0, liftM: 0 };
  const pad = groundPose({ ground }, earth);
  const k = 30 * Math.PI / 180;
  const p = groundPose({ ground: { ...ground, flight: { enuM: [100, -50, 2000], nose: [Math.sin(k), 0, Math.cos(k)], side: [0, 1, 0] } } }, earth);
  const d = M.scale(M.sub(p.position, pad.position), 1 / upm);
  assert.ok(Math.abs(M.dot(d, east) - 100) < 1e-3 && Math.abs(M.dot(d, north) + 50) < 1e-3 && Math.abs(M.dot(d, up) - 2000) < 1e-3);
  const nose = M.quatRotate(p.rotation, [1, 0, 0]), side = M.quatRotate(p.rotation, [0, 1, 0]);
  assert.ok(Math.abs(M.dot(nose, up) - Math.cos(k)) < 1e-6 && Math.abs(M.dot(nose, east) - Math.sin(k)) < 1e-6);
  assert.ok(Math.abs(M.dot(side, north) - 1) < 1e-6);
});

test('windToWeather: placed winds over the pad become a physics weather mapping', async () => {
  const { windToWeather } = await import('../src/scene/placements.js');
  const R = 6371000, pad = latLon(10, 20);
  const w = { ...newPlacement('wind', { dir: pad, heightM: 0 }), fromDeg: 300, speedMs: 12, gustMs: 6, radiusM: 2000, topM: 500 };
  const doc = windToWeather([w], pad, R);
  assert.ok(Math.abs(doc.surface_wind_mps - 12) < 1e-6 && Math.abs(doc.wind_from_deg - 300) < 1e-6);
  assert.equal(doc.gust_sigma_mps, 3);
  assert.deepEqual(doc.shear_layers, [{ alt_m: 450, thickness_m: 100, delta_mps: -doc.surface_wind_mps, from_deg: doc.wind_from_deg }]);
  assert.equal(windToWeather([w], latLon(10, 21), R), null); // pad outside the zone
  assert.equal(windToWeather([], pad, R), null);
  const north = windToWeather([{ ...w, fromDeg: 0 }], pad, R);
  assert.ok(north.wind_from_deg < 1e-6 || north.wind_from_deg > 359.999);
});

test('viewport draws only the active physics vehicle and physics-driven craft', async () => {
  const { drawnInViewport } = await import('../src/render/visibility.js');
  const scene = createScene(bodies);
  const kinds = new Map(scene.nodes.map((n) => [n.cfg.id, n]));
  assert.equal(drawnInViewport(kinds.get('earth')), true);
  assert.equal(drawnInViewport(kinds.get('earth-sat')), false);          // decorative craft: hidden
  const bridge = new SimBridge(bodies);
  updateScene(scene, 1);
  assert.equal(drawnInViewport(kinds.get('lunar-orbiter')), false);
  bridge.setState('lunar-orbiter', { positionM: [1737400 * 2, 0, 0], relativeTo: 'moon' });
  updateScene(scene, 1, bridge.resolve(scene));
  assert.equal(drawnInViewport(kinds.get('lunar-orbiter')), true);         // driven by physics: drawn
  const v = kinds.get('vehicle');
  assert.equal(drawnInViewport(v), false);                                 // not the active vehicle yet
  v.cfg.active = true;
  assert.equal(drawnInViewport(v), true);
});

// --- Physics flight effects (scene/flightFx.js) ---
import { vehicleGeom, finNear, partPoint, bodyToEnu, heading, createFlightFx, fxFrame, fxEvent, fxPrimitives } from '../src/scene/flightFx.js';

const flyGeom = () => {
  const d = presets['sonda-roketi'];
  return { d, an: analyzeDesign(d), geom: vehicleGeom(d, analyzeDesign(d)) };
};
const ANGLES = { fin_py: 0, fin_pz: Math.PI / 2, fin_my: Math.PI, fin_mz: -Math.PI / 2 };
const upFrame = (t, enu, extra = {}) => ({ t, enu, axes_enu: [[0, 0, 1], [1, 0, 0]], thrust_kn: 10, ...extra });

test('flight fx: physics fins map to the drawn fins by angle, nose otherwise', () => {
  const { geom } = flyGeom();
  assert.ok(geom.fins.length >= 3 && geom.length > 0);
  const f = finNear(geom, Math.PI / 2);
  assert.ok(Math.abs(Math.atan2(Math.sin(f.angle - Math.PI / 2), Math.cos(f.angle - Math.PI / 2))) <= Math.PI / geom.fins.length + 1e-9);
  const p = partPoint(geom, 'fin_py', ANGLES);
  assert.ok(p.fin && p.point[1] > 0 && Math.abs(p.point[2]) < 1e-9); // +y fin: starboard
  assert.deepEqual(partPoint(geom, 'core', ANGLES).point, [geom.length, 0, 0]);
});

test('flight fx: body frame to pad ENU and compass headings', () => {
  const pose = { enuM: [1, 2, 3], nose: [0, 0, 1], side: [1, 0, 0] }; // standing, starboard east
  close(bodyToEnu(pose, [5, 0, 0]), [1, 2, 8]);
  close(bodyToEnu(pose, [0, 1, 0]), [2, 2, 3]);
  close(bodyToEnu(pose, [0, 0, 1]), [1, 3, 3]); // +z = nose × starboard = north here
  assert.deepEqual([heading([1, 0, 0]).deg, heading([1, 0, 0]).point], [90, 'D']);
  assert.equal(heading([0, -1, 0]).point, 'G');
  assert.equal(heading([-1, 1, 0]).point, 'KB');
});

test('flight fx: detach hides the fin once and throws it off; primitives stay finite', () => {
  const { geom } = flyGeom();
  const fx = createFlightFx(geom, ANGLES, 270);
  fxFrame(fx, upFrame(0, [0, 0, 0]), 0);
  fxFrame(fx, upFrame(1, [0, 0, 50], { wind: 8, crew: { chute: 30 } }), 1);
  close(fx.vel, [0, 0, 50]);
  const lost = fxEvent(fx, { kind: 'detach', t: 1, part: 'fin_pz' }, 1);
  assert.equal(lost, finNear(geom, Math.PI / 2).index);
  assert.equal(fxEvent(fx, { kind: 'detach', t: 1.1, part: 'fin_pz' }, 1.1), null);
  assert.equal(fx.pieces.length, 1);
  assert.equal(fxEvent(fx, { kind: 'impact', t: 1, part: 'fin_py', label: 'bird strike' }, 1), null);
  const prims = fxPrimitives(fx, 1.05);
  assert.ok(prims.some((p) => p.mode === 'tris' && p.additive)); // flame
  assert.ok(prims.filter((p) => p.mode === 'tris' && !p.additive).length >= 3); // chute gores + fin piece
  for (const p of prims) {
    assert.equal(p.verts.length % (p.mode === 'tris' ? 9 : 6), 0);
    assert.ok(p.verts.every(Number.isFinite));
  }
  const mesh = buildRocketMesh(presets['sonda-roketi'], analyzeDesign(presets['sonda-roketi']), { skipFins: fx.lostFins });
  const whole = buildRocketMesh(presets['sonda-roketi'], analyzeDesign(presets['sonda-roketi']));
  const finTris = (m) => m.filter((c) => c.name && whole.find((w) => w.name === c.name)).map((c) => c.mesh.indices.length);
  assert.ok(finTris(mesh).reduce((a, b) => a + b) < finTris(whole).reduce((a, b) => a + b));
});

// --- Real geography, launch-site climate, wind drawn with the mouse ---
import { geoAt, continentAt, featuresAt, latLonToDir, dirToLatLon } from '../src/terrain/continents.js';
import { climateAt, siteWeather } from '../src/scene/climate.js';
import { windFromDrag } from '../src/scene/placements.js';

test('continents: known places on the right continent, seas open, ~29 % land', () => {
  const on = (lat, lon) => geoAt(...latLonToDir(lat, lon));
  const cases = [[23, 12, 'africa'], [48.85, 2.35, 'europe'], [39.9, 32.8, 'asia'], [39.7, -105, 'north_america'],
    [-3.1, -60, 'south_america'], [-23.7, 133.9, 'oceania'], [-85, 0, 'antarctica'], [72, -40, 'north_america']];
  for (const [la, lo, id] of cases) {
    assert.equal(continentAt(la, lo).id, id, `${la},${lo}`);
    assert.ok(on(la, lo).shore > 0.5, `${id} is land`);
  }
  for (const [la, lo] of [[30, -40], [0, -150], [-40, 80], [43, 34], [42, 50.5]]) assert.ok(on(la, lo).shore < 0.5, `${la},${lo} is water`);
  assert.equal(continentAt(0, -150), null);
  assert.ok(on(28, 86.9).mount > 0.8 && on(23, 12).dry > 0.9 && on(-3, -60).wet > 0.9 && on(-89, 0).ice > 0.9);
  assert.equal(featuresAt(28, 86.9)[0].name, 'Himalayalar');
  const [lon, lat] = dirToLatLon(...latLonToDir(-33.9, 151.2));
  assert.ok(Math.abs(lat + 33.9) < 1e-9 && Math.abs(lon - 151.2) < 1e-9);
  let land = 0, area = 0;
  for (let la = -88.5; la < 90; la += 3) for (let lo = -178.5; lo < 180; lo += 3) {
    const c = Math.cos((la * Math.PI) / 180);
    area += c;
    if (on(la, lo).shore > 0.5) land += c;
  }
  assert.ok(land / area > 0.25 && land / area < 0.33, `land ${land / area}`);
});

test('climate: weather follows the site and stays inside the engine limits', () => {
  const sahara = climateAt(23, 12, 400), ant = climateAt(-78.5, 106.8, 3500), amazon = climateAt(-3.1, -60, 50), everest = climateAt(28, 86.9, 5000);
  assert.ok(sahara.weather.delta_T > 10 && ant.weather.delta_T < -40);
  assert.ok(amazon.weather.rain_rate_mmh > 0 && sahara.weather.rain_rate_mmh === 0);
  assert.ok(everest.weather.pressure_scale * everest.weather.density_scale < 0.6);
  assert.equal(amazon.continent.name, 'Güney Amerika');
  for (const c of [sahara, ant, amazon, everest, climateAt(0, -150), climateAt(51.5, 0, 20)]) {
    const w = c.weather;
    assert.ok(w.surface_wind_mps >= 0 && w.surface_wind_mps <= 40 && w.gust_sigma_mps <= 20);
    assert.ok(w.delta_T >= -60 && w.delta_T <= 60 && w.pressure_scale >= 0.8 && w.pressure_scale <= 1.2);
    assert.ok(w.density_scale >= 0.5 && w.density_scale <= 1.5 && w.cloud_top_m >= w.cloud_base_m);
    for (const v of Object.values(w)) if (typeof v === 'number') assert.ok(Number.isFinite(v));
    assert.ok(c.lines.length >= 2);
  }
  // Placed winds replace the climate's surface wind, the rest stays.
  const placed = { surface_wind_mps: 20, wind_from_deg: 90, shear_exponent: 0, boundary_layer_m: 10, gust_sigma_mps: 0, shear_layers: [] };
  const s = siteWeather(sahara, placed);
  assert.equal(s.weather.surface_wind_mps, 20);
  assert.equal(s.weather.delta_T, sahara.weather.delta_T);
  assert.ok(s.placed && s.lines.some((l) => l.includes('(senin)')));
  assert.equal(siteWeather(sahara, null).weather, sahara.weather);
});

test('wind drawn with the mouse: blows toward the drag, speed from its length', () => {
  const c = latLonToDir(40, 30);
  const east = latLonToDir(40, 30.01), north = latLonToDir(40.01, 30);
  assert.deepEqual(windFromDrag(c, east, 80), { fromDeg: 270, speedMs: 10 }); // dragged east: a west wind
  assert.equal(windFromDrag(c, north, 40).fromDeg, 180);
  assert.equal(windFromDrag(c, latLonToDir(39.99, 30), 40).fromDeg, 0);
  assert.equal(windFromDrag(c, east, 5000).speedMs, 60);
  assert.ok(Number.isFinite(windFromDrag([0, 1, 0], [0.01, 0.9999, 0], 20).fromDeg)); // at the pole
});

// --- Atmosphere layers ---
import { layerAt, airAt, limbCircle, tropopauseM, describeHeight } from '../src/scene/atmosphereLayers.js';

test('atmosphere layers: boundaries, tropopause by latitude, standard air', () => {
  assert.equal(layerAt(5000).id, 'troposphere');
  assert.equal(layerAt(14000, 0).id, 'troposphere'); // tropopause ~17 km at the equator
  assert.equal(layerAt(14000, 80).id, 'stratosphere'); // ~8 km near the poles
  assert.equal(layerAt(60000).id, 'mesosphere');
  assert.equal(layerAt(400000).id, 'thermosphere');
  assert.equal(layerAt(2e6).id, 'exosphere');
  assert.ok(tropopauseM(0) > 16000 && tropopauseM(90) < 9000);
  // US76 checkpoints and a falling density all the way up.
  assert.ok(Math.abs(airAt(0).p - 101325) < 1 && Math.abs(airAt(11019).T - 216.65) < 0.01); // 11 km geopotential
  assert.ok(Math.abs(airAt(50000).p - 79.78) / 79.78 < 0.02);
  assert.ok(airAt(80000).T < 200 && airAt(300000).T > 900); // cold mesosphere, hot thermosphere
  let prev = Infinity;
  for (let h = 0; h <= 1e6; h += 5000) {
    const a = airAt(h);
    assert.ok(Number.isFinite(a.rho) && a.rho > 0 && a.rho < prev, `rho at ${h}`);
    prev = a.rho;
  }
  assert.match(describeHeight(24000), /^Stratosfer · 24 km · −?-?\d+ °C/);
  // Limb circle: tangent points are on the sphere and perpendicular to the line of sight.
  const L = limbCircle([0, 0, 0], 1, [0, 0, 3]);
  assert.ok(Math.abs(L.center[2] - 1 / 3) < 1e-12 && Math.abs(L.radius - Math.sqrt(8) / 3) < 1e-12);
  assert.equal(limbCircle([0, 0, 0], 1, [0, 0, 0.5]), null);
});

test('every launch site stands on land, with no sea within ~2 km of the pad', () => {
  const T = earthTerrain();
  for (const s of sites) {
    for (let k = 0; k < 16; k++) {
      const a = (k * Math.PI) / 8, r = k ? 0.02 : 0; // centre plus a ring ~2 km out
      const h = T.sample(...latLon(s.lat + r * Math.cos(a), s.lon + r * Math.sin(a)));
      assert.ok(!h.water && h.heightM > 0, `${s.id} is in the sea at ring point ${k}`);
    }
  }
});

// --- Free-fall prediction (scene/trajectory.js) ---
import { elementsOf, propagate, predictPath, predictionDrift, rotateAbout, flightDays, turnWithEarth, SIDEREAL_DAY_S, OMEGA_EARTH as OM_T, MU_EARTH as MU_T, R_EARTH as RE_T } from '../src/scene/trajectory.js';

test('trajectory: a circular orbit closes after one period, keeps its energy, apsides and inclination right', () => {
  const r0 = [0, 0, RE_T + 400e3], vc = Math.sqrt(MU_T / (RE_T + 400e3));
  const lat = 28.5 * Math.PI / 180, axis = [0, Math.cos(lat), Math.sin(lat)];
  const v0 = [vc, 0, 0];                                  // due east from the pad
  const el = elementsOf(r0, v0, axis);
  assert.ok(el.e < 1e-9 && el.bound);
  assert.ok(Math.abs(el.period - 2 * Math.PI * Math.sqrt((RE_T + 400e3) ** 3 / MU_T)) < 1e-6);
  assert.ok(Math.abs(el.inc - 28.5) < 1e-6, `inclination ${el.inc}`);  // launched east: inclination = latitude
  const back = propagate(r0, v0, el.period);
  assert.ok(Math.hypot(back.r[0] - r0[0], back.r[1] - r0[1], back.r[2] - r0[2]) < 1, 'closes');
  const half = propagate(r0, v0, el.period / 2);
  assert.ok(Math.abs(Math.hypot(...half.r) - (RE_T + 400e3)) < 1e-3 && Math.abs(Math.hypot(...half.v) - vc) < 1e-6);
  const p = predictPath(r0, v0, { axis });
  assert.ok(p.orbit && !p.impact && p.inertial.length === 181);
  const ell = predictPath(r0, [vc * 1.05, 0, 0], { axis });   // faster: periapsis here, apoapsis opposite
  assert.ok(ell.orbit && Math.abs(ell.peri.altM - 400e3) < 1 && ell.apo.altM > 400e3 + 500e3);
  assert.ok(Math.abs(Math.hypot(...ell.apo.r) - ell.el.ra) < 1e-3);
});

test('trajectory: a vertical hop peaks at ~v²/2g, falls back after ~2v/g and lands west of the pad', () => {
  const lat = 0, axis = [0, Math.cos(lat), Math.sin(lat)], v = 1000;
  const p = predictPath([0, 0, RE_T + 1], [0, 0, v], { axis, n: 240 });
  assert.ok(!p.orbit && p.impact, 'impact predicted');
  const g = MU_T / RE_T ** 2;
  assert.ok(Math.abs(p.impact.t - (2 * v) / g) < 5, `impact at ${p.impact.t}`);
  assert.ok(Math.abs(p.apo.altM - (v * v) / (2 * g)) < 1500, `apogee ${p.apo.altM}`);
  assert.ok(Math.abs(Math.hypot(...p.impact.r) - RE_T) < 0.01, 'impact on the surface');
  assert.ok(p.impact.r[0] < -1000, 'Earth turned east under it: lands west');
  const turned = rotateAbout([1, 0, 0], [0, 0, 1], Math.PI / 2);
  assert.ok(Math.abs(turned[1] - 1) < 1e-12 && Math.abs(turned[0]) < 1e-12);
});

test('trajectory: escape speed stays finite and is never called an orbit', () => {
  const r0 = [0, 0, RE_T + 300e3], v = Math.sqrt((2.2 * MU_T) / (RE_T + 300e3));
  const p = predictPath(r0, [v, 0, 0], { axis: [0, 1, 0], maxS: 7200 });
  assert.ok(!p.orbit && !p.el.bound && p.el.ra === Infinity);
  assert.ok(p.inertial.every((q) => q.every(Number.isFinite)));
  assert.ok(Math.hypot(...p.inertial[p.inertial.length - 1]) > 3 * RE_T);
});

test('trajectory: a cached prediction holds while the vehicle follows it and goes stale when it leaves it', () => {
  const lat = 42 * Math.PI / 180, axis = [0, Math.cos(lat), Math.sin(lat)];
  const r0 = [0, 0, RE_T + 300e3], v0 = [7800, 300, 100];                 // a closed orbit (horizon one period)
  const p = predictPath(r0, v0, { axis });
  // The vehicle's own Earth-fixed position later on: the same free fall, Earth turned under it.
  for (const dt of [0, 37, 600, 2500]) {
    const s = propagate(r0, v0, dt).r;
    const here = rotateAbout(s, axis, -7.2921159e-5 * dt);
    assert.ok(predictionDrift(p, dt, here) < 150, `on the path at ${dt} s: ${predictionDrift(p, dt, here)} m`);
  }
  const burn = propagate(r0, [v0[0] + 20, v0[1], v0[2]], 600).r;        // 20 m/s more: kilometres off
  assert.ok(predictionDrift(p, 600, rotateAbout(burn, axis, -7.2921159e-5 * 600)) > 2000);
  assert.equal(predictionDrift(p, 1e7, r0), Infinity);                   // past its horizon
  assert.equal(predictionDrift(p, -1, r0), Infinity);
});

test('one clock: the scene turns the Earth exactly as the physics does, at any time acceleration', () => {
  const earthCfg = bodies.find((b) => b.id === 'earth');
  // the scene's spin period is the physics sidereal day (2π / OMEGA_EARTH)
  assert.ok(Math.abs(earthCfg.spin.periodDays * 86400 - SIDEREAL_DAY_S) < 0.01, `${earthCfg.spin.periodDays * 86400} s`);
  // the scene day during a flight comes from t_sim alone: the same t_sim gives the same Earth angle
  // whether it was reached in 1 frame or in 10 000 (no per-frame accumulation, no frame-rate drift)
  const d0 = 123.25, tSim = 5400.5;
  let acc = d0;
  for (let k = 0; k < 10000; k++) acc = flightDays(d0, (tSim * (k + 1)) / 10000);
  assert.equal(acc, flightDays(d0, tSim));
  const angle = (d) => (2 * Math.PI * d) / earthCfg.spin.periodDays;
  assert.ok(Math.abs(angle(flightDays(d0, tSim)) - angle(d0) - OM_T * tSim) < 1e-6);
  // a point fixed in space, seen from the turned Earth: turning by the Earth's angle brings it back
  const p = [1.2, 0.4, -0.7];
  const q = turnWithEarth([p], tSim)[0], a = angle(flightDays(d0, tSim)) - angle(d0);
  const back = [q[0] * Math.cos(a) + q[2] * Math.sin(a), q[1], -q[0] * Math.sin(a) + q[2] * Math.cos(a)];
  assert.ok(Math.hypot(back[0] - p[0], back[1] - p[1], back[2] - p[2]) < 1e-9);
  assert.equal(turnWithEarth([p], 0)[0].join(), p.join());
});

import { sunlit } from '../src/render/renderer.js';

test('night visibility: the eclipse test finds the Earth shadow, a floor keeps the night lit', () => {
  const scene = { nodes: [{ cfg: { radius: 1, realRadiusKm: 6371 }, position: [0, 0, 0] },
    { cfg: { kind: 'star', radius: 5 }, position: [1000, 0, 0] }] };
  const sunPos = [1000, 0, 0];
  assert.equal(sunlit([1.1, 0, 0], sunPos, scene), 1);          // day side
  assert.equal(sunlit([-1.1, 0, 0], sunPos, scene), 0);         // straight behind: umbra
  assert.equal(sunlit([-3, 1.5, 0], sunPos, scene), 1);         // behind but beside the shadow
  const edge = sunlit([-2, 1.0, 0], sunPos, scene);
  assert.ok(edge > 0 && edge < 1, `soft edge ${edge}`);
  // the night floor and the vehicle's eclipse fill / outline are well above black
  assert.ok(sceneConfig.nightFloor.every((v) => v >= 0.08));
  assert.ok(sceneConfig.vehicleNight.fill.every((v) => v >= 0.15) && sceneConfig.vehicleNight.rimNight > sceneConfig.vehicleNight.rimDay);
});

test('damage: touchdown outcome spreads over the parts; wreck mesh stays finite', async () => {
  const { assessDamage, fuelLeftIn, severity } = await import('../src/scene/damage.js');
  const { buildWreckMesh } = await import('../src/design/rocketMesh.js');
  const d = presets['iki-kademe'], a = analyzeDesign(d);
  const td = (outcome, speed) => [{ kind: 'proximity', event: 'touchdown', outcome, speed, impact_energy_kJ: 10 }];
  assert.equal(assessDamage({ design: d, analysis: a, events: [] }), null); // stopped in the air: no wreck
  const soft = assessDamage({ design: d, analysis: a, events: td('landing', 4), nose: [0, 0, 1] });
  assert.equal(soft.verdict, 'Güvenli iniş');
  assert.ok(soft.parts.every((q) => q.level < 0.35));
  const crash = assessDamage({ design: d, analysis: a, events: td('crash', 150), nose: [0, 0, -1], fuelLeft: true });
  assert.equal(crash.contact, 'nose');
  assert.equal(crash.tone, 'bad');
  assert.ok(crash.fire && crash.parts.find((q) => q.type === 'tank').fire);
  assert.ok(crash.parts[0].level > crash.parts[crash.parts.length - 2].level, 'nose-first: the nose is hurt most');
  assert.ok(severity('crash', 300) > severity('hard landing', 14) && severity('hard landing', 14) > severity('landing', 8));
  const lost = assessDamage({ design: d, analysis: a, events: [...td('landing', 4), { kind: 'detach', part: 'fin_a' }], finParts: ['fin_a'] });
  assert.equal(lost.parts.find((q) => q.type === 'fins').state, 'Parçalandı');
  assert.equal(fuelLeftIn({ thrust_kn: 0 }), false);
  assert.equal(fuelLeftIn({ thrust_kn: 0, propulsion: { tanks: { lox: { role: 'oxidizer', fill: 0.3 } } } }), true);
  assert.equal(fuelLeftIn({ thrust_kn: 5, propulsion: { tanks: { rcs: { role: 'rcs', fill: 1 } } } }), false);
  for (const dm of [soft, crash]) {
    const w = buildWreckMesh(d, a, dm);
    assert.equal(w.length, d.components.length);
    for (const m of w) assert.ok(m.mesh.positions.every(Number.isFinite) && m.color.every(Number.isFinite));
  }
});

test('workshop: picking, drop position, dimensions and snapping', async () => {
  const { partShapes, pickPart, insertIndexAt, setDimension, snapTo } = await import('../src/ui/workshop.js');
  const d = structuredClone(presets['sonda-roketi']), a = analyzeDesign(d);
  const shapes = partShapes(d, a);
  const tank = d.components.findIndex((c) => c.type === 'tank'), mid = (a.layout[tank].xBase + a.layout[tank].xTop) / 2;
  assert.equal(pickPart(shapes, { o: [10, mid, 0], d: [-1, 0, 0] }).i, tank); // side-on hits the tank
  assert.equal(pickPart(shapes, { o: [10, 50, 0], d: [-1, 0, 0] }), null); // above the nose: nothing
  const fins = d.components.findIndex((c) => c.type === 'fins'), r0 = a.layout[fins].hostRadius;
  const hit = pickPart(shapes, { o: [r0 + 0.1, a.layout[fins].xBase + 0.05, 5], d: [0, 0, -1] }); // through fin 0 (along +x), outside the hull
  assert.equal(hit.i, fins);
  assert.equal(insertIndexAt(d, a, a.totals.length + 1), 0); // above the nose: on top
  assert.equal(insertIndexAt(d, a, mid + 0.01), tank); // upper half of the tank: above it
  assert.equal(insertIndexAt(d, a, -1), d.components.length); // below the base: at the bottom
  assert.equal(snapTo(0.1 + 0.2, 0.01), 0.3);
  assert.equal(snapTo(1.234, 0.05), 1.25);
  const c = structuredClone(d.components[tank]);
  setDimension(c, 'diameter', 0.006);
  assert.ok(c.wall < c.diameter * 500, 'the wall stays thinner than the radius');
  setDimension(c, 'length', -3);
  assert.ok(c.length > 0);
});
