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
  // a site corridor that points south (a Vandenberg-like site, passed in: the scene itself has only the main base)
  const SOUTH = { id: 'south', name: 'güney koridoru', lat: 34.632, lon: -120.611, elevationM: 30, azimuthRange: [140, 210] };
  const iss = applyOrbitPreset(structuredClone(m), 'iss'); // NE launch through a southward corridor
  assert.ok(assessMission(iss, SOUTH, v).checks.some((c) => c.label === 'Fırlatma yönü' && c.status === 'nogo'));
  const sso = applyOrbitPreset(structuredClone(m), 'sso');
  assert.equal(assessMission(sso, SOUTH, v).checks.find((c) => c.label === 'Fırlatma yönü').status, 'go');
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

test('mountain ranges: finite, separate ranges on land, clear of pads, anchored to the launch site', async () => {
  const { buildRidges, ridgesAreStale, ridgeAnchor, RIDGE_LAYERS, ANCHOR_RANGE_M, RANGE_COVER } = await import('../src/terrain/ridges.js');
  const R = 6371000, c = [0, 0, 1], S = 96;
  const land = { sample: () => ({ heightM: 120, water: false }) };
  const r = buildRidges(land, c, R, { segments: S });
  const nv = r.positions.length / 3;
  assert.equal(r.normals.length, nv * 3);
  assert.equal(r.colors.length, nv * 4);
  for (const a of [r.positions, r.normals, r.colors, r.crest]) assert.ok(a.every(Number.isFinite), 'no NaN/Inf');
  assert.ok(r.indices.every((i) => i < nv) && r.indices.length % 3 === 0);
  assert.ok(nv < 65536 && nv === RIDGE_LAYERS.length * S * 3, 'fits 16-bit indices: a light mesh');
  assert.ok(r.colors.every((v) => v >= 0 && v <= 1), 'rock to snow colours');
  const height = (m, k) => Math.hypot(m.positions[k * 3], m.positions[k * 3 + 1], m.positions[k * 3 + 2] + R) - R;
  RIDGE_LAYERS.forEach((L, li) => {
    const crests = Array.from({ length: S }, (_, j) => height(r, li * S * 3 + j * 3 + 1));
    assert.ok(crests.every((h) => h >= 120 - 0.01 && h <= 120 + L.baseM + L.ampM + 1), 'crests between the ground and the top');
    const up = crests.filter((h) => h > 170).length / S;
    assert.ok(up > RANGE_COVER - 0.2 && up < RANGE_COVER + 0.25, `separate ranges, not a wall: ${up}`);
    assert.ok(Math.max(...crests) > 120 + L.baseM * 0.8, 'real mountains in the ranges');
    for (let j = 0; j < S; j++) {
      const k = li * S * 3 + j * 3;
      assert.ok(height(r, k) < 120 && height(r, k + 2) < 120, 'feet below the ground line');
      const p = [r.positions[(k + 1) * 3], r.positions[(k + 1) * 3 + 1], r.positions[(k + 1) * 3 + 2] + R];
      assert.ok(Math.abs(Math.acos(p[2] / Math.hypot(...p)) * R - L.distM) < 50, 'at the ring distance');
      const n = [r.normals[(k + 1) * 3], r.normals[(k + 1) * 3 + 1], r.normals[(k + 1) * 3 + 2]];
      assert.ok(Math.abs(Math.hypot(...n) - 1) < 1e-5 && n[2] > 0, 'unit normals, facing up');
    }
  });
  // all sea: no ridges at all
  assert.equal(buildRidges({ sample: () => ({ heightM: 0, water: true }) }, c, R), null);
  // a pad where the first ring passes: flat ground there, the rest of the ring as without it
  const th = RIDGE_LAYERS[0].distM / R, padDir = [Math.sin(th), 0, Math.cos(th)];
  const p = buildRidges(land, c, R, { segments: S, pads: [{ dir: padDir }] });
  assert.ok(height(p, 1) < 120 + 1, `cleared at the pad: ${height(p, 1)}`);
  assert.ok(Math.abs(height(p, 48 * 3 + 1) - height(r, 48 * 3 + 1)) < 1e-6, 'unchanged across the ring');
  // anchored to a pad within range: the same anchor all the way up a launch, no rebuild
  const pad = { dir: c };
  for (const downM of [0, 2000, 60000, 250000]) {
    const below = [Math.sin(downM / R), 0, Math.cos(downM / R)];
    assert.deepEqual(ridgeAnchor(below, [pad], R), c);
    assert.equal(ridgesAreStale(r, ridgeAnchor(below, [pad], R), R), false);
  }
  const far = [Math.sin((ANCHOR_RANGE_M + 1000) / R), 0, Math.cos((ANCHOR_RANGE_M + 1000) / R)];
  assert.equal(ridgeAnchor(far, [pad], R), null, 'away from the main base: no props');
  assert.equal(ridgeAnchor(c, [], R), null, 'no base at all: plain ground');
  // without a pad: the same ranges from 1 km away, a rebuild only past ~4 km
  assert.equal(ridgesAreStale(r, [Math.sin(1000 / R), 0, Math.cos(1000 / R)], R), false);
  assert.equal(ridgesAreStale(r, [Math.sin(5000 / R), 0, Math.cos(5000 / R)], R), true);
  assert.equal(ridgesAreStale(null, c, R), true);
});

test('night lighting: one floor keeps ground and ridges readable, day and physics untouched', async () => {
  const { nightMask, moonDir, fogColor, nightGround } = await import('../src/render/nightLight.js');
  assert.equal(nightMask(1), 0);
  assert.equal(nightMask(-1), 1);
  assert.ok(nightMask(0.1) > 0 && nightMask(0.1) < 1, 'soft terminator');
  const up = [0, 0, 1], m = moonDir(up, [0, 1, 0]);
  assert.ok(Math.abs(Math.hypot(...m) - 1) < 1e-12 && m[2] > 0.5 && m[1] > 0.5, 'up and toward the north');
  assert.ok(moonDir([0, 1, 0], [0, 1, 0]).every(Number.isFinite), 'at the pole too');
  // a typical ground colour on the night side: clearly above black (was ~0.03 with the old floor)
  const albedo = [0.3, 0.28, 0.22];
  const flat = nightGround(albedo, -0.8, up, sceneConfig, m);
  assert.ok(flat.every((v) => v > 0.06 && Number.isFinite(v)), `night ground ${flat}`);
  // slopes facing the moonlight are brighter than those facing away: ridges keep their relief
  const toward = nightGround(albedo, -0.8, m, sceneConfig, m), away = nightGround(albedo, -0.8, [-m[0], -m[1], m[2] * 0.2], sceneConfig, m);
  assert.ok(toward[0] > away[0] * 1.3, 'contour shading');
  // in sunlight the night terms vanish: the day look is unchanged
  const day = nightGround(albedo, 0.9, up, sceneConfig, m);
  day.forEach((v, i) => assert.ok(Math.abs(v - albedo[i] * sceneConfig.ambient[i]) < 1e-12));
  // haze: the sky's colour by day, never darker than the night haze
  fogColor(1, sceneConfig.nightFog).forEach((v, i) => assert.ok(Math.abs(v - [0.48, 0.544, 0.624][i]) < 1e-9, 'day haze unchanged'));
  fogColor(0, sceneConfig.nightFog).forEach((v, i) => assert.ok(v >= sceneConfig.nightFog[i]));
  assert.ok(sceneConfig.ridges !== false);
});

test('damage schematic: live physics loads colour each component, peaks stay, finite everywhere', async () => {
  const { componentStress, createStressTrack, stressColor, bandOf, G_ULTIMATE } = await import('../src/scene/componentStress.js');
  const { schematicShapes } = await import('../src/ui/stressHud.js');
  const d = presets['iki-kademe'], a = analyzeDesign(d);
  const idx = (type) => d.components.findIndex((c) => c.type === type);
  const fins = ['fin_1', 'fin_2', 'fin_3', 'fin_4'];
  const frame = (stress, parts = fins, extra = {}) => ({ parts, stress: { fins: {}, nose_bending: null, nose_thermal: null, max_g: null, ...stress }, ...extra });
  const track = createStressTrack();
  const run = (f, more = {}) => componentStress({ design: d, frame: f, events: [], track, allFins: fins, ...more });
  // calm, healthy
  let r = run(frame({ fins: { fin_1: 0.1, fin_2: 0.2, fin_3: 0.1, fin_4: 0.1 }, nose_bending: 0.2, nose_thermal: 0.3, g_axial: 2, max_g: 6 }));
  assert.equal(r.parts.length, d.components.length);
  for (const p of r.parts) {
    assert.ok(Number.isFinite(p.level) && Number.isFinite(p.current), 'no NaN/Inf');
    assert.equal(p.status, 'ok');
    assert.equal(p.tone, 'ok', `${p.name} healthy`);
  }
  assert.ok(Math.abs(r.parts[idx('fins')].level - 0.2) < 1e-12);
  assert.ok(Math.abs(r.parts[idx('nose')].level - 0.3) < 1e-12 && r.parts[idx('nose')].cause === 'Burun ısınması');
  assert.ok(Math.abs(r.parts[idx('body') >= 0 ? idx('body') : idx('tank')].level - 2 / (6 * G_ULTIMATE)) < 1e-12);
  assert.equal(r.integrity, 1);
  // max-q: the nose bends hard -> orange, then a gust past its limit -> critical, and it stays
  r = run(frame({ nose_bending: 0.9, alpha_deg: 6, q_kpa: 30 }));
  assert.equal(r.parts[idx('nose')].tone, 'hot');
  r = run(frame({ nose_bending: 1.05 }));
  assert.equal(r.parts[idx('nose')].tone, 'bad');
  r = run(frame({ nose_bending: 0.1 }));
  assert.ok(r.parts[idx('nose')].level >= 1.05 && r.parts[idx('nose')].current < 0.2, 'the peak stays, current drops');
  assert.match(r.parts[idx('nose')].detail, /%105/);
  // a fin torn off: fins critical with the count; all of them: failed
  r = run(frame({}, ['fin_1', 'fin_2', 'fin_4']), { events: [{ kind: 'aero_overload', part: 'fin_3', t: 12 }] });
  assert.ok(r.parts[idx('fins')].level >= 1 && /1\/4/.test(r.parts[idx('fins')].detail) && r.parts[idx('fins')].status === 'ok');
  r = run(frame({}, []), { events: fins.map((part) => ({ kind: 'aero_overload', part, t: 13 })) });
  assert.equal(r.parts[idx('fins')].status, 'failed');
  // fins gone with their jettisoned stage (no event names them): not a failure
  r = componentStress({ design: d, frame: frame({}, []), allFins: fins, hiddenStages: new Set([1]) });
  assert.equal(r.parts[idx('fins')].status, 'detached');
  // staging: the first stage leaves by design, shown detached (not damage)
  r = run(frame({}), { hiddenStages: new Set([1]) });
  const s1 = r.parts.filter((p) => p.stage === 1 && p.type !== 'fins');
  assert.ok(s1.length && s1.every((p) => p.status === 'detached' && p.tone === 'off'));
  // structural breakup: every part failed, the nose named as the cause; integrity 0
  r = componentStress({ design: d, frame: frame({ breakup: { kind: 'breakup', t: 30, alt: 9000, cause: 'nose_bending' } }), events: [], allFins: fins });
  assert.ok(r.brokeUp && r.parts.every((p) => p.status === 'failed') && r.integrity === 0);
  assert.match(r.parts[idx('nose')].cause, /burun kırıldı/);
  assert.match(r.parts[idx('nose')].detail, /structural_breakup/);
  // diagnostics findings land on the component they name, as its root cause
  const nose = d.components[idx('nose')].name;
  r = componentStress({ design: d, frame: frame({}), allFins: fins,
    findings: [{ code: 'thermal_limit', severity: 'warning', title: 'Burun ucu ısıl sınırı aşıldı', message: 'm', components: [nose] }] });
  assert.equal(r.parts[idx('nose')].findings.length, 1);
  assert.equal(r.parts[idx('nose')].cause, 'Burun ucu ısıl sınırı aşıldı');
  // garbage in: still finite
  r = componentStress({ design: d, frame: frame({ fins: { fin_1: NaN }, nose_bending: Infinity, g_axial: NaN, max_g: 6 }), allFins: fins });
  assert.ok(r.parts.every((p) => Number.isFinite(p.level) && Number.isFinite(p.current)) && Number.isFinite(r.integrity));
  r = componentStress({ design: d });
  assert.ok(r.parts.every((p) => p.level === 0 && p.status === 'ok'));
  // colours: green -> yellow -> orange -> red; failed dark red, detached grey; all valid bytes
  const [g0, y0, o0, red] = [0.2, 0.62, 0.82, 1].map((v) => stressColor(v));
  assert.ok(g0[1] > g0[0] && y0[0] > 200 && y0[1] > 180 && o0[1] < y0[1] && red[0] === 255 && red[1] < 60);
  for (const c of [g0, y0, o0, red, stressColor(0.5, 'failed'), stressColor(0, 'detached'), stressColor(NaN)]) {
    assert.ok(c.every((v) => Number.isInteger(v) && v >= 0 && v <= 255));
  }
  assert.ok(stressColor(1, 'failed')[0] < 150);
  assert.deepEqual(bandOf(0.3), ['Sağlam', 'ok']);
  assert.deepEqual(bandOf(1.2), ['Kritik', 'bad']);
  // schematic outline: every component, finite, upright (nose highest)
  const sh = schematicShapes(d, a);
  assert.equal(sh.length, d.components.length);
  const pts = sh.flatMap((s) => s.polys.flat());
  assert.ok(pts.every(([x, y]) => Number.isFinite(x) && Number.isFinite(y)));
  const top = Math.max(...pts.map(([, y]) => y));
  assert.ok(sh.find((s) => s.i === idx('nose')).polys[0].some(([, y]) => y === top));
});

test('damage schematic inspection: small parts easy to hit, hover preview, click locks, no flicker', async () => {
  const { schematicShapes, pickPart, distToPoly, createInspectState, PICK_PAD_PX, DWELL_MS } = await import('../src/ui/stressHud.js');
  const d = presets['iki-kademe'], a = analyzeDesign(d);
  const fi = d.components.findIndex((c) => c.type === 'fins'), ni = d.components.findIndex((c) => c.type === 'nose');
  // the drawing as the HUD scales it (metres -> px, 200 px tall)
  const sc = 214 / a.totals.length, sx = 3 * sc;
  const px = schematicShapes(d, a).map(({ i, polys }) => ({ i, polys: polys.map((p) => p.map(([x, y]) => [60 + x * sx, 222 - y * sc])) }));
  const fin = px.find((s) => s.i === fi).polys[0];
  const tipX = Math.max(...fin.map(([x]) => x)), midY = fin.reduce((s, [, y]) => s + y, 0) / fin.length;
  assert.equal(distToPoly([[0, 0], [10, 0], [10, 10], [0, 10]], 5, 5), 0);
  assert.ok(Math.abs(distToPoly([[0, 0], [10, 0], [10, 10], [0, 10]], 13, 5) - 3) < 1e-12);
  // just outside a fin's tip (inside the pad): still the fin
  assert.equal(pickPart(px, tipX + PICK_PAD_PX - 2, midY), fi);
  // on the hull right next to the fin root: the small fin wins inside the pad
  const rootX = Math.min(...fin.map(([x]) => x));
  assert.equal(pickPart(px, rootX - 3, midY), fi);
  // the middle of the hull far from any fin, and the nose tip: those parts
  const noseTop = Math.min(...px.find((s) => s.i === ni).polys[0].map(([, y]) => y));
  assert.equal(pickPart(px, 60, noseTop + 4), ni);
  const tank = d.components.findIndex((c) => c.name === '1. kademe tankı');
  const tk = px.find((s) => s.i === tank).polys[0], tkY = (Math.min(...tk.map(([, y]) => y)) + Math.max(...tk.map(([, y]) => y))) / 2;
  assert.equal(pickPart(px, 60, tkY), tank);
  // far away: nothing
  assert.equal(pickPart(px, 500, 500), null);

  // hover previews at once; crossing parts on the way out does not replace what was looked at
  const st = createInspectState();
  assert.equal(st.shown(), null);
  st.enter(fi, 0);
  assert.equal(st.shown(), fi, 'hover updates immediately');
  st.enter(tank, DWELL_MS + 10);                 // rested on the fin, now passing over the hull
  st.leave(DWELL_MS + 40);                       // left within a blink: transit
  assert.equal(st.shown(), fi, 'the fin stays in the side panel');
  // click locks; hovering others previews, leaving returns to the lock
  st.click(fi);
  assert.equal(st.locked, fi);
  st.enter(ni, 1000);
  assert.equal(st.shown(), ni);
  assert.ok(st.preview());
  st.leave(2000);
  assert.equal(st.shown(), fi, 'locked part back after the preview');
  // another click moves the lock; the same click again releases it; clear empties
  st.click(ni);
  assert.equal(st.locked, ni);
  st.click(ni);
  assert.equal(st.locked, null);
  assert.equal(st.shown(), ni, 'released, still shown until the pointer rests elsewhere');
  st.clear();
  assert.equal(st.shown(), null);
});

test('damage panel folds into a pill: shortcut toggles, hover peeks with a grace, no flicker', async () => {
  const { createFoldState, PEEK_GRACE_MS } = await import('../src/ui/stressHud.js');
  const f = createFoldState(true);
  assert.equal(f.open(0), false, 'starts folded: small pill');
  f.enter();
  assert.ok(f.open(10) && f.peeking(10), 'hover opens a peek');
  f.leave(100);
  assert.ok(f.open(100 + PEEK_GRACE_MS - 1), 'still open just after leaving (moving back in does not flicker)');
  f.enter();
  f.leave(500);
  assert.equal(f.open(500 + PEEK_GRACE_MS + 1), false, 'closes after the grace');
  assert.equal(f.toggle(), false, 'H unfolds');
  assert.ok(f.open(10_000) && !f.peeking(10_000), 'unfolded: open, not a peek');
  f.enter();
  f.leave(20_000);
  assert.ok(f.open(30_000), 'unfolded stays open after the pointer leaves');
  assert.equal(f.toggle(), true, 'H folds again');
  assert.equal(f.open(40_000), false);
  assert.equal(createFoldState(false).open(0), true);
});

test('main base: one low-poly complex around the pad, outward faces, inside the graded ground', async () => {
  const mb = await import('../src/scene/mainBase.js');
  const R = 6371000, parts = mb.buildBaseMesh(R);
  const names = parts.map((p) => p.name);
  assert.equal(new Set(names).size, names.length, 'one part per material');
  let verts = 0, maxUp = -Infinity, minUp = Infinity, maxR = 0;
  for (const { mesh } of parts) {
    const { positions: P, normals: N, indices: I } = mesh;
    verts += P.length / 3;
    assert.ok(P.length / 3 <= 65535 && P.every(Number.isFinite) && N.every(Number.isFinite), 'finite, Uint16-indexable');
    assert.equal(mesh.uvs.length, (P.length / 3) * 2);
    for (let i = 0; i < P.length; i += 3) {
      maxUp = Math.max(maxUp, P[i]);
      minUp = Math.min(minUp, P[i]);
      maxR = Math.max(maxR, Math.hypot(P[i + 1], P[i + 2]));
    }
    for (let t = 0; t < I.length; t += 3) {       // every triangle faces along its normal (culling)
      const [a, b, c] = [I[t], I[t + 1], I[t + 2]].map((k) => [P[3 * k], P[3 * k + 1], P[3 * k + 2]]);
      const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
      const cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
      const n = [N[3 * I[t]], N[3 * I[t] + 1], N[3 * I[t] + 2]];
      assert.ok(cr[0] * n[0] + cr[1] * n[1] + cr[2] * n[2] >= -1e-6, 'front face outward');
    }
  }
  assert.ok(verts > 2000 && verts < 30000, `low-poly: ${verts} vertices`);
  assert.ok(maxUp > 150 && maxUp < 200, 'the assembly building is the tallest thing (~160 m)');
  assert.ok(minUp > -4, 'nothing buried deep');
  assert.ok(maxR < mb.BASE_LEVEL_M, 'everything stands on the graded ground');
  assert.ok(mb.BASE_SPOTS.some((s) => s.id === 'pad-a' && s.e === 0 && s.n === 0), 'the main pad is the origin');
  assert.ok(mb.BASE_SPOTS.filter((s) => s.id !== 'pad-a').every((s) => Math.hypot(s.e, s.n) > 300), 'small spots around it');
});

test('main base: placed on the planet, graded to the median land, clearings for trees', async () => {
  const mb = await import('../src/scene/mainBase.js');
  const R = 6371000, c = [0, 0, 1];
  const d = mb.offsetDir(c, 1000, 0, R);
  assert.ok(Math.abs(Math.acos(d[0] * c[0] + d[1] * c[1] + d[2] * c[2]) * R - 1000) < 0.5, '1 km away');
  assert.ok(d[0] > 0 && Math.abs(d[1]) < 1e-9, 'east at lat 0, lon 0 is +x');
  assert.ok(mb.offsetDir(c, 0, 1000, R)[1] > 0, 'north is +y');
  let calls = 0;
  const hilly = (x, y, z) => { calls++; return { heightM: 100 + 1000 * x, water: false }; };
  const h = mb.baseGroundM(hilly, c, R);
  assert.ok(calls >= 9 && Math.abs(h - 100) < 1, `median of a slope is the middle: ${h}`);
  assert.equal(mb.baseGroundM(() => ({ heightM: 0, water: true }), c, R), mb.MIN_BASE_HEIGHT_M, 'a base on the sea is a low island');
  const cl = mb.baseClearings(c, R);
  assert.ok(cl.length > 40 && cl.every((k) => k.radiusM > 0 && k.dir.every(Number.isFinite)));
  const near = (e, n) => cl.some((k) => Math.acos(Math.min(1, k.dir[0] * mb.offsetDir(c, e, n, R)[0] + k.dir[1] * mb.offsetDir(c, e, n, R)[1] + k.dir[2] * mb.offsetDir(c, e, n, R)[2])) * R < k.radiusM);
  assert.ok(near(0, 0) && near(-1900, -800) && near(-900, -2200) && near(-400, -470), 'pad, assembly building, runway, crawlerway');
  assert.ok(!near(2500, 2500), 'open ground keeps its trees');
});

test('one clock: pause and 1x/2x/3x pace the scene between flights, fast mode keeps the slider', async () => {
  const { sceneDayRate, fxRate } = await import('../src/scene/trajectory.js');
  assert.equal(sceneDayRate({ paused: true, simRate: 2, timeScale: 0.05 }), 0, '0x: paused');
  for (const r of [1, 2, 3]) assert.equal(sceneDayRate({ paused: false, simRate: r, timeScale: 0.05 }), r / 86400, `${r}x real time`);
  assert.equal(sceneDayRate({ paused: false, simRate: 'auto', timeScale: 0.05 }), 0.05, 'fast: the slider');
  assert.equal(sceneDayRate({ paused: false, simRate: 'bogus', timeScale: 0.05 }), 0, 'never NaN');
  assert.equal(sceneDayRate({ paused: false, simRate: 'auto', timeScale: NaN }), 0);
  assert.equal(fxRate({ paused: true, simRate: 3 }), 0);
  assert.equal(fxRate({ paused: false, simRate: 2 }), 2);
  assert.equal(fxRate({ paused: false, simRate: 'auto' }), 1);
});

test('trajectory ribbon: one continuous solid strip, shared joints, no dashes, no NaN', async () => {
  const { ribbonStrip } = await import('../src/render/ribbon.js');
  const pts = [];
  for (let k = 0; k <= 200; k++) { const a = k * 0.02; pts.push([Math.cos(a) * 100, Math.sin(a) * 100, -500]); }
  pts.splice(50, 0, pts[50].slice());                     // a repeated point
  pts.push([NaN, 0, 0]);                                   // a broken sample
  const v = ribbonStrip(pts, () => 1);
  assert.ok(v.length && v.every(Number.isFinite), 'finite');
  const quads = v.length / 18;
  assert.equal(quads, 200, 'every segment drawn: solid, no gaps or dashes');
  for (let q = 1; q < quads; q++) {                        // joint: this quad starts where the last ended
    const prevB0 = v.slice((q - 1) * 18 + 15, (q - 1) * 18 + 18), prevB1 = v.slice((q - 1) * 18 + 6, (q - 1) * 18 + 9);
    const a0 = v.slice(q * 18, q * 18 + 3), a1 = v.slice(q * 18 + 3, q * 18 + 6);
    assert.deepEqual(a0, prevB0);
    assert.deepEqual(a1, prevB1);
  }
  const long = Array.from({ length: 5000 }, (_, k) => [k, Math.sin(k / 50) * 10, -1000]);
  const a = ribbonStrip(long, () => 1), b = ribbonStrip(long.concat([[5000, 0, -1000]]), () => 1);
  assert.ok(a.length / 18 <= 1200, 'thinned for low-end GPUs');
  assert.deepEqual(a.slice(0, 180), b.slice(0, 180), 'a growing path keeps its earlier points (no shimmer)');
});

test('main base: the pad stands on the hardstand, surroundings are green', async () => {
  const mb = await import('../src/scene/mainBase.js');
  const { padRiseM } = await import('../src/design/padMesh.js');
  assert.ok(mb.PAD_DECK_M > 0.3, 'the deck is the hardstand top');
  for (const L of [2, 27]) {                                // a hobby rocket and Tölge-1
    const padTop = mb.PAD_DECK_M + padRiseM(L);
    assert.ok(padTop - mb.PAD_DECK_M >= 0.08, `pad ${L} m stands proud of the hardstand (no sinking, no z-fight)`);
  }
  assert.ok(mb.BASE_LUSH_M > mb.BASE_LEVEL_M + mb.BASE_BLEND_M, 'the green belt reaches past the graded ground');
});

test('trajectory freezes at every terminal state and never grows after the end', async () => {
  const { terminalOf, freezePaths, frozenFuture, TERMINAL_KINDS } = await import('../src/scene/trajectory.js');
  const td = (outcome) => ({ kind: 'proximity', event: 'touchdown', outcome });
  assert.equal(terminalOf([], null, null), null, 'still flying');
  assert.equal(terminalOf([td('landing')]), 'landed');
  assert.equal(terminalOf([td('crash')]), 'impact');
  assert.equal(terminalOf([{ kind: 'breakup' }]), 'structural_breakup');
  assert.equal(terminalOf([], { stopped: true }), 'aborted');
  assert.equal(terminalOf([], {}, { kind: 'orbit' }), 'mission_complete');
  for (const k of ['landed', 'impact', 'structural_breakup', 'mission_complete', 'aborted']) assert.ok(TERMINAL_KINDS.includes(k));
  // a crash: everything that looked ahead goes, the flown track stays as it was
  const past = [[1, 2, 3], [4, 5, 6]];
  const P = { past: past.slice(), future: [[9, 9, 9]], futureGround: [[1, 1, 1]], ring: null, pred: {}, drop: {},
    markers: [{ id: 'impact' }, { id: 'apo' }, { id: 'stage' }] };
  freezePaths(P, 'impact', NaN);
  assert.equal(P.frozen, 'impact');
  assert.deepEqual(P.past, past, 'the track is kept, not extended or moved');
  assert.equal(P.future, null); assert.equal(P.futureGround, null); assert.equal(P.pred, null);
  assert.deepEqual(P.markers.map((m) => m.id), ['stage'], 'no stray impact / apsis markers after the end');
  freezePaths(P, 'landed', NaN);
  assert.equal(P.frozen, 'impact', 'locked once: a later state does not re-open it');
  assert.equal(frozenFuture(P, 1), null, 'nothing ahead to draw');
  // a finished orbit: the ring stays, fixed in space, finite at any later scene day
  const ring = [[7000e3, 0, 0], [0, 7000e3, 0], [-7000e3, 0, 0]];
  const Q = { past: [], ring, future: ring, ringMarks: [{ id: 'apo', p: [7000e3, 0, 0] }], markers: [] };
  freezePaths(Q, 'mission_complete', 10);
  for (const d of [10, 10.5, 400]) {
    const f = frozenFuture(Q, d);
    assert.equal(f.future.length, ring.length);
    assert.ok(f.future.flat().every(Number.isFinite) && f.markers.every((m) => m.p.every(Number.isFinite)));
  }
  assert.deepEqual(frozenFuture(Q, 10).future, ring, 'at the lock time: exactly the ring');
});

test('trajectory reference follows the sphere of influence (patched conics)', async () => {
  const { soiBodyOf, soiRadius } = await import('../src/scene/trajectory.js');
  assert.equal(soiBodyOf([]), 'earth');
  assert.equal(soiBodyOf([{ kind: 'orbit' }, { kind: 'soi', from: 'earth', to: 'moon' }]), 'moon');
  assert.equal(soiBodyOf([{ kind: 'soi', to: 'moon' }, { kind: 'soi', to: 'earth' }]), 'earth', 'back home');
  const km = soiRadius(149.6e6, 3.986004418e14, 1.32712440018e20);
  assert.ok(Math.abs(km / 924.6e3 - 1) < 0.01, 'Earth SOI ~925,000 km');
});

test('one builder: no separate design tab, Üretim holds the fault badge and launch', async () => {
  const { readFileSync, existsSync } = await import('node:fs');
  const at = (p) => new URL(p, import.meta.url);
  assert.ok(!existsSync(at('../src/ui/designPanel.js')), 'the old design panel is gone');
  const main = readFileSync(at('../src/main.js'), 'utf8'), html = readFileSync(at('../index.html'), 'utf8');
  assert.ok(!/designPanel/.test(main) && !/designPanel|id="design"/.test(html));
  const ws = readFileSync(at('../src/ui/workshop.js'), 'utf8');
  assert.ok(/createFaultBadge/.test(ws) && /data-act="launch"/.test(ws), 'badge and launch in the workshop');
});

test('orbital satellite launcher preset: one click in Üretim, same as the Python flight test', async () => {
  const { readFileSync } = await import('node:fs');
  const at = (p) => new URL(p, import.meta.url);
  const p = presets.orbital_satellite_launcher;
  assert.ok(p, 'registered in design/presets.js');
  assert.equal(p.name, 'Orbital Satellite Launcher (LEO Demo)');
  const file = JSON.parse(readFileSync(at('../src/design/orbital_satellite_launcher.json'), 'utf8'));
  assert.deepEqual(p, file, 'presets.js and design/orbital_satellite_launcher.json must stay identical');
  const a = analyzeDesign(p);
  assert.ok(a.ok && a.errors.length === 0, a.errors && a.errors.join());
  assert.deepEqual(a.warnings, [], 'no designer warnings');
  assert.equal(a.stages.length, 2);
  const ws = readFileSync(at('../src/ui/workshop.js'), 'utf8');
  assert.ok(/class="ws-presets"/.test(ws) && /data-preset=/.test(ws), 'a visible ready-made rockets list, not a hidden select');
  const { presetBlurb } = await import('../src/ui/workshop.js');
  assert.match(presetBlurb(p), /^2 kademe · \d+(\.\d)? m · 300 kg yük$/);
});

test('flight log: one compact structured line per entry', async () => {
  const { formatLine, contextOf, eventLevel, eventMetric } = await import('../src/ui/flightLog.js');
  const line = formatLine({ t: 85.24, level: 'WARN', ctx: contextOf({ speed: 2, layer: 'troposfer' }), msg: 'Yakıt sızıntısı\n çok', metric: 'tank_lox', count: 3 });
  assert.equal(line, 'T+  85.2s  WARN  2×·troposfer  Yakıt sızıntısı çok · tank_lox  ×3');
  assert.ok(!line.includes('\n'), 'single line');
  assert.equal(formatLine({ t: NaN, level: 'INFO', msg: 'x' }), 'T+      –  INFO  x', 'broken time never prints NaN');
  assert.equal(formatLine({ t: 1, level: 'CRIT', msg: 'fin_py koptu', metric: 'fin_py' }), 'T+   1.0s  CRIT  fin_py koptu', 'metric not repeated');
  assert.equal(contextOf({ speed: 'auto', phase: 'motorlu', soi: 'Ay' }), 'hızlı·motorlu·Ay');
  assert.equal(contextOf({ speed: 3, layer: 'stratosfer', phase: 'süzülme', soi: 'earth' }), '3×·stratosfer', 'Earth SOI is the default: not shown');
  assert.equal(eventLevel({ kind: 'breakup' }), 'CRIT');
  assert.equal(eventLevel({ kind: 'proximity', event: 'touchdown', outcome: 'crash' }), 'CRIT');
  assert.equal(eventLevel({ kind: 'proximity', event: 'touchdown', outcome: 'hard landing' }), 'WARN');
  assert.equal(eventLevel({ kind: 'leak' }), 'WARN');
  assert.equal(eventLevel({ kind: 'staging' }), 'INFO');
  assert.equal(eventMetric({ kind: 'detach', part: 'fin_pz' }), 'fin_pz');
});

test('flight log: repeats across rapid substeps merge, terminal state writes one summary and stops', async () => {
  const { createFlightLog } = await import('../src/ui/flightLog.js');
  const log = createFlightLog({ cap: 200, throttleS: 5 });
  for (let k = 0; k < 300; k++) log.push({ t: 10 + k * 0.01, level: 'WARN', kind: 'clock', msg: `İşlemci ${(1.5 + k / 1000).toFixed(2)}× yetişiyor` });
  assert.equal(log.size, 1, '300 substep repeats (numbers differ) are one line');
  const e = log.entries()[0];
  assert.equal(e.count, 300);
  assert.match(e.msg, /1,8|1\.8/, 'latest values kept');
  log.push({ t: 20, level: 'WARN', kind: 'clock', msg: 'İşlemci 1.4× yetişiyor' });
  assert.equal(log.size, 2, 'after the throttle window it is a new line');
  log.push({ t: 20.1, level: 'CRIT', kind: 'clock', msg: 'İşlemci 1.4× yetişiyor' });
  assert.equal(log.size, 3, 'another level is another message');
  const v = log.version;
  const s = log.end('impact', { t: 21, detail: '120 m/s' });
  assert.equal(s.level, 'CRIT');
  assert.match(s.msg, /SON: yere çakıldı · 120 m\/s · 2 uyarı, 1 kritik/);
  assert.equal(log.end('landed', { t: 22 }), null, 'only one summary');
  assert.equal(log.push({ t: 23, level: 'INFO', msg: 'later frame' }), null, 'nothing after the end');
  assert.equal(log.size, 4);
  assert.ok(log.version > v);
  for (const k of ['landed', 'structural_breakup', 'mission_complete', 'aborted']) {
    const l = createFlightLog();
    assert.ok(l.end(k, { t: 1 }).msg.includes('SON:'), k);
    assert.equal(l.ended, k);
  }
  log.clear();
  assert.equal(log.size, 0); assert.equal(log.ended, null);
  assert.ok(log.push({ t: 0, level: 'INFO', msg: 'yeni uçuş' }), 'a new flight logs again');
});

test('flight log: ring buffer keeps the newest 200 lines, level filter, compact HTML', async () => {
  const { createFlightLog, flightLogHtml } = await import('../src/ui/flightLog.js');
  const log = createFlightLog({ cap: 200, throttleS: 5 });
  for (let k = 0; k < 1000; k++) log.push({ t: k, level: k % 10 === 0 ? 'CRIT' : k % 3 === 0 ? 'WARN' : 'INFO', kind: 'x', msg: `olay-${String.fromCharCode(97 + (k % 26))}${'z'.repeat(k % 7)} ${k}` });
  assert.equal(log.size, 200, 'capped');
  const all = log.entries('ALL');
  assert.equal(all.length, 200);
  assert.equal(all[0].t, 800, 'oldest dropped');
  assert.equal(all[199].t, 999, 'newest last');
  assert.ok(all.every((e, i) => i === 0 || e.t > all[i - 1].t), 'in order');
  assert.ok(log.entries('WARN').every((e) => e.level !== 'INFO'));
  assert.ok(log.entries('CRIT').length === 20 && log.entries('CRIT').every((e) => e.level === 'CRIT'));
  // a dropped line is never merged into: the same message comes back as a fresh line
  const l2 = createFlightLog({ cap: 2, throttleS: 100 });
  l2.push({ t: 0, level: 'INFO', msg: 'a' }); l2.push({ t: 1, level: 'INFO', msg: 'b' }); l2.push({ t: 2, level: 'INFO', msg: 'c' });
  const back = l2.push({ t: 3, level: 'INFO', msg: 'a' });
  assert.equal(back.count, 1); assert.deepEqual(l2.entries().map((e) => e.msg), ['c', 'a']);
  const html = flightLogHtml(log, 'WARN', 60);
  assert.equal((html.match(/<li class="lv-(warn|crit)"/g) || []).length, 60, 'only the newest 60 drawn');
  assert.match(html, /data-extra="logfilter:CRIT"/);
  assert.match(html, /eski satır/);
  assert.ok(!/<script|NaN/.test(flightLogHtml(createFlightLog(), 'ALL')));
  const x = createFlightLog(); x.push({ t: 1, level: 'INFO', msg: '<img onerror=1>' });
  assert.ok(flightLogHtml(x).includes('&lt;img'), 'escaped');
});

test('flight log: a readable event text is not followed by a repeated metric', async () => {
  const { createFlightLog, formatLine } = await import('../src/ui/flightLog.js');
  const log = createFlightLog();
  const ev = { t: 142, kind: 'throttle', q_kpa: 0, reason: 'max_g' };
  assert.equal(formatLine(log.event(ev, '2×', 'Gaz kısma başladı (G sınırı), q 0 kPa')), 'T+ 142.0s  WARN  2×  Gaz kısma başladı (G sınırı), q 0 kPa');
  assert.equal(formatLine(log.event({ t: 5, kind: 'detach', part: 'fin_py' })), 'T+   5.0s  CRIT  detach · fin_py', 'raw event: label + metric');
});

test('bird strike: the bird flies into its zone on the animation clock, then gets knocked away', async () => {
  const B = await import('../src/scene/birdStrike.js');
  const geom = { length: 10, radius: 0.5, fins: [{ index: 0, angle: 0, xTE: 0, xLE: 1.2, tip: 0.4, rIn: 0.5, rOut: 1.4 }] };
  const pose = { enuM: [0, 0, 500], nose: [0, 0, 1], side: [1, 0, 0] };
  const bs = B.createBirdStrike(geom);
  assert.equal(B.birdPrimitives(bs, pose, 0).length, 0, 'nothing before the player asks');
  assert.ok(B.birdIncoming(bs, { zone: 'nose' }, 10));
  assert.equal(B.birdIncoming(bs, { zone: 'fin' }, 10.1), false, 'one bird at a time');
  const far = B.incomingPos(bs, pose, 10), near = B.incomingPos(bs, pose, 10 + B.BIRD_APPROACH_S * 0.9);
  assert.ok(far.p[2] > near.p[2] && near.p[2] > 510 - 1e-9, 'it closes in from ahead of the nose');
  assert.equal(B.birdDue(bs, 10 + B.BIRD_APPROACH_S * 0.5), null, 'not yet');
  // paused: the animation clock stands still, so the bird stays where it is and never arrives
  const still = B.incomingPos(bs, pose, 10.2);
  assert.deepEqual(B.incomingPos(bs, pose, 10.2), still);
  assert.deepEqual(B.birdDue(bs, 10 + B.BIRD_APPROACH_S), { zone: 'nose', part: '' }, 'arrives: hit now');
  assert.equal(B.birdDue(bs, 11), null, 'handed over once');
  const prims = B.birdPrimitives(bs, pose, 10.75);
  assert.equal(prims.length, 1); assert.equal(prims[0].mode, 'tris');
  assert.ok(prims[0].verts.length % 9 === 0 && prims[0].verts.every(Number.isFinite));
  // the physics impact comes back: the bird is knocked off at the nose and falls
  const q = B.birdHit(bs, { kind: 'impact', label: 'bird strike', zone: 'nose', part: 'core' }, pose, 11, [0, 0, 120]);
  assert.equal(bs.incoming, null);
  assert.ok(Math.abs(q.p[2] - 510) < 1e-9, 'at the nose tip');
  const z0 = q.p[2];
  for (let k = 1; k <= 40; k++) B.birdPrimitives(bs, pose, 11 + k * 0.05);
  assert.ok(bs.hit[0].p[2] < z0 + 120 * 2, 'slowed by the air');
  const vz = bs.hit[0].v[2];
  for (let k = 1; k <= 40; k++) B.birdPrimitives(bs, pose, 13);  // paused: dt = 0, frozen
  assert.equal(bs.hit[0].v[2], vz, 'paused: the falling bird freezes');
  for (let k = 1; k <= 200; k++) B.birdPrimitives(bs, pose, 13 + k * 0.05);
  assert.equal(bs.hit.length, 0, 'gone after it fell');
  // a lost hit (no impact came back): the incoming bird leaves on its own
  B.birdIncoming(bs, { zone: 'body' }, 30); B.birdDue(bs, 31);
  B.birdPrimitives(bs, pose, 30 + B.BIRD_APPROACH_S + B.BIRD_LOST_S + 0.1);
  assert.equal(bs.incoming, null);
});

test('bird strike: zones on the drawn vehicle, a low-poly bird, larger than life', async () => {
  const B = await import('../src/scene/birdStrike.js');
  const geom = { length: 10, radius: 0.5, fins: [0, 1, 2, 3].map((k) => ({ index: k, angle: (k * Math.PI) / 2, xTE: 0, xLE: 1.2, tip: 0.4, rIn: 0.5, rOut: 1.4 })) };
  assert.deepEqual(B.zonePoint(geom, 'nose'), [10, 0, 0]);
  assert.ok(B.zonePoint(geom, 'body')[0] > B.zonePoint(geom, 'engine')[0]);
  const fz = B.zonePoint(geom, 'fin', 'fin_pz');
  assert.ok(Math.abs(fz[1]) < 1e-9 && fz[2] > 0.5, 'fin_pz is the +z fin');
  const t = B.birdTris([0, 0, 0], [0, 1, 0], 2, 1);
  assert.equal(t.length, 7 * 9, 'seven triangles: body, tail, two wings');
  assert.ok(t.every(Number.isFinite));
  const faced = B.birdTris([0, 0, 0], [1, 0, 0], 2, 0, 0, [0, -10, 0]);      // camera along -y: wings spread across the view (z)
  const zs = faced.filter((_, i) => i % 3 === 2), ys = faced.filter((_, i) => i % 3 === 1);
  assert.ok(Math.max(...zs) - Math.min(...zs) > 1.8 && Math.max(...ys) - Math.min(...ys) < 0.6, 'not edge-on to the camera');
  assert.ok(B.birdSpan({ length: 27 }) > 2 && B.birdSpan({ length: 1.5 }) === B.BIRD_SPAN_MIN_M);
});

test('bird strike: the hit lands on its component in the damage HUD, WARN or CRIT in the log', async () => {
  const S = await import('../src/scene/componentStress.js');
  const { eventLevel } = await import('../src/ui/flightLog.js');
  const comps = [{ type: 'nose', name: 'Burun' }, { type: 'payload', name: 'Yük' }, { type: 'tank', name: 'Tank' },
    { type: 'engine', name: 'Motor 2' }, { type: 'tank', name: 'Tank 1' }, { type: 'engine', name: 'Motor 1' }, { type: 'fins', name: 'Kanatçık' }];
  assert.deepEqual(S.birdZoneIndex(comps), { nose: 0, body: 1, fin: 6, engine: 5 });
  assert.deepEqual(S.birdZoneIndex([{ type: 'body', name: 'g' }]), { nose: 0, body: 0, fin: 0, engine: 0 }, 'falls back to the core');
  const warn = { kind: 'impact', label: 'bird strike', zone: 'nose', part: 'core', energy_kJ: 8, severity: 'WARN', fractured: false, t: 8, bird_mass: 1.8, rel_speed: 94, alt_m: 365 };
  const crit = { ...warn, energy_kJ: 40, severity: 'CRIT' };
  assert.ok(S.birdLevel(warn) >= 0.5 && S.birdLevel(warn) < 1, 'WARN: strained, not broken');
  assert.equal(S.birdLevel(crit), 1);
  assert.match(S.birdDetail(warn), /yapı dayandı/);
  assert.equal(eventLevel(warn), 'WARN'); assert.equal(eventLevel(crit), 'CRIT');
  assert.equal(eventLevel({ ...warn, fractured: true, severity: 'CRIT' }), 'CRIT');
});

test('single map: one launch site, the main base, whatever a saved mission says', async () => {
  const { sites, siteOf, MAIN_BASE, defaultMission } = await import('../src/mission/sites.js');
  const { BASE_ID } = await import('../src/scene/mainBase.js');
  assert.equal(sites.length, 1);
  assert.equal(MAIN_BASE.id, BASE_ID);
  assert.equal(defaultMission.siteId, BASE_ID);
  assert.equal(siteOf({ siteId: 'vsfb' }), MAIN_BASE, 'an old saved site falls back to the main base');
  assert.equal(siteOf({ siteId: 'custom', customSite: { lat: 1, lon: 2 } }), MAIN_BASE);
});

test('space station launcher preset: same document as the Python flight test, no designer warnings', async () => {
  const { readFileSync } = await import('node:fs');
  const at = (p) => new URL(p, import.meta.url);
  const p = presets.space_station_launcher;
  assert.ok(p, 'registered in design/presets.js');
  assert.equal(p.name, 'Space Station Module Launcher (LEO Demo)');
  const file = JSON.parse(readFileSync(at('../src/design/space_station_launcher.json'), 'utf8'));
  assert.deepEqual(p, file, 'presets.js and design/space_station_launcher.json must stay identical');
  const a = analyzeDesign(p);
  assert.ok(a.ok && a.errors.length === 0, a.errors && a.errors.join());
  assert.deepEqual(a.warnings, [], 'no designer warnings');
  assert.equal(a.stages.length, 2);
  assert.ok(a.stages[0].tw > 1.4, `lift-off T/W ${a.stages[0].tw}`);
  const sat = analyzeDesign(presets.orbital_satellite_launcher);
  assert.ok(a.totals.totalMass > 3 * sat.totals.totalMass, 'heavy: several times the satellite launcher');
});

test('orbiters: a deployed spacecraft keeps flying on its orbit, finite, saved and restored', async () => {
  const O = await import('../src/scene/orbiters.js');
  const { R_EARTH, MU_EARTH } = await import('../src/scene/trajectory.js');
  const lat = 28.608 * Math.PI / 180, axis = [0, Math.cos(lat), Math.sin(lat)];
  const rr = R_EARTH + 400e3, vc = Math.sqrt(MU_EARTH / rr);
  const affine = { o: [0, 0, 1], ax: [[1e-6, 0, 0], [0, 1e-6, 0], [0, 0, 1e-6]] };   // pad ENU m -> scene units
  const msg = { kind: 'station', name: 'Çekirdek modül', mass: 2000, t: 640,
    kep: { r: [0, 0, rr], v: [vc, 0, 0] }, spec: { array_w: 9000, load_w: 4200, battery_wh: 24000 },
    orbit: { sunlit_fraction: 0.63, eclipses: 1 }, lifetime_days: 475 };
  const o = O.createOrbiter(msg, { id: 'orb-1', day0: 10, axis, affine });
  assert.ok(o && o.kind === 'station' && o.name === 'Çekirdek modül');
  const per = O.elementsNow(o).periodS;
  assert.ok(Math.abs(per / 60 - 92.6) < 0.5, `period ${per / 60} min`);
  for (const k of [0, 0.25, 0.5, 1, 3.5, 40]) {                       // a few minutes up to dozens of orbits
    const st = O.orbiterAt(o, 10 + (k * per) / 86400);
    assert.ok(Math.abs(st.altM - 400e3) < 1, `stays at 400 km (${st.altM})`);
    assert.ok([...st.r, ...st.v, ...O.scenePos(o, 10 + (k * per) / 86400, st)].every(Number.isFinite));
  }
  // after a whole orbit it is back where it started (in space): the scene point only turned with the Earth
  const p0 = O.scenePos(o, 10), p1 = O.scenePos(o, 10 + per / 86400);
  assert.ok(Math.abs(Math.hypot(...p0) - Math.hypot(...p1)) < 1e-6);
  const ring = O.sceneRing(o, 10);
  assert.equal(ring.length, 129);
  assert.ok(ring.every((p) => p.every(Number.isFinite)));
  // battery: sunlight charges, eclipse drains, fast-forward uses the orbit average
  o.soc = 0.5; o.socDay = 10;
  O.stepPower(o, 10 + 60 / 86400, 1);
  assert.ok(o.soc > 0.5);
  const s1 = o.soc;
  O.stepPower(o, 10 + 120 / 86400, 0);
  assert.ok(o.soc < s1);
  O.stepPower(o, 12, 0);                                                // 2 days at once: average light
  assert.ok(o.soc > 0.9 && o.soc <= 1);
  // not in orbit: nothing stays
  assert.equal(O.createOrbiter({ ...msg, kep: { r: [0, 0, R_EARTH + 100e3], v: [3000, 0, 0] } }, { id: 'x', day0: 0, axis, affine }), null);
  assert.equal(O.createOrbiter({ ...msg, kep: { r: [NaN, 0, rr], v: [vc, 0, 0] } }, { id: 'x', day0: 0, axis, affine }), null);
  // saved / restored without the cached ring; past its lifetime it has re-entered
  const back = O.loadOrbiters(O.saveOrbiters([o]));
  assert.equal(back.length, 1);
  assert.deepEqual(back[0].r, o.r);
  assert.ok(!('_ring' in JSON.parse(O.saveOrbiters([o]))[0]));
  assert.deepEqual(O.loadOrbiters('not json'), []);
  assert.deepEqual(O.loadOrbiters('[{"id":"a"}]'), []);
  assert.ok(!O.reentered(o, 10 + 400) && O.reentered(o, 10 + 476));
  const s = O.orbiterSummary(o, 10.01, 0.2);
  assert.ok(s.ok && !s.lit && Math.abs(s.altKm - 400) < 0.01);
});

test('UAV: drone mesh, damage schematic, sticks and builder numbers (physics/uav.py)', async () => {
  const U = await import('../src/scene/uav.js');
  const { uavPresets } = await import('../src/design/uav_presets.js');
  const { BASE_SPOTS, UAV_PAD, UAV_HANGAR, BASE_LEVEL_M } = await import('../src/scene/mainBase.js');
  for (const [key, d] of Object.entries(uavPresets)) {
    const parts = U.buildUavMesh(d);
    const rotors = parts.filter((p) => /^uav-rotor\d$/.test(p.name));
    assert.equal(rotors.length, d.rotors, key);
    assert.equal(parts.some((p) => p.name === 'uav-wing'), d.wing_area_m2 > 0, key);
    let tris = 0;
    for (const p of parts) {
      const nv = p.mesh.positions.length / 3;
      assert.ok(p.mesh.positions.every(Number.isFinite) && p.mesh.indices.every((i) => i < nv), p.name);
      tris += p.mesh.indices.length / 3;
    }
    assert.ok(tris < 2500, `${key}: ${tris} triangles (low-end budget)`);
    // the HUD schematic lists every component the physics reports
    const v = U.uavHudVehicle(d);
    const ids = v.design.components.map((c) => c.id);
    assert.deepEqual(ids.filter((i) => i.startsWith('rotor')).length, d.rotors);
    assert.ok(['frame', 'motors', 'avionics', 'battery'].every((i) => ids.includes(i)));
    assert.equal(v.shapes.length, ids.length);
    const s = U.uavSummary(d);
    assert.ok(s.ok && s.tw > 2.5 && s.minutes > 20, key);
  }
  // numbers equal physics/uav.py UavDesign().summary() for the default (K4)
  const k4 = U.uavSummary(uavPresets.k4_gozcu);
  assert.ok(Math.abs(k4.mass - 3.88) < 1e-9 && Math.abs(k4.tw - 3.364) < 1e-3);
  assert.ok(Math.abs(k4.hoverW - 385.08) < 0.1 && Math.abs(k4.minutes - 29.40) < 0.05);
  assert.ok(!U.uavSummary({ ...uavPresets.k4_gozcu, arm_m: 0.2 }).ok);        // propellers overlap
  assert.ok(U.uavSummary({ ...uavPresets.k4_gozcu, motor_max_thrust_n: 9 }).tw < 1.3);
  assert.equal(U.cleanUavDesign({ rotors: 5, battery_wh: 1e9 }).rotors, 4);
  // a frame from the physics -> the HUD's parts; a failed rotor hidden on the mesh by its slug
  const frame = { terminal: null, components: [
    { id: 'frame', type: 'frame', load: 0.3, peak: 0.4, health: 1, cause: 'Yük çarpanı: 1.6 g / 4.0 g', status: 'ok' },
    { id: 'rotor2', type: 'rotor', load: 0, peak: 1, health: 0, cause: 'Kuş çarpması: 2.0 kg, 10 m/s, 100 J', status: 'failed' }] };
  const res = U.uavStress(frame, U.uavHudVehicle(uavPresets.k4_gozcu));
  const r2 = res.parts.find((p) => p.name === 'Rotor 2');
  assert.equal(r2.status, 'failed');
  assert.equal(r2.cause, 'Kuş çarpması');
  assert.ok(r2.detail.includes('100 J'));
  assert.ok(res.integrity < 1 && res.worst === 1);
  const hidden = U.lostRotors(frame);
  assert.ok(hidden.has(U.meshSlug('uav-rotor2')) && hidden.size === 1);
  assert.equal(U.meshSlug('uav-rotor2'), 'uav_rotor2');
  // keys: W/S throttle, A/D yaw, arrows pitch / roll; Shift full stick; the on-screen pad adds
  assert.deepEqual(U.sticksFromKeys(new Set(['KeyW', 'ArrowUp', 'KeyD'])), { throttle: 0.6, pitch: 0.6, roll: 0, yaw: 0.6 });
  assert.deepEqual(U.sticksFromKeys(new Set(['ArrowLeft']), true), { throttle: 0, pitch: 0, roll: -1, yaw: 0 });
  assert.equal(U.sticksFromKeys(new Set(['KeyW']), true, { throttle: 0.8 }).throttle, 1);
  // pose: on the UAV pad's deck at rest, carried by the frame's enu and axes in flight
  const rest = U.uavFlightPose(null, UAV_PAD, 0.45, 6371000);
  assert.ok(Math.abs(rest.enuM[0] - UAV_PAD.e) < 1e-9 && Math.abs(rest.enuM[1] - UAV_PAD.n) < 1e-9);
  assert.ok(rest.enuM[2] < 0.45 && rest.enuM[2] > 0.3);    // the deck, minus the curved ground's drop
  const up = U.uavFlightPose({ enu: [3, 4, 20], axes_enu: [[1, 0, 0], [0, 1, 0], [0, 0, 1]] }, UAV_PAD, 0.45, 6371000);
  assert.ok(Math.abs(up.enuM[2] - 20.45) < 0.2 && up.side[0] === 1 && up.nose[2] === 1);
  // the facility: one spot in the one base, clear of the rocket pad and the others
  const spot = BASE_SPOTS.find((s) => s.id === 'uav');
  assert.ok(spot && spot.e === UAV_PAD.e && spot.n === UAV_PAD.n);
  assert.ok(Math.hypot(UAV_HANGAR.e, UAV_HANGAR.n) < BASE_LEVEL_M - 500);
  for (const s of BASE_SPOTS) if (s !== spot) assert.ok(Math.hypot(s.e - spot.e, s.n - spot.n) > s.r + spot.r + 50, s.id);
});

test('UAV: the facility is in the base mesh and its clearing', async () => {
  const { buildBaseMesh, baseClearings, UAV_PAD } = await import('../src/scene/mainBase.js');
  const parts = buildBaseMesh(6371000);
  assert.ok(parts.every((p) => p.mesh.indices.length < 65536 * 3));
  // a vertex of the base mesh on the UAV pad's top (mesh frame [up, north, -east])
  const conc = parts.find((p) => p.name === 'base-concrete').mesh.positions;
  let found = false;
  for (let i = 0; i < conc.length; i += 3) {
    if (Math.abs(-conc[i + 2] - (UAV_PAD.e - UAV_PAD.size / 2)) < 0.01 && Math.abs(conc[i + 1] - (UAV_PAD.n - UAV_PAD.size / 2)) < 0.01) found = true;
  }
  assert.ok(found, 'UAV pad corner in the base mesh');
  const cl = baseClearings([1, 0, 0], 6371000);
  assert.ok(cl.length > 40 && cl.every((c) => c.radiusM > 0 && c.dir.every(Number.isFinite)));
});

test('UAV: guarded propellers spin from the physics revolutions, still when paused, faster at 2×', async () => {
  const U = await import('../src/scene/uav.js');
  const { uavPresets } = await import('../src/design/uav_presets.js');
  for (const d of Object.values(uavPresets)) {
    const parts = U.buildUavMesh(d);
    const guard = parts.find((p) => p.name === 'uav-guards');
    assert.ok(guard, 'guard rings');
    assert.equal(guard.mesh.indices.length / 3, d.rotors * (U.GUARD_SEG + 1) * 12);   // GUARD_SEG boxes + a strut each
    const props = parts.filter((p) => /^uav-rotor\d$/.test(p.name));
    props.forEach((p, k) => {
      assert.equal(p.spinIndex, k);
      assert.ok(p.pivot.every(Number.isFinite) && p.pivot[0] > 0.2);
      assert.ok(p.mesh.indices.length / 3 <= 24, 'a bar and a hub, not a blade mesh');
      // built about its own axis: the renderer moves it to the pivot
      const P = p.mesh.positions;
      let cy = 0, cz = 0;
      for (let i = 0; i < P.length; i += 3) { cy += P[i + 1]; cz += P[i + 2]; }
      assert.ok(Math.abs(cy) < 1e-6 && Math.abs(cz) < 1e-6);
    });
    // guard ring encloses the blade tips
    const tip = d.rotor_d_m / 2;
    const [, gx, gy] = props[0].pivot;
    const G = guard.mesh.positions;
    let rmin = Infinity;
    for (let i = 0; i < G.length; i += 3) {
      const r = Math.hypot(G[i + 1] - gx, G[i + 2] - gy);
      if (r < d.rotor_d_m) rmin = Math.min(rmin, r);
    }
    assert.ok(rmin > tip, `guard inside the tips: ${rmin} vs ${tip}`);
  }
  const frame = { revs: [100.25, 100.25, 3, 3], rpm: [6000, 6000, 0, 0] };
  const a0 = U.rotorSpin(frame, 0);
  assert.deepEqual(U.rotorSpin(frame, 0), a0);                         // paused: age held at 0 → still
  assert.ok(Math.abs(a0[0] + a0[1]) < 1e-9 && a0[0] !== 0);            // neighbours turn opposite ways
  const turn = (x, y) => ((y - x) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
  const d1 = turn(a0[0], U.rotorSpin(frame, 0.01)[0]);                 // 1×: 0.01 s simulated
  const d2 = turn(a0[0], U.rotorSpin(frame, 0.02)[0]);                 // 2×: the same wall time, twice the sim time
  assert.ok(Math.abs(d2 - 2 * d1) < 1e-9 && d1 > 0);
  assert.ok(Math.abs(d1 - 2 * Math.PI * (6000 / 60) * 0.01 * U.SPIN_VIS) < 1e-9);   // ∝ rpm
  assert.deepEqual(U.rotorSpin(frame, 0.5).slice(2), a0.slice(2));     // stopped rotors stay put
  assert.equal(U.rotorSpin({}, 0), null);
  // main.js holds the age while paused and feeds the renderer's fx.spin
  const { readFileSync } = await import('node:fs');
  const main = readFileSync(new URL('../src/main.js', import.meta.url), 'utf8');
  assert.ok(/if \(!uav\.paused\) uav\.ageHeld =/.test(main) && /spin: rotorSpin\(f, age/.test(main));
  const rend = readFileSync(new URL('../src/render/renderer.js', import.meta.url), 'utf8');
  assert.ok(/part\.pivot && fx && fx\.spin/.test(rend));
});

test('Lise model roketi: Üretim preset with recovery bays, same as the Python flight test', async () => {
  const { readFileSync } = await import('node:fs');
  const { FIELDS, DEFAULTS } = await import('../src/design/fields.js');
  const { componentTypes } = await import('../src/design/materials.js');
  const p = presets['lise-model-roketi'];
  assert.ok(p, 'registered in design/presets.js');
  assert.equal(p.name, 'Lise Model Roket (Paraşütlü)');
  const file = JSON.parse(readFileSync(new URL('../src/design/lise_model_roketi.json', import.meta.url), 'utf8'));
  assert.deepEqual(p, file, 'presets.js and design/lise_model_roketi.json must stay identical');
  assert.equal(componentTypes.recovery, 'Paraşüt bölmesi');
  assert.ok(FIELDS.recovery.some(([k]) => k === 'chuteDiameter') && FIELDS.recovery.some(([k]) => k === 'maxQkPa'));
  assert.ok(analyzeDesign({ components: [{ type: 'nose', name: 'n', stage: 1, length: 0.3, diameter: 0.1, wall: 2, material: 'gfrp' },
    { type: 'recovery', name: 'r', stage: 1, ...DEFAULTS.recovery }, ...p.components.slice(5)] }).ok, 'default bay is valid');
  const a = analyzeDesign(p);
  assert.ok(a.ok, a.errors && a.errors.join());
  const bays = p.components.map((c, i) => [c, i]).filter(([c]) => c.type === 'recovery');
  assert.equal(bays.length, 2);
  const shell = analyzeDesign({ components: p.components.map((c) => (c.type === 'recovery' ? { ...c, chuteMass: 0 } : c)) });
  assert.ok(Math.abs(a.totals.totalMass - shell.totals.totalMass - 0.22) < 1e-9, 'canopy masses counted');
  // fins mount on the nearest tube above them, a recovery bay included
  const finsOnly = layoutStack([{ type: 'recovery', name: 'r', stage: 1, length: 0.3, diameter: 0.1 }, { type: 'fins', count: 3, root: 0.1, span: 0.1 }]);
  assert.equal(finsOnly[1].host, 0);
  const parts = buildRocketMesh(p, a);
  assert.ok(parts.length >= p.components.length - 1, 'every part drawn');
  const b = structuredClone(p);
  b.components[2].chuteDiameter = 0;
  assert.ok(!analyzeDesign(b).ok, 'a canopy needs a diameter');
});

test('recovery bays on the damage card: stowed, open, overloaded, torn', async () => {
  const { componentStress, chuteLoad, bayStage, createStressTrack, CHUTE_STATE } = await import('../src/scene/componentStress.js');
  const design = presets['lise-model-roketi'];
  const stages = [{ name: 'sürüklenme_paraşütü', label: 'Sürüklenme paraşütü', state: 'open', q_kpa: 0.06, max_q_kpa: 1.5 },
    { name: 'ana_paraşüt', label: 'Ana paraşüt', state: 'stowed', q_kpa: null, max_q_kpa: 0.6 }];
  assert.equal(bayStage(design.components[3], 1, stages).name, 'ana_paraşüt', 'matched by name');
  assert.equal(bayStage({ name: 'x' }, 0, stages).name, 'sürüklenme_paraşütü', 'else in order');
  assert.equal(chuteLoad(stages[1], null).ratio, 0);
  assert.equal(chuteLoad(null, { state: 'overload', q_kpa: 2, max_q_kpa: 1.5 }).ratio, 0.9);
  const torn = chuteLoad(null, { state: 'torn', q_kpa: 3.3, max_q_kpa: 1.5, manual: true, t: 2, alt: 74 });
  assert.ok(torn.failed && torn.ratio >= 1.5 && /elle/.test(torn.detail));
  assert.equal(CHUTE_STATE.torn, 'Yırtıldı');
  const frame = { parts: [], recovery: { stages } };
  const track = createStressTrack();
  let res = componentStress({ design, frame, events: [], track });
  const drogue = res.parts[2], main = res.parts[3];
  assert.equal(drogue.type, 'recovery');
  assert.ok(drogue.level > 0 && drogue.level < 0.5 && drogue.tone === 'ok' && main.level === 0);
  // the main torn by a manual opening at high q: failed, and it stays after later frames
  const ev = { kind: 'recovery', t: 30, stage: 'ana_paraşüt', label: 'Ana paraşüt', state: 'torn', q_kpa: 1.5, max_q_kpa: 0.6, manual: true, alt: 900 };
  res = componentStress({ design, frame: { parts: [], recovery: { stages: [stages[0], { ...stages[1], state: 'torn', q_kpa: 1.5 }] } }, events: [ev], track });
  assert.equal(res.parts[3].status, 'failed');
  assert.equal(res.parts[3].cause, 'Paraşüt yırtıldı');
  res = componentStress({ design, frame: { parts: [] }, events: [ev], track });
  assert.equal(res.parts[3].status, 'failed', 'kept from the event and the remembered stages');
  assert.ok(res.integrity < 1);
});

test('parachute and touchdown lines: levels, texts and the hard_impact terminal state', async () => {
  const { eventLevel, TERMINAL_TR } = await import('../src/ui/flightLog.js');
  const { terminalOf, TERMINAL_KINDS } = await import('../src/scene/trajectory.js');
  assert.equal(eventLevel({ kind: 'recovery', state: 'open', before_apogee: false }), 'INFO');
  assert.equal(eventLevel({ kind: 'recovery', state: 'open', before_apogee: true }), 'WARN');
  assert.equal(eventLevel({ kind: 'recovery', state: 'overload' }), 'WARN');
  assert.equal(eventLevel({ kind: 'recovery', state: 'torn' }), 'CRIT');
  assert.equal(eventLevel({ kind: 'recovery', state: 'none' }), 'WARN');
  const td = (outcome, terminal) => ({ kind: 'proximity', event: 'touchdown', outcome, terminal });
  assert.equal(terminalOf([td('landing', 'landed')]), 'landed');
  assert.equal(terminalOf([td('hard landing', 'hard_impact')]), 'hard_impact');
  assert.equal(terminalOf([td('crash', 'hard_impact')]), 'impact', 'a crash leaves a wreck');
  assert.ok(TERMINAL_KINDS.includes('hard_impact') && TERMINAL_TR.hard_impact === 'sert iniş');
  const { readFileSync } = await import('node:fs');
  const main = readFileSync(new URL('../src/main.js', import.meta.url), 'utf8');
  assert.ok(/case 'recovery': \{/.test(main) && /case 'chute_command'/.test(main), 'console texts');
  assert.ok(/btn\('chute', `Paraşütü aç/.test(main) && /trigger\('chute', 'recovery'\)/.test(main), 'manual deploy button');
  const fx = readFileSync(new URL('../src/scene/flightFx.js', import.meta.url), 'utf8');
  assert.ok(/fx\.chute = f\.chute \|\|/.test(fx), 'canopy drawn for uncrewed rockets too');
});
