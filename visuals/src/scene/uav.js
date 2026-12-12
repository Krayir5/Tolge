// UAV / drone in the scene (physics/uav.py through ui/uav_run.py): the low-poly mesh, its pose
// on / above the main base's UAV pad, and the frame → damage-HUD mapping (ui/stressHud.js).
// Pure functions: no DOM / GL.
//
// Mesh frame (renderer.setVehicle, the base's own frame): +x up, +y forward, +z left; origin at
// the bottom of the skids, so a drone resting on the pad's deck sits on it. A few hundred
// triangles: cheap on a low-end GPU. One part per rotor (uav-rotor1 …) so a rotor torn off by a
// bird is hidden (fx.hideNames), like a fin a rocket loses.

import { createBoxes } from '../core/geometry.js';
import { bandOf } from './componentStress.js';

export const UAV_NODE_ID = 'uav';
const SKID_H = 0.18;                       // skids: bottom of the frame above the ground [m]
export const GUARD_SEG = 10;               // segments of a propeller guard ring (low-poly)
// Propellers turn at the physics' rpm × SPIN_VIS: 5 500 rpm reads as ~6 turns a second on
// screen instead of a strobing blur; still in proportion to throttle (rpm ∝ √thrust).
export const SPIN_VIS = 1 / 15;

// Defaults mirror physics/uav.py UavDesign (the server's own defaults win when they differ).
export const UAV_DEFAULTS = {
  name: 'Tölge-K4 Gözcü', rotors: 4, arm_m: 0.45, rotor_d_m: 0.38, motor_max_thrust_n: 32, motor_mass_kg: 0.12,
  frame_mass_kg: 1.6, battery_wh: 222, battery_mass_kg: 1.35, camera_mass_kg: 0.45, camera_fov_deg: 84,
  rain_limit_mmh: 15, wing_area_m2: 0, wing_mass_kg: 0, max_tilt_deg: 30, max_speed_mps: 16, max_climb_mps: 5,
};

// Body (x forward, y left) of rotor k: X layout, the first front-left (physics/uav.py rotor_layout).
export function rotorLayout(d) {
  const n = Math.round(d.rotors || 4);
  return Array.from({ length: n }, (_, k) => {
    const a = Math.PI / n + (2 * Math.PI * k) / n;
    return [d.arm_m * Math.cos(a), d.arm_m * Math.sin(a), k % 2 ? -1 : 1];
  });
}

// Boxes rotated by `ang` about +x (up): arms and blades at any angle.
function turned(boxes, ang) {
  const m = createBoxes(boxes), c = Math.cos(ang), s = Math.sin(ang);
  for (const arr of [m.positions, m.normals]) {
    for (let i = 0; i < arr.length; i += 3) {
      const y = arr[i + 1], z = arr[i + 2];
      arr[i + 1] = y * c - z * s;
      arr[i + 2] = y * s + z * c;
    }
  }
  return m;
}
function merge(meshes) {
  let nv = 0, ni = 0;
  for (const m of meshes) { nv += m.positions.length; ni += m.indices.length; }
  const out = { positions: new Float32Array(nv), normals: new Float32Array(nv), uvs: new Float32Array((nv / 3) * 2), indices: new Uint16Array(ni) };
  let v = 0, i = 0;
  for (const m of meshes) {
    out.positions.set(m.positions, v);
    out.normals.set(m.normals, v);
    out.uvs.set(m.uvs, (v / 3) * 2);
    for (let k = 0; k < m.indices.length; k++) out.indices[i + k] = m.indices[k] + v / 3;
    v += m.positions.length;
    i += m.indices.length;
  }
  return out;
}
// [up, forward, left] in the mesh frame
const at = (up, fwd, left) => [up, fwd, left];

// -> [{ name, stage: 0, color, spec, mesh }] (renderer.setVehicle)
export function buildUavMesh(design = UAV_DEFAULTS) {
  const d = { ...UAV_DEFAULTS, ...design };
  const rot = rotorLayout(d);
  const hBody = SKID_H + 0.07, rd = d.rotor_d_m, hRotor = SKID_H + 0.16;
  const parts = [];
  const add = (name, color, spec, mesh) => parts.push({ name, stage: 0, color, spec, mesh });
  // frame: hub, arms, skids and legs
  const frame = [createBoxes([
    { size: [0.1, 0.32, 0.22], offset: at(hBody, 0, 0) },
    { size: [0.03, 0.5, 0.03], offset: at(0.015, 0, 0.16) }, { size: [0.03, 0.5, 0.03], offset: at(0.015, 0, -0.16) },
    ...[[0.12, 0.16], [0.12, -0.16], [-0.12, 0.16], [-0.12, -0.16]].map(([f, l]) => ({ size: [SKID_H, 0.025, 0.025], offset: at(SKID_H / 2, f, l) })),
  ])];
  for (const [x, y] of rot) {
    const L = Math.hypot(x, y), ang = Math.atan2(y, x);
    frame.push(turned([{ size: [0.035, L, 0.04], offset: at(hBody, L / 2, 0) }], ang));
  }
  add('uav-frame', [0.18, 0.19, 0.21], 0.25, merge(frame));
  // heading marker: orange front arms' tips and a stripe on the hub
  add('uav-mark', [0.95, 0.45, 0.08], 0.1, createBoxes([{ size: [0.012, 0.1, 0.18], offset: at(hBody + 0.055, 0.1, 0) }]));
  // battery on top, camera pod (avionics) under the nose
  add('uav-battery', [0.2, 0.36, 0.62], 0.2, createBoxes([{ size: [0.07, 0.2, 0.12], offset: at(hBody + 0.085, -0.02, 0) }]));
  add('uav-avionics', [0.08, 0.08, 0.09], 0.5, createBoxes([
    { size: [0.09, 0.09, 0.09], offset: at(hBody - 0.09, 0.13, 0) },
    { size: [0.04, 0.02, 0.04], offset: at(hBody - 0.09, 0.185, 0) },
  ]));
  // motors (one part); guards: a ring of GUARD_SEG flat boxes round every propeller (static);
  // propellers: one two-blade bar and hub per rotor, built about its own axis and spun by the
  // renderer (part.pivot, part.spinIndex, fx.spin) — the same few triangles every frame
  add('uav-motors', [0.6, 0.62, 0.66], 0.6, createBoxes(rot.map(([x, y]) => ({ size: [0.07, 0.06, 0.06], offset: at(hBody + 0.05, x, y) }))));
  const rg = rd / 2 + 0.025, seg = (2 * Math.PI * rg) / GUARD_SEG * 1.08;
  const guards = [];
  rot.forEach(([x, y]) => {
    for (let j = 0; j < GUARD_SEG; j++) {
      const a = (2 * Math.PI * (j + 0.5)) / GUARD_SEG;
      const m = turned([{ size: [0.045, 0.012, seg] }], a);           // tangent along z, then turned
      for (let i = 0; i < m.positions.length; i += 3) {
        m.positions[i] += hRotor;
        m.positions[i + 1] += x + rg * Math.cos(a);
        m.positions[i + 2] += y + rg * Math.sin(a);
      }
      guards.push(m);
    }
    const strut = Math.hypot(x, y);                                       // a strut from the arm to the ring
    const m = turned([{ size: [0.012, 0.02, 0.012], offset: at(hRotor - 0.01, 0, 0) }], 0);
    for (let i = 0; i < m.positions.length; i += 3) { m.positions[i + 1] += x * (1 + rg / strut); m.positions[i + 2] += y * (1 + rg / strut); }
    guards.push(m);
  });
  add('uav-guards', [0.24, 0.27, 0.32], 0.2, merge(guards));
  rot.forEach(([x, y], k) => {
    const blade = createBoxes([{ size: [0.006, rd, 0.032] }, { size: [0.025, 0.035, 0.035] }]);
    parts.push({ name: `uav-rotor${k + 1}`, stage: 0, color: [0.86, 0.87, 0.9], spec: 0.15, mesh: blade,
      pivot: [hRotor, x, y], spinIndex: k });
  });
  if (d.wing_area_m2 > 0) {
    const span = Math.sqrt(d.wing_area_m2 * 6), chord = d.wing_area_m2 / span;
    add('uav-wing', [0.82, 0.84, 0.86], 0.2, createBoxes([{ size: [0.02, chord, span], offset: at(hBody + 0.03, -0.05, 0) }]));
  }
  return parts;
}
export const meshKeyOf = (d) => `uav:${Math.round(d.rotors || 4)}:${(+d.arm_m || 0).toFixed(2)}:${(+d.rotor_d_m || 0).toFixed(2)}:${(+d.wing_area_m2 || 0).toFixed(2)}`;

// Height of the curved ground below the tangent plane at (e, n) (scene/mainBase.js dropAt).
export const dropAt = (e, n, R) => (e * e + n * n) / (2 * R);

// The drone's ground.flight for scene groundPose: offset from the base's centre (the rocket pad)
// in its East/North/Up, nose = the drone's up, side = its forward (mesh +x up, +y forward).
// frame: { enu: [x, y, z] about the UAV pad's H, axes_enu: [fwd, left, up] }.
export function uavFlightPose(frame, pad, deckM, R) {
  const [x, y, z] = frame && frame.enu ? frame.enu : [0, 0, 0];
  const e = pad.e + x, n = pad.n + y;
  const ax = frame && frame.axes_enu ? frame.axes_enu : [[0, 1, 0], [-1, 0, 0], [0, 0, 1]];
  return { enuM: [e, n, deckM + Math.max(0, z) - dropAt(e, n, R)], nose: ax[2], side: ax[0] };
}

// Propeller angles [rad] for the renderer (fx.spin): from the physics' revolutions (frame.revs,
// counted on the simulation clock), moved on by rpm × ageSimS, the simulated seconds since that
// frame (0 while paused: the propellers stand still; × the 1× / 2× / 3× speed otherwise).
// Alternate rotors turn the other way (rotorLayout's spin).
export function rotorSpin(frame, ageSimS = 0, design = UAV_DEFAULTS) {
  if (!frame || !frame.revs) return null;
  const rot = rotorLayout({ ...UAV_DEFAULTS, ...design, rotors: frame.revs.length });
  return frame.revs.map((r, k) => {
    const turns = (r + ((frame.rpm && frame.rpm[k]) || 0) / 60 * Math.max(0, ageSimS)) * SPIN_VIS;
    return rot[k][2] * 2 * Math.PI * (turns - Math.floor(turns));
  });
}

// --- damage HUD (ui/stressHud.js) ----------------------------------------------------------------
// The schematic (top view, x right, y forward) and the component list of the HUD.
export function uavHudVehicle(design = UAV_DEFAULTS) {
  const d = { ...UAV_DEFAULTS, ...design };
  const rot = rotorLayout(d), r = d.rotor_d_m / 2;
  const reach = d.arm_m + r;
  const wing = d.wing_area_m2 > 0 ? Math.sqrt(d.wing_area_m2 * 6) / 2 : 0;
  const L = 2 * reach + 0.1, half = Math.max(reach, wing);
  const cy = L / 2;
  const P = (fwd, left) => [-left, cy + fwd];
  const rect = (f, l, df, dl) => [P(f - df / 2, l - dl / 2), P(f + df / 2, l - dl / 2), P(f + df / 2, l + dl / 2), P(f - df / 2, l + dl / 2)];
  const circle = (f, l, rr, k = 12) => Array.from({ length: k }, (_, j) => P(f + rr * Math.cos((2 * Math.PI * j) / k), l + rr * Math.sin((2 * Math.PI * j) / k)));
  const comps = [], shapes = [];
  const push = (id, type, name, polys) => { shapes.push({ i: comps.length, polys }); comps.push({ id, type, name }); };
  if (wing) {
    const chord = d.wing_area_m2 / (2 * wing);
    push('wing', 'wing', 'Kanat', [rect(-0.05, 0, chord, 2 * wing)]);
  }
  rot.forEach(([x, y], k) => push(`rotor${k + 1}`, 'rotor', `Rotor ${k + 1}`, [circle(x, y, r * 0.92)]));
  const arms = rot.map(([x, y]) => {
    const L2 = Math.hypot(x, y), ux = x / L2, uy = y / L2, w = 0.025;
    return [P(-uy * w, ux * w), P(x - uy * w, y + ux * w), P(x + uy * w, y - ux * w), P(uy * w, -ux * w)];
  });
  push('frame', 'frame', 'Gövde', [rect(0, 0, 0.34, 0.24), ...arms]);
  push('motors', 'motors', 'Motorlar / ESC', rot.map(([x, y]) => rect(x, y, 0.08, 0.08)));
  push('avionics', 'avionics', 'Aviyonik + kamera', [rect(0.13, 0, 0.1, 0.12)]);
  push('battery', 'battery', 'Batarya', [rect(-0.04, 0, 0.16, 0.1)]);
  return {
    title: 'İHA hasarı', uav: true, shapes, extent: { length: L, span: 2 * half },
    design: { name: d.name, components: comps },
    analysis: { totals: { length: L, maxDiameter: 2 * half, finSpan: 0 }, layout: [] },
  };
}

// frame.components (physics/uav.py UavSim.components) -> the componentStress() result shape.
export function uavStress(frame, vehicle) {
  const rows = new Map(((frame && frame.components) || []).map((c) => [c.id, c]));
  const parts = vehicle.design.components.map((c, i) => {
    const r = rows.get(c.id) || { load: 0, peak: 0, health: 1, cause: '', status: 'ok' };
    const status = r.status === 'failed' ? 'failed' : 'ok';
    const level = Math.max(0, +r.peak || 0), current = Math.max(0, +r.load || 0);
    const [state, tone] = bandOf(level, status);
    const [cause, ...rest] = String(r.cause || '').split(': ');
    return {
      i, name: c.name, type: c.type, stage: 0, current, level, status, state, tone, cause: r.cause ? cause : '',
      detail: [rest.join(': '), r.health < 1 ? `sağlık %${Math.round(r.health * 100)}` : ''].filter(Boolean).join(' · '),
      now: '', nowDetail: '', findings: [], health: r.health,
    };
  });
  const worst = Math.max(0, ...parts.map((p) => (p.status === 'failed' ? 1 : Math.min(p.level, 1))));
  const integrity = parts.length ? parts.reduce((a, p) => a + Math.max(0, Math.min(1, p.health ?? 1)), 0) / parts.length : 1;
  return { parts, worst, integrity, brokeUp: Boolean(frame && frame.terminal === 'crash') };
}

// Rotor parts to hide (torn off): the mesh names as the renderer slugs them for fx.hideNames
// (render/renderer.js: lower case, anything else '_'), e.g. 'uav_rotor2'.
export const meshSlug = (s) => String(s).toLowerCase().replace(/[^\p{L}\p{N}]/gu, '_').replace(/^_+|_+$/g, '') || 'part';
export function lostRotors(frame) {
  return new Set(((frame && frame.components) || []).filter((c) => c.type === 'rotor' && c.status === 'failed').map((c) => meshSlug(`uav-${c.id}`)));
}

// --- keyboard → sticks ----------------------------------------------------------------------------
// W/S throttle (climb), A/D yaw, ↑/↓ pitch (forward), ←/→ roll; Shift: full stick, else 60 %.
export const UAV_KEYS = {
  KeyW: ['throttle', 1], KeyS: ['throttle', -1], KeyA: ['yaw', -1], KeyD: ['yaw', 1],
  ArrowUp: ['pitch', 1], ArrowDown: ['pitch', -1], ArrowLeft: ['roll', -1], ArrowRight: ['roll', 1],
};
export function sticksFromKeys(down, shift = false, pad = null) {
  const s = { throttle: 0, pitch: 0, roll: 0, yaw: 0 };
  const k = shift ? 1 : 0.6;
  for (const code of down) {
    const m = UAV_KEYS[code];
    if (m) s[m[0]] += m[1] * k;
  }
  if (pad) for (const a of Object.keys(s)) if (pad[a]) s[a] += pad[a];
  for (const a of Object.keys(s)) s[a] = Math.max(-1, Math.min(1, Math.round(s[a] * 100) / 100));
  return s;
}
export const MODE_TR = { manual: 'Elle (dengeli)', alt_hold: 'İrtifa tutma', hover: 'Konum tutma' };
export const MODES = ['manual', 'alt_hold', 'hover'];

// --- Üretim: UAV builder fields and the numbers physics/uav.py UavDesign.summary() gives ---------
// [key, label, unit, min, max, step]; rotors is a choice (4 / 6 / 8).
export const UAV_FIELDS = [
  ['rotors', 'Rotor sayısı', '', 4, 8, 2],
  ['arm_m', 'Kol uzunluğu', 'm', 0.15, 1.2, 0.01],
  ['rotor_d_m', 'Pervane çapı', 'm', 0.1, 1.0, 0.01],
  ['motor_max_thrust_n', 'Motor itkisi (her biri)', 'N', 5, 200, 1],
  ['motor_mass_kg', 'Motor + ESC kütlesi (her biri)', 'kg', 0.03, 1.5, 0.01],
  ['frame_mass_kg', 'Gövde kütlesi', 'kg', 0.2, 20, 0.05],
  ['battery_wh', 'Batarya enerjisi', 'Wh', 20, 3000, 1],
  ['battery_mass_kg', 'Batarya kütlesi', 'kg', 0.1, 20, 0.05],
  ['camera_mass_kg', 'Kamera / sensör kütlesi', 'kg', 0, 5, 0.05],
  ['camera_fov_deg', 'Kamera görüş açısı', '°', 20, 120, 1],
  ['rain_limit_mmh', 'Su geçirmezlik (yağmur)', 'mm/sa', 1, 100, 1],
  ['wing_area_m2', 'Kanat alanı (0: yok)', 'm²', 0, 3, 0.05],
  ['wing_mass_kg', 'Kanat kütlesi', 'kg', 0, 5, 0.05],
  ['max_tilt_deg', 'En büyük eğim', '°', 10, 45, 1],
  ['max_speed_mps', 'Konum tutmada en büyük hız', 'm/s', 3, 40, 1],
];
const ETA = 0.62, G0 = 9.80665, RHO0 = 1.225, BUS_W = 26;   // avionics 18 W + camera 8 W
export function uavSummary(design) {
  const d = { ...UAV_DEFAULTS, ...design };
  const n = Math.round(d.rotors);
  const mass = d.frame_mass_kg + d.battery_mass_kg + d.camera_mass_kg + d.wing_mass_kg + n * d.motor_mass_kg;
  const maxThrust = n * d.motor_max_thrust_n, tw = maxThrust / (mass * G0);
  const disk = (Math.PI * d.rotor_d_m ** 2) / 4, f = (mass * G0) / n;
  const hoverW = (n * f ** 1.5) / Math.sqrt(2 * RHO0 * disk) / ETA + BUS_W;
  const minutes = (60 * 0.85 * d.battery_wh) / hoverW;
  // rotors overlapping each other: the arm too short for the propellers
  const gap = 2 * d.arm_m * Math.sin(Math.PI / n) - d.rotor_d_m;
  const warnings = [];
  if (tw < 1.3) warnings.push(`İtki/ağırlık ${tw.toFixed(2)}: en az 1,3 olmalı (kalkamaz ya da rüzgârda tutunamaz)`);
  if (gap < 0) warnings.push(`Pervaneler çakışıyor: kolu uzat ya da pervaneyi küçült (${(-gap * 100).toFixed(0)} cm)`);
  if (minutes < 5) warnings.push(`Havada kalma ${minutes.toFixed(1)} dk: batarya küçük`);
  if (![4, 6, 8].includes(n)) warnings.push('Rotor sayısı 4, 6 ya da 8 olmalı');
  return { mass, maxThrust, tw, hoverThrottle: 1 / tw, hoverW, minutes, warnings, ok: tw >= 1.05 && gap >= 0 && [4, 6, 8].includes(n) };
}
export function cleanUavDesign(d) {
  const out = { name: String((d && d.name) || UAV_DEFAULTS.name).slice(0, 60) };
  for (const [k, , , min, max] of UAV_FIELDS) {
    const v = Number(d && d[k]);
    out[k] = Number.isFinite(v) ? Math.max(min, Math.min(max, v)) : UAV_DEFAULTS[k];
  }
  out.rotors = [4, 6, 8].includes(Math.round(out.rotors)) ? Math.round(out.rotors) : 4;
  return out;
}
