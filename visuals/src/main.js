// Entry point: picks quality, builds the scene, starts the WebGL renderer (or the 2D fallback)
// and switches between the two cameras: orbit (circle a body) and fly (first-person, free flight).

import { bodies } from './config/bodies.js';
import { sceneConfig, qualityPresets, cameraViews } from './config/scene.js';
import { createScene, updateScene } from './scene/scene.js';
import { SimBridge } from './bridge/simBridge.js';
import { createContext } from './render/gl.js';
import { Renderer } from './render/renderer.js';
import { OrbitCamera } from './render/camera.js';
import { FlyCamera } from './render/flyCamera.js';
import { createHud } from './ui/hud.js';
import { createDesignPanel } from './ui/designPanel.js';
import { createStartScreen } from './ui/startScreen.js';
import { defaultMission, siteOf } from './mission/sites.js';
import { presets, defaultPreset } from './design/presets.js';
import { analyzeDesign } from './design/analysis.js';
import { buildRocketMesh } from './design/rocketMesh.js';
import { startFallback2d } from './fallback2d.js';
import { pickTerrain } from './terrain/pick.js';
import { add, sub, scale, dot, cross, normalize, length, quatRotate, quatConjugate, quatMultiply, quatFromAxisAngle, DEG } from './core/math.js';

const params = new URLSearchParams(location.search);

function pickQuality() {
  const q = params.get('quality');
  if (qualityPresets[q]) return q;
  const weak = (navigator.hardwareConcurrency || 4) <= 4 || (navigator.deviceMemory || 8) <= 4;
  return weak ? 'low' : 'medium';
}

const canvas = document.getElementById('view');
const overlay = document.getElementById('loading');
const progress = overlay.querySelector('progress');
const status = overlay.querySelector('[data-status]');
const hudRoot = document.getElementById('hud');

const scene = createScene(bodies);
const bridge = new SimBridge(bodies);
const state = {
  paused: false,
  timeScale: sceneConfig.timeScaleDaysPerSecond,
  showLabels: sceneConfig.showLabels,
  showOrbits: sceneConfig.showOrbits,
  showDust: false,
  mode: 'orbit',
  tDays: Number(params.get('day')) || sceneConfig.startDay,
  viewId: params.get('view') || sceneConfig.initialView,
};

// --- Vehicle design: kept in localStorage, analysed on every edit, drawn as the 'vehicle' node ---
const DESIGN_KEY = 'mergen.design.v1';
function loadDesign() {
  try {
    const d = JSON.parse(localStorage.getItem(DESIGN_KEY));
    if (d && Array.isArray(d.components)) return d;
  } catch { /* corrupt or unavailable storage: fall back to the preset */ }
  return structuredClone(presets[defaultPreset]);
}
let design = loadDesign();
let analysis = analyzeDesign(design);
const vehicleNode = scene.byId.get('vehicle');
const earthCfg = scene.byId.get('earth').cfg;
const unitsPerMetre = earthCfg.radius / (earthCfg.realRadiusKm * 1000);

// Push a valid analysis into the scene: size the node and rebuild the meshes.
function applyDesign() {
  if (!analysis.ok) return; // keep the last valid rocket on screen while inputs are invalid
  const c = vehicleNode.cfg, oldRadius = c.radius;
  c.name = design.name;
  c.meshScale = unitsPerMetre;
  c.radius = (Math.max(analysis.totals.length, analysis.totals.finSpan) / 2) * unitsPerMetre;
  c.realRadiusKm = Math.max(analysis.totals.length, analysis.totals.finSpan) / 2000;
  if (c.ground) c.ground.liftM = analysis.totals.cmX; // stand on its base: CM is cmX above it
  if (renderer) renderer.setVehicle(buildRocketMesh(design, analysis));
  if (state.mode === 'orbit' && orbit.followId === 'vehicle') {
    // Keep the framing when the rocket changes size.
    orbit.minDistance = c.radius * 1.15;
    orbit.targetDistance = Math.max(orbit.targetDistance * (c.radius / oldRadius), orbit.minDistance);
    showOrbitInfo(vehicleNode);
  }
}
// --- Mission (start screen): launch site, environment, target orbit. Kept in localStorage. ---
const MISSION_KEY = 'mergen.mission.v1';
function loadMission() {
  const m = structuredClone(defaultMission);
  try {
    const saved = JSON.parse(localStorage.getItem(MISSION_KEY));
    if (saved && saved.orbit) {
      // Merge over the defaults so fields added later still have values.
      Object.assign(m, saved, {
        environment: { ...m.environment, ...saved.environment },
        customSite: { ...m.customSite, ...saved.customSite },
        orbit: { ...m.orbit, ...saved.orbit },
      });
    }
  } catch { /* corrupt or unavailable storage: defaults */ }
  return m;
}
const mission = loadMission();

// The decorative vehicle orbit follows the mission: circular at the perigee altitude, with the
// target inclination measured from Earth's equator.
function applyMission() {
  const o = vehicleNode.cfg.orbit;
  o.radius = earthCfg.radius * (1 + mission.orbit.perigeeKm / earthCfg.realRadiusKm);
  o.inclinationDeg = mission.orbit.inclinationDeg;
  o.equatorTiltDeg = (earthCfg.spin && earthCfg.spin.tiltDeg) || 0;
}
applyMission();

let designTimer = 0;
function onDesignChange() {
  analysis = analyzeDesign(design);
  panel.renderAnalysis(analysis);
  start.update();
  clearTimeout(designTimer);
  designTimer = setTimeout(() => {
    applyDesign();
    try { localStorage.setItem(DESIGN_KEY, JSON.stringify(design)); } catch { /* storage full/blocked: edits stay in memory */ }
  }, 150);
}
const panel = createDesignPanel(document.getElementById('design'), {
  getDesign: () => design,
  setDesign: (d) => (design = d),
  onChange: onDesignChange,
  presets,
});
panel.renderAnalysis(analysis);

let missionTimer = 0;
const start = createStartScreen(document.getElementById('start'), {
  getMission: () => mission,
  getAnalysis: () => analysis,
  getDesign: () => design,
  onChange: () => {
    clearTimeout(missionTimer);
    missionTimer = setTimeout(() => {
      try { localStorage.setItem(MISSION_KEY, JSON.stringify(mission)); } catch { /* storage blocked: keep in memory */ }
    }, 200);
  },
  onLaunch: () => {
    start.close();
    applyMission();
    setView('vehicle');
  },
  onEditDesign: () => {
    start.close();
    applyMission();
    panel.setCollapsed(false);
  },
});

const qualityName = pickQuality();
const gl = params.get('renderer') === '2d' ? null : createContext(canvas);
const orbit = new OrbitCamera(canvas);
const fly = new FlyCamera(canvas);
// Terrain height under the fly camera (WebGL only; renderer owns the terrain samplers).
fly.groundHeight = (node, dirWorld) => {
  const t = renderer && renderer.terrains.get(node.cfg.id);
  if (!t) return null;
  const d = quatRotate(quatConjugate(node.rotation), dirWorld);
  return t.sample(d[0], d[1], d[2]).heightM;
};
const activeCamera = () => (state.mode === 'fly' ? fly : orbit);
let renderer = null;
let fallbackDraw = null;
const qualityNote = `<small>Kalite: ${qualityName}${gl ? '' : ' · 2D yedek görünüm'}</small>`;

// Switch camera mode, carrying the current viewpoint across so the picture does not jump.
function setMode(mode) {
  if (mode === state.mode) return;
  if (mode === 'fly') {
    fly.setPose(scene, orbit.eye, add(orbit.eye, orbit.forward));
  } else {
    fly.release();
    const anchor = scene.byId.get(fly.anchorId) || scene.nodes[0];
    const d = sub(fly.eye, anchor.position), dist = length(d) || 1;
    orbit.setView({ target: anchor.cfg.id, distance: dist }, anchor.position, (anchor.cfg.radius || 0.05) * 1.15);
    orbit.offset = [0, 0, 0];
    orbit.distance = orbit.targetDistance;
    orbit.yaw = Math.atan2(d[0], d[2]);
    orbit.pitch = Math.asin(Math.max(-0.99, Math.min(0.99, d[1] / dist)));
  }
  state.mode = mode;
  state.showDust = mode === 'fly';
  orbit.enabled = mode === 'orbit';
  fly.enabled = mode === 'fly';
  hud.setMode(mode);
  if (mode === 'orbit') showOrbitInfo(scene.byId.get(orbit.followId));
}

function showOrbitInfo(node) {
  const c = node.cfg;
  if (c.kind === 'vehicle') {
    const t = analysis.ok ? analysis.totals : null;
    hud.setInfo(`<strong>${c.name}</strong>` +
      (t ? `<br>${t.length.toLocaleString('tr-TR', { maximumFractionDigits: 1 })} m · ${(t.totalMass / 1000).toLocaleString('tr-TR', { maximumFractionDigits: 1 })} t` : '') +
      `<br>Üs: ${siteOf(mission).name}` +
      (c.ground
        ? `<br>Yerde: ${Math.round(c.ground.heightM).toLocaleString('tr-TR')} m rakım <small>(B: başka yere bırak)</small>`
        : `<br>Yörünge: ${mission.orbit.perigeeKm.toLocaleString('tr-TR')} km, eğim ${mission.orbit.inclinationDeg.toLocaleString('tr-TR')}° <small>(gösterim)</small>`) +
      `<br><small>Fizik motoru bağlanınca araç simülasyonla hareket edecek.</small>` +
      `<br>${qualityNote}`);
    return;
  }
  hud.setInfo(`<strong>${c.name}</strong>` +
    (c.realRadiusKm ? `<br>Yarıçap: ${c.realRadiusKm.toLocaleString('tr-TR')} km` : '') +
    (c.parent ? `<br>Yörünge: ${scene.byId.get(c.parent).cfg.name}` : '') +
    `<br>${qualityNote}`);
}

// Fly view pose: eye = anchor - f*back + r*side + u*up, looking toward `lookAt` (blended by `aim`).
function flyViewPose(view) {
  const anchor = scene.byId.get(view.anchor), look = scene.byId.get(view.lookAt);
  const f = normalize(sub(look.position, anchor.position));
  let r = normalize(cross(f, [0, 1, 0]));
  const sun = scene.nodes.find((n) => n.cfg.kind === 'star');
  if (view.sideTowardSun && sun && dot(r, sub(sun.position, anchor.position)) < 0) r = scale(r, -1);
  const u = cross(r, f);
  const eye = add(add(add(anchor.position, scale(f, -(view.back || 0))), scale(r, view.side || 0)), scale(u, view.up || 0));
  // aim 0 looks straight at `lookAt`, 1 at the anchor's centre; in between frames both.
  const toLook = normalize(sub(look.position, eye)), toAnchor = normalize(sub(anchor.position, eye));
  const dir = normalize(add(scale(toLook, 1 - (view.aim || 0)), scale(toAnchor, view.aim || 0)));
  const upHint = view.horizonUp ? normalize(sub(eye, anchor.position)) : [0, 1, 0];
  return { eye, lookAt: add(eye, dir), upHint };
}

// Body-frame unit direction for latitude/longitude (same layout as core/geometry.js createSphere).
const latLonDir = (lat, lon) => [Math.cos(lat * DEG) * Math.sin(lon * DEG), Math.sin(lat * DEG), Math.cos(lat * DEG) * Math.cos(lon * DEG)];

// Skip time forward to local mid-morning at a surface direction (body frame) of a spinning body,
// so the ground there is lit: the Sun stands morningDeg of rotation past dawn.
function toLocalMorning(node, dir, morningDeg) {
  const sunNode = scene.nodes.find((n) => n.cfg.kind === 'star');
  if (!sunNode || !node.cfg.spin || !node.cfg.spin.periodDays) return;
  const sb = quatRotate(quatConjugate(node.rotation), sub(sunNode.position, node.position));
  let dTheta = Math.atan2(sb[0], sb[2]) - Math.atan2(dir[0], dir[2]) - morningDeg * DEG;
  dTheta = ((dTheta % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
  state.tDays += (dTheta / (2 * Math.PI)) * node.cfg.spin.periodDays;
  updateScene(scene, state.tDays, bridge.resolve(scene));
}

// Ground view pose above the launch site. The planet is procedural, so the site may fall on sea:
// step outward in rings until hilly land (> 400 m) is found, so the view shows relief.
function groundViewPose(view) {
  const node = scene.byId.get(view.ground), terrain = renderer && renderer.terrains.get(view.ground);
  if (!node || !terrain) return null;
  const site = siteOf(mission);
  let dir = latLonDir(site.lat, site.lon), h = terrain.sample(...dir);
  const hilly = (s) => !s.water && s.heightM > 400;
  search: for (let ring = 1; !hilly(h) && ring <= 40; ring++) {
    for (let k = 0; k < 8 * ring; k++) {
      const a = (2 * Math.PI * k) / (8 * ring);
      const d = latLonDir(site.lat + ring * 0.5 * Math.sin(a), site.lon + ring * 0.5 * Math.cos(a));
      const s = terrain.sample(...d);
      if (hilly(s)) {
        [dir, h] = [d, s];
        break search;
      }
    }
  }
  const sunNode = scene.nodes.find((n) => n.cfg.kind === 'star');
  toLocalMorning(node, dir, view.morningDeg);
  const R = node.cfg.realRadiusKm * 1000, upm = node.cfg.radius / R;
  const upWorld = quatRotate(node.rotation, dir);
  const eye = add(node.position, scale(upWorld, node.cfg.radius + (Math.max(h.heightM, 0) + view.altitudeM) * upm));
  // Look along the horizon with the Sun to the side: relief shows best in cross light.
  const toSun = sunNode ? normalize(sub(sunNode.position, eye)) : [1, 0, 0];
  let fwd = cross(upWorld, toSun);
  fwd = length(fwd) > 1e-6 ? normalize(fwd) : normalize(cross(upWorld, [0, 1, 0]));
  const look = normalize(sub(scale(fwd, Math.cos(view.lookDownDeg * DEG)), scale(upWorld, Math.sin(view.lookDownDeg * DEG))));
  return { eye, lookAt: add(eye, look), upHint: upWorld };
}

function setView(id, snap = false) {
  const view = cameraViews.find((v) => v.id === id) || cameraViews[0];
  state.viewId = view.id;
  hud.setActive(view.id);
  if (view.mode === 'fly') {
    state.mode = 'orbit'; // force setMode to run its side effects
    setMode('fly');
    const pose = view.ground ? groundViewPose(view) : flyViewPose(view);
    if (!pose) return setView('earth', snap); // 2D fallback: no terrain
    fly.setPose(scene, pose.eye, pose.lookAt, pose.upHint);
    return;
  }
  setMode('orbit');
  const node = scene.byId.get(view.target);
  // yawDeg is measured from the target-to-Sun direction, so 0 = fully lit, 90 = half lit.
  const sun = scene.nodes.find((n) => n.cfg.kind === 'star');
  // Vehicle views use the vehicle's own frame (see OrbitCamera.update), so no Sun offset there.
  const toSun = sun && node.cfg.kind !== 'vehicle' ? [sun.position[0] - node.position[0], sun.position[2] - node.position[2]] : [0, 0];
  const sunYawDeg = (Math.atan2(toSun[0], toSun[1]) * 180) / Math.PI;
  const radius = node.cfg.radius || node.cfg.size || 0.05;
  let distance = view.distanceRadii ? view.distanceRadii * radius : view.distance;
  let yawDeg = view.yawDeg, pitchDeg = view.pitchDeg;
  if (node.cfg.ground) {
    // Standing vehicle: morning light, camera on the sunny side, eye near the horizon so the
    // whole rocket and the land behind it are in frame.
    const g = node.cfg.ground, body = scene.byId.get(g.body);
    toLocalMorning(body, g.dir, 50);
    if (sun && node.cameraFrame) {
      const s = quatRotate(quatConjugate(node.cameraFrame), sub(sun.position, node.position));
      // OrbitCamera: dir = (cos p sin yaw, sin p, cos p cos yaw); eye on the Sun's side, 35° off.
      yawDeg = Math.atan2(s[0], s[2]) / DEG + 35;
    }
    pitchDeg = 6;
    distance = 4.2 * radius;
    snap = true; // the time jump moved Earth along its orbit: easing from the old spot would fly through space
  }
  // Terrain bodies: zoom down to the ground (limit follows the terrain, see orbitGround); others stop at 1.15 radii.
  const minDistance = node.cfg.terrain ? radius * (1 + 0.15 / node.cfg.realRadiusKm) : radius * 1.15;
  orbit.floor = node.cfg.kind === 'vehicle' ? 0 : radius;
  orbit.horizonTilt = 0;
  orbit.setView({ ...view, distance, pitchDeg, yawDeg: (yawDeg || 0) + sunYawDeg }, node.position, minDistance);
  if (snap) {
    orbit.offset = [0, 0, 0];
    orbit.distance = orbit.targetDistance;
    if (orbit._angleGoal) [orbit.yaw, orbit.pitch] = orbit._angleGoal;
  }
  showOrbitInfo(node);
}

// --- Drop the vehicle on the ground ("Araç bırak"): choose a vehicle, click a spot on Earth. ---
const GROUND_KEY = 'mergen.ground.v1';
const dropState = { open: false };
const groundCfg = () => vehicleNode.cfg.ground;
try {
  const g = JSON.parse(localStorage.getItem(GROUND_KEY));
  if (g && Array.isArray(g.dir)) vehicleNode.cfg.ground = { body: 'earth', dir: g.dir, heightM: g.heightM || 0, liftM: analysis.totals.cmX };
} catch { /* no saved spot */ }

function saveGround() {
  const g = groundCfg();
  try {
    if (g) localStorage.setItem(GROUND_KEY, JSON.stringify({ dir: g.dir, heightM: g.heightM }));
    else localStorage.removeItem(GROUND_KEY);
  } catch { /* storage blocked: placement stays for this visit */ }
}

function setDropOpen(open) {
  dropState.open = open;
  document.body.classList.toggle('dropping', open);
  hud.setDrop({
    open, grounded: Boolean(groundCfg()),
    hint: renderer ? 'Yeryüzünde bir yere tıkla · Esc kapatır' : 'Yere bırakma WebGL gerektirir',
  });
}

// World ray through a canvas pixel, from the active camera (same fov/aspect as the renderer).
function screenRay(cam, x, y) {
  const r = canvas.getBoundingClientRect();
  const t = Math.tan((sceneConfig.fovDeg * DEG) / 2), aspect = r.width / r.height;
  const nx = ((x - r.left) / r.width) * 2 - 1, ny = 1 - ((y - r.top) / r.height) * 2;
  const right = normalize(cross(cam.forward, cam.up)), up = cross(right, cam.forward);
  return normalize(add(cam.forward, add(scale(right, nx * t * aspect), scale(up, ny * t))));
}

function dropAt(x, y) {
  const earth = scene.byId.get('earth'), terrain = renderer && renderer.terrains.get('earth');
  if (!terrain) return;
  const c = earth.cfg, Rm = c.realRadiusKm * 1000, upm = c.radius / Rm;
  const cam = activeCamera(), inv = quatConjugate(earth.rotation);
  const eye = scale(quatRotate(inv, sub(cam.eye, earth.position)), 1 / upm);
  const hit = pickTerrain(terrain, eye, quatRotate(inv, screenRay(cam, x, y)), Rm);
  if (!hit) return hud.setDrop({ open: true, grounded: Boolean(groundCfg()), hint: 'Dünya yüzeyine tıkla (gökyüzü değil)' });
  if (hit.water) return hud.setDrop({ open: true, grounded: Boolean(groundCfg()), hint: 'Orası deniz: karada bir yer seç' });
  vehicleNode.cfg.ground = { body: 'earth', dir: hit.dir, heightM: hit.heightM, liftM: analysis.totals.cmX };
  saveGround();
  // The drop point becomes the mission's launch site (custom site on the start screen).
  const lat = Math.asin(hit.dir[1]) / DEG, lon = Math.atan2(hit.dir[0], hit.dir[2]) / DEG;
  mission.siteId = 'custom';
  mission.customSite = { ...mission.customSite, name: 'Bırakılan nokta', lat: Math.round(lat * 1000) / 1000, lon: Math.round(lon * 1000) / 1000, elevationM: Math.round(hit.heightM) };
  try { localStorage.setItem(MISSION_KEY, JSON.stringify(mission)); } catch { /* storage blocked */ }
  start.update();
  setDropOpen(false);
  setView('vehicle');
}

// A click (not a drag) on the canvas drops the vehicle while the bar is open.
let downAt = null;
canvas.addEventListener('pointerdown', (e) => (downAt = [e.clientX, e.clientY]));
canvas.addEventListener('pointerup', (e) => {
  if (dropState.open && downAt && Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) < 5) dropAt(e.clientX, e.clientY);
  downAt = null;
});

const hud = createHud(hudRoot, {
  views: cameraViews,
  state,
  onView: setView,
  onToggleMode: () => setMode(state.mode === 'fly' ? 'orbit' : 'fly'),
  onMission: () => start.open(),
  drop: {
    vehicles: [{ value: 'current', label: 'Mevcut tasarım' }, ...Object.entries(presets).map(([k, p]) => ({ value: k, label: p.name }))],
    onToggle: setDropOpen,
    onVehicle: (value) => {
      if (value === 'current') return;
      design = structuredClone(presets[value]);
      panel.renderComponents();
      onDesignChange();
    },
    onToOrbit: () => {
      delete vehicleNode.cfg.ground;
      saveGround();
      setDropOpen(false);
      setView('vehicle');
    },
  },
});

function resize() {
  const ratio = Math.min(window.devicePixelRatio || 1, sceneConfig.maxPixelRatio);
  if (renderer) renderer.resize(canvas.clientWidth, canvas.clientHeight, ratio);
}
window.addEventListener('resize', resize);

let infoTimer = 0;
let helpOpen = false; // remember the <details> state across info refreshes
hudRoot.addEventListener('toggle', (e) => (helpOpen = e.target.open), true);
function updateFlyInfo(dt) {
  infoTimer -= dt;
  if (infoTimer > 0) return;
  infoTimer = 0.25;
  const anchor = scene.byId.get(fly.anchorId);
  const kmPerUnit = anchor && anchor.cfg.realRadiusKm ? anchor.cfg.realRadiusKm / anchor.cfg.radius : null;
  const km = (u) => (kmPerUnit ? `${Math.round(u * kmPerUnit).toLocaleString('tr-TR')} km` : `${u.toFixed(2)} br`);
  const kms = kmPerUnit ? `${(length(fly.velocity) * kmPerUnit).toLocaleString('tr-TR', { maximumFractionDigits: 1 })} km/s` : '';
  hud.setInfo(`<strong>Serbest uçuş</strong>` +
    (anchor ? `<br>En yakın: ${anchor.cfg.name}<br>İrtifa: ${km(Math.max(fly.surfaceDistance, 0))}` : '') +
    `<br>Hız: ${kms} <small>(×${fly.speedMul.toFixed(2)})</small>` +
    '<br><small>Sürükle: bakış</small>' +
    `<details${helpOpen ? ' open' : ''}><summary>Kontroller</summary><small>W/S/A/D hareket · R/F yukarı/aşağı · Q/E yuvarlanma · ` +
    `Shift hız · Tekerlek hız çarpanı · C mod · 1–0 görünümler</small></details>` +
    `<br>${qualityNote}`);
}

// Orbit camera over a terrain body: stay 150 m above the ground under the eye, and turn the
// view toward the horizon below ~150 km so the descent ends looking across the land.
let lastSpin = null; // { id, rotation } of the followed body on the previous frame
function orbitGround(node) {
  const c = node.cfg;
  const prev = lastSpin && lastSpin.id === c.id ? lastSpin.rotation : null;
  lastSpin = { id: c.id, rotation: node.rotation };
  if (!c.terrain || !c.realRadiusKm) return;
  const Rm = c.realRadiusKm * 1000;
  // Ride along with the planet's spin when low (fully below 500 km, none above 3000 km), so the
  // ground stays put under the camera instead of sliding past at the spin speed.
  const alt0 = (orbit.distance / c.radius - 1) * c.realRadiusKm;
  const ride = Math.min(Math.max((3000 - alt0) / 2500, 0), 1);
  if (prev && ride > 0) {
    let dq = quatMultiply(node.rotation, quatConjugate(prev));
    if (dq[3] < 0) dq = dq.map((v) => -v); // same rotation, shortest way round
    const angle = 2 * Math.acos(Math.min(1, dq[3]));
    const sinH = Math.hypot(dq[0], dq[1], dq[2]);
    if (sinH > 1e-12) {
      const step = quatFromAxisAngle([dq[0] / sinH, dq[1] / sinH, dq[2] / sinH], angle * ride);
      const cp = Math.cos(orbit.pitch);
      const dir = quatRotate(step, [cp * Math.sin(orbit.yaw), Math.sin(orbit.pitch), cp * Math.cos(orbit.yaw)]);
      orbit.pitch = Math.min(Math.max(Math.asin(Math.max(-1, Math.min(1, dir[1]))), -89 * DEG), 89 * DEG);
      orbit.yaw = Math.atan2(dir[0], dir[2]);
    }
  }
  const toEye = sub(orbit.eye, node.position), d = length(toEye);
  const h = fly.groundHeight(node, scale(toEye, 1 / d)) || 0;
  orbit.minDistance = c.radius * (1 + (Math.max(h, 0) + 150) / Rm);
  if (orbit.targetDistance < orbit.minDistance) orbit.targetDistance = orbit.minDistance;
  const altKm = (orbit.distance / c.radius - 1) * c.realRadiusKm;
  const t = Math.min(Math.max((150 - altKm) / (150 - 2), 0), 1);
  orbit.horizonTilt = t * t * (3 - 2 * t);
}

let last = performance.now();
function frame(now) {
  const dt = Math.min((now - last) / 1000, 0.1);
  last = now;
  if (!state.paused) state.tDays += dt * state.timeScale;
  updateScene(scene, state.tDays, bridge.resolve(scene));
  const cam = activeCamera();
  if (cam === fly) {
    fly.update(dt, scene);
    updateFlyInfo(dt);
  } else {
    const follow = scene.byId.get(orbit.followId);
    if (follow) orbitGround(follow);
    if (follow && follow.cfg.ground) {
      // Standing vehicle: keep the chase camera above the ground (CM is liftM up).
      const dM = orbit.distance / (follow.cfg.meshScale || unitsPerMetre);
      orbit.pitch = Math.max(orbit.pitch, Math.asin(Math.max(-1, Math.min(1, (3 - follow.cfg.ground.liftM) / dM))));
    }
    // Vehicles: yaw/pitch in their frame; a standing one uses its up-is-+y camera frame.
    const frame = follow && follow.cfg.kind === 'vehicle' ? follow.cameraFrame || follow.rotation : null;
    orbit.update(dt, follow ? follow.position : [0, 0, 0], frame);
  }
  if (!cam.eye.every(Number.isFinite) || !cam.forward.every(Number.isFinite)) {
    // Guard from CLAUDE.md: stop on NaN instead of drawing garbage, and log the last state.
    console.error('NaN in camera state, rendering stopped', { tDays: state.tDays, mode: state.mode, cam });
    return;
  }
  if (renderer) {
    renderer.render(scene, cam, state.tDays, state);
    const hideId = cam === orbit ? orbit.followId : null;
    hud.updateLabels(scene.nodes.map((n) => ({ id: n.cfg.id, name: n.cfg.name, screen: n.cfg.id === hideId ? null : renderer.project(n.position) })));
  } else fallbackDraw();
  requestAnimationFrame(frame);
}

async function boot() {
  updateScene(scene, state.tDays);
  if (gl) {
    renderer = new Renderer(gl, sceneConfig, qualityPresets[qualityName]);
    resize();
    await renderer.load(scene, (label, f) => {
      progress.value = f;
      status.textContent = label ? `Doku hazırlanıyor: ${label}` : 'Hazır';
    });
    applyDesign();
  } else {
    fallbackDraw = startFallback2d(canvas, scene, () => ({
      focusId: state.mode === 'fly' ? fly.anchorId : orbit.followId,
      zoom: activeCamera().scaleHint * 2,
    }));
  }
  setView(state.viewId, true);
  overlay.hidden = true;
  if (params.get('start') !== '0') start.open(); // ?start=0 skips the start screen
  requestAnimationFrame(frame);
}

// Public hooks for other code on the page (simulation bridge, tests, console).
window.mergenVisuals = { bridge, scene, state, setView, setMode, orbit, fly, quality: qualityName, getRenderer: () => renderer, getDesign: () => design, getAnalysis: () => analysis };

boot().catch((err) => {
  console.error(err);
  status.textContent = `Hata: ${err.message}`;
});
