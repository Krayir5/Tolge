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
import { add, sub, scale, dot, cross, normalize, length } from './core/math.js';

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
      `<br>Yörünge: ${mission.orbit.perigeeKm.toLocaleString('tr-TR')} km, eğim ${mission.orbit.inclinationDeg.toLocaleString('tr-TR')}° <small>(gösterim)</small>` +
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

function setView(id, snap = false) {
  const view = cameraViews.find((v) => v.id === id) || cameraViews[0];
  state.viewId = view.id;
  hud.setActive(view.id);
  if (view.mode === 'fly') {
    state.mode = 'orbit'; // force setMode to run its side effects
    setMode('fly');
    const pose = flyViewPose(view);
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
  const distance = view.distanceRadii ? view.distanceRadii * radius : view.distance;
  orbit.setView({ ...view, distance, yawDeg: (view.yawDeg || 0) + sunYawDeg }, node.position, radius * 1.15);
  if (snap) {
    orbit.offset = [0, 0, 0];
    orbit.distance = orbit.targetDistance;
    if (orbit._angleGoal) [orbit.yaw, orbit.pitch] = orbit._angleGoal;
  }
  showOrbitInfo(node);
}

const hud = createHud(hudRoot, {
  views: cameraViews,
  state,
  onView: setView,
  onToggleMode: () => setMode(state.mode === 'fly' ? 'orbit' : 'fly'),
  onMission: () => start.open(),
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
    `<br><small>${fly.locked ? 'Fare yakalandı · Esc bırakır' : 'Tıkla: fareyle 360° bakış'}</small>` +
    `<details${helpOpen ? ' open' : ''}><summary>Kontroller</summary><small>W/S/A/D hareket · R/F yukarı/aşağı · Q/E yuvarlanma · ` +
    `Shift hız · Tekerlek hız çarpanı · C mod · 1–0 görünümler</small></details>` +
    `<br>${qualityNote}`);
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
    orbit.update(dt, follow ? follow.position : [0, 0, 0], follow && follow.cfg.kind === 'vehicle' ? follow.rotation : null);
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
window.mergenVisuals = { bridge, scene, state, setView, setMode, orbit, fly, quality: qualityName, getDesign: () => design, getAnalysis: () => analysis };

boot().catch((err) => {
  console.error(err);
  status.textContent = `Hata: ${err.message}`;
});
