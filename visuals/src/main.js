// Entry point: picks quality, builds the scene, starts the WebGL renderer (or the 2D fallback)
// and switches between the two cameras: orbit (circle a body) and fly (first-person, free flight).

import { bodies } from './config/bodies.js';
import { sceneConfig, qualityPresets, cameraViews } from './config/scene.js';
import { createScene, updateScene, addNode, removeNode } from './scene/scene.js';
import { PLACEMENTS_KEY, placementTypes, newPlacement, setField, sanitizePlacements, windAt, windToWeather } from './scene/placements.js';
import { SimBridge } from './bridge/simBridge.js';
import { createFlightLink } from './bridge/flightLink.js';
import { createContext } from './render/gl.js';
import { Renderer } from './render/renderer.js';
import { OrbitCamera } from './render/camera.js';
import { FlyCamera } from './render/flyCamera.js';
import { createHud } from './ui/hud.js';
import { createDesignPanel } from './ui/designPanel.js';
import { createStartScreen } from './ui/startScreen.js';
import { createPlacePanel } from './ui/placePanel.js';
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
  if (place.open) placePanel.render(); // the designed rocket's name is listed there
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
  if (c.kind === 'wind') {
    const w = c.wind;
    hud.setInfo(`<strong>Rüzgâr</strong>` +
      `<br>${w.speedMs.toLocaleString('tr-TR')} m/s, ${w.fromDeg}° yönünden <small>(0 kuzey, 90 doğu)</small>` +
      `<br>Dikey açı ${w.elevationDeg}° · hamle +${w.gustMs.toLocaleString('tr-TR')} m/s` +
      `<br>Etki: ${w.radiusM.toLocaleString('tr-TR')} m yarıçap, ${w.topM.toLocaleString('tr-TR')} m yükseklik` +
      '<br><small>B: düzenle, sürükleyerek taşı</small>' +
      '<br><small>Fizik motoru bağlanınca araçlar bu rüzgârı hissedecek.</small>');
    return;
  }
  if (c.kind === 'vehicle') {
    const an = c.analysis || analysis, main = !c.analysis;
    const t = an.ok ? an.totals : null;
    const g = c.ground;
    hud.setInfo(`<strong>${c.name}</strong>` +
      (t ? `<br>${t.length.toLocaleString('tr-TR', { maximumFractionDigits: 1 })} m · ${(t.totalMass / 1000).toLocaleString('tr-TR', { maximumFractionDigits: 1 })} t` : '') +
      (main ? `<br>Üs: ${siteOf(mission).name}` : '') +
      (g
        ? `<br>Yerde: ${Math.round(g.heightM).toLocaleString('tr-TR')} m rakım` +
          (g.tiltDeg ? ` · eğim ${g.tiltDeg}°, yön ${g.headingDeg}°` : '') + ' <small>(B: yerleştir)</small>'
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

// targetId (optional): follow another node with this view's settings (placed vehicles, winds).
function setView(id, snap = false, targetId = null) {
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
  const node = scene.byId.get(targetId || view.target) || scene.byId.get(view.target);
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
    // Night or dusk there: skip ahead to morning (daylight is left alone).
    const upW = quatRotate(body.rotation, g.dir);
    if (!sun || dot(upW, normalize(sub(sun.position, body.position))) < 0.2) toLocalMorning(body, g.dir, 50);
    if (sun && node.cameraFrame) {
      const s = quatRotate(quatConjugate(node.cameraFrame), sub(sun.position, node.position));
      // OrbitCamera: dir = (cos p sin yaw, sin p, cos p cos yaw); eye on the Sun's side, 35° off.
      yawDeg = Math.atan2(s[0], s[2]) / DEG + 35;
    }
    pitchDeg = node.cfg.wind ? 24 : 6; // a wind area is seen best from a little above
    distance = (node.cfg.wind ? 2.4 : 4.2) * radius;
    snap = true; // the time jump moved Earth along its orbit: easing from the old spot would fly through space
  }
  // Terrain bodies: zoom down to the ground (limit follows the terrain, see orbitGround); others stop at 1.15 radii.
  const minDistance = node.cfg.terrain ? radius * (1 + 0.15 / node.cfg.realRadiusKm) : radius * 1.15;
  orbit.floor = node.cfg.kind === 'vehicle' || node.cfg.ground ? 0 : radius;
  orbit.horizonTilt = 0;
  orbit.setView({ ...view, target: node.cfg.id, distance, pitchDeg, yawDeg: (yawDeg || 0) + sunYawDeg }, node.position, minDistance);
  if (snap) {
    orbit.offset = [0, 0, 0];
    orbit.distance = orbit.targetDistance;
    if (orbit._angleGoal) [orbit.yaw, orbit.pitch] = orbit._angleGoal;
  }
  showOrbitInfo(node);
}

// --- Placement ("Yerleştir"): vehicles and components (wind...) put on Earth by hand. ---
// Every placement stands on the ground as a scene node (scene.js groundPose). The designed
// rocket ('current') is the existing vehicle node and exists once; presets become extra vehicle
// nodes with their own meshes; winds become 'wind' nodes that the renderer draws as streaks.
// Data and field specs: scene/placements.js. Panel: ui/placePanel.js.
const LEGACY_GROUND_KEY = 'mergen.ground.v1'; // the single dropped vehicle of earlier versions
let placements = [];
try {
  placements = sanitizePlacements(JSON.parse(localStorage.getItem(PLACEMENTS_KEY)));
  const old = !placements.length && JSON.parse(localStorage.getItem(LEGACY_GROUND_KEY));
  if (old && Array.isArray(old.dir)) placements = [newPlacement('vehicle', old, { vehicle: 'current' })];
} catch { /* corrupt or unavailable storage: start empty */ }
// armed: null, { add: 'vehicle:<key>' | '<type>' } (next ground click adds) or { move: id }.
const place = { open: false, selectedId: null, armed: null };
// Physics flight of one placement (see "Physics flight" below). pose: { enuM, nose, side }.
const flight = {
  config: null, designs: [], weathers: [], design: 'sounding_rocket', weather: 'scene', // choices (server lists)
  placementId: null, pose: null, last: null, events: [], status: '', report: '', landed: '', // the run
};
const placedIds = new Set(); // scene nodes created for placements
const presetAnalyses = new Map();
const presetAnalysis = (key) => {
  if (!presetAnalyses.has(key)) presetAnalyses.set(key, analyzeDesign(presets[key]));
  return presetAnalyses.get(key);
};
const isCurrent = (p) => p.type === 'vehicle' && p.vehicle === 'current';
const nodeIdOf = (p) => (isCurrent(p) ? 'vehicle' : p.id);
const liftOf = (an) => (an && an.ok ? an.totals.cmX : 0);
const groundOf = (p, liftM) => ({
  body: 'earth', dir: p.dir, heightM: p.heightM, liftM,
  headingDeg: p.headingDeg || 0, tiltDeg: p.tiltDeg || 0, raiseM: p.raiseM || 0,
  flight: flight.placementId === p.id ? flight.pose : null,
});
const trNum = (v, d = 1) => v.toLocaleString('tr-TR', { maximumFractionDigits: d });

function describe(p) {
  const lat = Math.asin(p.dir[1]) / DEG, lon = Math.atan2(p.dir[0], p.dir[2]) / DEG;
  const where = `${trNum(lat, 3)}°, ${trNum(lon, 3)}° · ${Math.round(p.heightM).toLocaleString('tr-TR')} m rakım`;
  if (p.type === 'wind') return { name: `Rüzgâr · ${trNum(p.speedMs)} m/s, ${Math.round(p.fromDeg)}°`, where };
  if (p.type === 'vehicle') {
    return { name: isCurrent(p) ? `${design.name} (tasarım)` : (presets[p.vehicle] ? presets[p.vehicle].name : p.vehicle), where };
  }
  return { name: placementTypes[p.type].label, where };
}

// Placements -> scene nodes (create, update, remove), then tell the renderer what is selected.
function syncPlacements() {
  const live = new Set();
  let current = null;
  for (const p of placements) {
    if (isCurrent(p)) {
      current = p;
      continue;
    }
    live.add(p.id);
    let node = scene.byId.get(p.id);
    if (!node) {
      node = addNode(scene, { id: p.id, name: '', kind: p.type, placed: true });
      placedIds.add(p.id);
    }
    const c = node.cfg;
    c.name = describe(p).name;
    if (p.type === 'vehicle') {
      const an = presetAnalysis(p.vehicle);
      const size = an.ok ? Math.max(an.totals.length, an.totals.finSpan) / 2 : 5;
      Object.assign(c, { meshKey: p.vehicle, analysis: an, meshScale: unitsPerMetre, radius: size * unitsPerMetre, realRadiusKm: size / 1000 });
      c.ground = groundOf(p, liftOf(an));
      if (renderer && an.ok && !renderer.hasVehicle(p.vehicle)) renderer.setVehicle(buildRocketMesh(presets[p.vehicle], an), p.vehicle);
    } else {
      const r = p.radiusM || 50;
      Object.assign(c, { wind: p.type === 'wind' ? p : undefined, radius: r * unitsPerMetre, realRadiusKm: r / 1000 });
      c.ground = groundOf(p, 0);
    }
  }
  for (const id of [...placedIds]) {
    if (live.has(id)) continue;
    removeNode(scene, id);
    placedIds.delete(id);
  }
  if (current) vehicleNode.cfg.ground = groundOf(current, liftOf(analysis.ok ? analysis : null) || (vehicleNode.cfg.ground ? vehicleNode.cfg.ground.liftM : 0));
  else delete vehicleNode.cfg.ground;
  const sel = placements.find((p) => p.id === place.selectedId);
  if (renderer) renderer.selectedId = place.open && sel ? nodeIdOf(sel) : null;
}
syncPlacements();

function savePlacements() {
  try {
    localStorage.setItem(PLACEMENTS_KEY, JSON.stringify(placements));
    localStorage.removeItem(LEGACY_GROUND_KEY);
  } catch { /* storage blocked: placements stay for this visit */ }
}

// The designed rocket's spot is the mission's launch site (custom site on the start screen).
function setLaunchSite(p) {
  const lat = Math.asin(p.dir[1]) / DEG, lon = Math.atan2(p.dir[0], p.dir[2]) / DEG;
  mission.siteId = 'custom';
  mission.customSite = { ...mission.customSite, name: 'Bırakılan nokta', lat: Math.round(lat * 1000) / 1000, lon: Math.round(lon * 1000) / 1000, elevationM: Math.round(p.heightM) };
  try { localStorage.setItem(MISSION_KEY, JSON.stringify(mission)); } catch { /* storage blocked */ }
  start.update();
}

// After any change: sync nodes, save, redraw the panel, refresh the info box if it shows one of them.
function commit() {
  syncPlacements();
  savePlacements();
  placePanel.render();
  const follow = state.mode === 'orbit' && scene.byId.get(orbit.followId);
  if (follow) showOrbitInfo(follow);
}

function setPlaceOpen(open) {
  place.open = open;
  hud.setPlaceOpen(open);
  document.body.classList.toggle('place-open', open);
  if (!open) arm(null);
  placePanel.setHint(renderer ? 'Türü seç, "Yere koy", sonra Dünya\'da bir yere tıkla. Nesneleri sürükleyerek taşı.' : 'Yerleştirme WebGL gerektirir');
  syncPlacements();
  placePanel.render();
}

function arm(value, moveId = null) {
  place.armed = value ? { add: value } : moveId ? { move: moveId } : null;
  placePanel.setArmed(value);
  document.body.classList.toggle('placing', Boolean(place.armed));
  if (value) placePanel.setHint('Koymak için Dünya\'da bir yere tıkla');
  if (moveId) placePanel.setHint('Yeni yeri için Dünya\'da bir yere tıkla');
}

function select(id) {
  place.selectedId = id;
  syncPlacements();
  placePanel.render();
}

// World ray through a canvas pixel, from the active camera (same fov/aspect as the renderer).
function screenRay(cam, x, y) {
  const r = canvas.getBoundingClientRect();
  const t = Math.tan((sceneConfig.fovDeg * DEG) / 2), aspect = r.width / r.height;
  const nx = ((x - r.left) / r.width) * 2 - 1, ny = 1 - ((y - r.top) / r.height) * 2;
  const right = normalize(cross(cam.forward, cam.up)), up = cross(right, cam.forward);
  return normalize(add(cam.forward, add(scale(right, nx * t * aspect), scale(up, ny * t))));
}

// Ground point under a pixel: { dir (Earth body frame), heightM, water } or null (sky).
function pickGround(x, y) {
  const earth = scene.byId.get('earth'), terrain = renderer && renderer.terrains.get('earth');
  if (!terrain) return null;
  const Rm = earth.cfg.realRadiusKm * 1000;
  const cam = activeCamera(), inv = quatConjugate(earth.rotation);
  const eye = scale(quatRotate(inv, sub(cam.eye, earth.position)), 1 / unitsPerMetre);
  return pickTerrain(terrain, eye, quatRotate(inv, screenRay(cam, x, y)), Rm);
}

// Placement drawn within 24 px of a pixel, or null. Vehicles: distance to the body axis on
// screen (base to nose); components: to their ground point.
function placedAt(x, y) {
  if (!renderer) return null;
  const r = canvas.getBoundingClientRect();
  const px = x - r.left, py = y - r.top;
  let best = null, bestD = 24;
  for (const p of placements) {
    const node = scene.byId.get(nodeIdOf(p));
    if (!node || !node.cfg.ground) continue;
    let a = renderer.project(node.position), b = a;
    if (p.type === 'vehicle') {
      const nose = quatRotate(node.rotation, [1, 0, 0]), lift = node.cfg.ground.liftM;
      const len = (node.cfg.radius / unitsPerMetre) * 2; // radius is half the length (or fin span)
      a = renderer.project(add(node.position, scale(nose, -lift * unitsPerMetre)));
      b = renderer.project(add(node.position, scale(nose, (len - lift) * unitsPerMetre)));
      if (!a || !b) a = b = renderer.project(node.position);
    }
    if (!a) continue;
    // Point-to-segment distance in screen pixels.
    const vx = b[0] - a[0], vy = b[1] - a[1], l2 = vx * vx + vy * vy;
    const t = l2 > 0 ? Math.min(Math.max(((px - a[0]) * vx + (py - a[1]) * vy) / l2, 0), 1) : 0;
    const d = Math.hypot(px - a[0] - t * vx, py - a[1] - t * vy);
    if (d < bestD) [best, bestD] = [p, d];
  }
  return best;
}

// Move a placement to a picked ground point. Vehicles stay off the sea. false = refused.
function moveTo(p, hit) {
  if (p.type === 'vehicle' && hit.water) return false;
  if (flight.placementId === p.id) resetFlight(); // moved off its pad: back to standing
  p.dir = hit.dir;
  p.heightM = hit.heightM;
  return true;
}

function focusPlacement(id) {
  const p = placements.find((q) => q.id === id);
  if (p) setView('vehicle', false, nodeIdOf(p));
}

function addAt(value, hit) {
  const [type, key] = value.split(':');
  if (type === 'vehicle' && hit.water) return placePanel.setHint('Orası deniz: araç için karada bir yer seç');
  // The designed rocket exists once: adding it again moves it.
  let p = type === 'vehicle' && key === 'current' ? placements.find(isCurrent) : null;
  if (p) moveTo(p, hit);
  else {
    p = newPlacement(type, hit, type === 'vehicle' ? { vehicle: key } : {});
    placements.push(p);
  }
  if (isCurrent(p)) setLaunchSite(p);
  place.selectedId = p.id;
  arm(null);
  commit();
  placePanel.setHint(`${describe(p).name} yerleştirildi. Ayarları aşağıda; sürükleyerek taşıyabilirsin.`);
  // Placed from far away (orbit): bring the camera down to it so the result is visible.
  const node = scene.byId.get(nodeIdOf(p));
  if (node && length(sub(activeCamera().eye, node.position)) > 30000 * unitsPerMetre) focusPlacement(p.id);
}

function onGroundClick(x, y) {
  if (!place.armed) {
    const p = placedAt(x, y);
    return p ? select(p.id) : placePanel.setHint('Bir nesneye tıklayıp seç ya da "Yere koy" ile yenisini ekle');
  }
  const hit = pickGround(x, y);
  if (!hit) return placePanel.setHint('Dünya yüzeyine tıkla (gökyüzü değil)');
  if (place.armed.add) return addAt(place.armed.add, hit);
  const p = placements.find((q) => q.id === place.armed.move);
  if (p && !moveTo(p, hit)) return placePanel.setHint('Orası deniz: araç için karada bir yer seç');
  if (p && isCurrent(p)) setLaunchSite(p);
  arm(null);
  commit();
}

// A click (not a drag) on the canvas places, moves or selects while the panel is open.
let downAt = null;
canvas.addEventListener('pointerdown', (e) => (downAt = [e.clientX, e.clientY]));
canvas.addEventListener('pointerup', (e) => {
  if (place.open && downAt && Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) < 5) onGroundClick(e.clientX, e.clientY);
  downAt = null;
});

// Drag a placed object along the ground. Capture phase on window: runs before the cameras'
// canvas listeners, and stopping it there keeps the camera still while dragging.
let drag = null;
window.addEventListener('pointerdown', (e) => {
  if (!place.open || place.armed || e.target !== canvas || e.button !== 0) return;
  const p = placedAt(e.clientX, e.clientY);
  if (!p) return;
  e.stopPropagation();
  // The orbit camera holds still while its own target is dragged (else the ground under the
  // cursor runs away with it) and moves to the new spot on release.
  const followed = state.mode === 'orbit' && orbit.followId === nodeIdOf(p) && scene.byId.get(orbit.followId);
  drag = { p, moved: false, anchor: followed ? followed.position : null, local: null };
  document.body.classList.add('dragging');
  select(p.id);
}, true);
window.addEventListener('pointermove', (e) => {
  if (!drag) return;
  const hit = pickGround(e.clientX, e.clientY);
  if (hit && moveTo(drag.p, hit)) {
    drag.moved = true;
    syncPlacements();
  }
}, true);
window.addEventListener('pointerup', () => {
  if (!drag) return;
  if (drag.moved) {
    if (isCurrent(drag.p)) setLaunchSite(drag.p);
    commit();
  }
  drag = null;
  document.body.classList.remove('dragging');
}, true);

const hud = createHud(hudRoot, {
  views: cameraViews,
  state,
  onView: setView,
  onToggleMode: () => setMode(state.mode === 'fly' ? 'orbit' : 'fly'),
  onMission: () => start.open(),
  place: { onToggle: setPlaceOpen },
});

const placePanel = createPlacePanel(hud.placeRoot, {
  addOptions: [
    { value: 'vehicle:current', label: 'Araç · mevcut tasarım' },
    ...Object.entries(presets).map(([k, p]) => ({ value: `vehicle:${k}`, label: `Araç · ${p.name}` })),
    ...Object.entries(placementTypes).filter(([k]) => k !== 'vehicle').map(([k, t]) => ({ value: k, label: t.label })),
  ],
  getList: () => placements,
  getSelected: () => place.selectedId,
  describe,
  onArm: (value) => arm(value),
  onSelect: select,
  onField: (id, key, value) => {
    const p = placements.find((q) => q.id === id);
    if (!p) return;
    setField(p, key, value);
    syncPlacements();
    clearTimeout(placeSaveTimer);
    placeSaveTimer = setTimeout(commit, 250); // save and refresh once the slider settles
  },
  onMove: (id) => arm(null, id),
  onFocus: focusPlacement,
  onRemove: (id) => {
    const p = placements.find((q) => q.id === id);
    if (!p) return;
    placements = placements.filter((q) => q !== p);
    if (place.selectedId === id) place.selectedId = null;
    if (flight.placementId === id) resetFlight();
    commit();
    // The camera was following it: back to the designed vehicle (in orbit if it left the ground).
    if (state.mode === 'orbit' && orbit.followId === nodeIdOf(p)) setView('vehicle');
    placePanel.setHint(`${describe(p).name} kaldırıldı`);
  },
  onClose: () => setPlaceOpen(false),
  extra: flightHtml,
  onExtra: onFlight,
});
let placeSaveTimer = 0;
placePanel.render();

// --- Physics flight: the engine in physics/ flies a placed vehicle (visuals/server.py). ---
// The server runs ui/server.py's scenario: a physics design (designs/presets, chosen here),
// launched from the placement's latitude, in a weather: the winds placed over the pad
// (placements.js windToWeather) or one of the engine's weather files. Each streamed frame sets
// the node's pose relative to its pad (scene.js groundPose, ground.flight).
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const IMPACT_NAMES = { 'bird strike': 'Kuş çarpması', 'debris grazing': 'Enkaz sıyırması' };
const SEVERITY = { ok: 'iyi', injury: 'yaralanma', fatal: 'ölümcül' };
const ON_SCREEN_S = 90; // a flight plays at least 2x real time and in at most ~90 s
const trn = (v, d) => (Number.isFinite(v) ? trNum(v, d) : '–');

const flightLink = createFlightLink({
  frame(f) {
    if (!flight.placementId || flight.landed) return; // reset or down: later frames are dropped
    if (f.t > 1 && f.enu[2] <= 0) {
      // Designs without recovery have no ground contact in physics/ (they fly on below the
      // surface): stop at touchdown. Crewed designs stop there themselves (touchdown event).
      f.enu[2] = 0;
      f.alt = 0;
      const td = flight.events.find((e) => e.kind === 'proximity' && e.event === 'touchdown'); // logged before this frame
      flight.landed = td ? `Yere indi (${trNum(f.t, 1)} s, ${trNum(td.speed, 1)} m/s)` : `Yere düştü (${trNum(f.t, 1)} s)`;
      if (!td) flightLink.stop();
    }
    flight.last = f;
    flight.pose = { enuM: f.enu, nose: f.axes_enu[0], side: f.axes_enu[1] };
    const p = placements.find((q) => q.id === flight.placementId);
    const node = p && scene.byId.get(nodeIdOf(p));
    if (node && node.cfg.ground) node.cfg.ground.flight = flight.pose;
    if (flight.status === 'Fizik motoru hesaplıyor…') flight.status = 'Uçuyor';
    refreshTelemetry();
  },
  event(e) {
    flight.events.push(e);
    refreshTelemetry();
  },
  done(d) {
    flight.status = `${flight.landed || (d.stopped ? 'Durduruldu' : 'Uçuş bitti')}, teşhis hesaplanıyor…`;
    refreshTelemetry();
  },
  report(r) {
    flight.report = r.text || '';
    flight.status = `${flight.landed || 'Uçuş bitti'}${r.anomaly ? ': sapma bulundu' : ''}`;
  },
  error(e) {
    flight.status = `Hata: ${e.reason}`;
  },
  end: () => placePanel.renderExtra(),
});
Promise.all([flightLink.config(), flightLink.designs(), flightLink.weathers()]).then(([c, designs, weathers]) => {
  Object.assign(flight, { config: c, designs, weathers });
  if (designs.length && !designs.some((d) => d.name === flight.design)) flight.design = designs[0].name;
  placePanel.render();
});

function eventText(e) {
  switch (e.kind) {
    case 'impact': return `${IMPACT_NAMES[e.label] || e.label} (${e.part})${e.fractured ? ', kırıldı' : ''}`;
    case 'detach': return `Parça koptu (${e.part})`;
    case 'aero_overload': return `Aerodinamik aşırı yük, ${e.part} koptu`;
    case 'rail_exit': return `Rampadan çıkış: ${trn(e.speed, 1)} m/s, rüzgâr ${trn(e.wind_mps, 1)} m/s, hücum ${trn(e.aoa_deg, 1)}°`;
    case 'crew': return `Yolcu ${e.passenger}: ${SEVERITY[e.severity] || e.severity} (${e.cause})`;
    case 'recovery': return `Paraşüt açıldı: ${e.stage}, ${trn(e.alt / 1000, 2)} km`;
    case 'icing': return `Buzlanma: ${trn(e.ice_kg, 2)} kg buz`;
    case 'proximity':
      if (e.event === 'touchdown') return `Yere indi: ${trn(e.speed, 1)} m/s (${e.outcome})`;
      return e.event === 'collision' ? `Çarpışma: ${e.hazard}` : `Yakın geçiş: ${e.hazard}, ${trn(e.distance, 0)} m`;
    default: return e.label || e.kind;
  }
}

function telemetryHtml() {
  const f = flight.last;
  const lines = flight.status ? [esc(flight.status)] : [];
  if (f) {
    lines.push(`t ${trn(f.t, 1)} s · irtifa ${trn(f.alt / 1000, 2)} km · hız ${trn(f.speed, 0)} m/s`,
      `itki ${trn(f.thrust_kn, 2)} kN · kütle ${trn(f.mass, 1)} kg · eğim ${trn(f.elev_deg, 1)}° · hücum ${trn(f.aoa_deg, 1)}°` +
      (f.wind != null ? ` · rüzgâr ${trn(f.wind, 1)} m/s` : ''));
    const c = f.crew;
    if (c) lines.push(`yolcu: ${trn(c.g, 2)} g · doz ${trn(c.dose, 1)} · ${SEVERITY[c.worst] || c.worst}${c.chute > 0 ? ' · paraşüt açık' : ''}`);
  }
  for (const e of flight.events.slice(-4)) lines.push(`${trn(e.t, 1)} s: ${esc(eventText(e))}`);
  if (flight.report) lines.push(`<small>${esc(flight.report.split('\n')[0])}</small>`);
  return lines.join('<br>');
}

// Only the text: the buttons stay put so a click is not lost to a redraw (20 frames/s).
function refreshTelemetry() {
  const out = hud.placeRoot.querySelector('[data-out=telemetry]');
  if (out && place.selectedId === flight.placementId) out.innerHTML = telemetryHtml();
}

// The weather a launch from placement p would get.
function weatherFor(p) {
  return flight.weather === 'scene' ? windToWeather(placements, p.dir, earthCfg.realRadiusKm * 1000) || 'calm' : flight.weather;
}

function flightHtml(p) {
  if (p.type !== 'vehicle') return '';
  if (!flight.config) return '<p class="muted">Fizik motoruyla uçurmak için sayfayı <code>.venv/bin/python visuals/server.py</code> ile aç.</p>';
  const mine = flight.placementId === p.id, live = mine && flightLink.running;
  const btn = (cmd, label, title = '') => `<button type="button" data-extra="${cmd}" title="${esc(title)}">${label}</button>`;
  const select = (key, label, items, cur) => `<label class="pick">${label} <select data-extra="${key}">${items
    .map(([v, l]) => `<option value="${esc(v)}"${v === cur ? ' selected' : ''}>${esc(l)}</option>`).join('')}</select></label>`;
  let setup = '';
  if (!live) {
    const w = weatherFor(p);
    const note = flight.weather !== 'scene' ? ''
      : w === 'calm' ? 'Rampanın üstünde rüzgâr yok: sakin hava.'
        : `Rampada ${trNum(w.surface_wind_mps, 1)} m/s, ${Math.round(w.wind_from_deg)}° yönünden, ${Math.round(w.shear_layers[0].alt_m / 0.9)} m'ye kadar` +
          (w.gust_sigma_mps ? `, türbülans σ ${trNum(w.gust_sigma_mps, 1)} m/s` : '') + '. Dikey açı motora gitmez.';
    setup = select('design', 'Fizik aracı', flight.designs.map((d) => [d.name, d.label]), flight.design) +
      select('weather', 'Hava', [['scene', 'Sahnedeki rüzgâr'], ...flight.weathers.map((x) => [x.name, x.label])], flight.weather) +
      (note ? `<p class="muted">${esc(note)}</p>` : '');
  }
  const cmds = live
    ? [btn('stop', 'Durdur'), btn('bird', 'Kuş çarpması', '1,8 kg kuş, kanatçık hücum kenarına'),
      btn('debris', 'Enkaz', '5 g, 3 km/s sıyırma'), btn('detach', 'Kanatçık kopar')]
    : [btn('launch', mine && flight.pose ? 'Yeniden fırlat' : 'Fırlat (fizik)', 'physics/ bu tasarımı bu noktanın enleminden ve seçilen havada uçurur'),
      ...(mine && flight.pose ? [btn('reset', 'Rampaya al')] : [])];
  return `<h4>Fizik uçuşu</h4>${setup}<div class="cmds">${cmds.join('')}</div><p class="telemetry" data-out="telemetry" aria-live="polite">${mine ? telemetryHtml() : ''}</p>`;
}

function resetFlight() {
  if (flightLink.running) flightLink.stop();
  Object.assign(flight, { placementId: null, pose: null, last: null, events: [], status: '', report: '', landed: '' });
}

async function onFlight(id, cmd, value) {
  const p = placements.find((q) => q.id === id);
  if (!p) return;
  if (cmd === 'design' || cmd === 'weather') {
    flight[cmd] = value;
    return placePanel.renderExtra();
  }
  if (cmd === 'reset') {
    resetFlight();
    return commit();
  }
  if (cmd === 'stop') return flightLink.stop();
  if (cmd !== 'launch') {
    // Live disturbance on a fin still attached (ui/server.py trigger, applied now).
    const parts = (flight.last && flight.last.parts) || [];
    const part = parts[cmd === 'debris' ? 2 : 0] || parts[0];
    if (part) await flightLink.trigger(cmd, part);
    return;
  }
  const weather = weatherFor(p);
  resetFlight();
  flight.placementId = p.id;
  flight.status = 'Fizik motoru hesaplıyor…';
  commit();
  hud.setPaused(true); // a real-time flight: hold the sun and Earth's spin still meanwhile
  focusPlacement(p.id);
  const lat = Math.max(-89, Math.min(89, Math.asin(p.dir[1]) / DEG)); // pad frame undefined at the poles
  try {
    const cfg = await flightLink.config(flight.design);
    const tEnd = Math.min((cfg && cfg.t_end) || 120, (cfg && cfg.max_t_end) || 900);
    await flightLink.start({
      design: flight.design, params: { launch_lat_deg: lat }, t_end: tEnd, speed: Math.max(2, tEnd / ON_SCREEN_S),
      weather, low_power: qualityName === 'low',
    });
  } catch (err) {
    flight.status = `Hata: ${err.message}`;
  }
  placePanel.renderExtra();
}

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
    // Vehicles: yaw/pitch in their frame; anything standing on the ground uses its up-is-+y camera frame.
    const frame = follow ? follow.cameraFrame || (follow.cfg.kind === 'vehicle' ? follow.rotation : null) : null;
    let followPos = follow ? follow.position : [0, 0, 0];
    if (drag && drag.anchor && follow) {
      // Hold the camera where the dragged target was, riding along with Earth's spin.
      const earth = scene.byId.get('earth');
      if (!drag.local) drag.local = quatRotate(quatConjugate(earth.rotation), sub(drag.anchor, earth.position));
      followPos = add(earth.position, quatRotate(earth.rotation, drag.local));
    }
    orbit.update(dt, followPos, frame);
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
    syncPlacements(); // preset vehicles placed earlier need their meshes now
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
// getPlacements(): vehicles and components on the ground (scene/placements.js format).
// windAt(dir, aglM): wind [east, north, up] m/s from the placed winds at a body-frame unit direction
// and height above ground, for the simulation to use once it is connected.
window.mergenVisuals = {
  bridge, scene, state, setView, setMode, orbit, fly, quality: qualityName, getRenderer: () => renderer, getDesign: () => design, getAnalysis: () => analysis,
  getPlacements: () => placements,
  windAt: (dir, aglM) => windAt(placements, dir, aglM, earthCfg.realRadiusKm * 1000),
};

boot().catch((err) => {
  console.error(err);
  status.textContent = `Hata: ${err.message}`;
});
