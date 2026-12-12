// Entry point: picks quality, builds the scene, starts the WebGL renderer (or the 2D fallback)
// and switches between the two cameras: orbit (circle a body) and fly (first-person, free flight).

import { bodies } from './config/bodies.js';
import { sceneConfig, qualityPresets, cameraViews } from './config/scene.js';
import { createScene, updateScene, addNode, removeNode, groundPose } from './scene/scene.js';
import { createFlightLog, flightLogHtml, contextOf } from './ui/flightLog.js';
import { predictPath, predictionDrift, flightDays, turnWithEarth, sceneDayRate, fxRate, terminalOf, freezePaths, frozenFuture, soiBodyOf, R_EARTH as R_PHYS } from './scene/trajectory.js';
import { assessMission } from './mission/environment.js';
import { PLACEMENTS_KEY, placementTypes, newPlacement, setField, sanitizePlacements, windAt, windToWeather, windFromDrag } from './scene/placements.js';
import { SimBridge } from './bridge/simBridge.js';
import { createContext } from './render/gl.js';
import { Renderer, sunlit } from './render/renderer.js';
import { ORBITERS_KEY, MAX_ORBITERS, KIND_TR, KIND_COLOR, createOrbiter, orbiterAt, scenePos, sceneRing, stepPower, reentered,
  saveOrbiters, loadOrbiters, orbiterSummary, mapAffine } from './scene/orbiters.js';
import { createOrbiterPanel, orbiterInfoHtml } from './ui/orbiterPanel.js';
import { OrbitCamera } from './render/camera.js';
import { FlyCamera } from './render/flyCamera.js';
import { createHud } from './ui/hud.js';
import { createFlightLink } from './bridge/flightLink.js';
import { createWorkshop } from './ui/workshop.js';
import { damageCard } from './ui/damageCard.js';
import { createStartScreen, UAV_KIND } from './ui/startScreen.js';
import { createPlacePanel } from './ui/placePanel.js';
import { defaultMission, siteOf } from './mission/sites.js';
import { presets, defaultPreset } from './design/presets.js';
import { analyzeDesign } from './design/analysis.js';
import { buildRocketMesh, buildWreckMesh } from './design/rocketMesh.js';
import { createFlightFx, fxFrame, fxEvent, setWreck, vehicleGeom } from './scene/flightFx.js';
import { createBirdStrike, birdIncoming, birdDue, birdHit } from './scene/birdStrike.js';
import { assessDamage, fuelLeftIn } from './scene/damage.js';
import { buildPadMesh, padRiseM } from './design/padMesh.js';
import { BASE_ID, BASE_LEVEL_M, BASE_BLEND_M, BASE_LUSH_M, PAD_DECK_M, UAV_PAD, buildBaseMesh, baseGroundM, baseClearings } from './scene/mainBase.js';
import { createUavLink } from './bridge/uavLink.js';
import { createUavPanel } from './ui/uavPanel.js';
import { loadUavDesign } from './ui/uavBuilder.js';
import { UAV_NODE_ID, UAV_KEYS, MODES, MODE_TR, buildUavMesh, meshKeyOf, uavFlightPose, uavHudVehicle, uavStress, uavSummary, lostRotors, rotorSpin, sticksFromKeys } from './scene/uav.js';
import { startFallback2d } from './fallback2d.js';
import { drawnInViewport } from './render/visibility.js';
import { pickTerrain } from './terrain/pick.js';
import { componentStress, createStressTrack, slug as stressSlug, ZONE_NAMES as ZONE_TR, BIRD_CRIT_KJ, CHUTE_STATE } from './scene/componentStress.js';
import { createStressHud } from './ui/stressHud.js';
import { climateAt, siteWeather } from './scene/climate.js';
import { dirToLatLon } from './terrain/continents.js';
import { LAYERS, MARKS, limbCircle, describeHeight } from './scene/atmosphereLayers.js';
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
  simRate: 'auto',  // flight speed: 1, 2, 3 (× real time) or 'auto' (fast, ~90 s on screen); hud rate buttons
  fxS: 0,           // visual animation clock [s]: stops with a pause, so nothing moves while paused
  timeScale: sceneConfig.timeScaleDaysPerSecond,
  showLabels: sceneConfig.showLabels,
  showOrbits: sceneConfig.showOrbits,
  showAtmoLayers: sceneConfig.showAtmoLayers,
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
      Object.assign(m, saved, { siteId: 'main_base',
        environment: { ...m.environment, ...saved.environment },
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
  start.update();
  flightFindings = [];               // a flight's findings belong to the design that flew
  refreshFindings();
  updateActiveVehicle();
  clearTimeout(designTimer);
  designTimer = setTimeout(() => {
    applyDesign();
    checkDesign();
    try { localStorage.setItem(DESIGN_KEY, JSON.stringify(design)); } catch { /* storage full/blocked: edits stay in memory */ }
  }, 150);
}

// --- Design faults (badge next to "Araç tasarımı"): input errors from the in-browser analysis,
// pre-launch checks from the physics server, and limit violations found in the last flight.
let designCheck = { findings: [], blocked: false, pending: true };
let currentFindings = [];
let flightFindings = [];
let checkSeq = 0;
function inputFindings() {
  if (analysis.ok) return [];
  // analysis.js errors read "<component>: <problem>": the problem is the title, the component is affected
  return analysis.errors.map((e) => {
    const m = /^(.+?):\s*(.+)$/.exec(e);
    return { code: 'input', severity: 'critical', title: m ? `Girdi hatası: ${m[2]}` : `Girdi hatası: ${e}`, message: e,
      components: m ? [m[1]] : [], params: {}, fix: 'Bileşenler sekmesinde bu alanı geçerli bir değerle düzeltin.', source: 'input' };
  });
}
function refreshFindings() {
  currentFindings = [...inputFindings(), ...(analysis.ok ? designCheck.findings : []), ...flightFindings];
  workshop.setFindings(currentFindings);       // the badge lives in the "Üretim" workshop
  start.update();
}
async function checkDesign() {
  if (!analysis.ok) return refreshFindings();
  const seq = ++checkSeq;
  designCheck.pending = true;
  const r = await flightLink.checkVisual(design);
  if (seq !== checkSeq) return;     // a newer edit is being checked
  designCheck = { findings: (r && r.findings) || [], blocked: Boolean(r && r.blocked), pending: false };
  refreshFindings();
}
// Why the designer's rocket may not fly, or null.
function launchBlock() {
  if (!analysis.ok) return `${analysis.errors.length} girdi hatası`;
  const crit = designCheck.findings.filter((f) => f.severity === 'critical');
  return crit.length ? crit.map((f) => f.title).join('; ') : null;
}
// "Üretim": the Tinkercad-style workshop is the only builder. It edits a copy; "Bitti" hands it
// back, "Fırlat" hands it back and launches it from the main base (the mission's settings).
const workshop = createWorkshop(document.getElementById('workshop'), {
  getDesign: () => design,
  presets,
  onApply(d) {
    design = d;
    onDesignChange();
  },
  onUav: (d) => startUav(d),
  onLaunch: () => {
    applyMission();
    syncPlacements();
    launchMission();
  },
});

let missionTimer = 0;
const start = createStartScreen(document.getElementById('start'), {
  getMission: () => mission,
  getAnalysis: () => analysis,
  getDesign: () => design,
  getFindings: () => currentFindings,
  onChange: () => {
    clearTimeout(missionTimer);
    missionTimer = setTimeout(() => {
      try { localStorage.setItem(MISSION_KEY, JSON.stringify(mission)); } catch { /* storage blocked: keep in memory */ }
    }, 200);
  },
  onLaunch: () => {
    start.close();
    applyMission();
    syncPlacements();               // the main base moves with the mission's launch site
    if (start.vehicle === UAV_KIND) startUav(loadUavDesign());   // the drone: its own pad and session
    else launchMission(start.vehicle === MODEL_ROCKET ? MODEL_ROCKET : MINE);   // the model rocket flies itself
  },
  onClose: () => {
    start.close();
    applyMission();
    syncPlacements();
    setView('vehicle');
  },
  onEditDesign: () => {
    start.close();
    applyMission();
    workshop.show();
  },
  onVehicle: (name) => chooseVehicle(name),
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
const qualityNote = gl ? '' : '<br><small>2D yedek görünüm (WebGL yok)</small>';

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
  if (c.kind === 'orbiter') {                  // a spacecraft left in orbit: live card (refreshOrbiterUi)
    const o = orbiters.find((q) => q.id === c.id);
    if (o) hud.setInfo(orbiterInfoHtml(o, orbiterSummary(o, state.tDays, orbiterLit.get(o.id) ?? 1), KIND_TR[o.kind]));
    return;
  }
  if (c.id === UAV_NODE_ID) {                 // the drone: its builder numbers (live ones in its cockpit)
    const d = uav.design || {}, s = uavSummary(d);
    hud.setInfo(`<strong>${c.name}</strong><br>İHA · ${d.rotors} rotor · ${s.mass.toFixed(2)} kg · itki/ağırlık ${s.tw.toFixed(2)}`
      + `<br>Askıda ~${Math.round(s.minutes)} dk · ${Math.round(s.hoverW)} W<br>Üs: ana üs, İHA pisti <small>(kumanda: sol altta)</small>`);
    return;
  }
  if (c.kind === 'wind') {
    const w = c.wind;
    hud.setInfo(`<strong>Rüzgâr</strong>` +
      `<br>${w.speedMs.toLocaleString('tr-TR')} m/s, ${w.fromDeg}° yönünden <small>(0 kuzey, 90 doğu)</small>` +
      `<br>Dikey açı ${w.elevationDeg}° · hamle +${w.gustMs.toLocaleString('tr-TR')} m/s` +
      `<br>Etki: ${w.radiusM.toLocaleString('tr-TR')} m yarıçap, ${w.topM.toLocaleString('tr-TR')} m yükseklik` +
      '<br><small>B: düzenle, sürükleyerek taşı</small>' +
      '<br><small>Fizik uçuşunda "Sahnedeki rüzgâr" seçiliyse araç bu rüzgârı hisseder.</small>');
    return;
  }
  if (c.kind === 'vehicle') {
    const an = c.analysis || analysis, main = !c.analysis || Boolean(c.flightVisual);
    const fv = c.flightVisual;                // flown physics design: its own length and mass
    const t = fv && fv.massKg ? { length: fv.lengthM, totalMass: fv.massKg } : an.ok ? an.totals : null;
    const g = c.ground;
    hud.setInfo(`<strong>${c.name}</strong>` +
      (t ? `<br>${t.length.toLocaleString('tr-TR', { maximumFractionDigits: 1 })} m · ${t.totalMass < 1000
        ? `${t.totalMass.toLocaleString('tr-TR', { maximumFractionDigits: 1 })} kg`
        : `${(t.totalMass / 1000).toLocaleString('tr-TR', { maximumFractionDigits: 1 })} t`}` : '') +
      (main ? `<br>Üs: ${siteOf(mission).name}` : '') +
      (g
        ? `<br>Yerde: ${Math.round(g.heightM).toLocaleString('tr-TR')} m rakım` +
          (g.tiltDeg ? ` · eğim ${g.tiltDeg}°, yön ${g.headingDeg}°` : '') + ' <small>(B: yerleştir)</small>'
        : `<br>Hedef yörünge: ${mission.orbit.perigeeKm.toLocaleString('tr-TR')} km, eğim ${mission.orbit.inclinationDeg.toLocaleString('tr-TR')}° <small>(başlangıç ekranında "Görevi başlat" fizikle uçurur)</small>`) +
      `<br>${qualityNote}`);
    return;
  }
  hud.setInfo(`<strong>${c.name}</strong>` +
    (c.realRadiusKm ? `<br>Yarıçap: ${c.realRadiusKm.toLocaleString('tr-TR')} km` : '') +
    (c.parent ? `<br>Yörünge: ${scene.byId.get(c.parent).cfg.name}` : '') +
    qualityNote);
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
// shownId: the rocket last placed or selected; it is the one drawn on its pad (single active vehicle).
const place = { open: false, selectedId: null, armed: null, shownId: null };
// the live drone session (see "UAV / drone" below); here because the HUD asks for it at once
const uav = { live: false, open: false, design: null, vehicle: null, last: null, recvAt: 0, day0: 0,
  keys: new Set(), shift: false, paused: false, speed: 1, sent: '', logDrawn: -1, status: '' };

// Physics flight of one placement (see "Physics flight" below). pose: { enuM, nose, side }.
const MINE = '__mine__'; // "my design": the designer's rocket, converted by the server
const flight = {
  config: null, designs: [], weathers: [], design: MINE, weather: 'scene', // choices (server lists)
  birdZone: 'nose', birds: null, // the player's bird strike: target zone, drawn bird (scene/birdStrike.js)
  placementId: null, pose: null, last: null, events: [], status: '', report: '', landed: '', // the run
  mission: null, hidden: new Set(), hiddenNames: new Set(), report2: null, orbit: null,
  paths: null, // flight paths drawn by the renderer (updatePaths): past track, prediction, pieces
  stress: createStressTrack(), allFins: null, crewTolG: 0, // damage schematic (refreshStress)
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
  headingDeg: p.headingDeg || 0, tiltDeg: p.tiltDeg || 0, raiseM: p.type === 'vehicle' ? 0 : p.raiseM || 0,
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
  for (const p of placements) if (p.type === 'vehicle') pinToBase(p);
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
  updateActiveVehicle();
  const sel = placements.find((p) => p.id === place.selectedId);
  if (renderer) renderer.selectedId = place.open && sel ? nodeIdOf(sel) : null;
}
// Single active physics vehicle (renderer.drawnInViewport): the placement being flown, else the
// designer's rocket standing on its pad. A design with input errors has no valid physics vehicle:
// nothing is drawn for it (no stale model) until it is fixed — unless it is the one in flight.
// Which placement that is: the one flying, else the rocket last placed or selected by hand, else
// the previewed physics design's placement, else the designer's rocket.
function activePlacementId() {
  const cur = placements.find(isCurrent);
  const shown = placements.find((p) => p.id === place.shownId && p.type === 'vehicle');
  return flight.placementId || (shown && shown.id) || flight.previewId || (cur ? cur.id : null);
}
function updateActiveVehicle() {
  const cur = placements.find(isCurrent);
  const activeId = activePlacementId();
  for (const p of placements) {
    if (p.type !== 'vehicle') continue;
    const node = scene.byId.get(nodeIdOf(p));
    if (!node) continue;
    const flying = flight.placementId === p.id;
    const shown = flying || !isCurrent(p) || analysis.ok || Boolean(flight.visual && flight.previewId === p.id);
    node.cfg.active = p.id === activeId && shown;
  }
  if (!cur) vehicleNode.cfg.active = false;
  applyFlightVisual();
  if (flight.wreck) {                       // down: the wreck model stays until "Rampaya al"
    const node = nodeOfPlacement(flight.placementId);
    if (node) node.cfg.meshKey = flight.wreck.key;
  }
  updatePad();
}

// --- Main base (scene/mainBase.js): the single launch site, at the mission's launch site. ---
// Rockets are not placed by hand: every vehicle stands on the base's main pad (pinToBase). The
// complex around it (assembly building, control centre, masts, tanks, roads, pad B, landing zone,
// runway) is one 'pad' node drawn with the vehicle shader; the ground under it is graded flat.
let baseMemo = null;
function baseSite() {
  const site = siteOf(mission);
  const terrain = renderer && renderer.terrains.get('earth');
  const key = `${site.lat},${site.lon},${Boolean(terrain && terrain.sampleNatural)}`;
  if (baseMemo && baseMemo.key === key) return baseMemo;
  const dir = latLonDir(site.lat, site.lon);
  const R = earthCfg.realRadiusKm * 1000;
  const levelM = terrain && terrain.sampleNatural ? baseGroundM(terrain.sampleNatural, dir, R) : Math.max(site.elevationM || 0, 3);
  baseMemo = { key, dir, levelM, R, clearings: baseClearings(dir, R) };
  return baseMemo;
}
// A vehicle on the main pad: on the hardstand's deck (PAD_DECK_M above the graded ground), the
// pad's own top padRiseM higher. The pad never sinks into the hardstand, whatever the rocket.
function pinToBase(p) {
  const b = baseSite();
  const an = isCurrent(p) ? analysis : presetAnalysis(p.vehicle);
  p.dir = b.dir.slice();
  p.heightM = b.levelM + PAD_DECK_M + padRiseM(an && an.ok ? an.totals.length : 10);
  p.raiseM = 0;
}
const baseNode = addNode(scene, { id: 'base', base: BASE_ID, name: '', kind: 'pad', meshKey: BASE_ID });
function updateBase() {
  const b = baseSite(), c = baseNode.cfg;
  if (renderer && !renderer.hasVehicle(BASE_ID)) renderer.setVehicle(buildBaseMesh(b.R), BASE_ID);
  Object.assign(c, { active: true, meshScale: unitsPerMetre, radius: BASE_LEVEL_M * unitsPerMetre, realRadiusKm: BASE_LEVEL_M / 1000,
    levelM: b.levelM, levelRadiusM: BASE_LEVEL_M, levelBlendM: BASE_BLEND_M, treeFreeM: 0, clearings: b.clearings,
    lushM: BASE_LUSH_M,                       // green, wooded ground out to here (earthTerrain greenUp)
    ground: { body: 'earth', dir: b.dir, heightM: b.levelM, liftM: 0, headingDeg: 0 } });
}

// Launch pad under the active rocket (design/padMesh.js), sized to it; it stays put in flight.
const padNode = addNode(scene, { id: 'pad', base: BASE_ID, name: '', kind: 'pad' });   // the main base's main pad
function updatePad() {
  updateBase();
  const id = activePlacementId();
  const p = placements.find((q) => q.id === id && q.type === 'vehicle');
  const node = p ? scene.byId.get(nodeIdOf(p)) : null;
  const an = node && (node.cfg.analysis || analysis);
  const c = padNode.cfg;
  c.active = Boolean(node && node.cfg.active && an && an.ok);
  if (!c.active) return;
  const L = an.totals.length, D = an.totals.maxDiameter || 1;
  const key = `pad:${L.toFixed(1)}:${D.toFixed(2)}`;
  if (renderer && !renderer.hasVehicle(key)) renderer.setVehicle(buildPadMesh({ length: L, diameter: D }), key);
  const size = Math.max(12, 4 * D + 10, L);
  Object.assign(c, { meshKey: key, meshScale: unitsPerMetre, radius: size * unitsPerMetre, realRadiusKm: size / 1000,
    levelM: baseSite().levelM,               // the same graded ground as the base (one datum)
    ground: { body: 'earth', dir: p.dir, heightM: p.heightM, liftM: 0, headingDeg: 0 } });
}

// The flown physics design's own model (ui/server.py config → "visual", config/visual_design.py)
// replaces the placement's model while it flies: a University rocket flight draws that rocket,
// not Tölge-1. The scene draws the base at the physics reference point, as before (liftM = cmX).
let swapped = null;                  // the node whose model is swapped, with what it had
function reframe(node, oldRadius) {   // keep the chase framing when the drawn rocket changes size
  if (state.mode !== 'orbit' || orbit.followId !== node.cfg.id || !(oldRadius > 0)) return;
  const r = node.cfg.radius;
  orbit.minDistance = r * 1.15;
  orbit.targetDistance = Math.max(orbit.targetDistance * (r / oldRadius), orbit.minDistance);
  showOrbitInfo(node);
}
function applyFlightVisual() {
  const fv = flight.visual;
  const node = fv ? nodeOfPlacement(flight.placementId || flight.previewId) : null;
  if (swapped && swapped.node !== node) {
    const c = swapped.node.cfg, oldRadius = c.radius;
    Object.assign(c, swapped.prev);
    for (const k of Object.keys(swapped.prev)) if (swapped.prev[k] === undefined) delete c[k];
    if (c.ground && c.analysis) c.ground.liftM = c.analysis.totals.cmX;
    else if (c.ground && swapped.node === vehicleNode && analysis.ok) c.ground.liftM = analysis.totals.cmX;
    reframe(swapped.node, oldRadius);
    swapped = null;
  }
  if (!node) return;
  const c = node.cfg, oldRadius = c.radius;
  if (!swapped) swapped = { node, prev: { meshKey: c.meshKey, analysis: c.analysis, name: c.name, flightVisual: c.flightVisual, radius: c.radius, realRadiusKm: c.realRadiusKm } };
  const size = Math.max(fv.an.totals.length, fv.an.totals.finSpan) / 2;
  Object.assign(c, { meshKey: fv.key, analysis: fv.an, name: fv.vis.name, flightVisual: fv.vis, meshScale: unitsPerMetre,
    radius: size * unitsPerMetre, realRadiusKm: size / 1000 });
  if (c.ground) c.ground.liftM = fv.an.totals.cmX;
  reframe(node, oldRadius);
}
function nodeOfPlacement(id) {
  const p = placements.find((q) => q.id === id);
  return p ? scene.byId.get(nodeIdOf(p)) : null;
}

// The designer's rocket always stands on the mission's launch site (no decorative orbit).
function standOnPad() {
  if (placements.find(isCurrent)) return;
  const b = baseSite();
  const p = newPlacement('vehicle', { dir: b.dir, heightM: b.levelM }, { vehicle: 'current' });
  pinToBase(p);
  placements.push(p);
}

syncPlacements();

function savePlacements() {
  try {
    localStorage.setItem(PLACEMENTS_KEY, JSON.stringify(placements));
    localStorage.removeItem(LEGACY_GROUND_KEY);
  } catch { /* storage blocked: placements stay for this visit */ }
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
  placePanel.setHint(renderer ? 'Araç seç, "Rampaya koy": ana üsteki rampada durur. Rüzgâr için "Yere koy", sonra Dünya\'da bir yere tıkla.' : 'Yerleştirme WebGL gerektirir');
  syncPlacements();
  placePanel.render();
}

// value: add that type on the next ground click; moveId: move it there; aimId: redraw that
// wind's direction and speed with a drag.
function arm(value, moveId = null, aimId = null) {
  place.armed = value ? { add: value } : moveId ? { move: moveId } : aimId ? { aim: aimId } : null;
  placePanel.setArmed(value);
  document.body.classList.toggle('placing', Boolean(place.armed));
  if (value === 'wind') placePanel.setHint('Rüzgârın başlayacağı yere bas, estiği yöne sürükle: uzun çekiş = hızlı rüzgâr');
  else if (value) placePanel.setHint('Koymak için Dünya\'da bir yere tıkla');
  if (moveId) placePanel.setHint('Yeni yeri için Dünya\'da bir yere tıkla');
  if (aimId) placePanel.setHint('Rüzgârın üstüne bas, estiği yöne sürükle');
}

function select(id) {
  place.selectedId = id;
  if (placements.some((p) => p.id === id && p.type === 'vehicle')) place.shownId = id;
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

// Move a placement to a picked ground point. false = refused.
// Vehicles stay on the main base's pad: never moved (false).
function moveTo(p, hit) {
  if (p.type === 'vehicle') return false;
  p.dir = hit.dir;
  p.heightM = hit.heightM;
  return true;
}

function focusPlacement(id) {
  const p = placements.find((q) => q.id === id);
  if (p) setView('vehicle', false, nodeIdOf(p));
}

// A vehicle onto the main base's pad (the only spot a rocket stands): the designed rocket, or a
// preset in its place. The pad holds one: other presets standing there are taken off.
function putOnPad(key) {
  if (flight.placementId && placements.some((q) => q.id === flight.placementId)) resetFlight();
  let p = key === 'current' ? placements.find(isCurrent) : null;
  if (!p) {
    standOnPad();
    p = key === 'current' ? placements.find(isCurrent) : newPlacement('vehicle', { dir: baseSite().dir, heightM: 0 }, { vehicle: key });
    if (!isCurrent(p)) placements.push(p);
  }
  placements = placements.filter((q) => q === p || q.type !== 'vehicle' || isCurrent(q));
  place.selectedId = p.id;
  place.shownId = p.id;
  arm(null);
  commit();
  placePanel.setHint(`${describe(p).name} ana üsteki rampada. Yönünü ve eğimini aşağıdan ayarla.`);
  focusPlacement(p.id);
}

function addAt(value, hit) {
  const [type] = value.split(':');
  if (type === 'vehicle') return putOnPad(value.split(':')[1]);
  const p = newPlacement(type, hit);
  placements.push(p);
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
  if (p && !moveTo(p, hit)) return placePanel.setHint('Araçlar ana üsteki rampada durur, taşınmaz');
  arm(null);
  commit();
}

// A click (not a drag) on the canvas places, moves or selects while the panel is open.
let downAt = null;
canvas.addEventListener('pointerdown', (e) => (downAt = [e.clientX, e.clientY]));
canvas.addEventListener('pointerup', (e) => {
  const click = downAt && Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) < 5;
  if (click && place.open) onGroundClick(e.clientX, e.clientY);
  else if (click) showSiteCard(e.clientX, e.clientY); // panel closed: what is here, fly from here
  downAt = null;
});

// Site card: a click on Earth (from space or anywhere, with the place panel closed) shows the
// spot (landform, continent, height, climate). Rockets fly only from the main base: the card
// offers a way back to it, not a launch from the clicked spot.
const siteCard = document.createElement('div');
siteCard.className = 'site-card';
siteCard.hidden = true;
siteCard.setAttribute('role', 'dialog');
siteCard.setAttribute('aria-label', 'Seçilen yer');
document.body.appendChild(siteCard);
let siteHit = null;
function showSiteCard(x, y) {
  const hit = pickGround(x, y);
  siteHit = hit;
  if (!hit) {
    siteCard.hidden = true;
    return;
  }
  const [lon, lat] = dirToLatLon(...hit.dir), c = climateAt(lat, lon, hit.heightM);
  const deg = (v, pos, neg) => `${Math.abs(v).toLocaleString('tr-TR', { maximumFractionDigits: 1 })}° ${v >= 0 ? pos : neg}`;
  siteCard.innerHTML = `<header><b>${esc(hit.water ? 'Deniz' : c.place)}</b><button type="button" data-act="close" aria-label="Kapat">×</button></header>
    <p class="muted">${c.continent ? `${esc(c.continent.name)} · ` : ''}${deg(lat, 'K', 'G')}, ${deg(lon, 'D', 'B')}${hit.water ? '' : ` · ${Math.round(hit.heightM).toLocaleString('tr-TR')} m`}</p>
    <ul>${c.lines.slice(0, 3).map((l) => `<li>${esc(l)}</li>`).join('')}</ul>
    <p class="muted">Roketler yalnızca ana üsten fırlar (${esc(siteOf(mission).name)}); üssün yeri Görev ekranındaki fırlatma yeridir.</p>
    <button type="button" class="primary" data-act="base">Ana üsse git</button>`;
  siteCard.hidden = false;
  const r = siteCard.getBoundingClientRect();
  siteCard.style.left = `${Math.min(x + 12, innerWidth - r.width - 8)}px`;
  siteCard.style.top = `${Math.min(y + 12, innerHeight - r.height - 8)}px`;
}
siteCard.addEventListener('click', (e) => {
  const act = e.target.closest('button') && e.target.closest('button').dataset.act;
  if (act === 'close') siteCard.hidden = true;
  if (act !== 'base') return;
  siteCard.hidden = true;
  const id = activePlacementId();
  if (id) focusPlacement(id);
});

// Atmosphere layer labels along the upper-right limb of Earth (rings: renderer._drawAtmoLayers),
// stacked so they never overlap, with a leader line to their height; plus the layer the camera
// is in. Hidden with the "Atmosfer katmanları" layer (K).
const atmoBox = document.createElement('div');
atmoBox.className = 'atmo-labels';
atmoBox.setAttribute('aria-hidden', 'true');
atmoBox.innerHTML = '<svg></svg><div class="items"></div><p class="here"></p>';
document.body.appendChild(atmoBox);
const atmoItems = [...LAYERS.map((l) => ({ name: l.name, alt: (l.base + Math.min(l.top, 2000000)) / 2, color: l.color, range: [l.base, l.top] })),
  ...MARKS.map((m) => ({ name: m.name, alt: m.alt, color: m.color }))].sort((a, b) => a.alt - b.alt);
function updateAtmoLabels(cam) {
  const earth = scene.byId.get('earth');
  atmoBox.hidden = !state.showAtmoLayers || !renderer || !earth;
  if (atmoBox.hidden) return;
  const R = earth.cfg.radius, upm = unitsPerMetre;
  const altM = (length(sub(cam.eye, earth.position)) / R - 1) * earth.cfg.realRadiusKm * 1000;
  const [lon, lat] = dirToLatLon(...quatRotate(quatConjugate(earth.rotation), normalize(sub(cam.eye, earth.position))));
  atmoBox.querySelector('.here').textContent = altM < 2e6 ? `Kamera: ${describeHeight(altM, lat)}` : '';
  const svg = [], html = [];
  let lastY = Infinity;
  // Labels only while Earth is big on screen (else they pile up on a dot).
  const c0 = renderer.project(earth.position), L0 = limbCircle(earth.position, R, cam.eye);
  const edge = L0 && renderer.project(add(L0.center, scale(normalize(sub(cam.up, scale(L0.normal, dot(cam.up, L0.normal)))), L0.radius)));
  const big = c0 && edge ? Math.hypot(edge[0] - c0[0], edge[1] - c0[1]) > 120 : L0 && !c0;
  for (const it of big ? atmoItems : []) {
    const L = limbCircle(earth.position, R + it.alt * upm, cam.eye);
    if (!L) continue;
    let u = normalize(sub(cam.up, scale(L.normal, dot(cam.up, L.normal))));
    const right = cross(u, L.normal), a = 40 * DEG;
    const p = renderer.project(add(L.center, scale(add(scale(u, Math.cos(a)), scale(right, Math.sin(a))), L.radius)));
    if (!p) continue;
    const y = Math.min(p[1], lastY - 18), x = p[0] + 40;
    lastY = y;
    const col = `rgb(${it.color.map((v) => Math.round(v * 255)).join(',')})`;
    svg.push(`<line x1="${p[0]}" y1="${p[1]}" x2="${x - 4}" y2="${y}" stroke="${col}"/><circle cx="${p[0]}" cy="${p[1]}" r="2" fill="${col}"/>`);
    const km = (m) => (m / 1000).toLocaleString('tr-TR', { maximumFractionDigits: 0 });
    html.push(`<span style="transform:translate(${x}px,${y - 8}px);color:${col}">${esc(it.name)}${it.range ? ` <small>${km(it.range[0])}–${km(it.range[1])} km</small>` : ` <small>${km(it.alt)} km</small>`}</span>`);
  }
  atmoBox.querySelector('svg').innerHTML = svg.join('');
  atmoBox.querySelector('.items').innerHTML = html.join('');
}

// Draw a wind with the mouse: press on the ground where it blows, drag the way it blows; the
// drag length sets the speed (placements.js windFromDrag). Adding ('wind' armed) puts it at the
// press point; re-aiming (aim armed) keeps it where it is. An arrow and the numbers follow the
// cursor; the 3D streaks update live. A press without a drag keeps the default wind.
const windTip = document.createElement('div');
windTip.className = 'wind-draw';
windTip.hidden = true;
windTip.innerHTML = '<svg aria-hidden="true"><defs><marker id="wd-head" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z"/></marker></defs><line marker-end="url(#wd-head)"/><circle r="5"/></svg><output></output>';
document.body.appendChild(windTip);
const COMPASS8 = ['K', 'KD', 'D', 'GD', 'G', 'GB', 'B', 'KB'];
let aim = null;
window.addEventListener('pointerdown', (e) => {
  const a = place.open && place.armed;
  if (!a || !(a.add === 'wind' || a.aim) || e.target !== canvas || e.button !== 0) return;
  const hit = pickGround(e.clientX, e.clientY);
  if (!hit) return; // sky: let the camera have it
  e.stopPropagation();
  let p = a.aim && placements.find((q) => q.id === a.aim);
  if (!p) {
    p = newPlacement('wind', hit);
    placements.push(p);
  }
  aim = { p, x: e.clientX, y: e.clientY, moved: false };
  place.selectedId = p.id;
  syncPlacements();
  document.body.classList.add('dragging');
  showWindTip(e.clientX, e.clientY);
}, true);
window.addEventListener('pointermove', (e) => {
  if (!aim) return;
  const px = Math.hypot(e.clientX - aim.x, e.clientY - aim.y), hit = px > 6 && pickGround(e.clientX, e.clientY);
  if (hit) {
    const w = windFromDrag(aim.p.dir, hit.dir, px);
    setField(aim.p, 'fromDeg', w.fromDeg);
    setField(aim.p, 'speedMs', w.speedMs);
    aim.moved = true;
    syncPlacements();
  }
  showWindTip(e.clientX, e.clientY);
}, true);
window.addEventListener('pointerup', () => {
  if (!aim) return;
  const p = aim.p;
  aim = null;
  windTip.hidden = true;
  document.body.classList.remove('dragging');
  arm(null);
  commit();
  placePanel.setHint(`Rüzgâr: ${p.speedMs} m/s, ${COMPASS8[Math.round(p.fromDeg / 45) % 8]}'den (${p.fromDeg}°). "Yönünü çiz" ile yeniden çizebilirsin.`);
}, true);
function showWindTip(x, y) {
  windTip.hidden = false;
  const line = windTip.querySelector('line'), dot = windTip.querySelector('circle');
  line.setAttribute('x1', aim.x);
  line.setAttribute('y1', aim.y);
  line.setAttribute('x2', x);
  line.setAttribute('y2', y);
  dot.setAttribute('cx', aim.x);
  dot.setAttribute('cy', aim.y);
  const p = aim.p, o = windTip.querySelector('output');
  o.textContent = aim.moved ? `${p.speedMs.toLocaleString('tr-TR')} m/s · ${COMPASS8[Math.round(p.fromDeg / 45) % 8]}'den (${p.fromDeg}°)` : 'Estiği yöne sürükle';
  o.style.left = `${x + 14}px`;
  o.style.top = `${y + 14}px`;
}

// Drag a placed object along the ground. Capture phase on window: runs before the cameras'
// canvas listeners, and stopping it there keeps the camera still while dragging.
let drag = null;
window.addEventListener('pointerdown', (e) => {
  if (!place.open || place.armed || e.target !== canvas || e.button !== 0) return;
  const p = placedAt(e.clientX, e.clientY);
  if (!p) return;
  if (p.type === 'vehicle') return select(p.id);       // on the base's pad: selected, never dragged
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
  if (drag.moved) commit();
  drag = null;
  document.body.classList.remove('dragging');
}, true);

const hud = createHud(hudRoot, {
  views: cameraViews,
  state,
  onView: setView,
  onToggleMode: () => setMode(state.mode === 'fly' ? 'orbit' : 'fly'),
  onMission: () => start.open(),
  onWorkshop: () => (workshop.open ? workshop.hide() : workshop.show()),
  place: { onToggle: setPlaceOpen },
  // Sims-style time control. During a flight: the physics clock (pause holds physics, attitude,
  // Earth spin, weather and every visual motion at t_sim; 1×/2×/3× run them all at that rate).
  // Without a flight: pause holds the scene clock; the chosen rate is used for the next flight.
  onPause: () => {
    if (uav.live) {
      uav.paused = !uav.paused;
      uavLink.setClock({ paused: uav.paused });
      return hud.refreshTime();
    }
    if (flightLive()) setFlightClock({ paused: !flight.paused });
    else if (flight.clock && flight.finished) releaseFlightClock();   // a finished flight: ▶ runs the scene on
    else state.paused = !state.paused;
  },
  onRate: (r) => {
    state.simRate = r;
    if (uav.live) {                                       // the drone: 1× / 2× / 3× (⏩ = 3×)
      uav.speed = r === 'auto' ? 3 : r;
      uav.paused = false;
      uavLink.setClock({ speed: uav.speed, paused: false });
      return hud.refreshTime();
    }
    if (flightLive()) setFlightClock({ speed: r === 'auto' ? flight.autoSpeed : r, paused: false });
    else {
      releaseFlightClock();
      state.paused = false;
    }
  },
  // the "gün/s" slider is the ⏩ rate between flights: moving it selects ⏩ there
  onSpeedSlider: () => {
    if (!flightLive() && state.simRate !== 'auto') state.simRate = 'auto';
  },
  onUav: () => (uav.open ? closeUav() : startUav(loadUavDesign())),
  isPaused: () => (uav.live ? uav.paused : flightLive() ? flight.paused : flight.clock && flight.finished ? true : state.paused),
});

// --- Spacecraft left in orbit (scene/orbiters.js): they keep flying after their launch ---------------
let orbiters = [];
try { orbiters = loadOrbiters(localStorage.getItem(ORBITERS_KEY)); } catch { orbiters = []; }
const orbiterLit = new Map();                             // id -> 0..1 in sunlight (this frame)
const orbiterPanel = createOrbiterPanel(document.getElementById('orbiters'), {
  onFocus: (id) => focusOrbiter(id),
  onRemove: (id) => removeOrbiter(id),
  colorOf: (o) => KIND_COLOR[o.kind] || KIND_COLOR.satellite,
});
function saveOrbitersNow() {
  try { localStorage.setItem(ORBITERS_KEY, saveOrbiters(orbiters)); } catch { /* storage blocked: keep in memory */ }
}
function addOrbiterNode(o) {
  const earth = scene.byId.get('earth');
  const upm = earth ? earth.cfg.radius / (earth.cfg.realRadiusKm * 1000) : 1e-6;
  // no mesh (low-end): a marker, a label and its orbit ring; the radius only sets the camera distance
  addNode(scene, { id: o.id, name: o.name, kind: 'orbiter', radius: 25000 * upm, realRadiusKm: 25 });   // ~80 km away
}
function removeOrbiter(id) {
  const i = orbiters.findIndex((o) => o.id === id);
  if (i < 0) return;
  if (state.mode === 'orbit' && orbit.followId === id) setView('earth');
  orbiters.splice(i, 1);
  removeNode(scene, id);
  orbiterLit.delete(id);
  saveOrbitersNow();
}
function focusOrbiter(id) {
  const node = scene.byId.get(id);
  if (!node) return;
  if (place.open) setPlaceOpen(false);                    // the info card (its telemetry) shows then
  placeOrbiters();
  setView('vehicle', true, id);
}
function spawnOrbiter(msg) {
  const P = flight.paths, p = placements.find((q) => q.id === flight.placementId);
  if (!P || !P.map || !P.map.affine || !flight.clock || !p) return null;
  const la = Math.asin(Math.max(-1, Math.min(1, p.dir[1])));
  const o = createOrbiter(msg, { id: `orb-${Date.now().toString(36)}`, day0: flightDays(flight.clock.tDays0, msg.t),
    axis: [0, Math.cos(la), Math.sin(la)], affine: P.map.affine, flight: flight.design });
  if (!o) return null;
  orbiters.push(o);
  while (orbiters.length > MAX_ORBITERS) removeOrbiter(orbiters[0].id);
  addOrbiterNode(o);
  saveOrbitersNow();
  // the launch hands over: its own orbit ring and the spacecraft mesh give way to the orbiter
  P.ring = P.ringMarks = null;
  P.future = null;
  P.markers = [];
  flight.handedOff = o.id;
  const node = nodeOfPlacement(flight.placementId);
  if (node && node.cfg.fx) node.cfg.fx.hideAll = true;
  flightLog.push({ t: msg.t, level: 'INFO', kind: 'orbiter',
    msg: `${KIND_TR[o.kind]} yörüngede kalıyor: ${o.name}, ${trn(msg.perigee_km, 0)} × ${trn(msg.apogee_km, 0)} km` +
      (msg.orbit ? `, güneşte geçen pay %${trn(msg.orbit.sunlit_fraction * 100, 0)}` : '') });
  if (state.mode === 'orbit' && orbit.followId === (node && node.cfg.id)) setTimeout(() => focusOrbiter(o.id), 0);
  return o;
}
// Each frame, after updateScene: positions, light and battery; drawing list for the renderer.
function placeOrbiters() {
  const earth = scene.byId.get('earth');
  const sun = scene.nodes.find((n) => n.cfg.kind === 'star');
  state.orbiterDraw = [];
  if (!earth) return;
  for (const o of orbiters.slice()) {
    if (reentered(o, state.tDays)) { removeOrbiter(o.id); continue; }
    const node = scene.byId.get(o.id) || (addOrbiterNode(o), scene.byId.get(o.id));
    const st = orbiterAt(o, state.tDays);
    if (!Number.isFinite(st.altM)) continue;              // never draw a NaN
    const pE = scenePos(o, state.tDays, st);
    node.position = add(earth.position, quatRotate(earth.rotation, pE));
    const lit = sun ? sunlit(node.position, sun.position, scene) : 1;
    orbiterLit.set(o.id, lit);
    stepPower(o, state.tDays, lit);
    state.orbiterDraw.push({ id: o.id, pos: pE, ring: state.showOrbits ? sceneRing(o, state.tDays) : null,
      color: KIND_COLOR[o.kind] || KIND_COLOR.satellite, focused: state.mode === 'orbit' && orbit.followId === o.id });
  }
}
let orbiterUiAt = 0, orbiterSaveAt = 0;
function refreshOrbiterUi(now) {
  if (now - orbiterUiAt < 400) return;                    // numbers twice a second: plenty
  orbiterUiAt = now;
  const items = orbiters.map((o) => ({ o, s: orbiterSummary(o, state.tDays, orbiterLit.get(o.id) ?? 1),
    focused: state.mode === 'orbit' && orbit.followId === o.id }));
  orbiterPanel.update(items);
  const f = items.find((x) => x.focused);
  if (f) hud.setInfo(orbiterInfoHtml(f.o, f.s, KIND_TR[f.o.kind]));
  if (now - orbiterSaveAt > 10000 && orbiters.length) { orbiterSaveAt = now; saveOrbitersNow(); }   // battery, clock
}

// Lock the drawn trajectory once the flight reaches a terminal state (scene/trajectory.js).
function lockPaths() {
  const kind = terminalOf(flight.events, flight.doneMsg || null, flight.orbit);
  if (!kind || !flight.paths || flight.paths.frozen) return;
  const P = flight.paths;
  freezePaths(P, kind, flight.clock && Number.isFinite(P.predT) ? flightDays(flight.clock.tDays0, P.predT) : NaN);
  flight.terminal = kind;
}
// A finished flight holds the scene at its last physics time (the vehicle's last pose stays where
// it was); the user's ▶ or a rate hands the time back to the scene clock, from that moment on.
function releaseFlightClock() {
  if (!flight.clock || !flight.finished) return;   // starting or live: the physics owns the clock
  flight.clock = null;
  state.paused = false;
  hud.refreshTime();
}
// A flight whose physics is still running (the server's clock can be paused or re-paced).
function flightLive() {
  return Boolean(flight.placementId && flightLink.running && !flight.finished);
}
async function setFlightClock(body) {
  if ('paused' in body) flight.paused = body.paused;
  if ('speed' in body) flight.speed = body.speed;
  hud.refreshTime();
  refreshTelemetry();
  try {
    const st = await flightLink.setClock(body);
    if (st && st.speed != null) flight.speed = st.speed;     // what the server actually runs (clamps)
  } catch (err) {
    flight.status = `Hata: saat ayarlanamadı (${err.message})`;
  }
  refreshTelemetry();
}

const placePanel = createPlacePanel(hud.placeRoot, {
  addOptions: [
    { value: 'vehicle:current', label: 'Araç · mevcut tasarım' },
    ...Object.entries(presets).map(([k, p]) => ({ value: `vehicle:${k}`, label: `Araç · ${p.name}` })),
    ...Object.entries(placementTypes).filter(([k]) => k !== 'vehicle').map(([k, t]) => ({ value: k, label: t.label })),
  ],
  getList: () => placements,
  getSelected: () => place.selectedId,
  describe,
  onArm: (value) => (value && value.startsWith('vehicle:') ? putOnPad(value.slice(8)) : arm(value)),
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
  onAim: (id) => arm(null, null, id),
  onFocus: focusPlacement,
  onRemove: (id) => {
    const p = placements.find((q) => q.id === id);
    if (!p) return;
    if (isCurrent(p)) return placePanel.setHint('Tasarlanan araç ana üsteki rampada kalır; başka bir aracı "Rampaya koy" ile koyabilirsin');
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
const EXHAUST_TR = {
  off: 'kapalı', nominal: 'nominal', overexpanded: 'aşırı genişlemiş', underexpanded: 'az genişlemiş',
  underexpanded_vacuum: 'vakum alevi', sputtering_flameout: 'teklemede (yakıt bitiyor)',
  fuel_leak_vent: 'sızıntı tahliyesi', cutoff_meco: 'kesildi',
};
const ON_SCREEN_S = 90; // a flight plays at least 2x real time and in at most ~90 s
const trn = (v, d) => (Number.isFinite(v) ? trNum(v, d) : '–');
// The flown rocket carries a space-station module (payload named so, as physics/orbiter.py decides).
function flownPayloadIsStation() {
  const node = nodeOfPlacement(flight.placementId);
  const v = node ? node.cfg.flightVisual || (node.cfg.analysis ? presetOfNode(node) : design) : design;
  const STATION = /istasyon|station|modül|module/i;
  return Boolean(v && ((v.components || []).some((c) => c.type === 'payload' && STATION.test(c.name || '')) || STATION.test(v.name || '')));
}

const flightLink = createFlightLink({
  // The nominal flight, computed by the server before lift-off: drawn as the planned path while
  // the engines burn (updatePaths), so nothing is re-predicted frame by frame.
  nominal(n) {
    flight.nominal = n.path_t && n.path_enu3 ? { t: n.path_t, enu3: n.path_enu3 } : null;
  },
  frame(f) {
    if (!flight.placementId || flight.landed) return; // reset or down: later frames are dropped
    // physics/ground.py stops every flight on the surface (touchdown event, logged before this frame).
    const td = flight.events.find((e) => e.kind === 'proximity' && e.event === 'touchdown');
    if (td) {
      flight.landed = td.outcome === 'crash' ? `Yere çakıldı (${trNum(td.t, 1)} s, ${trNum(td.speed, 0)} m/s)`
        : `Yere indi (${trNum(td.t, 1)} s, ${trNum(td.impact_mps ?? td.speed, 1)} m/s${td.outcome === 'hard landing' || td.terminal === 'hard_impact' ? ', sert' : ''})`;
    }
    if (flight.clock) state.tDays = flightDays(flight.clock.tDays0, f.t);   // same t_sim as the pose below
    const firstProp = f.propulsion && !(flight.last && flight.last.propulsion);
    const chuteKey = f.recovery ? f.recovery.stages.map((s) => s.state).join() : '';
    const chutesChanged = chuteKey !== flight.chuteKey;
    flight.chuteKey = chuteKey;
    flight.last = f;
    if (firstProp || chutesChanged) placePanel.renderExtra(); // leak / cutoff / parachute buttons
    flight.pose = { enuM: f.enu3 || f.enu, nose: f.axes_enu[0], side: f.axes_enu[1], birds: flight.birds };
    const p = placements.find((q) => q.id === flight.placementId);
    const node = p && scene.byId.get(nodeIdOf(p));
    if (node && node.cfg.ground) {
      node.cfg.ground.flight = flight.pose;
      updateFx(node, f);
    }
    if (flight.status === 'Fizik motoru hesaplıyor…') flight.status = 'Uçuyor';
    if (td && node && !flight.wreck) makeWreck(node, f);
    lockPaths();                                         // touchdown / impact: the track ends here
    if (td) logTerminal();
    flight.prevFrame = f;
    if (!flight.allFins && Array.isArray(f.parts)) flight.allFins = [...f.parts];
    refreshTelemetry();
    refreshStress(Boolean(td));
  },
  event(e) {
    flight.events.push(e);
    flightLog.event(e, logCtx(), eventText(e));
    if (e.kind === 'impact' && /bird/.test(e.label || '') && birdsOn()) {        // the drawn bird gets hit
      const f = flight.last, vel = f && f.axes_enu ? f.axes_enu[0].map((c) => c * (f.speed || 0)) : null;
      birdHit(flight.birds, e, flight.pose, state.fxS, vel);
    }
    if (e.kind === 'staging') for (let k = 1; k <= e.stage; k++) flight.hidden.add(k); // jettisoned meshes
    if (e.kind === 'orbit') flight.orbit = e;
    // fairing halves and (at deployment) the spent upper stage leave: hide their meshes by physics part name
    if ((e.kind === 'separation' || e.kind === 'deploy') && e.parts) for (const n of e.parts) flight.hiddenNames.add(n);
    lockPaths();                                         // structural breakup: the track ends here
    if (e.kind === 'breakup' || (e.kind === 'proximity' && e.event === 'touchdown')) logTerminal();
    refreshTelemetry();
    refreshStress(true);
  },
  done(d) {
    flight.finished = true;
    flight.doneMsg = d || {};
    if (d && d.orbiter) spawnOrbiter(d.orbiter);         // the satellite / station module stays in orbit
    lockPaths();                                         // mission complete, aborted or out of time
    logTerminal();
    flight.paused = false;
    hud.refreshTime();
    flight.status = `${flight.landed || (d.stopped ? 'Durduruldu' : 'Uçuş bitti')}, teşhis hesaplanıyor…`;
    refreshTelemetry();
  },
  report(r) {
    flight.report = r.text || '';
    flight.report2 = r;
    if (flight.design === MINE) {
      flightFindings = r.findings || [];
      refreshFindings();
    }
    refreshTelemetry();
    refreshStress(true);
    flight.status = `${flight.landed || 'Uçuş bitti'}${r.anomaly ? ': sapma bulundu' : ''}`;
  },
  error(e) {
    flight.status = `Hata: ${e.reason}`;
  },
  end: () => placePanel.renderExtra(),
});
refreshFindings();
checkDesign();
if (!placements.find(isCurrent)) {
  standOnPad();
  commit();
}
Promise.all([flightLink.config(), flightLink.designs(), flightLink.weathers()]).then(([c, designs, weathers]) => {
  Object.assign(flight, { config: c, designs, weathers });
  if (flight.design !== MINE && designs.length && !designs.some((d) => d.name === flight.design)) flight.design = designs[0].name;
  placePanel.render();
});

// Flight console log (ui/flightLog.js): compact lines, merged repeats, one terminal summary, 200 lines.
const flightLog = createFlightLog({ cap: 200, throttleS: 5 });
let logFilter = 'ALL', logDrawn = -1;
function logCtx() {
  const f = flight.last;
  const phase = !f ? '' : f.chute > 0 ? 'paraşüt' : f.thrust_kn > 0 ? 'motorlu' : 'süzülme';
  return contextOf({ speed: state.simRate === 'auto' ? 'auto' : flight.speed, phase,
    layer: f && f.atm ? LAYER_TR[f.atm.layer] || f.atm.layer : '', soi: soiName(soiBodyOf(flight.events)) });
}
// The single summary line once the flight reaches a terminal state (scene/trajectory.js terminalOf).
function logTerminal() {
  if (flightLog.ended) return;
  const kind = terminalOf(flight.events, flight.doneMsg || null, flight.orbit);
  if (!kind) return;
  const f = flight.last, td = flight.events.find((e) => e.kind === 'proximity' && e.event === 'touchdown');
  const br = flight.events.find((e) => e.kind === 'breakup');
  const detail = td ? `${trn(td.impact_mps ?? td.speed, 1)} m/s` : br ? `${trn((br.alt || 0) / 1000, 1)} km`
    : kind === 'mission_complete' && flight.orbit ? `${trn(flight.orbit.perigee_km, 0)} × ${trn(flight.orbit.apogee_km, 0)} km`
      : f ? `irtifa ${trn(f.alt / 1000, 1)} km` : '';
  const t = td ? td.t : br ? br.t : f ? f.t : 0;
  flightLog.end(kind, { t, ctx: logCtx(), detail });
}
function refreshLog(force = false) {
  const out = hud.placeRoot.querySelector('[data-out=flog]');
  if (!out || (!force && logDrawn === flightLog.version)) return;   // unchanged: no DOM work
  logDrawn = flightLog.version;
  out.innerHTML = flightLogHtml(flightLog, logFilter);
  const ol = out.querySelector('.flog-lines');
  if (ol) ol.scrollTop = ol.scrollHeight;
}
const soiName = (b) => (b === 'earth' ? '' : SOI_TR[b] || b);
const SOI_TR = { earth: 'Dünya', moon: 'Ay', sun: 'Güneş', venus: 'Venüs', mars: 'Mars' };
function eventText(e) {
  switch (e.kind) {
    case 'soi': return `Etki küresi geçişi: ${SOI_TR[e.from] || e.from} → ${SOI_TR[e.to] || e.to} (baskın kütle çekimi), ${trn(e.r_rel_km, 0)} km, ${trn(e.v_rel_kms, 2)} km/s`;
    case 'impact':
      if (e.zone) {                                     // bird strike (physics/birds.py): zone, energy, diagnosis
        const why = e.fractured ? `${ZONE_TR[e.zone] || e.zone} bağlantısı kırıldı (${e.part})`
          : e.severity === 'CRIT' ? `enerji ${trn(BIRD_CRIT_KJ, 0)} kJ sertifika sınırını aşıyor` : 'yapı dayandı';
        return `Kuş çarpması: ${ZONE_TR[e.zone] || e.zone} · ${trn(e.energy_kJ, 1)} kJ (${trn(e.bird_mass, 1)} kg, ${trn(e.rel_speed, 0)} m/s bağıl, ${trn(e.alt_m, 0)} m) · teşhis: ${why}`;
      }
      return `${IMPACT_NAMES[e.label] || e.label} (${e.part})${e.fractured ? ', kırıldı' : ''}`;
    case 'detach': return `Parça koptu (${e.part})`;
    case 'aero_overload': return `Aerodinamik aşırı yük, ${e.part} koptu`;
    case 'rail_exit': return `Rampadan çıkış: ${trn(e.speed, 1)} m/s, rüzgâr ${trn(e.wind_mps, 1)} m/s, hücum ${trn(e.aoa_deg, 1)}°`;
    case 'crew': return `Yolcu ${e.passenger}: ${SEVERITY[e.severity] || e.severity} (${e.cause})`;
    case 'recovery': {
      if (e.state === 'none') return 'Paraşüt komutu: açılacak paraşüt kalmadı';
      const name = e.label || e.stage, q = Number.isFinite(e.q_kpa) ? `q ${trn(e.q_kpa, 2)} kPa` : '';
      const lim = Number.isFinite(e.max_q_kpa) ? ` / sınır ${trn(e.max_q_kpa, 2)} kPa` : '';
      const how = e.manual ? 'elle' : 'otomatik';
      const head = `${name} ${how} açıldı: ${trn(e.alt, 0)} m, ${trn(e.speed, 1)} m/s, ${q}${lim}`;
      return e.state === 'torn' ? `${head} · AŞIRI q: paraşüt yırtıldı, sürükleme alanının ¼'ü kaldı`
        : e.state === 'overload' ? `${head} · aşırı yük: paraşüt zorlandı` + (e.before_apogee ? ' (tepe noktasından önce)' : '')
          : e.before_apogee ? `${head} · tepe noktasından önce` : head;
    }
    case 'chute_command': return 'Paraşüt komutu verildi (elle)';
    case 'clock': return e.reason === 'cpu'
      ? `Zaman hızlandırma sınırlandı: işlemci ${trn(e.achieved_speed, 1)}× yetişiyor (istenen ${trn(e.requested_speed, 0)}×); fizik adımı aynı`
      : e.reason === 'max_speed' ? `Zaman hızlandırma ${trn(e.speed, 0)}× ile sınırlandı (istenen ${trn(e.requested_speed, 0)}×)`
        : e.reason === 'anomaly' ? `Benzetim uyarısı (${e.what}): ${e.text}` : e.text;
    case 'weather': return `Hava değişiyor: ${e.label}${e.ramp_s > 0 ? ` (${trn(e.ramp_s, 0)} s içinde)` : ''}`;
    case 'icing': return `Buzlanma: ${trn(e.ice_kg, 2)} kg buz`;
    case 'leak': return `Yakıt sızıntısı: ${e.tank}, ${trn(e.rate, 2)} kg/s`;
    case 'cutoff': return e.label === 'orbit insertion' ? `Yörüngeye giriş: motor kesildi, ${trn(e.propellant_left, 0)} kg yakıt kaldı`
      : `Motor kesildi (MECO), ${trn(e.propellant_left, 1)} kg yakıt kaldı`;
    case 'flameout': return e.stage ? `${e.stage}. kademe söndü (yakıt bitti)` : `Motor söndü: ${(e.empty || []).join(', ')} bitti`;
    case 'separation': return e.sep === 'fairing'
      ? `Burun kaplaması (fairing) atıldı: ${(e.entities || []).length} parça, ${trn(Math.abs(e.dm), 0)} kg`
      : `Ayrılma: ${e.label}`;
    case 'deploy': return `${flownPayloadIsStation() ? 'Uzay istasyonu modülü' : 'Uydu'} ayrıldı: ${trn(e.handoff ? e.handoff.mass : 0, 0)} kg` +
      (e.handoff ? `, ${trn(e.handoff.perigee_km, 0)} × ${trn(e.handoff.apogee_km, 0)} km, dönme ${trn(e.handoff.tipoff_dps, 2)}°/s` : '');
    case 'ignition': return `${e.stage}. kademe ateşlendi`;
    case 'staging': return `Kademe ayrılması: ${e.stage}. kademe atıldı (${trn(Math.abs(e.dm), 0)} kg), ${e.next_stage}. kademe ateşlendi`;
    case 'orbit': return `Yörünge: ${trn(e.perigee_km, 0)} × ${trn(e.apogee_km, 0)} km, eğim ${trn(e.inclination_deg, 1)}°` +
      (e.orbit === 'orbit' ? '' : ' (yerberi atmosferde: geri düşer)');
    case 'throttle': return `Gaz kısma başladı (${e.reason.startsWith('max_q') ? 'Max-Q' : e.reason.startsWith('max_g') ? 'G sınırı' : e.reason}), q ${trn(e.q_kpa, 1)} kPa`;
    case 'exhaust': return `Egzoz: ${EXHAUST_TR[e.regime] || e.regime}`;
    case 'proximity':
      if (e.event === 'touchdown') {
        const o = { landing: 'yumuşak iniş', 'hard landing': 'sert iniş', crash: 'çarpma' }[e.outcome] || e.outcome;
        const sink = e.impact_mps != null && Math.abs(e.impact_mps - e.speed) > 0.05
          ? ` (çarpma ${trn(e.impact_mps, 1)} m/s: iniş ${trn(Math.abs(e.vertical_speed), 1)} m/s + rüzgârla sürüklenme)` : '';
        const safe = e.safe_mps != null ? ` · güvenli ≤ ${trn(e.safe_mps, 1)} m/s` : '';
        const kj = e.impact_energy_kJ != null ? ` · ${e.impact_energy_kJ < 1 ? `${trn(e.impact_energy_kJ * 1000, 0)} J` : `${trn(e.impact_energy_kJ, 0)} kJ`}` : '';
        return `Yere temas: ${trn(e.speed, 1)} m/s${sink}, ${o}${e.terminal ? ` [${e.terminal}]` : ''}${safe}${kj}`;
      }
      return e.event === 'collision' ? `Çarpışma: ${e.hazard}` : `Yakın geçiş: ${e.hazard}, ${trn(e.distance, 0)} m`;
    default: return e.label || e.kind;
  }
}

// Tank ids are slugs of the part names ("2__kademe_tankı_lox" -> "2. kademe tankı LOX").
const tankName = (k) => k.replace(/__/g, '. ').replace(/_/g, ' ').replace(/ (lox|fuel)$/, (m, r) => (r === 'lox' ? ' LOX' : ' yakıt'));
const LAYER_TR = { troposphere: 'troposfer', stratosphere: 'stratosfer', mesosphere: 'mezosfer',
  thermosphere: 'termosfer', exosphere: 'ekzosfer' };
const REGIME_TR = { continuum: 'sürekli', slip: 'kaygan', transitional: 'geçiş', 'free molecular': 'serbest moleküler' };

function telemetryHtml() {
  const f = flight.last;
  const lines = flight.status ? [esc(flight.status)] : [];
  if (f && flightLive()) {
    const rate = flight.speed > 0 ? `${trn(flight.speed, flight.speed < 10 ? 1 : 0)}×` : 'en hızlı';
    lines.push(flight.paused
      ? `<strong>❚❚ Duraklatıldı</strong> · fizik, yönelim, Dünya ve hava t = ${trn(f.t, 1)} s'de bekliyor`
      : `zaman ${rate}${f.clock && f.clock.clamped === 'cpu' ? ' (işlemci sınırında)' : ''}`);
  }
  if (f) {
    const down = f.enu ? Math.hypot(f.enu[0], f.enu[1]) / 1000 : 0;
    lines.push(`t ${trn(f.t, 1)} s · irtifa ${trn(f.alt / 1000, 2)} km · menzil ${trn(down, 1)} km · hız ${trn(f.speed, 0)} m/s` +
      (f.mach != null ? ` (Mach ${trn(f.mach, 2)})` : ''),
      `itki ${trn(f.thrust_kn, 2)} kN · kütle ${trn(f.mass, 1)} kg · q ${trn(f.q_kpa, 1)} kPa · eğim ${trn(f.elev_deg, 1)}° · hücum ${trn(f.aoa_deg, 1)}°` +
      (f.wind != null ? ` · rüzgâr ${trn(f.wind, 1)} m/s` : ''),
      `yanal yük ${trn(Math.hypot(f.load_y || 0, f.load_z || 0), 2)} g · nominalden sapma ${trn(f.dev ? Math.hypot(...f.dev) : 0, 0)} m · ` +
      `KM kayması ${trn(f.cm_mm ? Math.hypot(...f.cm_mm) / 1000 : 0, 2)} m`);
    const at = f.atm;
    if (at) lines.push(`katman: ${LAYER_TR[at.layer] || at.layer} · ${trn(at.T, 0)} K · ` +
      `ρ ${at.rho > 0 ? at.rho.toExponential(2).replace('.', ',') : '0'} kg/m³ · akış: ${REGIME_TR[at.regime] || at.regime}` +
      (at.heat_kw_m2 >= 0.1 ? ` · ısı akısı ${trn(at.heat_kw_m2, 1)} kW/m²` : ''));
    const pf = f.propulsion;
    if (pf) {
      const lim = pf.throttle_limit ? ` (${pf.throttle_limit.startsWith('max_q') ? 'Max-Q' : pf.throttle_limit.startsWith('max_g') ? 'G sınırı' : pf.throttle_limit})` : '';
      lines.push((pf.stages > 1 ? `${pf.stage}/${pf.stages}. kademe · ` : '') + `motor: ${EXHAUST_TR[pf.regime] || pf.regime}` +
        (pf.intensity > 0 ? ` · gaz %${trn(100 * pf.throttle, 0)}${lim} · Isp ${trn(pf.isp, 0)} s` : '') +
        (pf.slosh > 0.001 ? ` · çalkalanma ${trn(pf.slosh * 100, 0)} cm` : '') + (pf.leak > 0 ? ` · sızıntı ${trn(pf.leak, 1)} kg/s` : ''),
        'tanklar: ' + Object.entries(pf.tanks).filter(([, v]) => v.fill > 0 || pf.stages === 1).map(([k, v]) => `${esc(tankName(k))} %${trn(100 * v.fill, 0)}`).join(' · '));
    }
    if (f.msl != null && Math.abs(f.msl - f.alt) > 1) lines.push(`deniz seviyesinden ${trn(f.msl / 1000, 2)} km · yerden ${trn((f.agl ?? f.alt) / 1000, 2)} km (rampa ${trn(f.msl - f.alt, 0)} m)`);
    const pr = flight.paths && flight.paths.pred;
    if (pr && f.alt > 200) {
      const el = pr.el, km = (m) => trn(m / 1000, 0);
      lines.push(pr.orbit
        ? `anlık yörünge: Ap ${km(el.ra - R_PHYS)} km · Pe ${km(el.rp - R_PHYS)} km · eğim ${trn(el.inc, 1)}° · periyot ${trn(el.period / 60, 1)} dk`
        : `serbest düşüş tahmini (sürtünmesiz): ${pr.apo ? `tepe ${km(pr.apo.altM)} km · ` : ''}` +
          (pr.impact ? `düşüş t+${trn(pr.impact.t, 0)} s` : el.bound ? 'yörüngeye yakın' : 'kaçış yörüngesi') + ` · eğim ${trn(el.inc, 1)}°`);
    }
    if (f.chute > 0) lines.push(`paraşüt açık: ${trn(f.chute, 1)} m²`);
    if (f.recovery) lines.push(`paraşütler: ${f.recovery.stages.map((s) => `${esc(s.label)} ${CHUTE_STATE[s.state] || s.state}`).join(' · ')}`);
    if (flight.orbit) lines.push(`<strong>${esc(eventText(flight.orbit))}</strong>`);
    const c = f.crew;
    if (c) lines.push(`yolcu: ${trn(c.g, 2)} g · doz ${trn(c.dose, 1)} · ${SEVERITY[c.worst] || c.worst}${c.chute > 0 ? ' · paraşüt açık' : ''}`);
  }
  if (flight.report) {
    lines.push(`<details><summary>Teşhis raporu</summary><pre class="report">${esc(flight.report)}</pre></details>`);
  }
  return lines.join('<br>');
}

// Only the text: the buttons stay put so a click is not lost to a redraw (20 frames/s).
function refreshTelemetry() {
  const out = hud.placeRoot.querySelector('[data-out=telemetry]');
  if (out && place.selectedId === flight.placementId) out.innerHTML = telemetryHtml();
  refreshLog();
}

// The weather a launch from placement p would get.
function weatherFor(p) {
  if (flight.weather === 'site') return siteClimate(p).weather;
  return flight.weather === 'scene' ? windToWeather(placements, p.dir, earthCfg.realRadiusKm * 1000) || 'calm' : flight.weather;
}
// The launch site's typical climate (scene/climate.js), placed winds over the pad on top.
function siteClimate(p) {
  const [lon, lat] = dirToLatLon(...p.dir);
  return siteWeather(climateAt(lat, lon, p.heightM || 0), windToWeather(placements, p.dir, earthCfg.realRadiusKm * 1000));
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
    const note = flight.weather === 'site' ? siteClimate(p).lines.join(' · ')
      : flight.weather !== 'scene' ? ''
      : w === 'calm' ? 'Rampanın üstünde rüzgâr yok: sakin hava.'
        : `Rampada ${trNum(w.surface_wind_mps, 1)} m/s, ${Math.round(w.wind_from_deg)}° yönünden, ${Math.round(w.shear_layers[0].alt_m / 0.9)} m'ye kadar` +
          (w.gust_sigma_mps ? `, türbülans σ ${trNum(w.gust_sigma_mps, 1)} m/s` : '') + '. Dikey açı motora gitmez.';
    const own = isCurrent(p) ? [[MINE, `${design.name} (tasarımım)`]] : [];
    setup = select('design', 'Fizik aracı', [...own, ...flight.designs.map((d) => [d.name, d.label])], flight.design) +
      select('weather', 'Hava', [['scene', 'Sahnedeki rüzgâr'], ['site', 'Konuma göre (iklim)'], ...flight.weathers.map((x) => [x.name, x.label])], flight.weather) +
      (note ? `<p class="muted">${esc(note)}</p>` : '');
  }
  const cmds = live
    ? [btn('stop', 'Durdur'), select('birdzone', 'Kuş →', Object.entries(ZONE_TR), flight.birdZone),
      btn('bird', 'Kuş çarpması', '1,8 kg kuş seçilen bölgeye uçar ve çarpar'),
      btn('debris', 'Enkaz', '5 g, 3 km/s sıyırma'), btn('detach', 'Kanatçık kopar'),
      ...(flight.last && flight.last.propulsion ? [btn('leak', 'Yakıt sızıntısı', 'besleme tankında 2 kg/s sızıntı'), btn('cutoff', 'Motoru kes', 'MECO: motor şimdi kapanır')] : []),
      ...(stowedChute() ? [btn('chute', `Paraşütü aç: ${stowedChute().label}`, 'Sıradaki katlı paraşüt şimdi açılır; q sınırının üstünde aşırı yüklenir, 2 katında yırtılır')] : [])]
    : [btn('launch', mine && flight.pose ? 'Yeniden fırlat' : 'Fırlat (fizik)', 'physics/ bu tasarımı bu noktanın enleminden ve seçilen havada uçurur'),
      ...(mine && flight.pose ? [btn('reset', 'Rampaya al')] : [])];
  const dmg = mine && flight.wreck ? damageCard(flight.wreck.damage, flight.wreck.vehicle) : '';
  return `<h4>Fizik uçuşu</h4>${setup}<div class="cmds">${cmds.join('')}</div><p class="telemetry" data-out="telemetry" aria-live="polite">${mine ? telemetryHtml() : ''}</p>${mine ? flogBox() : ''}${dmg}`;
}
function flogBox() {
  logDrawn = flightLog.version;
  return `<div class="flog" data-out="flog" role="log" aria-label="Uçuş günlüğü">${flightLogHtml(flightLog, logFilter)}</div>`;
}

// The selected physics design's own model, before launch too (ui/server.py config → "visual").
const configCache = new Map();
async function configOf(name) {
  if (!configCache.has(name)) configCache.set(name, await flightLink.config(name));
  return configCache.get(name);
}
function setVisual(name, cfg) {
  const vis = cfg && cfg.visual;
  const an = vis ? analyzeDesign(vis) : null;
  if (!an || !an.ok) return false;
  const key = `flight:${name}`;
  if (renderer && !renderer.hasVehicle(key)) renderer.setVehicle(buildRocketMesh(vis, an), key);
  flight.visual = { key, an, vis };
  updateActiveVehicle();
  return true;
}
async function previewDesign(p) {
  if (flightLink.running || (flight.placementId && flight.pose)) return;   // a flight owns the model now
  if (p.type === 'vehicle') place.shownId = p.id;                        // the previewed rocket is the one shown
  const name = flight.design === MINE && !isCurrent(p) ? (flight.designs[0] || {}).name : flight.design;
  if (name === MINE || !name) {
    flight.visual = null;
    flight.previewId = null;
    return updateActiveVehicle();
  }
  const cfg = await configOf(name).catch(() => null);
  if (flight.design !== name && !(flight.design === MINE && !isCurrent(p))) return;   // changed meanwhile
  flight.previewId = p.id;
  if (!setVisual(name, cfg)) {
    flight.visual = null;
    updateActiveVehicle();
  }
}

// The start screen's vehicle type (form2 startScreen "Araç cinsi") is the physics vehicle to fly:
// shown on the pad at once (previewDesign) when the server lists it.
function chooseVehicle(name) {
  if (!name || name === UAV_KIND) return;          // the drone is not a rocket design
  flight.design = name;
  const p = placements.find(isCurrent);
  if (p && flight.designs.some((d) => d.name === name)) previewDesign(p);
  placePanel.renderExtra();
}
// The next parachute stage still folded (ui/server.py _recovery_frame), or null.
function stowedChute() {
  const r = flight.last && flight.last.recovery;
  return (r && flightLive() && r.stages.find((s) => s.state === 'stowed')) || null;
}
function physicsVehicleName() {
  if (flight.design === MINE) return `${design.name} (tasarımım)`;
  const d = flight.designs.find((x) => x.name === flight.design);
  return d ? d.label : flight.design;
}

// After touchdown (test4): the damage the touchdown did (scene/damage.js), the wreck model lying
// where it came down (design/rocketMesh.js buildWreckMesh) and the wreck site: scorch, crater,
// smoke, fire (scene/flightFx.js setWreck, drawn by renderer _drawFx on the animation clock).
function makeWreck(node, f) {
  const c = node.cfg, an = c.analysis || analysis;
  const des = c.flightVisual || (c.analysis ? presetOfNode(node) : design);
  if (!an || !an.ok || !des) return;
  const s = state.fxS, prev = flight.prevFrame;
  const fx = createFlightFx(vehicleGeom(des, an), {}, null);
  if (prev && prev.t < f.t) fxFrame(fx, prev, s - (f.t - prev.t));
  fxFrame(fx, f, s);
  const td = flight.events.find((e) => e.kind === 'proximity' && e.event === 'touchdown');
  fxEvent(fx, td, s);                                       // dust, chips, sparks by how hard it hit
  const finParts = [...new Set(flight.events.filter((e) => e.part && /^fin/i.test(e.part)).map((e) => e.part))];
  const damage = assessDamage({ design: des, analysis: an, events: flight.events, nose: f.axes_enu[0],
    fuelLeft: fuelLeftIn(f), finParts });
  if (!damage) return;
  setWreck(fx, damage, s);
  fx.trail = [];                                            // our own trails and paths stay (updatePaths)
  fx.nominal = [];
  fx.noCompass = true;
  // lying on the ground under the last pose: drop it by its height above the terrain (agl)
  const lastZ = (f.enu3 || f.enu)[2];
  fx.wreck.pose.enuM[2] += lastZ - Math.max(f.agl || 0, 0);
  const key = `wreck@${flight.placementId}`;
  if (renderer) renderer.setVehicle(buildWreckMesh(des, an, damage), key);
  flight.wreck = { key, damage, vehicle: { design: des, analysis: an }, prevKey: c.meshKey };
  flight.pose = { ...fx.wreck.pose, fx };
  c.meshKey = key;
  if (c.ground) c.ground.flight = flight.pose;
  // camera down to the wreck: close enough to see the damage, wide enough for the smoke
  if (state.mode === 'orbit' && orbit.followId === c.id) orbit.targetDistance = Math.max(c.radius * 7, orbit.minDistance);
  placePanel.renderExtra();
}

// The drawn bird of the player's strike (scene/birdStrike.js), made for the flown vehicle on first use.
function birdsOn() {
  if (flight.birds) return true;
  const node = nodeOfPlacement(flight.placementId);
  const an = node && (node.cfg.analysis || analysis);
  const des = node && (node.cfg.flightVisual || (node.cfg.analysis ? presetOfNode(node) : design));
  if (!an || !an.ok || !des) return false;
  flight.birds = createBirdStrike(vehicleGeom(des, an));
  if (flight.pose) flight.pose.birds = flight.birds;
  return true;
}
function resetFlight() {
  flightLog.clear();
  if (flightLink.running) flightLink.stop();
  if (flight.wreck) {
    const node = nodeOfPlacement(flight.placementId);
    if (node) node.cfg.meshKey = flight.wreck.prevKey;
  }
  for (const n of scene.nodes) delete n.cfg.fx;
  Object.assign(flight, { birds: null, placementId: null, pose: null, last: null, events: [], status: '', report: '', landed: '',
    hidden: new Set(), hiddenNames: new Set(), report2: null, orbit: null, visual: null, paths: null, nominal: null, clock: null, doneMsg: null, terminal: null, handedOff: null,
    paused: false, finished: false, speed: 0, autoSpeed: 0, wreck: null, prevFrame: null,
    stress: createStressTrack(), allFins: null, crewTolG: 0, chuteKey: '' });
  updateActiveVehicle();
  refreshStress(true);
}

// Damage schematic (ui/stressHud.js): every component of the flown vehicle coloured by its live
// load from the physics frame (scene/componentStress.js), at most 10 times a second.
function flownVehicle(node) {
  const c = node.cfg, an = c.analysis || analysis;
  const des = c.flightVisual || (c.analysis ? presetOfNode(node) : design);
  return an && an.ok && des && des.components && des.components.length === an.layout.length ? { design: des, analysis: an } : null;
}
function refreshStress(force = false) {
  const now = performance.now();
  if (!force && now - (flight.stressAt || 0) < 100) return;
  flight.stressAt = now;
  const stressHud = flight.stressHud || (flight.stressHud = createStressHud(document.getElementById('stress')));
  const node = flight.placementId && flight.last ? nodeOfPlacement(flight.placementId) : null;
  const vehicle = flight.wreck ? flight.wreck.vehicle : node && flownVehicle(node);
  if (!vehicle) return stressHud.hide();
  const res = componentStress({
    design: vehicle.design, frame: flight.last, events: flight.events, track: flight.stress,
    allFins: flight.allFins || [], hiddenStages: flight.hidden,
    hiddenNames: new Set([...flight.hiddenNames].map(stressSlug)),
    landing: flight.wreck ? flight.wreck.damage : null,
    findings: (flight.report2 && flight.report2.findings) || [], crewTolG: flight.crewTolG,
  });
  stressHud.update(res, vehicle);
}

// Effects drawn by the renderer (_drawFlightFx) from a telemetry frame: plume, leak, chute, trail,
// jettisoned stages and the CM offset (the pose is the physics CM, the mesh origin the dry one).
// A separated piece (fairing half, spent stage) in Earth's frame, from its pad-relative offset.
function piecePos(node, earth, enu3) {
  if (!earth || !node.cfg.ground) return null;
  const cfg = { ground: { ...node.cfg.ground, liftM: 0, flight: { enuM: enu3, nose: [0, 0, 1], side: [1, 0, 0] } } };
  return quatRotate(quatConjugate(earth.rotation), sub(groundPose(cfg, earth).position, earth.position));
}
const presetOfNode = (node) => {
  const p = placements.find((q) => q.id === node.cfg.id);
  return (p && presets[p.vehicle]) || { components: [] };
};
function updateFx(node, f) {
  const an = node.cfg.analysis || analysis;
  if (!an || !an.ok) return;
  const pos = an.layout || [];
  const comps = (node.cfg.flightVisual || (node.cfg.analysis ? presetOfNode(node) : design)).components || [];
  const stage = f.propulsion ? f.propulsion.stage : 1;
  const engines = comps.map((c, i) => [c, pos[i]]).filter(([c, q]) => c.type === 'engine' && q && (c.stage || 1) >= stage);
  const eng = engines.length ? engines.reduce((a, b) => (a[1].xBase < b[1].xBase ? a : b)) : null;
  const tanks = comps.map((c, i) => [c, pos[i]]).filter(([c, q]) => c.type === 'tank' && q && (c.stage || 1) >= stage);
  const cm0 = an.totals.cmX;
  const earth = scene.byId.get('earth');
  const thrustK = f.thrust_kn > 0 ? Math.min(f.thrust_kn / Math.max(an.stages[0].thrust / 1000, 1e-3), 1.5) : 0;
  node.cfg.fx = {
    plume: f.propulsion ? { intensity: f.propulsion.intensity, expansion: f.propulsion.expansion, regime: f.propulsion.regime }
      : thrustK > 0 ? { intensity: thrustK, expansion: 1, regime: 'nominal' } : null,
    leak: Boolean(f.propulsion && f.propulsion.leak > 0),
    leakX: tanks.length ? tanks[0][1].xBase + 0.5 * (tanks[0][0].length || 1) - cm0 : 0,
    chute: f.chute || 0,
    hideStages: flight.hidden,
    hideNames: flight.hiddenNames,
    pieces: (f.pieces || []).map((pc) => piecePos(node, earth, pc.enu3)).filter(Boolean),
    cmB: f.cm_mm ? f.cm_mm.map((v) => v / 1000) : null,
    nozzleX: (eng ? eng[1].xBase : 0) - cm0,
    nozzleR: eng ? Math.max((eng[0].diameter || an.totals.maxDiameter || 1) * 0.4, 0.05) : an.totals.maxDiameter * 0.3,
    noseX: an.totals.length - cm0,
    radius: (an.totals.maxDiameter || 1) / 2,
    length: an.totals.length,
    trailBody: 'earth',
  };
  if (earth) node.cfg.fx.paths = updatePaths(node, earth, f);
}

// --- Flight paths (renderer _drawFlightFx draws them as ribbons; scene/trajectory.js predicts) ---
// All points in Earth's own frame, scene units. The Earth turns during a flight with the physics
// clock (flightDays), so Earth-fixed tracks ride along; a closed orbit (fixed in space) is turned
// back by the Earth's rotation since its prediction (turnWithEarth):
//   past       the vehicle's track so far, and its ground track below it;
//   future     while the engines burn: the nominal flight the server computed before lift-off
//              (sent once, flightLink 'nominal'), from now on. Coasting: a free-fall prediction
//              (the closed orbit once the periapsis is above ~100 km, else the arc to the impact
//              point over the turning Earth) plus the ground track it will draw. The prediction is
//              computed once when the engines stop and again only on a major change: a flight
//              event (staging, separation, cutoff, orbit…) or the vehicle drifting off it (drag);
//              never every frame (predictionStale);
//   pieces     separated stages and fairing halves, each with its own track (other colour);
//   drop       a line from the vehicle straight down to the ground under it (altitude cue);
//   markers    apoapsis / periapsis / impact, labelled by main.js's frame loop.
const PATH_DT_S = 0.5;       // a track point every 0.5 s of flight time
const PREDICT_MIN_DT_S = 1.0; // at most one prediction per second of flight time, whatever happens
const PREDICT_TOL_M = 2000;   // drift from the prediction that makes it stale (or 1 % of the distance flown on it)
const PREDICT_SKIP = new Set(['exhaust', 'weather', 'proximity', 'throttle', 'icing', 'crew', 'rail_exit', 'leak']);   // events that do not change the path
const TRACK_MAX = 4000;
// pad East/North/Up offsets [m] -> Earth-frame scene units (affine: the pad does not move), as plain
// numbers { o, ax } so a spacecraft left in orbit keeps it (scene/orbiters.js, saved with it).
function padAffine(node, earth) {
  const o = piecePos(node, earth, [0, 0, 0]);
  const ax = [[1000, 0, 0], [0, 1000, 0], [0, 0, 1000]].map((d) => scale(sub(piecePos(node, earth, d), o), 1 / 1000));
  return { o, ax };
}
function padMap(node, earth) {
  const A = padAffine(node, earth);
  const map = (e) => mapAffine(A, e);
  map.affine = A;
  return map;
}
function surfaceBelow(earth, q, liftM = 15) {
  const terrain = renderer && renderer.terrains.get('earth');
  const Rv = earth.cfg.radius, upm = Rv / (earth.cfg.realRadiusKm * 1000);
  const d = normalize(q);
  const h = terrain ? Math.max(terrain.sample(d[0], d[1], d[2]).heightM, 0) : 0;
  return scale(d, Rv + (h + liftM) * upm);
}
// Why the cached prediction no longer fits (null: it still does). Cheap: one interpolation.
function predictionStale(P, f, kep, burning) {
  if (!P.pred) return 'none';
  if (burning) return 'thrust';                                 // no nominal path to show: follow the burn
  const ev = flight.events;
  for (let k = P.nEvents; k < ev.length; k++) if (!PREDICT_SKIP.has(ev[k].kind)) return 'event';
  P.nEvents = ev.length;
  const err = predictionDrift(P.pred, f.t - P.predT, kep.r);
  if (err === Infinity) return 'horizon';
  const flown = length(sub(kep.r, P.pred.fixed[0]));
  return err > Math.max(PREDICT_TOL_M, 0.01 * flown) ? 'drift' : null;
}
// A new free-fall prediction from the frame's state; its scene points are mapped here, once.
function predictNow(P, f, kep, earth) {
  P.lastPredictT = P.predT = f.t;
  P.nEvents = flight.events.length;
  P.planned = false;
  P.predictions = (P.predictions || 0) + 1;
  const la = Math.asin(Math.max(-1, Math.min(1, (placements.find((q) => q.id === flight.placementId) || { dir: [0, 0, 0] }).dir[1])));
  const pred = predictPath(kep.r, kep.v, { axis: [0, Math.cos(la), Math.sin(la)], n: 160 });
  const toScene = (c) => P.map([c[0], c[1], c[2] - R_PHYS]);
  P.pred = pred;
  P.future = (pred.orbit ? [...pred.inertial, pred.inertial[0]] : pred.fixed).map(toScene);
  P.ring = pred.orbit ? P.future : null;        // fixed in space: turned with the Earth each frame
  P.futureGround = pred.fixed.map((c) => surfaceBelow(earth, toScene(c)));
  P.markers = [];
  const km = (m) => `${trNum(m / 1000, m < 100e3 ? 1 : 0)} km`;
  if (pred.apo) P.markers.push({ id: 'apo', p: toScene(pred.apo.r), label: `${pred.orbit ? 'Ap' : 'Tepe'} ${km(pred.apo.altM)}`, color: [1, 0.85, 0.35] });
  if (pred.peri) P.markers.push({ id: 'peri', p: toScene(pred.peri.r), label: `Pe ${km(pred.peri.altM)}`, color: [0.55, 0.85, 1] });
  P.ringMarks = pred.orbit ? P.markers.slice() : null;
  if (pred.impact) P.markers.push({ id: 'impact', p: surfaceBelow(earth, toScene(pred.impact.r), 0), label: `Düşüş ~t+${trNum(pred.impact.t + f.t, 0)} s`, color: [1, 0.45, 0.35] });
}
function updatePaths(node, earth, f) {
  const P = flight.paths || (flight.paths = { map: padMap(node, earth), past: [], ground: [], pieces: new Map(),
    future: null, futureGround: null, markers: [], lastT: -Infinity, lastPredictT: -Infinity, pred: null,
    predT: 0, nEvents: 0, predictions: 0 });
  if (P.frozen) return P;                       // terminal state: locked (freezePaths)
  const here = quatRotate(quatConjugate(earth.rotation), sub(groundPose(node.cfg, earth).position, earth.position));
  if (!here.every(Number.isFinite) || !Number.isFinite(f.t)) return P;   // a broken frame adds nothing
  if (f.t - P.lastT >= PATH_DT_S) {
    P.lastT = f.t;
    P.past.push(here);
    P.ground.push(surfaceBelow(earth, here));
    if (P.past.length > TRACK_MAX) {
      P.past.splice(0, P.past.length - TRACK_MAX);
      P.ground.splice(0, P.ground.length - TRACK_MAX);
    }
    for (const pc of f.pieces || []) {
      const q = piecePos(node, earth, pc.enu3);
      if (!q || !q.every(Number.isFinite)) continue;
      const tr = P.pieces.get(pc.name) || [];
      tr.push(q);
      if (tr.length > TRACK_MAX / 2) tr.shift();
      P.pieces.set(pc.name, tr);
    }
  }
  const kep = f.kep;
  const burning = f.thrust_kn > 0;
  // Another body's sphere of influence (physics/soi.py): the Earth-centred conic ahead no longer
  // holds, so nothing is predicted from it (the flown track stays).
  if (!kep || f.alt <= 200 || soiBodyOf(flight.events) !== 'earth') {
    P.future = P.futureGround = null;
    P.pred = P.ring = null;
  } else if (burning && flight.nominal) {
    // powered flight: the pre-computed nominal path ahead of now (mapped once, sliced here)
    const nm = flight.nominal;
    if (!nm.scene) nm.scene = nm.enu3.map((e) => P.map(e));
    let i = nm.from || 0;
    while (i < nm.t.length - 1 && nm.t[i] < f.t) i++;
    nm.from = i;
    if (P.futureFrom !== i || !P.planned) {
      P.futureFrom = i;
      P.planned = true;
      P.future = [here, ...nm.scene.slice(i)];
      P.futureGround = null;
      P.markers = [];
    }
    P.pred = P.ring = null;
  } else {
    const why = predictionStale(P, f, kep, burning);
    if (why && f.t - P.lastPredictT >= PREDICT_MIN_DT_S) predictNow(P, f, kep, earth);
    // A closed orbit is fixed in space while the Earth (and these Earth-frame points) turn under
    // it: re-turn the cached ring by the Earth's rotation since the prediction (no re-prediction).
    if (P.ring) {
      P.future = turnWithEarth(P.ring, f.t - P.predT);
      const m = turnWithEarth(P.ringMarks.map((k) => k.p), f.t - P.predT);
      P.markers = P.ringMarks.map((k, j) => ({ ...k, p: m[j] }));
    }
  }
  P.drop = f.alt > 30 ? [here, surfaceBelow(earth, here, 0)] : null;
  return P;
}

// Weather for the physics engine from the mission's settings (start screen, sites.js).
function missionWeather(env, elevationM) {
  const isaT = 15 - 0.0065 * (elevationM || 0);
  const w = {
    label: 'Görev havası', surface_wind_mps: Math.min(env.windSpeed, 80), wind_from_deg: ((env.windFromDeg % 360) + 360) % 360,
    gust_sigma_mps: Math.min(Math.max(env.gustSpeed - env.windSpeed, 0) / 2, 30),
    delta_T: Math.max(-60, Math.min(60, env.temperatureC - isaT)),
    jet_mps: Math.min(env.upperWindSpeed || 0, 150), jet_alt_m: 12000, jet_width_m: 4000, jet_from_deg: ((env.windFromDeg % 360) + 360) % 360,
  };
  if (env.precipitation) Object.assign(w, { rain_rate_mmh: 10, rain_top_m: 4000, cloud_base_m: 800, cloud_top_m: 6000, lwc_gm3: 0.5 });
  return w;
}

// "Görevi başlat": the designed rocket stands on the mission's launch site and the physics engine
// flies it (staging, gravity turn, orbit insertion) in the mission's weather, toward its azimuth.
// vehicle: MINE (the Üretim design, flown to the mission's orbit) or a physics preset flown as is
// (the start screen's model rocket: a suborbital hop with parachutes, no orbit target).
const MODEL_ROCKET = 'high_school_model_rocket';
function launchMission(vehicle = MINE) {
  if (uav.open) closeUav();                                 // one server run at a time
  const site = siteOf(mission);
  standOnPad();                                  // on the main base's pad (pinToBase)
  const p = placements.find(isCurrent);
  p.tiltDeg = 0;
  place.shownId = p.id;
  placements = placements.filter((q) => q === p || q.type !== 'vehicle');
  const a = assessMission(mission, site, analysis);
  const az = a.azimuth ? a.azimuth.groundDeg : 90;
  flight.design = vehicle;
  flight.mission = {
    weather: missionWeather(mission.environment, site.elevationM),
    params: vehicle === MINE ? {
      launch_azimuth_deg: az, target_perigee_km: mission.orbit.perigeeKm, target_apogee_km: mission.orbit.apogeeKm,
    } : { launch_azimuth_deg: az },
    t_end: 900,
  };
  place.selectedId = p.id;
  if (!place.open) setPlaceOpen(true);
  commit();
  onFlight(p.id, 'launch');
}

// Standard elevation: the launch site's height above sea level goes to the physics engine, which
// keeps the ground at pad height and reads the air at altitude + elevation (no terrain grids).
const elevationFor = (p) => Math.max(-500, Math.min(9000, Math.round((p.heightM || 0) * 10) / 10));

async function onFlight(id, cmd, value) {
  if (cmd && cmd.startsWith('logfilter:')) {            // ALL / WARN / CRIT: only the drawing changes
    logFilter = cmd.slice(10);
    return refreshLog(true);
  }
  const p = placements.find((q) => q.id === id);
  if (!p) return;
  if (cmd === 'design' || cmd === 'weather') {
    flight[cmd] = value;
    placePanel.renderExtra();
    if (cmd === 'design') await previewDesign(p);
    return;
  }
  if (cmd === 'reset') {
    resetFlight();
    commit();
    return previewDesign(p);
  }
  if (cmd === 'birdzone') {
    flight.birdZone = value;
    return;
  }
  if (cmd === 'bird') {                                 // a bird flies in; the physics hit when it arrives
    if (!birdsOn()) return;
    const parts = (flight.last && flight.last.parts) || [];
    birdIncoming(flight.birds, { zone: flight.birdZone, part: flight.birdZone === 'fin' ? parts[0] || '' : '' }, state.fxS);
    return;
  }
  if (cmd === 'stop') return flightLink.stop();
  if (cmd !== 'launch') {
    // Live disturbance on a fin still attached (ui/server.py trigger, applied now).
    if (cmd === 'leak' || cmd === 'cutoff') return flightLink.trigger(cmd, '');
    if (cmd === 'chute') return flightLink.trigger('chute', 'recovery');   // physics/crew.py opens the next stage
    const parts = (flight.last && flight.last.parts) || [];
    const part = parts[cmd === 'debris' ? 2 : 0] || parts[0];
    if (part) await flightLink.trigger(cmd, part);
    return;
  }
  const ms = flight.mission;
  flight.mission = null;
  const weather = ms ? ms.weather : weatherFor(p);
  resetFlight();
  flight.placementId = p.id;
  flight.status = 'Fizik motoru hesaplıyor…';
  commit();
  // One clock: from now on the scene day follows the physics time t_sim (Earth spin, Sun), frame by
  // frame, at whatever time acceleration the server runs; the scene's own day speed waits (the
  // frame loop skips it while flight.clock is set: no separate pause, so ❚❚ stays the user's).
  state.paused = false;
  flight.clock = { tDays0: state.tDays };
  focusPlacement(p.id);
  const lat = Math.max(-89, Math.min(89, Math.asin(p.dir[1]) / DEG)); // pad frame undefined at the poles
  try {
    let name = flight.design;
    if (name === MINE && !isCurrent(p)) name = (flight.designs[0] || {}).name; // a placed preset: not "my design"
    if (name === MINE) {
      if (designCheck.pending) await checkDesign();
      const why = launchBlock();
      if (why) {
        workshop.show();
        throw new Error(`fırlatma engellendi: ${why} (ayrıntı: "Üretim" üst çubuğundaki ⛔ işareti)`);
      }
      flight.status = 'Tasarım fizik modeline çevriliyor…';
      placePanel.renderExtra();
      name = (await flightLink.registerVisual(design)).design.name;
      flight.status = 'Fizik motoru hesaplıyor…';
    }
    const cfg = await configOf(name);
    const tol = ((cfg && cfg.crew) || []).map((c) => c.g_tol_max).filter((v) => v > 0);
    flight.crewTolG = tol.length ? Math.min(...tol) : 0;      // the least tolerant passenger (damage schematic)
    const own = flight.design === MINE && isCurrent(p);      // the designer's rocket flies as drawn
    if (!own) setVisual(name, cfg);
    const maxT = (cfg && cfg.max_t_end) || 900;
    // physics/ground.py ends the flight at touchdown, so a long horizon costs nothing on short hops
    const tEnd = Math.min(ms ? ms.t_end : Math.max((cfg && cfg.t_end) || 120, 300), maxT);
    flight.autoSpeed = Math.max(2, Math.min(tEnd, 600) / ON_SCREEN_S);    // ⏩: the whole flight in ~90 s
    flight.speed = state.simRate === 'auto' ? flight.autoSpeed : state.simRate;  // 1×, 2×, 3×: real time × rate
    flight.paused = false;
    flight.finished = false;
    hud.refreshTime();
    const heading = p.headingDeg || 0;
    await flightLink.start({
      design: name, params: { launch_lat_deg: lat, launch_azimuth_deg: heading || 90, ...(ms ? ms.params : {}) },
      t_end: tEnd, speed: flight.speed, weather, low_power: qualityName === 'low',
      elevation_m: elevationFor(p),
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
    `Shift hız · Tekerlek hız çarpanı · C mod · 1–0 görünümler · H hasar paneli</small></details>` +
    qualityNote);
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

// --- UAV / drone (physics/uav.py, ui/uav_run.py): flown live from the main base's UAV pad -------
// One server run at a time: a drone session ends a rocket flight and the other way round. While
// it flies, the scene day follows the drone's physics clock (❚❚ and 1× / 2× / 3× go to the
// server), so the Earth, the Sun and the spacecraft left in orbit hold or run with it.
const uavPanel = createUavPanel(document.getElementById('uav'), {
  onSticks: () => sendUavSticks(),
  onMode: (m) => uav.live && uavLink.control({ mode: m }),
  onCommand: (c) => uavCommand(c),
  onBird: () => uavBird(),
  onEnd: () => closeUav(),
});
const uavLink = createUavLink({
  uav(msg) {
    uav.last = msg.frame;
    uav.recvAt = performance.now();
    uavPanel.setName(`${msg.design.name} · ${msg.summary.mass_kg.toFixed(2)} kg · İ/A ${msg.summary.thrust_to_weight.toFixed(2)}`);
    flightLog.push({ t: 0, level: 'INFO', kind: 'uav', msg: `İHA pistte: ${msg.design.name}, ${msg.design.rotors} rotor, `
      + `askıda ~${Math.round(msg.summary.hover_endurance_min)} dk. Kalkış: T ya da "Kalkış ⬆"` });
  },
  frame(f) {
    uav.last = f;
    uav.recvAt = performance.now();
    uav.ageHeld = 0;
    if (f.clock) { uav.paused = f.clock.paused; uav.speed = f.clock.speed || uav.speed; }
    uav.status = f.terminal === 'crash' ? 'İHA düştü' : f.on_ground ? (f.armed ? 'Yerde, motorlar çalışıyor' : 'Yerde') : MODE_TR[f.mode];
  },
  event(e) {
    if (e.kind === 'clock') flightLog.event(e, '', e.text);
    else flightLog.push({ t: e.t, level: e.level, kind: 'uav', msg: e.msg });
  },
  done(d) {
    const why = { crash: 'İHA düştü', stopped: 'oturum bitirildi', time: 'oturum süresi doldu' }[d.reason] || d.reason;
    const strikes = (d.strikes || []).length;
    flightLog.push({ t: d.t, level: d.reason === 'crash' ? 'CRIT' : 'INFO', kind: 'terminal',
      msg: `■ SON: ${why} · ${Math.round(d.distance_m)} m yol, en yüksek ${d.max_alt_m.toFixed(0)} m, ${strikes} kuş çarpması · `
        + `${flightLog.counts.WARN} uyarı, ${flightLog.counts.CRIT} kritik` });
  },
  error(e) {
    uav.status = `Hata: ${e.reason}`;
    if (!e.soft) flightLog.push({ t: uav.last ? uav.last.t : 0, level: 'CRIT', kind: 'uav', msg: `Hata: ${e.reason}` });
  },
  end() {
    uav.live = false;
    if (!uav.status.startsWith('Hata')) uav.status = 'Oturum bitti · Bitir ile kapat ya da Üretim\'den yeniden uçur';
    hud.refreshTime();
  },
});

async function startUav(design) {
  if (flightLive()) flightLink.stop();                      // one run at a time on the server
  if (uav.live) await uavLink.stop();
  const b = baseSite();
  uav.design = design;
  uav.vehicle = uavHudVehicle(design);
  const key = meshKeyOf(design);
  if (renderer && !renderer.hasVehicle(key)) renderer.setVehicle(buildUavMesh(design), key);
  const node = scene.byId.get(UAV_NODE_ID) || addNode(scene, { id: UAV_NODE_ID, kind: 'vehicle', name: design.name });
  Object.assign(node.cfg, { name: design.name, meshKey: key, active: true, meshScale: unitsPerMetre,
    radius: 2.2 * unitsPerMetre, realRadiusKm: 0.0022, fx: { hideNames: new Set() },
    ground: { body: 'earth', dir: b.dir, heightM: b.levelM, liftM: 0, headingDeg: 0,
      flight: uavFlightPose(null, UAV_PAD, PAD_DECK_M, b.R) } });
  Object.assign(uav, { open: true, live: false, last: null, keys: new Set(), sent: '', paused: false, status: 'Bağlanıyor…' });
  uav.speed = state.simRate === 'auto' ? 3 : state.simRate || 1;
  flightLog.clear();
  uav.logDrawn = -1;
  if (!hud.placeRoot.hidden) setPlaceOpen(false);
  uavPanel.show();
  document.body.classList.add('uav-on');
  setView('vehicle', true, UAV_NODE_ID);
  uav.day0 = state.tDays;                                   // after setView's jump to morning
  if (!flight.config) { uav.status = 'Fizik sunucusu yok: visuals/server.py ile aç'; return; }
  const named = flight.weather && !['site', 'scene'].includes(flight.weather) ? flight.weather : null;
  const weather = named || weatherFor({ dir: b.dir, heightM: b.levelM });
  try {
    await uavLink.start({ design, weather, elevation_m: b.levelM, speed: uav.speed, low_power: qualityName === 'low' });
    uav.live = true;
    hud.refreshTime();
  } catch (err) {
    uav.status = `Hata: ${err.message}`;
  }
}
// Bitir: end the session and take the drone, its panel and its damage card away.
function closeUav() {
  if (uav.live) uavLink.stop();
  uav.live = uav.open = false;
  uav.keys.clear();
  removeNode(scene, UAV_NODE_ID);
  uavPanel.hide();
  document.body.classList.remove('uav-on');
  if (flight.stressHud) flight.stressHud.hide();
  if (orbit.followId === UAV_NODE_ID) setView('earth');
  hud.refreshTime();
}
function sendUavSticks() {
  if (!uav.live) return;
  const s = sticksFromKeys(uav.keys, uav.shift, uavPanel.pad);
  const k = JSON.stringify(s);
  if (k === uav.sent) return;
  uav.sent = k;
  uavLink.control(s);
}
async function uavCommand(cmd) {
  if (!uav.live) return;
  try { await uavLink.command(cmd); } catch (err) { uav.status = `Hata: ${err.message}`; }
}
async function uavBird() {
  if (!uav.live) return;
  try {
    const r = await uavLink.bird();
    if (r && r.ok === false) uav.status = r.error;
  } catch (err) { uav.status = `Hata: ${err.message}`; }
}
window.addEventListener('keydown', (e) => {
  if (!uav.live || e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.target instanceof HTMLElement && e.target.closest('input, select, textarea')) return;
  uav.shift = e.shiftKey;
  if (UAV_KEYS[e.code]) {
    e.preventDefault();
    uav.keys.add(e.code);
    sendUavSticks();
  } else if (e.code === 'KeyT' && !e.repeat) uavCommand('takeoff');
  else if (e.code === 'KeyG' && !e.repeat) uavCommand('land');
  else if (e.code === 'KeyV' && !e.repeat) {
    const m = MODES[(MODES.indexOf(uav.last ? uav.last.mode : 'hover') + 1) % MODES.length];
    uavLink.control({ mode: m });
  } else if (e.key === 'Shift') sendUavSticks();
});
window.addEventListener('keyup', (e) => {
  uav.shift = e.shiftKey;
  if (uav.keys.delete(e.code) || e.key === 'Shift') sendUavSticks();
});
window.addEventListener('blur', () => { uav.keys.clear(); sendUavSticks(); });

// Each frame, before updateScene: the drone's pose (the last physics frame moved on by its
// velocity for the time since it arrived: smooth at 20 frames/s), the scene day on its clock.
function placeUav() {
  const node = uav.open && scene.byId.get(UAV_NODE_ID);
  if (!node || !uav.last) return;
  const f = uav.last;
  // simulated seconds since the frame; held while paused (nothing moves on, nothing snaps back)
  if (!uav.live) uav.ageHeld = 0;
  else if (!uav.paused) uav.ageHeld = Math.min((performance.now() - uav.recvAt) / 1000, 0.15) * uav.speed;
  const age = uav.ageHeld || 0;
  const ext = f.vel && f.enu ? { ...f, enu: f.enu.map((v, i) => v + f.vel[i] * age) } : f;
  node.cfg.ground.flight = uavFlightPose(ext, UAV_PAD, PAD_DECK_M, baseSite().R);
  node.cfg.fx = { hideNames: lostRotors(f), spin: rotorSpin(f, age, uav.design || {}) };
  if (uav.live) state.tDays = uav.day0 + (f.t + age) / 86400;
}
let uavUiAt = 0;
function refreshUav(now) {
  if (!uav.open || now - uavUiAt < 100) return;
  uavUiAt = now;
  uavPanel.update(uav.last);
  uavPanel.setStatus(uav.status);
  if (uav.logDrawn !== flightLog.version) {
    uav.logDrawn = flightLog.version;
    uavPanel.setLog(flightLogHtml(flightLog, 'ALL'));
  }
  if (uav.last && uav.vehicle) {
    const hudS = flight.stressHud || (flight.stressHud = createStressHud(document.getElementById('stress')));
    hudS.update(uavStress(uav.last, uav.vehicle), uav.vehicle);
  }
}

let last = performance.now();
function frame(now) {
  const dt = Math.min((now - last) / 1000, 0.1);
  last = now;
  // One clock. During a flight the physics clock drives the scene day (flightLink.frame): no second
  // clock here. After it ends the scene holds at the last physics time until ▶ or a rate hands
  // the time back (releaseFlightClock); between flights ❚❚ / 1× / 2× / 3× / ⏩ pace the scene day.
  if (!flight.clock && !uav.live) state.tDays += dt * sceneDayRate(state);   // a drone flight: its clock (placeUav)
  // Visual motion (plumes, wind streaks, effects) on the same pause and rate, up to 3×.
  state.fxS += dt * (flightLive() ? (flight.paused ? 0 : Math.min(Math.max(flight.speed, 1), 3)) : flight.clock ? 0 : fxRate(state));
  const bird = flight.birds && birdDue(flight.birds, state.fxS);   // the bird reached its zone: hit now
  if (bird && flightLink.running) flightLink.trigger('bird', bird.part, { zone: bird.zone });
  placeUav();
  updateScene(scene, state.tDays, bridge.resolve(scene));
  const fr = frozenFuture(flight.paths, state.tDays);    // a finished orbit: fixed in space
  if (fr) Object.assign(flight.paths, fr);
  placeOrbiters();                                       // spacecraft left in orbit keep flying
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
    updateAtmoLabels(cam);
    const hideId = cam === orbit ? orbit.followId : null;
    const earthN = scene.byId.get('earth');
    const marks = state.showOrbits && flight.paths && earthN ? flight.paths.markers.map((m) => ({ id: `mark-${m.id}`, name: m.label,
      screen: renderer.project(add(earthN.position, quatRotate(earthN.rotation, m.p))) })) : [];
    hud.updateLabels(scene.nodes.map((n) => ({ id: n.cfg.id, name: n.cfg.name, screen: n.cfg.id === hideId || n.cfg.kind === 'pad' || !drawnInViewport(n) || (n.cfg.fx && n.cfg.fx.hideAll) ? null : renderer.project(n.position) }))
      .concat(marks));
  } else fallbackDraw();
  refreshOrbiterUi(now);
  refreshUav(now);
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
    // Ground height under each placement from today's terrain (saved ones may come from an
    // older map: the continents replaced the noise world).
    // Vehicles are pinned to the main base, graded from today's terrain (baseSite).
    const terrain = renderer.terrains.get('earth');
    if (terrain) for (const p of placements) if (p.type !== 'vehicle') p.heightM = terrain.sample(...p.dir).heightM;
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
