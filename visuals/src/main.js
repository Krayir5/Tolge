// Entry point: picks quality, builds the scene, starts the WebGL renderer (or the 2D fallback).

import { bodies } from './config/bodies.js';
import { sceneConfig, qualityPresets, cameraViews } from './config/scene.js';
import { createScene, updateScene } from './scene/scene.js';
import { SimBridge } from './bridge/simBridge.js';
import { createContext } from './render/gl.js';
import { Renderer } from './render/renderer.js';
import { OrbitCamera } from './render/camera.js';
import { createHud } from './ui/hud.js';
import { startFallback2d } from './fallback2d.js';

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
  tDays: Number(params.get('day')) || sceneConfig.startDay,
  viewId: params.get('view') || sceneConfig.initialView,
};

const qualityName = pickQuality();
const gl = params.get('renderer') === '2d' ? null : createContext(canvas);
const camera = new OrbitCamera(canvas);
let renderer = null;
let fallbackDraw = null;

function setView(id) {
  const view = cameraViews.find((v) => v.id === id) || cameraViews[0];
  state.viewId = view.id;
  const node = scene.byId.get(view.target);
  // yawDeg is measured from the target-to-Sun direction, so 0 = fully lit, 90 = half lit.
  const sun = scene.nodes.find((n) => n.cfg.kind === 'star');
  const toSun = sun ? [sun.position[0] - node.position[0], sun.position[2] - node.position[2]] : [0, 0];
  const sunYawDeg = (Math.atan2(toSun[0], toSun[1]) * 180) / Math.PI;
  camera.setView({ ...view, yawDeg: (view.yawDeg || 0) + sunYawDeg }, node.position, (node.cfg.radius || node.cfg.size || 0.05) * 1.15);
  hud.setActive(view.id);
  const c = node.cfg;
  hud.setInfo(`<strong>${c.name}</strong>` +
    (c.realRadiusKm ? `<br>Yarıçap: ${c.realRadiusKm.toLocaleString('tr-TR')} km` : '') +
    (c.parent ? `<br>Yörünge: ${scene.byId.get(c.parent).cfg.name}` : '') +
    `<br><small>Kalite: ${qualityName}${gl ? '' : ' · 2D yedek görünüm'}</small>`);
}

const hud = createHud(hudRoot, { views: cameraViews, state, onView: setView });

function resize() {
  const ratio = Math.min(window.devicePixelRatio || 1, sceneConfig.maxPixelRatio);
  if (renderer) renderer.resize(canvas.clientWidth, canvas.clientHeight, ratio);
}
window.addEventListener('resize', resize);

let last = performance.now();
function frame(now) {
  const dt = Math.min((now - last) / 1000, 0.1);
  last = now;
  if (!state.paused) state.tDays += dt * state.timeScale;
  updateScene(scene, state.tDays, bridge.resolve(scene));
  const follow = scene.byId.get(camera.followId);
  camera.update(dt, follow ? follow.position : [0, 0, 0]);
  if (!camera.eye.every(Number.isFinite)) {
    // Guard from CLAUDE.md: stop on NaN instead of drawing garbage, and log the last state.
    console.error('NaN in camera state, rendering stopped', { tDays: state.tDays, camera });
    return;
  }
  if (renderer) {
    renderer.render(scene, camera, state.tDays, state);
    hud.updateLabels(scene.nodes.map((n) => ({ id: n.cfg.id, name: n.cfg.name, screen: n.cfg.id === camera.followId ? null : renderer.project(n.position) })));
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
  } else {
    fallbackDraw = startFallback2d(canvas, scene, () => ({ focusId: camera.followId, zoom: camera.distance * 2 }));
  }
  setView(state.viewId);
  // Start already at the chosen view instead of easing in from the origin.
  camera.offset = [0, 0, 0];
  camera.distance = camera.targetDistance;
  if (camera._angleGoal) [camera.yaw, camera.pitch] = camera._angleGoal;
  overlay.hidden = true;
  requestAnimationFrame(frame);
}

// Public hooks for other code on the page (simulation bridge, tests, console).
window.mergenVisuals = { bridge, scene, state, setView, quality: qualityName };

boot().catch((err) => {
  console.error(err);
  status.textContent = `Hata: ${err.message}`;
});
