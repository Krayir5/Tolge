// Draws the scene graph with WebGL1. Rendering is camera-relative: positions are shifted by
// the eye on the CPU (doubles) before upload, so the Moon stays jitter-free even though it sits
// ~1260 units from the origin.
//
// Depth is logarithmic (see shaders.js), so one pass covers 0.002 .. 100000 units.
//
// Draw order: sky stars -> star shell -> opaque bodies + craft -> dust -> orbit lines -> clouds
// -> atmospheres -> sun glow.

import { createProgram, uploadMesh, uploadTexture, drawMesh, bindAttrib } from './gl.js';
import * as S from './shaders.js';
import { createSphere, createBoxes, createCircle } from '../core/geometry.js';
import {
  DEG, add, sub, scale, dot, cross, normalize, mat4Multiply, mat4Perspective, mat4LookAt, mat4Compose, mat3Normal,
  transformPoint, quatMultiply, quatFromAxisAngle, quatRotate, quatConjugate, length,
} from '../core/math.js';
import { bakeTexture, bakeDetailTile } from '../textures/procedural.js';
import { createEarthTerrain } from '../terrain/earthTerrain.js';
import { buildPatch, patchIsStale } from '../terrain/surfacePatch.js';
import { buildScatter } from '../terrain/scatter.js';
import { ribbonStrip } from './ribbon.js';
import { buildRidges, ridgesAreStale, ridgeAnchor } from '../terrain/ridges.js';
import { moonDir, fogColor } from './nightLight.js';
import { windVectorENU } from '../scene/placements.js';
import { fxPrimitives } from '../scene/flightFx.js';
import { birdPrimitives } from '../scene/birdStrike.js';
import { LAYERS, MARKS, limbCircle } from '../scene/atmosphereLayers.js';

const smoothstep = (a, b, x) => {
  const t = Math.min(Math.max((x - a) / (b - a), 0), 1);
  return t * t * (3 - 2 * t);
};
import { createStarfield, createDust } from '../scene/starfield.js';
import { orbitFrame } from '../scene/scene.js';
import { models } from '../config/models.js';
import { drawnInViewport } from './visibility.js';

const DETAIL = { high: 1, normal: 0.6, low: 0.35 };
// Far plane for the logarithmic depth buffer (visual units). The projection's own near/far only
// affect z, which the shaders replace, so near can be tiny without hurting precision.
export const FAR = 100000;
const LOG_DEPTH = 2 / Math.log2(S.LOG_C * FAR + 1);
const nextFrame = () => new Promise((r) => setTimeout(r, 0));

async function loadImage(url) {
  const img = new Image();
  img.src = url;
  await img.decode();
  // WebGL1 mipmaps need power-of-two sizes: redraw into a 2:1 POT canvas.
  const h = 2 ** Math.round(Math.log2(img.height));
  const c = document.createElement('canvas');
  c.width = h * 2;
  c.height = h;
  c.getContext('2d').drawImage(img, 0, 0, c.width, c.height);
  return c;
}

// Physics part names are slugs of the designer's component names (config/visual_design.py _slug).
const slug = (s) => String(s).toLowerCase().replace(/[^\p{L}\p{N}]/gu, '_').replace(/^_+|_+$/g, '') || 'part';

// How much of the Sun a point sees past the planets and moons (1 lit, 0 in the umbra; a soft
// edge over ±2 % of the body radius). Cylindrical shadow: enough to light the scene.
export function sunlit(p, sunPos, scene) {
  let lit = 1;
  for (const n of scene.nodes) {
    const c = n.cfg;
    if (c.kind || !c.radius || !c.realRadiusKm) continue;           // planets and moons only
    const s = normalize(sub(sunPos, n.position)), d = sub(p, n.position);
    const along = dot(d, s);
    if (along >= 0) continue;                                         // on the day side of it
    const perp = length(sub(d, scale(s, along)));
    lit = Math.min(lit, smoothstep(c.radius * 0.98, c.radius * 1.02, perp));
  }
  return lit;
}

export class Renderer {
  constructor(gl, sceneConfig, quality) {
    this.gl = gl;
    this.config = sceneConfig;
    this.quality = quality;
    this.pixelRatio = 1;
    this.viewProj = null;
    this.eye = [0, 0, 0];
    this.items = new Map(); // node id -> GPU resources
    this.terrains = new Map(); // node id -> terrain sampler (terrain/earthTerrain.js)
    this.patches = new Map(); // node id -> { data, gpu } ground patch under the camera
    this.scatters = new Map(); // node id -> { at, parts: [{ data, gpu }] } trees and rocks near the camera
    this.vehicleMeshes = new Map(); // mesh key ('current' = the designed rocket, else a preset key) -> parts
    this.selectedId = null; // placed node to ring on the ground (main.js sets it)
    this.windTravel = new Map(); // wind node id -> metres its streaks have moved (gusts vary the speed)
    this.lineBuf = gl.createBuffer(); // per-frame line vertices (wind streaks, markers)
    this.sphereCache = new Map();
    gl.getExtension('EXT_frag_depth');   // exact per-pixel log depth (shaders.js FRAG_DEPTH) where available
    const p = (v, f) => createProgram(gl, v, f);
    this.prog = {
      body: p(S.bodyVert, S.bodyFrag),
      atmo: p(S.bodyVert, S.atmosphereFrag),
      scatter: p(S.bodyVert, S.scatterFrag),
      terrain: p(S.terrainVert, S.terrainFrag),
      stars: p(S.starVert, S.starFrag),
      glow: p(S.glowVert, S.glowFrag),
      line: p(S.lineVert, S.lineFrag),
    };
    this.white = uploadTexture(gl, { width: 1, height: 1, data: new Uint8Array([255, 255, 255, 255]) });
    this.detailTile = uploadTexture(gl, bakeDetailTile(256), gl.REPEAT);
    this.quad = uploadMesh(gl, { positions: new Float32Array([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0]), indices: new Uint16Array([0, 1, 2, 0, 2, 3]) });
    this.circle = uploadMesh(gl, { positions: createCircle(256) });
    const layer = (d) => ({ pos: this._buf(d.positions), col: this._buf(d.colors), size: this._buf(d.sizes), count: d.sizes.length });
    this.stars = layer(createStarfield(sceneConfig.stars));
    this.nearStars = sceneConfig.nearStars ? layer(createStarfield(sceneConfig.nearStars)) : null;
    this.dust = sceneConfig.dust ? layer(createDust(sceneConfig.dust)) : null;
    this.maxTex = Math.min(gl.getParameter(gl.MAX_TEXTURE_SIZE) / 2, 4096);
  }

  _buf(data) {
    const gl = this.gl, b = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, b);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    return b;
  }

  _sphere(cfg) {
    const lat = Math.max(16, Math.round(this.quality.segments * (DETAIL[cfg.detail] || DETAIL.normal)));
    if (!this.sphereCache.has(lat)) this.sphereCache.set(lat, uploadMesh(this.gl, createSphere(lat, lat * 2)));
    return this.sphereCache.get(lat);
  }

  async _texture(spec, cfg) {
    const size = Math.min(this.maxTex, Math.max(128, this.quality.texture * (DETAIL[cfg.detail] || DETAIL.normal)));
    const h = 2 ** Math.round(Math.log2(size));
    if (spec.url) {
      try {
        const img = await loadImage(spec.url);
        return { tex: uploadTexture(this.gl, img), texel: [1 / img.width, 1 / img.height], meta: spec.meta || {} };
      } catch (e) {
        console.warn(`texture ${spec.url} failed, using procedural fallback`, e);
        if (!spec.type) return { tex: this.white, texel: [0, 0], meta: {} };
      }
    }
    const baked = bakeTexture(spec, h);
    return { tex: uploadTexture(this.gl, baked), texel: [1 / baked.width, 1 / baked.height], meta: baked.meta };
  }

  // Builds meshes and bakes textures for every node. onProgress(label, fraction).
  async load(scene, onProgress = () => {}) {
    const nodes = scene.nodes;
    for (let i = 0; i < nodes.length; i++) {
      const { cfg } = nodes[i];
      onProgress(cfg.name, i / nodes.length);
      await nextFrame();
      const item = {};
      // Vehicles: meshes arrive later through setVehicle(). Placed components (cfg.placed) are
      // drawn by _drawPlaced, not as bodies.
      if (cfg.kind === 'vehicle' || cfg.kind === 'pad' || cfg.placed) continue;
      if (cfg.kind === 'craft') {
        item.parts = (models[cfg.model] || models.probe).map((part) => ({
          mesh: uploadMesh(this.gl, createBoxes([{ size: part.size, offset: part.offset }])),
          color: part.color,
          spec: part.spec || 0,
        }));
      } else {
        item.mesh = this._sphere(cfg);
        item.surface = cfg.texture ? await this._texture(cfg.texture, cfg) : { tex: this.white, texel: [0, 0], meta: {} };
        if (cfg.clouds) item.clouds = await this._texture({ type: 'clouds', ...cfg.clouds }, cfg);
        // Close-up terrain shares the texture's noise and elevation thresholds.
        if (cfg.terrain && item.surface.meta.thresholds) {
          this.terrains.set(cfg.id, createEarthTerrain({ ...cfg.texture, ...cfg.terrain }, item.surface.meta.thresholds));
        }
      }
      this.items.set(cfg.id, item);
    }
    onProgress('', 1);
  }

  _drawTerrain(scene, eye, rel, vp, lightPos, lightColor, sun, options = {}) {
    const gl = this.gl;
    for (const [id, terrain] of this.terrains) {
      const node = scene.byId.get(id), cfg = node.cfg;
      const Rm = cfg.realRadiusKm * 1000, upm = cfg.radius / Rm;
      const local = quatRotate(quatConjugate(node.rotation), sub(eye, node.position));
      const altM = length(local) / upm - Rm;
      if (altM > cfg.terrain.maxAltitudeKm * 1000) continue;
      const below = normalize(local);
      const aglM = Math.max(altM - Math.max(terrain.sample(below[0], below[1], below[2]).heightM, 0), 1);
      // Mesh in the terrain format -> GPU buffers (old ones freed); data null = nothing to draw.
      const upload = (old, data) => {
        if (old && old.gpu) for (const buf of [old.gpu.pos, old.gpu.nrm, old.gpu.col, old.gpu.idx]) gl.deleteBuffer(buf);
        if (!data) return { data, gpu: null };
        const gpu = uploadMesh(gl, { positions: data.positions, normals: data.normals, indices: data.indices });
        gpu.col = uploadMesh(gl, { positions: data.colors }).pos;
        return { data, gpu };
      };
      // Launch pads standing on this body level the ground under them (earthTerrain setPads).
      const pads = terrain.setPads ? scene.nodes.filter((n) => n.cfg.kind === 'pad' && n.cfg.active && n.cfg.ground && n.cfg.ground.body === id)
        .map((n) => {
          const half = n.cfg.realRadiusKm * 1000;
          // the main base (scene/mainBase.js) brings its own grading radius, blend and clearings
          return { dir: n.cfg.ground.dir, heightM: n.cfg.levelM ?? n.cfg.ground.heightM, radiusM: n.cfg.levelRadiusM ?? half * 1.5 + 4,
            blendM: n.cfg.levelBlendM ?? Math.max(30, half * 1.5), treeFreeM: n.cfg.treeFreeM, lushM: n.cfg.lushM, clear: n.cfg.clearings, planetM: Rm };
        }) : [];
      const padKey = pads.map((k) => `${k.dir.map((v) => v.toFixed(7)).join()}:${k.heightM.toFixed(2)}:${Math.round(k.radiusM)}`).join('|');
      let p = this.patches.get(id);
      const padsChanged = (this.padKeys || (this.padKeys = new Map())).get(id) !== padKey;
      if (padsChanged) {
        terrain.setPads(pads);
        this.padKeys.set(id, padKey);
        const old = this.scatters.get(id);
        if (old) old.at = { center: [0, 0, 0], radiusM: 0 };   // rebuild: trees leave the pad
      }
      if (!p || padsChanged || patchIsStale(p.data, local, altM, Rm, aglM)) {
        // low quality: a coarser ground patch (≈ 2.6k vertices instead of 5.4k / 9.2k)
        const [rings, segments] = this.quality.texture <= 512 ? [36, 72] : this.quality.texture <= 1024 ? [56, 96] : [72, 128];
        p = upload(p, buildPatch(terrain, local, Math.max(altM, 1), Rm, rings, segments, aglM));
        this.patches.set(id, p);
      }
      // The main base (the single active launch pad, terrain/ridges.js ridgeAnchor): its
      // surroundings, simple trees and the mountain ranges, are built around it once and stay put
      // through a launch; away from the base the ground stays plain (no props anywhere else).
      const mb = this.config.mainBase || {};
      const base = ridgeAnchor(local, pads, Rm);
      // Trees in a belt around the base (low-poly, the terrain shader: haze and night floor too),
      // until they are below a pixel.
      let sc = this.scatters.get(id);
      const scatterOn = mb.trees !== false && base && aglM < (mb.treesMaxAglM || 30000);
      // The pad and vehicles standing on this body get a clearing (no trees through a rocket).
      const clear = scene.nodes.filter((n) => n.cfg.kind === 'vehicle' && n.cfg.ground && n.cfg.ground.body === id)
        .map((n) => ({ dir: n.cfg.ground.dir, radiusM: Math.max(14, (n.cfg.radius / upm) * 2.5) }))
        .concat(...pads.map((k) => k.clear || [{ dir: k.dir, radiusM: k.radiusM + k.blendM }]));
      const clearKey = clear.map((k) => `${k.dir.map((v) => v.toFixed(6)).join()}:${Math.round(k.radiusM)}`).join('|');
      const nowS = performance.now() / 1000;
      const moved = sc && sc.clearKey !== clearKey && nowS - sc.builtS > 0.5; // throttled while dragging
      if (scatterOn && (!sc || moved || ridgesAreStale({ center: sc.at.center }, base, Rm, 50))) {
        const low = this.quality.texture <= 512;
        const radiusM = low ? (mb.treesRadiusLowM || 1800) : (mb.treesRadiusM || 3000);
        if (sc) sc.parts.forEach((part) => upload(part, null));
        const built = buildScatter(terrain, base, Rm, { radiusM, cellM: Math.max(30, radiusM / 70), maxTrees: low ? (mb.maxTreesLow || 900) : (mb.maxTrees || 3000), clear });
        sc = {
          clearKey, builtS: nowS,
          at: { center: base, radiusM }, // where it was built (also when nothing grows)
          parts: built ? built.chunks.map((ch) => upload(null, { ...ch, origin: built.origin })) : [],
        };
        this.scatters.set(id, sc);
      }
      const meshes = [p];
      if (scatterOn && sc) meshes.push(...sc.parts);
      // Mountain ranges around the main base (terrain/ridges.js): fixed through a launch, so they
      // stay in view as the rocket climbs; drawn as long as the ground is. Same shader, haze and
      // night floor as the ground.
      const ridgesOn = this.config.ridges !== false && base;
      let rg = (this.ridges || (this.ridges = new Map())).get(id);
      if (ridgesOn && (!rg || rg.padKey !== padKey || ridgesAreStale(rg, base, Rm))) {
        const data = buildRidges(terrain, base, Rm, { segments: this.quality.texture <= 512 ? 160 : 256, pads });
        rg = { center: base, padKey, mesh: upload(rg && rg.mesh, data), crest: data ? data.crest : null };
        this.ridges.set(id, rg);
      }
      const ridgeMesh = ridgesOn && rg && rg.mesh.gpu ? rg.mesh : null;
      if (ridgeMesh) meshes.push(ridgeMesh);
      const up = normalize(sub(eye, node.position));
      const sunUp = sun ? dot(up, normalize(sub(sun.position, eye))) : 1;
      const day = smoothstep(-0.1, 0.25, sunUp);
      const t = this.prog.terrain;
      t.use();
      t.set('uLogDepth', LOG_DEPTH);
      t.set('uViewProj', vp);
      t.set('uLightPos', lightPos);
      // Same eye adaptation as the sky (scattering groundExposure): brighter ground when low.
      const s = cfg.atmosphere && cfg.atmosphere.scattering;
      const exposure = 1 + ((s && s.groundExposure ? 1.8 : 1) - 1) * (1 - smoothstep(10000, 60000, altM));
      t.set('uLightColor', scale(lightColor, exposure));
      // Skylight by day; at night the shared floor and a dim moonlight (render/nightLight.js), on
      // all the ground and the ridges alike, and a haze that fades to dim blue, never to black.
      t.set('uAmbient', add(this.config.ambient, scale([0.1, 0.12, 0.14], day)));
      t.set('uNightFloor', this.config.nightFloor || [0, 0, 0]);
      t.set('uMoonColor', this.config.moonlight || [0, 0, 0]);
      t.set('uMoonDir', moonDir(quatRotate(node.rotation, below), quatRotate(node.rotation, [0, 1, 0])));
      t.set('uFogColor', fogColor(day, this.config.nightFog || [0, 0, 0]));
      t.set('uFogDist', 120000 * upm * Math.exp(Math.max(altM, 0) / 8000)); // thinner air, clearer view
      t.set('uFogAmount', 1 - smoothstep(30000, 120000, altM));
      t.set('uMetres', 1 / upm);
      t.set('uBump', this.quality.texture <= 512 ? 0 : 1); // weak GPUs skip the per-pixel relief
      t.set('uOctaves', this.quality.texture <= 512 ? 2 : 6); // and most of the ground noise
      for (const m of meshes) {
        // Mesh origin in world space (doubles), then camera-relative: stays precise at metre scale.
        const originWorld = add(node.position, quatRotate(node.rotation, scale(m.data.origin, upm)));
        const model = mat4Compose(rel(originWorld), node.rotation, upm);
        t.set('uModel', model);
        t.set('uNormalMat', mat3Normal(model));
        t.set('uLocalToWorld', mat3Normal(model));
        // Origins are millions of metres; fold them into the noise period (102.4 km) so the
        // shader's float coordinates stay small. The noise wraps at that period: no seam.
        t.set('uOffset', m.data.origin.map((v) => ((v % 102400) + 102400) % 102400));
        bindAttrib(gl, 0, m.gpu.pos, 3);
        bindAttrib(gl, 1, m.gpu.nrm, 3);
        bindAttrib(gl, 2, null);
        bindAttrib(gl, 3, m.gpu.col, 4);
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, m.gpu.idx);
        if (m === ridgeMesh) gl.disable(gl.CULL_FACE);   // both slopes of a ridge face somewhere
        gl.drawElements(gl.TRIANGLES, m.gpu.count, gl.UNSIGNED_SHORT, 0);
        if (m === ridgeMesh) gl.enable(gl.CULL_FACE);
      }
      bindAttrib(gl, 3, null);
      // At night the ridge crests get a faint moonlit line: the skyline stays readable.
      if (ridgeMesh && rg.crest && rg.crest.length && day < 0.95) {
        const l = this.prog.line;
        l.use();
        l.set('uLogDepth', LOG_DEPTH);
        l.set('uViewProj', vp);
        l.set('uModel', mat4Compose(rel(add(node.position, quatRotate(node.rotation, scale(ridgeMesh.data.origin, upm)))), node.rotation, upm));
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        this._lines(rg.crest, [0.62, 0.7, 0.88, 0.55 * (1 - day)]);
        gl.disable(gl.BLEND);
        l.set('uModel', mat4Compose([0, 0, 0], [0, 0, 0, 1], 1));
      }
    }
  }

  // Replace a vehicle's meshes (parts from design/rocketMesh.js). Vehicle nodes pick theirs by
  // cfg.meshKey; 'current' is the designed rocket, presets placed on the ground use their key.
  setVehicle(parts, key = 'current') {
    const gl = this.gl;
    for (const p of this.vehicleMeshes.get(key) || []) {
      for (const b of [p.gpu.pos, p.gpu.nrm, p.gpu.uv, p.gpu.idx]) if (b) gl.deleteBuffer(b);
    }
    this.vehicleMeshes.set(key, parts.map((p) => ({ ...p, gpu: uploadMesh(gl, p.mesh) })));
  }

  hasVehicle(key) {
    return this.vehicleMeshes.has(key);
  }

  // Line segments (eye-relative world positions, flat [x,y,z, x,y,z, ...]) in one colour.
  _lines(verts, color, mode = this.gl.LINES) {
    if (!verts.length) return;
    const gl = this.gl, l = this.prog.line;
    l.set('uColor', color);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuf);
    gl.bufferData(gl.ARRAY_BUFFER, verts instanceof Float32Array ? verts : new Float32Array(verts), gl.DYNAMIC_DRAW);
    bindAttrib(gl, 0, this.lineBuf, 3);
    bindAttrib(gl, 1, null);
    bindAttrib(gl, 2, null);
    gl.drawArrays(mode, 0, verts.length / 3);
  }

  // Physics flight effects (scene/flightFx.js) of nodes with ground.flight.fx: built in metres in
  // the pad's East/North/Up frame, turned here into eye-relative lines and triangles.
  // Expects the line program in use.
  _drawFx(scene, rel, nowS) {
    const gl = this.gl;
    for (const node of scene.nodes) {
      const g = node.cfg.ground;
      if (!g || !g.flight || !(g.flight.fx || g.flight.birds)) continue;
      const body = scene.byId.get(g.body), b = body.cfg, upm = b.radius / (b.realRadiusKm * 1000);
      const up = quatRotate(body.rotation, g.dir), axis = quatRotate(body.rotation, [0, 1, 0]);
      const north = normalize(sub(axis, scale(up, dot(axis, up)))), east = cross(north, up);
      const o = rel(add(body.position, scale(up, b.radius + ((g.heightM || 0) + (g.raiseM || 0)) * upm)));
      const E = scale(east, upm), N = scale(north, upm), U = scale(up, upm);
      const prims = g.flight.fx ? fxPrimitives(g.flight.fx, nowS) : [];
      if (g.flight.birds) {                       // scene/birdStrike.js: the camera in pad ENU, so the bird comes in from the side
        const eye = [-dot(o, east) / upm, -dot(o, north) / upm, -dot(o, up) / upm];
        prims.push(...birdPrimitives(g.flight.birds, g.flight, nowS, eye));
      }
      for (const p of prims) {
        const v = p.verts, lines = p.mode !== 'tris', n = v.length;
        // Lines are 1 px in WebGL: each segment again ~1 px higher (as _drawPlaced's thick()).
        const w = new Float32Array(lines ? n * 2 : n);
        for (let k = 0; k < n; k += 3) {
          for (let i = 0; i < 3; i++) w[k + i] = o[i] + E[i] * v[k] + N[i] * v[k + 1] + U[i] * v[k + 2];
        }
        if (lines) {
          for (let k = 0; k < n; k += 6) {
            const d = Math.hypot(w[k] + w[k + 3], w[k + 1] + w[k + 4], w[k + 2] + w[k + 5]) * 0.5 * 0.0016;
            for (let i = 0; i < 6; i++) w[n + k + i] = w[k + i] + up[i % 3] * d;
          }
        }
        if (p.additive) gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
        this._lines(w, p.color, p.mode === 'tris' ? gl.TRIANGLES : gl.LINES);
        if (p.additive) gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      }
    }
  }

  // Atmosphere layers (scene/atmosphereLayers.js) of terrain bodies: each layer's top and the
  // marked heights (ozone, Kármán line) as rings along the limb, at their real height. Rings of
  // shells the eye is inside are skipped. Expects the line program in use.
  _drawAtmoLayers(scene, rel, cam) {
    const gl = this.gl;
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
    for (const node of scene.nodes) {
      const b = node.cfg;
      if (!b.terrain || !b.realRadiusKm) continue;
      const upm = b.radius / (b.realRadiusKm * 1000), c = rel(node.position);
      const rings = [...LAYERS.map((l) => [l.top, l.color, 0.55]), ...MARKS.map((m) => [m.alt, m.color, 0.8])];
      for (const [alt, color, a] of rings) {
        const L = limbCircle(c, b.radius + alt * upm, [0, 0, 0]);
        if (!L) continue;
        let u = cross(L.normal, cam.up);
        if (Math.hypot(...u) < 1e-9) u = cross(L.normal, [1, 0, 0]);
        u = normalize(u);
        const v = cross(L.normal, u), n = 192, w = new Float32Array(n * 6);
        for (let k = 0; k < n; k++) {
          for (let j = 0; j < 2; j++) {
            const t = ((k + j) / n) * Math.PI * 2, cs = Math.cos(t) * L.radius, sn = Math.sin(t) * L.radius;
            for (let i = 0; i < 3; i++) w[k * 6 + j * 3 + i] = L.center[i] + u[i] * cs + v[i] * sn;
          }
        }
        this._lines(w, [...color, a]);
      }
    }
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  }

  _tris(verts, color) {
    if (!verts.length) return;
    const gl = this.gl, l = this.prog.line;
    l.set('uColor', color);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.DYNAMIC_DRAW);
    bindAttrib(gl, 0, this.lineBuf, 3);
    bindAttrib(gl, 1, null);
    bindAttrib(gl, 2, null);
    gl.drawArrays(gl.TRIANGLES, 0, verts.length / 3);
  }

  // Physics flight effects of a vehicle node (cfg.fx, filled from the telemetry by main.js): the
  // trajectory trail, the exhaust plume (length ∝ plume_intensity, width ∝ plume_expansion_ratio,
  // colour by exhaust regime, flicker when sputtering), a venting puff for a leak and a parachute.
  // A few flat additive cones and lines: no particles, no extra shaders. Expects the line program.
  // A path as a camera-facing ribbon `px` CSS pixels wide (WebGL lines are 1 px on most GPUs),
  // over a dark halo 2 px wider so it reads on a bright Earth and on black space alike.
  // pts: camera-relative points. Always solid and continuous (render/ribbon.js ribbonStrip:
  // neighbouring segments share their edge vertices, so no gaps, no overlaps doubling the alpha,
  // no dash pattern to crawl along the line as it grows or the clock changes speed).
  _ribbon(pts, px, color) {
    if (!pts || pts.length < 2) return;
    const build = (w) => ribbonStrip(pts, (p) => length(p) * this._pxk * w * 0.5);
    const gl = this.gl;
    gl.disable(gl.CULL_FACE);
    gl.depthMask(false);
    this._tris(build(px + 2), [0, 0, 0, 0.5 * color[3]]);
    gl.depthMask(true);
    this._tris(build(px), color);
    gl.enable(gl.CULL_FACE);
  }

  // Flight paths of a vehicle (cfg.fx.paths, main.js updatePaths), Earth-frame scene units.
  _drawPaths(paths, earth, rel) {
    const at = (p) => rel(add(earth.position, quatRotate(earth.rotation, p)));
    const map = (list) => (list ? list.map(at) : null);
    this._ribbon(map(paths.ground), 2, [0.45, 1, 0.55, 0.75]);                  // where it has flown over
    this._ribbon(map(paths.futureGround), 1.5, [0.45, 1, 0.55, 0.4]);         // where it will fly over (fainter)
    for (const tr of paths.pieces.values()) this._ribbon(map(tr), 2, [1, 0.55, 0.2, 0.9]);   // stages, fairings
    this._ribbon(map(paths.past), 3, [0.35, 0.9, 1, 1]);                        // the vehicle's own track
    // the prediction: solid like the flown track; an orbit brighter than a ballistic arc
    if (paths.future) this._ribbon(map(paths.future), 2.5, paths.pred && paths.pred.orbit ? [1, 0.85, 0.3, 0.95] : [1, 0.85, 0.3, 0.7]);
    if (paths.drop) this._ribbon(map(paths.drop), 1, [1, 1, 1, 0.55]);
    for (const m of paths.markers) {                                           // apsides, impact: small diamonds
      const c = at(m.p), k = length(c) * this._pxk * 7;
      const r = scale(this._camRight, k), u = scale(this._camUp, k);
      this._ribbon([add(c, u), add(c, r), sub(c, u), sub(c, r), add(c, u)], 2.5, [...m.color, 1]);
    }
  }

  // Spacecraft left in orbit (main.js placeOrbiters): orbit ring + a marker each, Earth-frame units.
  // Schematic on purpose: no mesh, a few hundred vertices per spacecraft.
  _drawOrbiters(scene, rel, list) {
    const earth = scene.byId.get('earth');
    if (!earth) return;
    const gl = this.gl;
    const at = (p) => rel(add(earth.position, quatRotate(earth.rotation, p)));
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    for (const o of list) {
      if (o.ring) this._ribbon(o.ring.map(at), o.focused ? 2.5 : 1.8, [...o.color, o.focused ? 0.95 : 0.6]);
      const c = at(o.pos), k = length(c) * this._pxk * (o.focused ? 9 : 7);
      const r = scale(this._camRight, k), u = scale(this._camUp, k);
      this._ribbon([add(c, u), add(c, r), sub(c, u), sub(c, r), add(c, u)], 3, [...o.color, 1]);   // diamond
      this._ribbon([add(c, scale(r, 0.25)), sub(c, scale(r, 0.25))], 3, [...o.color, 1]);            // centre dot
    }
  }

  _drawFlightFx(scene, rel, nowS, options = {}) {
    const gl = this.gl;
    for (const node of scene.nodes) {
      const fx = node.cfg.fx;
      if (!fx || !drawnInViewport(node)) continue;
      const s = node.cfg.meshScale || 1;
      const off = fx.cmB || [0, 0, 0];
      // body-frame metres (mesh coordinates) -> camera-relative world
      const W = (p) => rel(add(node.position, quatRotate(node.rotation, scale(sub(p, off), s))));
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      const earth = fx.trailBody && scene.byId.get(fx.trailBody);
      if (earth && fx.paths && options.showOrbits !== false) {
        this._drawPaths(fx.paths, earth, rel);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      }
      if (earth && fx.pieces && fx.pieces.length) {     // separated pieces: small crosses sized by distance
        const v = [];
        for (const p of fx.pieces) {
          const c = rel(add(earth.position, quatRotate(earth.rotation, p)));
          const k = Math.max(length(c) * 0.006, 2 * s);
          v.push(c[0] - k, c[1], c[2], c[0] + k, c[1], c[2], c[0], c[1] - k, c[2], c[0], c[1] + k, c[2],
            c[0], c[1], c[2] - k, c[0], c[1], c[2] + k);
        }
        this._lines(v, [1, 0.75, 0.35, 0.95]);
      }
      if (fx.chute > 0) {
        const R = fx.radius * (1.5 + 2.5 * Math.min(fx.chute / 20, 1)), top = fx.noseX + 4 * fx.radius + 2 * R, v = [];
        for (let k = 0; k < 24; k++) {
          const a0 = (k / 24) * 2 * Math.PI, a1 = ((k + 1) / 24) * 2 * Math.PI;
          v.push(...W([top - R * 0.4, R * Math.cos(a0), R * Math.sin(a0)]), ...W([top - R * 0.4, R * Math.cos(a1), R * Math.sin(a1)]));
          if (k % 3 === 0) {
            v.push(...W([fx.noseX, 0, 0]), ...W([top - R * 0.4, R * Math.cos(a0), R * Math.sin(a0)]));
            v.push(...W([top - R * 0.4, R * Math.cos(a0), R * Math.sin(a0)]), ...W([top, 0.5 * R * Math.cos(a0), 0.5 * R * Math.sin(a0)]));
            v.push(...W([top, 0.5 * R * Math.cos(a0), 0.5 * R * Math.sin(a0)]), ...W([top + 0.15 * R, 0, 0]));
          }
        }
        this._lines(v, [1, 0.45, 0.25, 0.95]);
      }
      gl.disable(gl.CULL_FACE);
      gl.blendFunc(gl.ONE, gl.ONE); // additive glow
      const cone = (x0, r0, len, rTip, dir = [-1, 0, 0], side = [0, 1, 0]) => {
        const up = cross(dir, side), v = [], n = 14;
        const P = (x, r, a) => add(add(scale(dir, x), scale(side, r * Math.cos(a))), scale(up, r * Math.sin(a)));
        for (let k = 0; k < n; k++) {
          const a0 = (k / n) * 2 * Math.PI, a1 = ((k + 1) / n) * 2 * Math.PI;
          const b0 = add(x0, P(0, r0, a0)), b1 = add(x0, P(0, r0, a1));
          const t0 = add(x0, P(len, rTip, a0)), t1 = add(x0, P(len, rTip, a1));
          v.push(...W(b0), ...W(b1), ...W(t1), ...W(b0), ...W(t1), ...W(t0));
        }
        return v;
      };
      const pl = fx.plume;
      if (pl && pl.intensity > 0) {
        const sput = pl.regime === 'sputtering_flameout';
        const flick = sput ? 0.3 + 0.7 * Math.abs(Math.sin(nowS * 22)) : 0.92 + 0.08 * Math.sin(nowS * 31);
        const vac = pl.regime === 'underexpanded_vacuum';
        const len = fx.length * (0.25 + 0.9 * pl.intensity) * (vac ? 1.6 : 1) * flick;
        const rn = fx.nozzleR, spread = Math.min(Math.max(pl.expansion, 0.4), 6);
        const tail = [fx.nozzleX, 0, 0];
        const outer = vac ? [0.35, 0.25, 0.45] : sput ? [0.9, 0.35, 0.08] : [0.95, 0.5, 0.12];
        this._tris(cone(tail, rn, len, rn * (vac ? 2.5 * spread : 0.35 + 0.3 * spread)), [...outer.map((c) => c * 0.55 * flick), 1]);
        this._tris(cone(tail, rn * 0.6, len * 0.45, rn * 0.15), [1 * flick, 0.85 * flick, 0.5 * flick, 1]);
        if (pl.regime === 'overexpanded' || pl.regime === 'nominal') { // shock diamonds in dense air
          for (let k = 1; k <= 3; k++) this._tris(cone([fx.nozzleX - len * 0.12 * k, 0, 0], rn * 0.35, len * 0.05, 0), [0.6, 0.6, 0.55, 1]);
        }
      }
      if (fx.leak) {
        const puff = 0.6 + 0.4 * Math.sin(nowS * 6);
        this._tris(cone([fx.leakX, 0, fx.radius], fx.radius * 0.1, fx.radius * 4 * puff, fx.radius * 1.2, [0, 0, 1], [1, 0, 0]),
          [0.25, 0.27, 0.3, 1]);
      }
      gl.enable(gl.CULL_FACE);
    }
  }

  // Wind components (cfg.kind 'wind', cfg.wind = placement): streaks drifting downwind inside the
  // component's cylinder, a mast with a pennant and an arrow on the ground. Plus a ring on the
  // ground around the selected placed node. Expects the line program in use.
  _drawPlaced(scene, eye, rel, nowS) {
    const dt = this._lastWindS === undefined ? 0 : Math.min(nowS - this._lastWindS, 0.1);
    this._lastWindS = nowS;
    for (const node of scene.nodes) {
      const cfg = node.cfg, g = cfg.ground;
      if (!g || !node.cameraFrame || !drawnInViewport(node)) continue;
      const body = scene.byId.get(g.body), upm = body.cfg.radius / (body.cfg.realRadiusKm * 1000);
      const f = node.cameraFrame; // +x north, +y up, +z east (heading 0 for winds)
      const N = quatRotate(f, [1, 0, 0]), U = quatRotate(f, [0, 1, 0]), E = quatRotate(f, [0, 0, 1]);
      const groundPt = add(body.position, scale(quatRotate(body.rotation, g.dir), body.cfg.radius + (g.heightM || 0) * upm));
      const at = (e, n, u) => rel(add(groundPt, scale(add(add(scale(E, e), scale(N, n)), scale(U, u)), upm)));
      // WebGL lines are 1 px: draw each segment again shifted ~1 px up (offset grows with distance).
      const thick = (verts, copies = 1) => {
        const out = verts.slice();
        for (let c = 1; c <= copies; c++) {
          for (let k = 0; k < verts.length; k += 6) {
            const mid = [(verts[k] + verts[k + 3]) / 2, (verts[k + 1] + verts[k + 4]) / 2, (verts[k + 2] + verts[k + 5]) / 2];
            const o = scale(U, length(mid) * 0.0016 * c);
            out.push(verts[k] + o[0], verts[k + 1] + o[1], verts[k + 2] + o[2], verts[k + 3] + o[0], verts[k + 4] + o[1], verts[k + 5] + o[2]);
          }
        }
        return out;
      };

      if (cfg.id === this.selectedId) {
        const r = cfg.wind ? cfg.wind.radiusM : Math.max((cfg.radius || 0) / upm * 1.3, 3);
        const ring = [];
        for (let k = 0; k < 64; k++) {
          for (const kk of [k, k + 1]) {
            const a = (kk / 64) * 2 * Math.PI;
            ring.push(...at(Math.cos(a) * r, Math.sin(a) * r, 1.5));
          }
        }
        this._lines(thick(ring), [1, 0.85, 0.3, 0.95]);
      }
      if (!cfg.wind) continue;

      const w = cfg.wind, R = w.radiusM;
      if (length(sub(eye, node.position)) > R * 80 * upm) continue; // too far to see
      const v = windVectorENU(w), speed = w.speedMs;
      const strong = Math.min(speed / 30, 1);
      const col = [0.55 + 0.45 * strong, 0.85 - 0.45 * strong, 1 - 0.7 * strong];
      // Gusts: the speed rises and falls over a few seconds.
      const gust = w.gustMs * 0.5 * (1 + Math.sin(nowS * 0.9 + R) * Math.sin(nowS * 0.37 + 1.3));
      const travel = (this.windTravel.get(cfg.id) || 0) + (speed + gust) * dt;
      this.windTravel.set(cfg.id, travel);

      const hv = Math.hypot(v[0], v[1]);
      const fwd = hv > 1e-6 ? [v[0] / hv, v[1] / hv] : [0, 1]; // horizontal downwind (east, north)
      const side = [-fwd[1], fwd[0]];
      const dir3 = speed > 0 ? v.map((x) => x / speed) : [0, 0, 0];
      const streaks = [];
      const len = Math.max(Math.min(speed * 2, R * 0.15), R * 0.05);
      const n = Math.round(160 + Math.min(R, 2000) * 0.2);
      for (let k = 0; k < n; k++) {
        const h1 = Math.sin(k * 12.9898) * 43758.5453, a = h1 - Math.floor(h1);
        const h2 = Math.sin(k * 78.233) * 12543.21, b = h2 - Math.floor(h2);
        const h3 = Math.sin(k * 39.425) * 24634.63, c = h3 - Math.floor(h3);
        const across = (b * 2 - 1) * R, along0 = (a * 2 - 1) * R, z0 = 2 + c * (w.topM - 2);
        // Each streak loops along the wind, 2R long: its start is fixed, its offset grows with travel.
        const u = (((along0 + travel) % (2 * R)) + 2 * R) % (2 * R) - R;
        const pe = fwd[0] * u + side[0] * across, pn = fwd[1] * u + side[1] * across, pu = z0 + dir3[2] * u;
        if (pe * pe + pn * pn > R * R || pu < 0.5 || pu > w.topM) continue;
        streaks.push(...at(pe, pn, pu), ...at(pe - dir3[0] * len, pn - dir3[1] * len, pu - dir3[2] * len));
      }
      this._lines(thick(streaks), [...col, 0.8]);

      // Mast with a pennant pointing downwind, and a ground arrow scaled with the radius.
      const mast = Math.max(35, R * 0.1), pen = mast * 0.4 * (0.4 + 0.6 * Math.min(speed / 15, 1));
      const tip = [fwd[0] * pen, fwd[1] * pen, mast - pen * 0.15 + dir3[2] * pen];
      const marker = [
        ...at(0, 0, 0), ...at(0, 0, mast),
        ...at(0, 0, mast), ...at(tip[0], tip[1], tip[2]),
        ...at(0, 0, mast * 0.85), ...at(tip[0], tip[1], tip[2]),
      ];
      const A = R * 0.5, hd = A * 0.18, lift = Math.max(25, R * 0.04); // above the tree tops
      const ax = (s, t) => [fwd[0] * s + side[0] * t, fwd[1] * s + side[1] * t];
      const [t0, t1, t2, t3] = [ax(-A * 0.5, 0), ax(A * 0.5, 0), ax(A * 0.5 - hd, hd * 0.6), ax(A * 0.5 - hd, -hd * 0.6)];
      marker.push(...at(...t0, lift), ...at(...t1, lift), ...at(...t1, lift), ...at(...t2, lift), ...at(...t1, lift), ...at(...t3, lift));
      this._lines(thick(marker, 2), [...col, 1]);
    }
  }

  resize(width, height, pixelRatio) {
    this.pixelRatio = pixelRatio;
    this.gl.canvas.width = Math.round(width * pixelRatio);
    this.gl.canvas.height = Math.round(height * pixelRatio);
    this.gl.viewport(0, 0, this.gl.canvas.width, this.gl.canvas.height);
  }

  // Projects a world position to CSS pixels; null when behind the camera.
  project(world) {
    if (!this.viewProj) return null;
    const p = transformPoint(this.viewProj, sub(world, this.eye));
    if (p[3] <= 0 || Math.abs(p[0]) > 1.2 || Math.abs(p[1]) > 1.2) return null;
    const c = this.gl.canvas;
    return [((p[0] + 1) / 2) * (c.width / this.pixelRatio), ((1 - p[1]) / 2) * (c.height / this.pixelRatio)];
  }

  render(scene, camera, tDays, options) {
    const gl = this.gl;
    const eye = camera.eye;
    this.eye = eye;
    const rel = (p) => sub(p, eye);
    const aspect = gl.canvas.width / gl.canvas.height;
    // camera: { eye, forward, up, scaleHint } (OrbitCamera and FlyCamera both provide it).
    const proj = mat4Perspective(this.config.fovDeg * DEG, aspect, 0.0001, FAR);
    const view = mat4LookAt([0, 0, 0], camera.forward, camera.up);
    this.viewProj = mat4Multiply(proj, view);
    const vp = this.viewProj;
    // world units per CSS pixel at unit distance, and the camera's screen axes (ribbons, markers)
    this._pxk = (2 * Math.tan((this.config.fovDeg * DEG) / 2)) / (gl.canvas.height / (this.pixelRatio || 1));
    this._camRight = normalize(cross(camera.forward, camera.up));
    this._camUp = cross(this._camRight, camera.forward);

    const sun = scene.nodes.find((n) => n.cfg.kind === 'star');
    const light = sun ? sun.cfg.light : { color: [1, 1, 1], intensity: 1 };
    const lightColor = scale(light.color, light.intensity);
    const lightPos = sun ? rel(sun.position) : [1e4, 0, 0];

    gl.clearColor(0, 0, 0, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    // Background: sky stars at infinity, then the world-fixed star shell (parallax).
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE);
    const st = this.prog.stars;
    const drawPoints = (pts, mode, cell = 1) => {
      st.use();
      st.set('uViewProj', vp);
      st.set('uLogDepth', LOG_DEPTH);
      st.set('uPointScale', this.pixelRatio * (this.quality.starScale || 1));
      st.set('uMode', mode);
      st.set('uEye', eye);
      st.set('uCell', cell);
      st.set('uDim', starDim);
      bindAttrib(gl, 0, pts.pos, 3);
      bindAttrib(gl, 1, null);
      bindAttrib(gl, 2, null);
      bindAttrib(gl, 3, pts.col, 3);
      bindAttrib(gl, 4, pts.size, 1);
      gl.drawArrays(gl.POINTS, 0, pts.count);
      bindAttrib(gl, 3, null);
      bindAttrib(gl, 4, null);
    };
    // Inside a sunlit atmosphere the sky outshines the stars.
    let starDim = 1;
    for (const node of scene.nodes) {
      const s = node.cfg.atmosphere && node.cfg.atmosphere.scattering;
      if (!s) continue;
      const d = sub(eye, node.position), r = length(d);
      const altKm = (r / node.cfg.radius - 1) * node.cfg.realRadiusKm;
      const sunUp = sun ? dot(scale(d, 1 / r), normalize(sub(sun.position, node.position))) : -1;
      const day = smoothstep(-0.12, 0.12, sunUp) * (1 - smoothstep(25, 90, altKm));
      starDim = Math.min(starDim, 1 - 0.97 * day);
    }
    drawPoints(this.stars, 0);
    if (this.nearStars) drawPoints(this.nearStars, 1);

    // Opaque bodies and craft.
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    const b = this.prog.body;
    b.use();
    b.set('uLogDepth', LOG_DEPTH);
    b.setInt('uTex', 0);
    b.setInt('uDetail', 1);
    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, this.detailTile);
    b.set('uViewProj', vp);
    b.set('uCamPos', [0, 0, 0]);
    b.set('uLightPos', lightPos);
    gl.activeTexture(gl.TEXTURE0);

    const drawBody = (model, mesh, tex, texel, mat, alphaMode) => {
      b.set('uModel', model);
      b.set('uNormalMat', mat3Normal(model));
      b.set('uTexel', texel);
      b.set('uTint', mat.tint || [1, 1, 1]);
      b.set('uBump', mat.bump || 0);
      b.set('uWrap', mat.wrap || 0);
      b.set('uSpec', mat.spec || 0);
      b.set('uSpecPower', mat.specPower || 24);
      b.set('uSeaLevel', mat.seaLevel === undefined ? -1 : mat.seaLevel);
      b.set('uEmissive', mat.emissive || 0);
      b.set('uRim', mat.rim || [0, 0, 0, 0]);
      b.set('uAlphaMode', alphaMode);
      // material.detail: { scale: tiles per v-span, strength, bump, fade (in body radii) }
      const d = mat.detail;
      b.set('uDetailParams', d ? [d.scale || 64, d.strength ?? 0.3, d.bump ?? 1] : [0, 0, 0]);
      b.set('uDetailFade', d ? (d.fade || 0.6) * (mat.radius || 1) : 1);
      gl.bindTexture(gl.TEXTURE_2D, tex);
      drawMesh(gl, mesh);
    };

    const shapeScale = (cfg, k = 1) => (cfg.shape || [1, 1, 1]).map((s) => s * cfg.radius * k);

    for (const node of scene.nodes) {
      const { cfg } = node;
      const item = this.items.get(cfg.id);
      if (!item && cfg.kind !== 'vehicle' && cfg.kind !== 'pad') continue;
      if (!drawnInViewport(node)) continue;
      const t = rel(node.position);
      if (cfg.kind === 'star') {
        b.set('uLightColor', [0, 0, 0]);
        b.set('uAmbient', [0, 0, 0]);
        b.set('uNightFloor', [0, 0, 0]);
        drawBody(mat4Compose(t, node.rotation, cfg.radius), item.mesh, this.white, [0, 0],
          { tint: cfg.glow ? cfg.glow.color : [1, 0.9, 0.7], emissive: 1.2 }, 0);
        continue;
      }
      b.set('uLightColor', lightColor);
      b.set('uAmbient', this.config.ambient);
      b.set('uNightFloor', this.config.nightFloor || [0, 0, 0]);   // night sides: dim, never black
      if (cfg.kind === 'vehicle' || cfg.kind === 'pad') {
        const parts = this.vehicleMeshes.get(cfg.meshKey || 'current');
        if (!parts) continue;
        // Night / eclipse: a stronger fill and a rim outline as the Sun is hidden (visual only).
        const vn = this.config.vehicleNight || { fill: [0.06, 0.07, 0.09], rim: [0, 0, 0], rimDay: 0, rimNight: 0 };
        const dark = 1 - (sun ? sunlit(node.position, sun.position, scene) : 1);
        b.set('uAmbient', vn.fill.map((v, i) => [0.06, 0.07, 0.09][i] + (v - [0.06, 0.07, 0.09][i]) * dark));
        b.set('uNightFloor', [0, 0, 0]);      // vehicles have their own fill and rim
        const rim = [...vn.rim, vn.rimDay + (vn.rimNight - vn.rimDay) * dark];
        // In flight (cfg.fx, see main.js): the pose is the physics CM, which moves in the body as tanks
        // drain and stages drop; shift the mesh so the geometry stays put. Jettisoned stages are hidden.
        const fx = cfg.fx;
        const tt = fx && fx.cmB ? add(t, quatRotate(node.rotation, scale(fx.cmB, -(cfg.meshScale || 1)))) : t;
        const model = mat4Compose(tt, node.rotation, cfg.meshScale || 1);
        for (const part of parts) {
          if (fx && fx.hideAll) break;          // handed over to a spacecraft left in orbit (scene/orbiters.js)
          if (fx && fx.hideStages && fx.hideStages.has(part.stage)) continue;
          if (fx && fx.hideNames && fx.hideNames.size && fx.hideNames.has(slug(part.name))) continue;
          if (part.doubleSided) gl.disable(gl.CULL_FACE);
          // a spinning part (scene/uav.js propellers): turned about the mesh's +x (up) through its
          // pivot by fx.spin[spinIndex] radians; one small matrix per part, no extra geometry
          const pm = part.pivot && fx && fx.spin ? mat4Multiply(model, mat4Compose(part.pivot,
            quatFromAxisAngle([1, 0, 0], fx.spin[part.spinIndex] || 0), 1)) : model;
          drawBody(pm, part.gpu, this.white, [0, 0], { tint: part.color, spec: part.spec, specPower: 40, wrap: 0.05, rim }, 0);
          if (part.doubleSided) gl.enable(gl.CULL_FACE);
        }
        continue;
      }
      if (cfg.kind === 'craft') {
        const model = mat4Compose(t, node.rotation, cfg.size || 0.05);
        for (const part of item.parts) {
          drawBody(model, part.mesh, this.white, [0, 0], { tint: part.color, spec: part.spec, specPower: 40, wrap: 0.1 }, 0);
        }
        continue;
      }
      const mat = { ...cfg.material, seaLevel: item.surface.meta.seaLevel, radius: cfg.radius };
      drawBody(mat4Compose(t, node.rotation, shapeScale(cfg)), item.mesh, item.surface.tex, item.surface.texel, mat, 0);
    }

    // Ground patch under the camera (terrain bodies only, below terrain.maxAltitudeKm). Opaque.
    this._drawTerrain(scene, eye, rel, vp, lightPos, lightColor, sun, options);

    // Translucent passes: no depth writes.
    gl.depthMask(false);
    gl.enable(gl.BLEND);

    // Space dust wraps around the eye: it streams past while flying and gives near-field depth.
    if (this.dust && options.showDust) {
      gl.blendFunc(gl.ONE, gl.ONE);
      drawPoints(this.dust, 2, this.config.dust.cell);
    }

    if (options.showOrbits) {
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      const l = this.prog.line;
      l.use();
      l.set('uLogDepth', LOG_DEPTH);
      l.set('uViewProj', vp);
      l.set('uColor', this.config.orbitColor);
      for (const node of scene.nodes) {
        const { cfg } = node;
        if (!cfg.orbit || !cfg.parent || node.external || cfg.ground || !drawnInViewport(node)) continue;
        // Huge orbits passing through a close-up view only draw stray lines across the screen.
        if (cfg.orbit.radius > camera.scaleHint * 40) continue;
        const parent = scene.byId.get(cfg.parent);
        l.set('uModel', mat4Compose(rel(parent.position), orbitFrame(cfg.orbit), cfg.orbit.radius));
        drawMesh(gl, this.circle, gl.LINE_LOOP);
      }
    }

    // Placed components (wind streaks, markers) and the selection ring: depth-tested lines.
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    this.prog.line.use();
    this.prog.line.set('uLogDepth', LOG_DEPTH);
    this.prog.line.set('uViewProj', vp);
    this.prog.line.set('uModel', mat4Compose([0, 0, 0], [0, 0, 0, 1], 1));
    // Animation time: the app's visual clock (stops while paused), else the wall clock.
    const animS = options && Number.isFinite(options.fxS) ? options.fxS : performance.now() / 1000;
    this._drawPlaced(scene, eye, rel, animS);
    this._drawFlightFx(scene, rel, animS, options);
    if (options.orbiterDraw && options.orbiterDraw.length) this._drawOrbiters(scene, rel, options.orbiterDraw);
    this._drawFx(scene, rel, animS);          // scene/flightFx.js (form2): idle until fed
    if (options.showAtmoLayers) this._drawAtmoLayers(scene, rel, camera);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

    // Clouds (alpha blended) use the body program again.
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    b.use();
    b.set('uLightColor', lightColor);
    b.set('uAmbient', this.config.ambient);
    b.set('uNightFloor', scale(this.config.nightFloor || [0, 0, 0], 0.6));   // night clouds: faint, not black
    for (const node of scene.nodes) {
      const item = this.items.get(node.cfg.id);
      if (!item || !item.clouds) continue;
      const c = node.cfg.clouds;
      const drift = quatMultiply(node.rotation, quatFromAxisAngle([0, 1, 0], tDays * (c.speed || 0)));
      // The cloud shell is a low-resolution texture: fade it out on the way down to the ground
      // (it would cover the whole sky as a blur), fully shown again from ~60 km up.
      const altKm = node.cfg.realRadiusKm ? (length(sub(eye, node.position)) / node.cfg.radius - 1) * node.cfg.realRadiusKm : Infinity;
      const fade = node.cfg.terrain ? smoothstep(25, 60, altKm) : 1;
      if (fade <= 0) continue;
      drawBody(mat4Compose(rel(node.position), drift, shapeScale(node.cfg, c.scale || 1.01)),
        item.mesh, item.clouds.tex, item.clouds.texel, { wrap: 0.1 }, fade);
    }

    // Atmosphere rims (additive).
    gl.blendFunc(gl.ONE, gl.ONE);
    const a = this.prog.atmo;
    a.use();
    a.set('uLogDepth', LOG_DEPTH);
    a.set('uViewProj', vp);
    a.set('uCamPos', [0, 0, 0]);
    a.set('uLightPos', lightPos);
    for (const node of scene.nodes) {
      const atm = node.cfg.atmosphere;
      const item = this.items.get(node.cfg.id);
      if (!atm || !item || atm.scattering) continue;
      const model = mat4Compose(rel(node.position), node.rotation, shapeScale(node.cfg, atm.scale || 1.03));
      a.set('uModel', model);
      a.set('uNormalMat', mat3Normal(model));
      a.set('uColor', atm.color);
      a.set('uIntensity', atm.intensity || 1);
      a.set('uPower', atm.power || 3);
      drawMesh(gl, item.mesh);
    }

    // Scattering atmospheres: front faces from outside the shell, back faces from inside it,
    // so the shell always covers the sky it shades and still depth-tests against the planet.
    const sc = this.prog.scatter;
    sc.use();
    sc.set('uLogDepth', LOG_DEPTH);
    sc.set('uViewProj', vp);
    sc.set('uLightPos', lightPos);
    for (const node of scene.nodes) {
      const atm = node.cfg.atmosphere, s = atm && atm.scattering;
      const item = this.items.get(node.cfg.id);
      if (!s || !item) continue;
      const top = 1 + s.heightKm / node.cfg.realRadiusKm;
      const center = rel(node.position);
      const inside = Math.hypot(...center) < node.cfg.radius * top;
      gl.cullFace(inside ? gl.FRONT : gl.BACK);
      const model = mat4Compose(center, node.rotation, node.cfg.radius * top);
      sc.set('uModel', model);
      sc.set('uNormalMat', mat3Normal(model));
      sc.set('uCenter', center);
      sc.set('uRadius', node.cfg.radius);
      sc.set('uRadiusKm', node.cfg.realRadiusKm);
      sc.set('uAtmoTop', top);
      sc.set('uBetaR', s.rayleigh);
      sc.set('uBetaM', s.mie);
      sc.set('uScaleH', [s.rayleighHeightKm, s.mieHeightKm]);
      sc.set('uMieG', s.mieG);
      // sunPower is tuned for the view from orbit; down in the air the eye adapts to the bright
      // sky, so raise the exposure toward groundExposure below ~60 km.
      const altKm = (Math.hypot(...center) / node.cfg.radius - 1) * node.cfg.realRadiusKm;
      sc.set('uSunPower', s.sunPower * (1 + ((s.groundExposure || 1) - 1) * (1 - smoothstep(10, 60, altKm))));
      drawMesh(gl, item.mesh);
    }
    gl.cullFace(gl.BACK);

    // Sun corona billboard, facing the camera.
    if (sun && sun.cfg.glow) {
      gl.disable(gl.CULL_FACE);
      const g = this.prog.glow;
      g.use();
      g.set('uLogDepth', LOG_DEPTH);
      const center = rel(sun.position);
      const fwd = normalize(center);
      const right = normalize([fwd[2], 0, -fwd[0]]);
      const up = [
        right[1] * fwd[2] - right[2] * fwd[1],
        right[2] * fwd[0] - right[0] * fwd[2],
        right[0] * fwd[1] - right[1] * fwd[0],
      ];
      g.set('uViewProj', vp);
      // Pull the quad toward the camera so the sun sphere does not cut it in half.
      g.set('uCenter', sub(center, scale(fwd, Math.min(sun.cfg.radius * 1.05, length(center) * 0.5))));
      g.set('uRight', right);
      g.set('uUp', up);
      g.set('uSize', sun.cfg.glow.size);
      g.set('uColor', sun.cfg.glow.color);
      drawMesh(gl, this.quad);
      gl.enable(gl.CULL_FACE);
    }

    gl.depthMask(true);
    gl.disable(gl.BLEND);
  }
}
