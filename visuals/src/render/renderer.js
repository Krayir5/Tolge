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
  DEG, add, sub, scale, dot, normalize, mat4Multiply, mat4Perspective, mat4LookAt, mat4Compose, mat3Normal,
  transformPoint, quatMultiply, quatFromAxisAngle, quatRotate, quatConjugate, length,
} from '../core/math.js';
import { bakeTexture, bakeDetailTile } from '../textures/procedural.js';
import { createEarthTerrain } from '../terrain/earthTerrain.js';
import { buildPatch, patchIsStale } from '../terrain/surfacePatch.js';

const smoothstep = (a, b, x) => {
  const t = Math.min(Math.max((x - a) / (b - a), 0), 1);
  return t * t * (3 - 2 * t);
};
import { createStarfield, createDust } from '../scene/starfield.js';
import { orbitFrame } from '../scene/scene.js';
import { models } from '../config/models.js';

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
    this.sphereCache = new Map();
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
      if (cfg.kind === 'vehicle') {
        this.items.set(cfg.id, item); // meshes arrive later through setVehicle()
        continue;
      }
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

  _drawTerrain(scene, eye, rel, vp, lightPos, lightColor, sun) {
    const gl = this.gl;
    for (const [id, terrain] of this.terrains) {
      const node = scene.byId.get(id), cfg = node.cfg;
      const Rm = cfg.realRadiusKm * 1000, upm = cfg.radius / Rm;
      const local = quatRotate(quatConjugate(node.rotation), sub(eye, node.position));
      const altM = length(local) / upm - Rm;
      if (altM > cfg.terrain.maxAltitudeKm * 1000) continue;
      let p = this.patches.get(id);
      const below = normalize(local);
      const aglM = Math.max(altM - Math.max(terrain.sample(below[0], below[1], below[2]).heightM, 0), 1);
      if (!p || patchIsStale(p.data, local, altM, Rm, aglM)) {
        const data = buildPatch(terrain, local, Math.max(altM, 1), Rm, 56, 96, aglM);
        if (p) for (const buf of [p.gpu.pos, p.gpu.nrm, p.gpu.col, p.gpu.idx]) gl.deleteBuffer(buf);
        const gpu = uploadMesh(gl, { positions: data.positions, normals: data.normals, indices: data.indices });
        gpu.col = uploadMesh(gl, { positions: data.colors }).pos;
        p = { data, gpu };
        this.patches.set(id, p);
      }
      // Patch origin in world space (doubles), then camera-relative: stays precise at metre scale.
      const originWorld = add(node.position, quatRotate(node.rotation, scale(p.data.origin, upm)));
      const model = mat4Compose(rel(originWorld), node.rotation, upm);
      const up = normalize(sub(eye, node.position));
      const sunUp = sun ? dot(up, normalize(sub(sun.position, eye))) : 1;
      const day = smoothstep(-0.1, 0.25, sunUp);
      const t = this.prog.terrain;
      t.use();
      t.set('uLogDepth', LOG_DEPTH);
      t.set('uViewProj', vp);
      t.set('uModel', model);
      t.set('uNormalMat', mat3Normal(model));
      t.set('uLightPos', lightPos);
      // Same eye adaptation as the sky (scattering groundExposure): brighter ground when low.
      const s = cfg.atmosphere && cfg.atmosphere.scattering;
      const exposure = 1 + ((s && s.groundExposure ? 1.8 : 1) - 1) * (1 - smoothstep(10000, 60000, altM));
      t.set('uLightColor', scale(lightColor, exposure));
      t.set('uAmbient', add(this.config.ambient, scale([0.1, 0.12, 0.14], day))); // skylight
      t.set('uFogColor', scale([0.6, 0.68, 0.78], 0.06 + 0.74 * day));
      t.set('uFogDist', 120000 * upm * Math.exp(Math.max(altM, 0) / 8000)); // thinner air, clearer view
      t.set('uFogAmount', 1 - smoothstep(30000, 120000, altM));
      t.set('uMetres', 1 / upm);
      // Patch origins are millions of metres; fold them into the noise period (102.4 km) so the
      // shader's float coordinates stay small. The noise wraps at that period: no seam.
      t.set('uOffset', p.data.origin.map((v) => ((v % 102400) + 102400) % 102400));
      bindAttrib(gl, 0, p.gpu.pos, 3);
      bindAttrib(gl, 1, p.gpu.nrm, 3);
      bindAttrib(gl, 2, null);
      bindAttrib(gl, 3, p.gpu.col, 4);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, p.gpu.idx);
      gl.drawElements(gl.TRIANGLES, p.gpu.count, gl.UNSIGNED_SHORT, 0);
      bindAttrib(gl, 3, null);
    }
  }

  // Replace the designed vehicle's meshes (parts from design/rocketMesh.js).
  setVehicle(parts) {
    const gl = this.gl;
    for (const p of this.vehicleParts || []) {
      for (const b of [p.gpu.pos, p.gpu.nrm, p.gpu.uv, p.gpu.idx]) if (b) gl.deleteBuffer(b);
    }
    this.vehicleParts = parts.map((p) => ({ ...p, gpu: uploadMesh(gl, p.mesh) }));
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
      if (!item) continue;
      const t = rel(node.position);
      if (cfg.kind === 'star') {
        b.set('uLightColor', [0, 0, 0]);
        b.set('uAmbient', [0, 0, 0]);
        drawBody(mat4Compose(t, node.rotation, cfg.radius), item.mesh, this.white, [0, 0],
          { tint: cfg.glow ? cfg.glow.color : [1, 0.9, 0.7], emissive: 1.2 }, 0);
        continue;
      }
      b.set('uLightColor', lightColor);
      b.set('uAmbient', this.config.ambient);
      if (cfg.kind === 'vehicle') {
        if (!this.vehicleParts) continue;
        b.set('uAmbient', [0.06, 0.07, 0.09]); // earthshine fill: keeps the design readable on the night side
        const model = mat4Compose(t, node.rotation, cfg.meshScale || 1);
        for (const part of this.vehicleParts) {
          if (part.doubleSided) gl.disable(gl.CULL_FACE);
          drawBody(model, part.gpu, this.white, [0, 0], { tint: part.color, spec: part.spec, specPower: 40, wrap: 0.05 }, 0);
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
    this._drawTerrain(scene, eye, rel, vp, lightPos, lightColor, sun);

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
        if (!cfg.orbit || !cfg.parent || node.external) continue;
        // Huge orbits passing through a close-up view only draw stray lines across the screen.
        if (cfg.orbit.radius > camera.scaleHint * 40) continue;
        const parent = scene.byId.get(cfg.parent);
        l.set('uModel', mat4Compose(rel(parent.position), orbitFrame(cfg.orbit), cfg.orbit.radius));
        drawMesh(gl, this.circle, gl.LINE_LOOP);
      }
    }

    // Clouds (alpha blended) use the body program again.
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    b.use();
    b.set('uLightColor', lightColor);
    b.set('uAmbient', this.config.ambient);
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
