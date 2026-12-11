// Draws the scene graph with WebGL1. Rendering is camera-relative: positions are shifted by
// the eye on the CPU (doubles) before upload, so the Moon stays jitter-free even though it sits
// ~1260 units from the origin.
//
// Draw order: stars -> opaque bodies + craft -> orbit lines -> clouds -> atmospheres -> sun glow.

import { createProgram, uploadMesh, uploadTexture, drawMesh, bindAttrib } from './gl.js';
import * as S from './shaders.js';
import { createSphere, createBoxes, createCircle } from '../core/geometry.js';
import {
  DEG, sub, scale, normalize, mat4Multiply, mat4Perspective, mat4LookAt, mat4Compose, mat3Normal,
  transformPoint, quatMultiply, quatFromAxisAngle, length,
} from '../core/math.js';
import { bakeTexture } from '../textures/procedural.js';
import { createStarfield } from '../scene/starfield.js';
import { orbitFrame } from '../scene/scene.js';
import { models } from '../config/models.js';

const DETAIL = { high: 1, normal: 0.6, low: 0.35 };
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
    this.sphereCache = new Map();
    const p = (v, f) => createProgram(gl, v, f);
    this.prog = {
      body: p(S.bodyVert, S.bodyFrag),
      atmo: p(S.bodyVert, S.atmosphereFrag),
      stars: p(S.starVert, S.starFrag),
      glow: p(S.glowVert, S.glowFrag),
      line: p(S.lineVert, S.lineFrag),
    };
    this.white = uploadTexture(gl, { width: 1, height: 1, data: new Uint8Array([255, 255, 255, 255]) });
    this.quad = uploadMesh(gl, { positions: new Float32Array([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0]), indices: new Uint16Array([0, 1, 2, 0, 2, 3]) });
    this.circle = uploadMesh(gl, { positions: createCircle(256) });
    const stars = createStarfield(sceneConfig.stars);
    this.stars = {
      pos: this._buf(stars.positions), col: this._buf(stars.colors), size: this._buf(stars.sizes),
      count: stars.sizes.length,
    };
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
      }
      this.items.set(cfg.id, item);
    }
    onProgress('', 1);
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
    const near = Math.min(Math.max(camera.distance * 0.01, 0.0005), 5);
    const proj = mat4Perspective(this.config.fovDeg * DEG, aspect, near, 20000);
    const view = mat4LookAt([0, 0, 0], rel(camera.target), [0, 1, 0]);
    this.viewProj = mat4Multiply(proj, view);
    const vp = this.viewProj;

    const sun = scene.nodes.find((n) => n.cfg.kind === 'star');
    const light = sun ? sun.cfg.light : { color: [1, 1, 1], intensity: 1 };
    const lightColor = scale(light.color, light.intensity);
    const lightPos = sun ? rel(sun.position) : [1e4, 0, 0];

    gl.clearColor(0, 0, 0, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    // Stars: rotation only (view has no translation in camera-relative space).
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE);
    const st = this.prog.stars;
    st.use();
    st.set('uViewRotProj', vp);
    st.set('uPointScale', this.pixelRatio * (this.quality.starScale || 1));
    bindAttrib(gl, 0, this.stars.pos, 3);
    bindAttrib(gl, 1, null);
    bindAttrib(gl, 2, null);
    bindAttrib(gl, 3, this.stars.col, 3);
    bindAttrib(gl, 4, this.stars.size, 1);
    gl.drawArrays(gl.POINTS, 0, this.stars.count);
    bindAttrib(gl, 3, null);
    bindAttrib(gl, 4, null);

    // Opaque bodies and craft.
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    const b = this.prog.body;
    b.use();
    b.setInt('uTex', 0);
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
      if (cfg.kind === 'craft') {
        const model = mat4Compose(t, node.rotation, cfg.size || 0.05);
        for (const part of item.parts) {
          drawBody(model, part.mesh, this.white, [0, 0], { tint: part.color, spec: part.spec, specPower: 40, wrap: 0.1 }, 0);
        }
        continue;
      }
      const mat = { ...cfg.material, seaLevel: item.surface.meta.seaLevel };
      drawBody(mat4Compose(t, node.rotation, shapeScale(cfg)), item.mesh, item.surface.tex, item.surface.texel, mat, 0);
    }

    // Translucent passes: no depth writes.
    gl.depthMask(false);
    gl.enable(gl.BLEND);

    if (options.showOrbits) {
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      const l = this.prog.line;
      l.use();
      l.set('uViewProj', vp);
      l.set('uColor', this.config.orbitColor);
      for (const node of scene.nodes) {
        const { cfg } = node;
        if (!cfg.orbit || !cfg.parent || node.external) continue;
        // Huge orbits passing through a close-up view only draw stray lines across the screen.
        if (cfg.orbit.radius > camera.distance * 40) continue;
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
      drawBody(mat4Compose(rel(node.position), drift, shapeScale(node.cfg, c.scale || 1.01)),
        item.mesh, item.clouds.tex, item.clouds.texel, { wrap: 0.1 }, 1);
    }

    // Atmosphere rims (additive).
    gl.blendFunc(gl.ONE, gl.ONE);
    const a = this.prog.atmo;
    a.use();
    a.set('uViewProj', vp);
    a.set('uCamPos', [0, 0, 0]);
    a.set('uLightPos', lightPos);
    for (const node of scene.nodes) {
      const atm = node.cfg.atmosphere;
      const item = this.items.get(node.cfg.id);
      if (!atm || !item) continue;
      const model = mat4Compose(rel(node.position), node.rotation, shapeScale(node.cfg, atm.scale || 1.03));
      a.set('uModel', model);
      a.set('uNormalMat', mat3Normal(model));
      a.set('uColor', atm.color);
      a.set('uIntensity', atm.intensity || 1);
      a.set('uPower', atm.power || 3);
      drawMesh(gl, item.mesh);
    }

    // Sun corona billboard, facing the camera.
    if (sun && sun.cfg.glow) {
      gl.disable(gl.CULL_FACE);
      const g = this.prog.glow;
      g.use();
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
