// 3D view of the "Üretim" workshop (ui/workshop.js): the rocket standing on a gridded workplane,
// lit plainly like a CAD tool, with an orbit camera. Plain WebGL1, its own canvas and context
// (the space renderer stays untouched). World frame: y up, the workplane is y = 0; the rocket's
// body axis (+x in the mesh, origin at its CM) stands along +y with its base on the plane.
//
// The view only draws; picking, handles and labels live in workshop.js (project / ray below).

import { createContext, createProgram, uploadMesh, drawMesh, bindAttrib } from './gl.js';
import { mat4Multiply, mat4Perspective, mat4LookAt, transformPoint } from '../core/math.js';

const MESH_VERT = `
attribute vec3 aPos; attribute vec3 aNormal;
uniform mat4 uVP;
varying vec3 vN; varying vec3 vW;
void main() { vN = aNormal; vW = aPos; gl_Position = uVP * vec4(aPos, 1.0); }`;
const MESH_FRAG = `
precision mediump float;
varying vec3 vN; varying vec3 vW;
uniform vec3 uColor; uniform vec3 uEye; uniform float uSel; uniform float uHover;
void main() {
  vec3 n = normalize(vN);
  vec3 v = normalize(uEye - vW);
  if (!gl_FrontFacing) n = -n;
  vec3 key = normalize(vec3(0.45, 0.8, 0.35)), fill = normalize(vec3(-0.6, 0.3, -0.5));
  float d = max(dot(n, key), 0.0) * 0.75 + max(dot(n, fill), 0.0) * 0.25;
  vec3 c = uColor * (0.38 + 0.72 * d);
  c += pow(max(dot(reflect(-key, n), v), 0.0), 24.0) * 0.18;
  float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0);
  c = mix(c, vec3(0.25, 0.55, 1.0), uSel * (0.22 + 0.55 * rim));
  c += uHover * 0.08;
  gl_FragColor = vec4(c, 1.0);
}`;
const LINE_VERT = `
attribute vec3 aPos; uniform mat4 uVP;
void main() { gl_Position = uVP * vec4(aPos, 1.0); }`;
const LINE_FRAG = `
precision mediump float; uniform vec4 uColor;
void main() { gl_FragColor = uColor; }`;

export function createWorkshopView(canvas) {
  const gl = createContext(canvas);
  if (!gl) return null;
  const meshProg = createProgram(gl, MESH_VERT, MESH_FRAG);
  const lineProg = createProgram(gl, LINE_VERT, LINE_FRAG);
  const cam = { target: [0, 1, 0], dist: 8, yaw: 0.7, pitch: 0.42, fov: (40 * Math.PI) / 180 };
  let meshes = []; // { gpu, color, sel, hover }
  let grid = null; // { plane, minor, major }
  let vp = new Float32Array(16), eye = [0, 0, 0], cssW = 1, cssH = 1;

  const lineBuf = (verts) => uploadMesh(gl, { positions: new Float32Array(verts) });
  const free = (m) => {
    for (const k of ['pos', 'nrm', 'uv', 'idx']) if (m && m[k]) gl.deleteBuffer(m[k]);
  };

  // parts: [{ mesh (buildRocketMesh, CM frame), color }], shift: CM height above the base.
  function setMeshes(parts, shift) {
    meshes.forEach((m) => free(m.gpu));
    meshes = parts.map((p) => {
      const src = p.mesh, P = new Float32Array(src.positions.length), N = new Float32Array(src.normals.length);
      for (let i = 0; i < P.length; i += 3) { // body (x, y, z) -> world (y, x + shift, z)
        P[i] = src.positions[i + 1];
        P[i + 1] = src.positions[i] + shift;
        P[i + 2] = src.positions[i + 2];
        N[i] = src.normals[i + 1];
        N[i + 1] = src.normals[i];
        N[i + 2] = src.normals[i + 2];
      }
      return { gpu: uploadMesh(gl, { positions: P, normals: N, indices: src.indices }), color: p.color, sel: 0, hover: 0 };
    });
  }

  // Workplane: half-size `extent` [m], minor lines every `step`, a major line every 10 steps.
  function setGrid(extent, step) {
    if (grid) Object.values(grid).forEach(free);
    const n = Math.min(Math.ceil(extent / step), 400), E = n * step, minor = [], major = [];
    for (let i = -n; i <= n; i++) {
      const v = i * step, list = i % 10 === 0 ? major : minor;
      list.push(v, 0, -E, v, 0, E, -E, 0, v, E, 0, v);
    }
    const plane = [-E, 0, -E, E, 0, -E, E, 0, E, -E, 0, -E, E, 0, E, -E, 0, E];
    grid = { plane: lineBuf(plane), minor: lineBuf(minor), major: lineBuf(major) };
  }

  function resize() {
    const r = Math.min(window.devicePixelRatio || 1, 2);
    cssW = canvas.clientWidth || 1;
    cssH = canvas.clientHeight || 1;
    canvas.width = Math.round(cssW * r);
    canvas.height = Math.round(cssH * r);
  }

  function updateCamera() {
    const cp = Math.cos(cam.pitch);
    eye = [cam.target[0] + cam.dist * cp * Math.sin(cam.yaw), cam.target[1] + cam.dist * Math.sin(cam.pitch),
      cam.target[2] + cam.dist * cp * Math.cos(cam.yaw)];
    const proj = mat4Perspective(cam.fov, cssW / cssH, Math.max(cam.dist * 0.01, 0.005), cam.dist * 60);
    vp = mat4Multiply(proj, mat4LookAt(eye, cam.target, [0, 1, 0]));
  }

  // lines: [{ verts (flat world xyz), color [r, g, b, a], onTop }] overlays drawn in GL.
  function render(lines = []) {
    if (canvas.clientWidth !== cssW || canvas.clientHeight !== cssH) resize();
    updateCamera();
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clearColor(0.89, 0.91, 0.94, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.disable(gl.CULL_FACE);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    lineProg.use();
    lineProg.set('uVP', vp);
    if (grid) { // plane first, pushed back so the lines and the rocket's base sit on top of it
      gl.enable(gl.POLYGON_OFFSET_FILL);
      gl.polygonOffset(1, 1);
      lineProg.set('uColor', [0.97, 0.98, 1, 1]);
      drawMesh(gl, grid.plane);
      gl.disable(gl.POLYGON_OFFSET_FILL);
      lineProg.set('uColor', [0.55, 0.7, 0.92, 0.45]);
      drawMesh(gl, grid.minor, gl.LINES);
      lineProg.set('uColor', [0.3, 0.5, 0.85, 0.75]);
      drawMesh(gl, grid.major, gl.LINES);
    }
    meshProg.use();
    meshProg.set('uVP', vp);
    meshProg.set('uEye', eye);
    for (const m of meshes) {
      meshProg.set('uColor', m.color);
      meshProg.set('uSel', m.sel);
      meshProg.set('uHover', m.hover);
      drawMesh(gl, m.gpu);
    }
    lineProg.use();
    for (const l of lines) {
      if (!l.verts.length) continue;
      const b = lineBuf(l.verts);
      if (l.onTop) gl.disable(gl.DEPTH_TEST);
      lineProg.set('uColor', l.color);
      bindAttrib(gl, 1, null);
      drawMesh(gl, b, gl.LINES);
      gl.enable(gl.DEPTH_TEST);
      free(b);
    }
  }

  // World point -> CSS pixels in the canvas ([x, y, inFront]).
  function project(p) {
    const c = transformPoint(vp, p);
    return [(c[0] * 0.5 + 0.5) * cssW, (0.5 - c[1] * 0.5) * cssH, c[3] > 0];
  }

  // CSS pixel -> world ray { o, d } (d unit).
  function ray(px, py) {
    const f = Math.tan(cam.fov / 2), a = cssW / cssH;
    const nx = (px / cssW) * 2 - 1, ny = 1 - (py / cssH) * 2;
    const z = normalize3(sub3(eye, cam.target)), x = normalize3(cross3([0, 1, 0], z)), y = cross3(z, x);
    const d = normalize3([0, 1, 2].map((k) => x[k] * nx * f * a + y[k] * ny * f - z[k]));
    return { o: eye.slice(), d };
  }

  resize();
  return {
    gl, cam, setMeshes, setGrid, render, resize, project, ray,
    get meshes() { return meshes; },
    get eye() { return eye; },
    get size() { return [cssW, cssH]; },
  };
}

const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const normalize3 = (a) => {
  const l = Math.hypot(a[0], a[1], a[2]) || 1;
  return [a[0] / l, a[1] / l, a[2] / l];
};
