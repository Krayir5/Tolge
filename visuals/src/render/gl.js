// Thin WebGL1 helpers: programs, meshes, textures. No external dependency.

const ATTRIBS = ['aPos', 'aNormal', 'aUv', 'aColor', 'aSize'];

export function createContext(canvas) {
  const opts = { antialias: true, alpha: false, powerPreference: 'low-power' };
  return canvas.getContext('webgl', opts) || canvas.getContext('experimental-webgl', opts);
}

function compile(gl, type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s) || 'shader compile failed');
  return s;
}

// Returns { use(), set(name, value) }. `set` picks the uniform call from the value's length.
export function createProgram(gl, vertSrc, fragSrc) {
  const prog = gl.createProgram();
  gl.attachShader(prog, compile(gl, gl.VERTEX_SHADER, vertSrc));
  gl.attachShader(prog, compile(gl, gl.FRAGMENT_SHADER, fragSrc));
  ATTRIBS.forEach((name, i) => gl.bindAttribLocation(prog, i, name));
  gl.linkProgram(prog);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog) || 'link failed');
  const locs = new Map();
  const loc = (name) => {
    if (!locs.has(name)) locs.set(name, gl.getUniformLocation(prog, name));
    return locs.get(name);
  };
  return {
    use: () => gl.useProgram(prog),
    set(name, v) {
      const l = loc(name);
      if (l === null) return; // uniform optimised away or unused in this program
      if (typeof v === 'number') gl.uniform1f(l, v);
      else if (v.length === 2) gl.uniform2fv(l, v);
      else if (v.length === 3) gl.uniform3fv(l, v);
      else if (v.length === 4) gl.uniform4fv(l, v);
      else if (v.length === 9) gl.uniformMatrix3fv(l, false, v);
      else if (v.length === 16) gl.uniformMatrix4fv(l, false, v);
    },
    setInt: (name, v) => gl.uniform1i(loc(name), v),
  };
}

function buffer(gl, target, data) {
  const b = gl.createBuffer();
  gl.bindBuffer(target, b);
  gl.bufferData(target, data, gl.STATIC_DRAW);
  return b;
}

// mesh: { positions, normals?, uvs?, indices? } typed arrays.
export function uploadMesh(gl, mesh) {
  return {
    pos: buffer(gl, gl.ARRAY_BUFFER, mesh.positions),
    nrm: mesh.normals && buffer(gl, gl.ARRAY_BUFFER, mesh.normals),
    uv: mesh.uvs && buffer(gl, gl.ARRAY_BUFFER, mesh.uvs),
    idx: mesh.indices && buffer(gl, gl.ELEMENT_ARRAY_BUFFER, mesh.indices),
    count: mesh.indices ? mesh.indices.length : mesh.positions.length / 3,
  };
}

export function bindAttrib(gl, location, buf, size) {
  if (!buf) {
    gl.disableVertexAttribArray(location);
    return;
  }
  gl.bindBuffer(gl.ARRAY_BUFFER, buf);
  gl.enableVertexAttribArray(location);
  gl.vertexAttribPointer(location, size, gl.FLOAT, false, 0, 0);
}

export function drawMesh(gl, m, mode = gl.TRIANGLES) {
  bindAttrib(gl, 0, m.pos, 3);
  bindAttrib(gl, 1, m.nrm, 3);
  bindAttrib(gl, 2, m.uv, 2);
  if (m.idx) {
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, m.idx);
    gl.drawElements(mode, m.count, gl.UNSIGNED_SHORT, 0);
  } else {
    gl.drawArrays(mode, 0, m.count);
  }
}

// Equirectangular texture: repeat in u (longitude), clamp in v. Sizes must be powers of two
// for mipmaps in WebGL1; procedural bakes always are, images are resized by textures.js.
export function uploadTexture(gl, source, wrapT = gl.CLAMP_TO_EDGE) {
  const t = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, t);
  gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false);
  if (source.data) {
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, source.width, source.height, 0, gl.RGBA, gl.UNSIGNED_BYTE, source.data);
  } else {
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, source);
  }
  gl.generateMipmap(gl.TEXTURE_2D);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, wrapT);
  return t;
}
