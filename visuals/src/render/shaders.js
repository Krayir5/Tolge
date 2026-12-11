// GLSL ES 1.00 shaders (WebGL1) so the scene runs on old integrated GPUs.
// Attribute locations are fixed in gl.js: 0 aPos, 1 aNormal, 2 aUv, 3 aColor, 4 aSize.

const FRAG_PRECISION = `
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
`;

// Shared by solid bodies, clouds and atmosphere shells.
export const bodyVert = `
attribute vec3 aPos;
attribute vec3 aNormal;
attribute vec2 aUv;
uniform mat4 uModel;
uniform mat4 uViewProj;
uniform mat3 uNormalMat;
varying vec3 vWorldPos;
varying vec3 vNormal;
varying vec3 vTangent;
varying vec2 vUv;
void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorldPos = wp.xyz;
  vNormal = normalize(uNormalMat * aNormal);
  // East tangent of the unit sphere: d/dlon of (cos lat sin lon, sin lat, cos lat cos lon).
  vec3 east = vec3(aPos.z, 0.0, -aPos.x);
  vTangent = normalize(uNormalMat * (length(east) > 1e-4 ? east : vec3(1.0, 0.0, 0.0)));
  vUv = aUv;
  gl_Position = uViewProj * wp;
}
`;

// Lambert + wrap lighting, height-map bump, optional ocean specular.
// uAlphaMode 0: opaque, texture alpha is height. 1: texture alpha is coverage (clouds).
export const bodyFrag = `${FRAG_PRECISION}
uniform sampler2D uTex;
uniform vec2 uTexel;
uniform vec3 uTint;
uniform float uBump;
uniform float uWrap;
uniform float uSpec;
uniform float uSpecPower;
uniform float uSeaLevel;
uniform float uEmissive;
uniform float uAlphaMode;
uniform vec3 uLightPos;
uniform vec3 uLightColor;
uniform vec3 uAmbient;
uniform vec3 uCamPos;
varying vec3 vWorldPos;
varying vec3 vNormal;
varying vec3 vTangent;
varying vec2 vUv;
void main() {
  vec4 tex = texture2D(uTex, vUv);
  vec3 n = normalize(vNormal);
  if (uBump > 0.0) {
    vec3 t = normalize(vTangent - n * dot(vTangent, n));
    vec3 b = cross(n, t);
    float cosLat = max(sin(vUv.y * 3.14159265), 0.08);
    float hu = texture2D(uTex, vUv + vec2(uTexel.x, 0.0)).a - texture2D(uTex, vUv - vec2(uTexel.x, 0.0)).a;
    float hv = texture2D(uTex, vUv + vec2(0.0, uTexel.y)).a - texture2D(uTex, vUv - vec2(0.0, uTexel.y)).a;
    n = normalize(n - uBump * (hu / cosLat * t + hv * b));
  }
  vec3 L = normalize(uLightPos - vWorldPos);
  float ndl = dot(n, L);
  float diff = clamp((ndl + uWrap) / (1.0 + uWrap), 0.0, 1.0);
  vec3 V = normalize(uCamPos - vWorldPos);
  float spec = 0.0;
  if (uSpec > 0.0 && ndl > 0.0) {
    float mask = uSeaLevel >= 0.0 ? 1.0 - step(uSeaLevel + 0.001, tex.a) : 1.0;
    spec = uSpec * mask * pow(max(dot(n, normalize(L + V)), 0.0), uSpecPower);
  }
  vec3 albedo = tex.rgb * uTint;
  vec3 col = albedo * (uAmbient + uLightColor * diff) + uLightColor * spec + albedo * uEmissive;
  float alpha = uAlphaMode > 0.5 ? tex.a * clamp(diff * 1.5 + 0.1, 0.0, 1.0) : 1.0;
  gl_FragColor = vec4(col, alpha);
}
`;

// Fresnel rim on a slightly larger shell, brighter on the day side. Drawn additively.
export const atmosphereFrag = `${FRAG_PRECISION}
uniform vec3 uColor;
uniform float uIntensity;
uniform float uPower;
uniform vec3 uLightPos;
uniform vec3 uCamPos;
varying vec3 vWorldPos;
varying vec3 vNormal;
void main() {
  vec3 n = normalize(vNormal);
  vec3 V = normalize(uCamPos - vWorldPos);
  float rim = pow(1.0 - max(dot(n, V), 0.0), uPower);
  float lit = smoothstep(-0.35, 0.45, dot(n, normalize(uLightPos - vWorldPos)));
  gl_FragColor = vec4(uColor * rim * lit * uIntensity, 1.0);
}
`;

// Stars live at infinity: rotate with the camera, never translate.
export const starVert = `
attribute vec3 aPos;
attribute vec3 aColor;
attribute float aSize;
uniform mat4 uViewRotProj;
uniform float uPointScale;
varying vec3 vColor;
void main() {
  vec4 p = uViewRotProj * vec4(aPos, 1.0);
  gl_Position = p.xyww;
  gl_PointSize = aSize * uPointScale;
  vColor = aColor;
}
`;

export const starFrag = `${FRAG_PRECISION}
varying vec3 vColor;
void main() {
  float d = length(gl_PointCoord - 0.5);
  float a = smoothstep(0.5, 0.0, d);
  gl_FragColor = vec4(vColor * a * a, 1.0);
}
`;

// Camera-facing quad for the Sun's corona.
export const glowVert = `
attribute vec3 aPos;
uniform mat4 uViewProj;
uniform vec3 uCenter;
uniform vec3 uRight;
uniform vec3 uUp;
uniform float uSize;
varying vec2 vQuad;
void main() {
  vQuad = aPos.xy;
  vec3 wp = uCenter + (uRight * aPos.x + uUp * aPos.y) * uSize;
  gl_Position = uViewProj * vec4(wp, 1.0);
}
`;

export const glowFrag = `${FRAG_PRECISION}
uniform vec3 uColor;
varying vec2 vQuad;
void main() {
  float d = length(vQuad);
  float g = exp(-d * d * 9.0) * 0.9 + exp(-d * 4.0) * 0.35;
  gl_FragColor = vec4(uColor * g * (1.0 - smoothstep(0.85, 1.0, d)), 1.0);
}
`;

export const lineVert = `
attribute vec3 aPos;
uniform mat4 uModel;
uniform mat4 uViewProj;
void main() { gl_Position = uViewProj * uModel * vec4(aPos, 1.0); }
`;

export const lineFrag = `${FRAG_PRECISION}
uniform vec4 uColor;
void main() { gl_FragColor = uColor; }
`;
