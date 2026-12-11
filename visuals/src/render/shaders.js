// GLSL ES 1.00 shaders (WebGL1) so the scene runs on old integrated GPUs.
// Attribute locations are fixed in gl.js: 0 aPos, 1 aNormal, 2 aUv, 3 aColor, 4 aSize.

const FRAG_PRECISION = `
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
`;

// Logarithmic depth: keeps precision from a rocket a few metres away to the far planets in one
// 24-bit depth buffer, so no near/far juggling is needed. 1 unit = 1737 km, so LOG_C = 1e6 makes
// the curve resolve metre-scale geometry. uLogDepth = 2 / log2(LOG_C * far + 1).
export const LOG_C = 1e6;
const LOG_DEPTH = `
uniform float uLogDepth;
vec4 logDepth(vec4 p) {
  p.z = (log2(max(1e-6, 1.0 + ${LOG_C.toFixed(1)} * p.w)) * uLogDepth - 1.0) * p.w;
  return p;
}
`;

// Shared by solid bodies, clouds and atmosphere shells.
export const bodyVert = `${LOG_DEPTH}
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
  gl_Position = logDepth(uViewProj * wp);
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
uniform sampler2D uDetail;
uniform vec3 uDetailParams; // tiles per v-span, albedo strength, bump strength (0 = off)
uniform float uDetailFade;  // camera distance where the detail layer has faded out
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
  vec3 t = normalize(vTangent - n * dot(vTangent, n));
  vec3 b = cross(n, t);
  float cosLat = max(sin(vUv.y * 3.14159265), 0.08);
  vec3 bumped = n;
  if (uBump > 0.0) {
    float hu = texture2D(uTex, vUv + vec2(uTexel.x, 0.0)).a - texture2D(uTex, vUv - vec2(uTexel.x, 0.0)).a;
    float hv = texture2D(uTex, vUv + vec2(0.0, uTexel.y)).a - texture2D(uTex, vUv - vec2(0.0, uTexel.y)).a;
    bumped -= uBump * (hu / cosLat * t + hv * b);
  }
  // Close-up detail: a seamless tile at two scales, faded in as the camera approaches.
  float detail = 1.0;
  float df = uDetailParams.y > 0.0 ? clamp(1.0 - length(uCamPos - vWorldPos) / uDetailFade, 0.0, 1.0) : 0.0;
  if (df > 0.0) {
    vec2 duv = vec2(vUv.x * 2.0, vUv.y) * uDetailParams.x; // integer tiles -> seamless at u = 0|1
    const float e = 1.0 / 256.0;
    float h1u = texture2D(uDetail, duv + vec2(e, 0.0)).a - texture2D(uDetail, duv - vec2(e, 0.0)).a;
    float h1v = texture2D(uDetail, duv + vec2(0.0, e)).a - texture2D(uDetail, duv - vec2(0.0, e)).a;
    vec2 duv2 = duv * 7.3;
    float h2u = texture2D(uDetail, duv2 + vec2(e, 0.0)).a - texture2D(uDetail, duv2 - vec2(e, 0.0)).a;
    float h2v = texture2D(uDetail, duv2 + vec2(0.0, e)).a - texture2D(uDetail, duv2 - vec2(0.0, e)).a;
    bumped -= df * uDetailParams.z * ((h1u + 0.5 * h2u) * t + (h1v + 0.5 * h2v) * b);
    float a1 = texture2D(uDetail, duv).r * 2.0, a2 = texture2D(uDetail, duv2).r * 2.0;
    detail = mix(1.0, a1 * a2, df * uDetailParams.y);
  }
  n = normalize(bumped);
  vec3 L = normalize(uLightPos - vWorldPos);
  float ndl = dot(n, L);
  float diff = clamp((ndl + uWrap) / (1.0 + uWrap), 0.0, 1.0);
  vec3 V = normalize(uCamPos - vWorldPos);
  float spec = 0.0;
  if (uSpec > 0.0 && ndl > 0.0) {
    float mask = uSeaLevel >= 0.0 ? 1.0 - step(uSeaLevel + 0.001, tex.a) : 1.0;
    spec = uSpec * mask * pow(max(dot(n, normalize(L + V)), 0.0), uSpecPower);
  }
  vec3 albedo = tex.rgb * uTint * detail;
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

// Point layers. uMode 0: sky stars at infinity (rotate only, no parallax).
// 1: world-fixed star shell (parallax on long flights). 2: space dust in a cell of size uCell
// that wraps around the eye, so nearby specks always stream past while moving.
export const starVert = `${LOG_DEPTH}
attribute vec3 aPos;
attribute vec3 aColor;
attribute float aSize;
uniform mat4 uViewProj;
uniform float uPointScale;
uniform float uMode;
uniform vec3 uEye;
uniform float uCell;
varying vec3 vColor;
void main() {
  vec3 p = aPos;
  float fade = 1.0;
  if (uMode > 1.5) {
    p = (fract(aPos - uEye / uCell) - 0.5) * uCell;
    fade = 1.0 - smoothstep(0.2, 0.5, length(p) / uCell);
  } else if (uMode > 0.5) {
    p = aPos - uEye;
  }
  vec4 c = uViewProj * vec4(p, 1.0);
  gl_Position = uMode < 0.5 ? c.xyww : logDepth(c);
  gl_PointSize = aSize * uPointScale;
  vColor = aColor * fade;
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
export const glowVert = `${LOG_DEPTH}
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
  gl_Position = logDepth(uViewProj * vec4(wp, 1.0));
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

export const lineVert = `${LOG_DEPTH}
attribute vec3 aPos;
uniform mat4 uModel;
uniform mat4 uViewProj;
void main() { gl_Position = logDepth(uViewProj * uModel * vec4(aPos, 1.0)); }
`;

export const lineFrag = `${FRAG_PRECISION}
uniform vec4 uColor;
void main() { gl_FragColor = uColor; }
`;
