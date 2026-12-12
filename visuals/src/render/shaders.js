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
// Depth d = z/w starts at -1 + 1e-3 (not -1) and is held there behind the camera (w <= 0). Then
// z + w = 1e-3 * w near the eye on both sides, so the GPU's near-plane clip cuts triangles that
// pass beside the camera at w ~ 0. Without it, vertices behind the eye got z > -w, escaped the
// clip and projected inverted across the whole screen (ground seen from a few metres up).
varying float vLogW;   // 1 + C·w, for the exact per-pixel depth (FRAG_DEPTH below)
vec4 logDepth(vec4 p) {
  vLogW = 1.0 + ${LOG_C.toFixed(1)} * max(p.w, 0.0);
  float d = log2(vLogW) * uLogDepth;
  p.z = (d * 0.999 - 0.999) * p.w;
  return p;
}
`;

// Exact log depth per pixel. The vertex value above is interpolated linearly across a triangle,
// which is off by metres on a large face seen at a grazing angle (a launch pad's slab against the
// ground triangles: the ground showed through in patches that moved with the camera). w itself
// interpolates exactly, so the log is taken here. Needs EXT_frag_depth and highp; otherwise the
// vertex depth stands. Must be the first lines of a fragment shader (the #extension directive).
const FRAG_DEPTH = `
#ifdef GL_EXT_frag_depth
#extension GL_EXT_frag_depth : enable
#endif
#ifdef GL_FRAGMENT_PRECISION_HIGH
varying highp float vLogW;
uniform highp float uLogDepth;
void writeDepth() {
#ifdef GL_EXT_frag_depth
  gl_FragDepthEXT = (log2(vLogW) * uLogDepth * 0.999 + 0.001) * 0.5;
#endif
}
#else
void writeDepth() {}
#endif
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
// uAlphaMode 0: opaque, texture alpha is height. > 0: texture alpha is coverage (clouds), scaled by uAlphaMode.
export const bodyFrag = `${FRAG_DEPTH}${FRAG_PRECISION}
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
  float alpha = uAlphaMode > 0.0 ? tex.a * clamp(diff * 1.5 + 0.1, 0.0, 1.0) * uAlphaMode : 1.0;
  gl_FragColor = vec4(col, alpha);
  writeDepth();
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

// Physically based single scattering (Rayleigh + Mie) for a planet seen from space.
// Drawn on the atmosphere shell; every fragment re-casts the eye ray analytically, so the shell
// mesh only marks where to shade. Work is in planet radii (planet = 1, shell = uAtmoTop), optical
// depth in km. 10 view samples x 4 light samples: cheap enough for integrated GPUs.
export const scatterFrag = `${FRAG_PRECISION}
uniform vec3 uCenter;      // planet centre, camera-relative (camera at the origin)
uniform float uRadius;     // planet radius in visual units
uniform float uRadiusKm;   // planet radius in km
uniform float uAtmoTop;    // shell radius in planet radii (1 + height / radius)
uniform vec3 uBetaR;       // Rayleigh scattering per km at sea level
uniform float uBetaM;      // Mie scattering per km at sea level
uniform vec2 uScaleH;      // Rayleigh, Mie scale heights in km
uniform float uMieG;       // Mie anisotropy
uniform float uSunPower;
uniform vec3 uLightPos;
varying vec3 vWorldPos;

// Ray / sphere at the origin: returns (near, far) distances, far < near when missed.
vec2 hitSphere(vec3 ro, vec3 rd, float r) {
  float b = dot(ro, rd), c = dot(ro, ro) - r * r, d = b * b - c;
  if (d < 0.0) return vec2(1.0, -1.0);
  d = sqrt(d);
  return vec2(-b - d, -b + d);
}

vec2 density(vec3 p) {
  float h = (length(p) - 1.0) * uRadiusKm;
  return exp(-max(h, 0.0) / uScaleH);
}

void main() {
  vec3 ro = -uCenter / uRadius;               // eye in planet space
  vec3 rd = normalize(vWorldPos);
  vec3 L = normalize(uLightPos - uCenter);
  vec2 atm = hitSphere(ro, rd, uAtmoTop);
  if (atm.y < 0.0) discard;
  float t0 = max(atm.x, 0.0), t1 = atm.y;
  vec2 ground = hitSphere(ro, rd, 1.0);
  if (ground.x > 0.0) t1 = min(t1, ground.x);
  float ds = (t1 - t0) / 10.0;
  vec2 depthView = vec2(0.0);
  vec3 sumR = vec3(0.0), sumM = vec3(0.0);
  for (int i = 0; i < 10; i++) {
    vec3 p = ro + rd * (t0 + ds * (float(i) + 0.5));
    vec2 d = density(p) * ds * uRadiusKm;
    depthView += d;
    // Planet shadow: no sunlight reaches this sample.
    vec2 g = hitSphere(p, L, 1.0);
    if (g.x > 0.0) continue;
    float tl = hitSphere(p, L, uAtmoTop).y, dl = tl / 4.0;
    vec2 depthLight = vec2(0.0);
    for (int j = 0; j < 4; j++) depthLight += density(p + L * dl * (float(j) + 0.5)) * dl * uRadiusKm;
    vec3 tau = uBetaR * (depthView.x + depthLight.x) + 1.1 * uBetaM * (depthView.y + depthLight.y);
    vec3 att = exp(-tau);
    sumR += d.x * att;
    sumM += d.y * att;
  }
  float mu = dot(rd, L);
  float phaseR = 0.0596831 * (1.0 + mu * mu);
  float g2 = uMieG * uMieG;
  float phaseM = 0.1193662 * (1.0 - g2) * (1.0 + mu * mu) / ((2.0 + g2) * pow(1.0 + g2 - 2.0 * uMieG * mu, 1.5));
  vec3 c = uSunPower * (sumR * uBetaR * phaseR + sumM * uBetaM * phaseM);
  gl_FragColor = vec4(1.0 - exp(-c), 1.0);   // soft exposure, additive blend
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
uniform float uDim; // 1 in space, ~0 under a bright daytime sky
varying vec3 vColor;
void main() {
  float d = length(gl_PointCoord - 0.5);
  float a = smoothstep(0.5, 0.0, d);
  gl_FragColor = vec4(vColor * a * a * uDim, 1.0);
}
`;

// Close-up ground patch (terrain/surfacePatch.js): vertex colours, A = water flag.
// Lambert sun light, sun glint and sky reflection on water, distance haze toward the sky colour.
export const terrainVert = `${LOG_DEPTH}
attribute vec3 aPos;
attribute vec3 aNormal;
attribute vec4 aColor;
uniform mat4 uModel;
uniform mat4 uViewProj;
uniform mat3 uNormalMat;
varying vec3 vWorldPos;
varying vec3 vNormal;
varying vec4 vColor;
varying vec3 vLocal; // metres, patch frame (precise enough for metre-scale noise)
varying vec3 vLocalN; // normal in the patch frame (bump mapping works there)
void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorldPos = wp.xyz;
  vLocal = aPos;
  vLocalN = aNormal;
  vNormal = normalize(uNormalMat * aNormal);
  vColor = aColor;
  gl_Position = logDepth(uViewProj * wp);
}
`;

export const terrainFrag = `${FRAG_DEPTH}${FRAG_PRECISION}
uniform vec3 uLightPos;
uniform vec3 uLightColor;
uniform vec3 uAmbient;
uniform vec3 uFogColor;
uniform float uFogDist;   // distance (visual units) where haze reaches ~63 %
uniform float uFogAmount; // 0 above the atmosphere, 1 near the ground
uniform float uMetres;    // metres per visual unit
uniform vec3 uOffset;     // patch origin offset [m], keeps the noise fixed to the ground across rebuilds
uniform mat3 uLocalToWorld; // patch frame -> world (normal matrix; result is renormalised)
uniform float uBump;      // relief strength of the small-scale bumps (0 = off)
uniform vec3 uUp;         // patch frame: unit "up" at the patch origin (sea level below the camera)
uniform float uRadiusM;   // planet radius [m]
uniform float uContourM;  // contour interval [m]; 0 = no contours or height tint (trees, props)
uniform float uPxAngle;   // radians per screen pixel (contour line width)
varying vec3 vWorldPos;
varying vec3 vNormal;
varying vec4 vColor;
varying vec3 vLocal;
varying vec3 vLocalN;

// Lattice wraps every "per" cells, so the 102.4 km offset fold (uOffset) is seamless.
float hash(vec3 p, float per) {
  p = mod(p, per);
  return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453);
}
float vnoise(vec3 p, float per) {
  vec3 i = floor(p), f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(mix(hash(i, per), hash(i + vec3(1, 0, 0), per), f.x), mix(hash(i + vec3(0, 1, 0), per), hash(i + vec3(1, 1, 0), per), f.x), f.y),
             mix(mix(hash(i + vec3(0, 0, 1), per), hash(i + vec3(1, 0, 1), per), f.x), mix(hash(i + vec3(0, 1, 1), per), hash(i + vec3(1, 1, 1), per), f.x), f.y), f.z);
}
// Ground detail below the mesh resolution, each octave faded out before it would shimmer.
// Wavelengths divide 102400 m exactly, so the lattice period is a whole number of cells.
float groundDetail(vec3 p, float dist) {
  float s = 0.0;
  for (int i = 0; i < 6; i++) {
    float w = 1.5625 * pow(4.0, float(i)); // 1.6 m .. 1.6 km
    float fade = 1.0 - smoothstep(w * 60.0, w * 200.0, dist);
    s += (vnoise(p / w, 102400.0 / w) - 0.5) * fade;
  }
  return s;
}
// Small relief [m] for lighting only (bump mapping): 1.6 m .. 100 m bumps, faded with distance.
float bumpHeight(vec3 p, float dist) {
  float h = 0.0;
  for (int i = 0; i < 4; i++) {
    float w = 1.6 * pow(4.0, float(i));
    float fade = 1.0 - smoothstep(w * 40.0, w * 120.0, dist);
    h += (vnoise(p / w, 102400.0 / w) - 0.5) * w * 0.35 * fade;
  }
  return h;
}

void main() {
  vec3 n = normalize(vNormal);
  vec3 L = normalize(uLightPos - vWorldPos);
  vec3 V = normalize(-vWorldPos);
  float water = vColor.a;
  float distM = length(vWorldPos) * uMetres;
  vec3 p = vLocal + uOffset;
  if (uBump > 0.0) {
    // Tilt the normal by the slope of bumpHeight (finite differences along two tangents).
    vec3 nl = normalize(vLocalN);
    vec3 t1 = normalize(cross(abs(nl.y) < 0.99 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0), nl));
    vec3 t2 = cross(nl, t1);
    float eps = clamp(distM * 0.01, 0.3, 20.0);
    float h0 = bumpHeight(p, distM);
    float gx = (bumpHeight(p + t1 * eps, distM) - h0) / eps;
    float gy = (bumpHeight(p + t2 * eps, distM) - h0) / eps;
    float k = uBump * (1.0 - water * 0.85); // water: faint ripples only
    n = normalize(uLocalToWorld * normalize(nl - (gx * t1 + gy * t2) * k));
  }
  float diff = max(dot(n, L), 0.0);
  float g = groundDetail(p, distM);
  vec3 base = vColor.rgb * (1.0 + g * 0.55 * (1.0 - water));
  base = mix(base, base * vec3(0.75, 1.05, 0.7), clamp(g * 1.5, 0.0, 1.0) * (1.0 - water)); // greener hollows
  // Elevation above sea level from the patch frame: |O + L| - R with O = R·up, to second order
  // (exact enough over a patch, and free of float cancellation at 6 400 km).
  if (uContourM > 0.0 && water < 0.5) {
    float lu = dot(vLocal, uUp);
    float hM = lu + (dot(vLocal, vLocal) - lu * lu) / (2.0 * uRadiusM);
    // Height tint: lowlands a touch greener, highlands drier and lighter (subtle, on top of the texture).
    base *= mix(vec3(0.94, 1.03, 0.94), vec3(1.12, 1.04, 0.92), smoothstep(200.0, 3500.0, hM));
    // Contours: ground distance to the nearest contour = height gap / slope; drawn ~1 px wide,
    // every 5th one stronger; faded where they would crowd closer than a few pixels.
    float c = clamp(dot(normalize(vLocalN), uUp), 0.05, 1.0);
    float slope = max(sqrt(1.0 - c * c) / c, 0.002);
    float px = max(distM * uPxAngle, 0.01);
    float k = hM / uContourM;
    float gap = abs(fract(k + 0.5) - 0.5) * uContourM / slope;
    float major = step(abs(fract(k / 5.0 + 0.5) - 0.5) * 5.0, 0.5);
    float w = mix(0.7, 1.3, major) * px;
    float line = 1.0 - smoothstep(w * 0.5, w * 1.3, gap);
    float crowd = smoothstep(3.0 * px, 8.0 * px, uContourM / slope);
    base *= 1.0 - line * crowd * mix(0.28, 0.45, major) * step(1.0, hM);
  }
  vec3 col = base * (uLightColor * diff + uAmbient);
  // Water: sun glint plus a fresnel reflection of the sky.
  float fres = pow(1.0 - max(dot(n, V), 0.0), 5.0);
  col = mix(col, uFogColor, water * fres * 0.4);
  col += water * uLightColor * pow(max(dot(reflect(-L, n), V), 0.0), 300.0) * 0.4;
  float haze = (1.0 - exp(-length(vWorldPos) / uFogDist)) * uFogAmount;
  gl_FragColor = vec4(mix(col, uFogColor, haze), 1.0);
  writeDepth();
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
