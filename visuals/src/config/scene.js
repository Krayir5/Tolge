// Scene-wide settings: time, lighting, stars, quality presets and camera views.

export const sceneConfig = {
  timeScaleDaysPerSecond: 0.05, // simulated days per real second for the ambient motion
  startDay: 0,
  ambient: [0.006, 0.006, 0.009], // minimal fill (stars, glows)
  // Night / eclipse visibility floor (visual only: the physics' solar power and heating still see
  // the true eclipse). Night sides and night ground get a dim moonlit fill instead of black; a
  // vehicle in the Earth's shadow gets a stronger fill and a bright rim outline.
  // One floor for every surface the Sun does not reach (planets, ground, ridges; clouds at 60 %),
  // applied on the night side only, plus a dim fixed moonlight that shades slopes and crests, and
  // a night haze. render/nightLight.js; shaders bodyFrag / terrainFrag.
  nightFloor: [0.26, 0.29, 0.38],
  moonlight: [0.16, 0.18, 0.25],
  nightFog: [0.075, 0.085, 0.11],
  ridges: true,                      // mountain ranges around the main base (terrain/ridges.js)
  // The single launch site, "main_base": the active pad. Its surroundings (trees here, the ranges
  // above) are built around it once; away from it the ground stays plain. renderer _drawTerrain.
  mainBase: { id: 'main_base', trees: true, treesRadiusM: 5000, treesRadiusLowM: 3200, maxTrees: 4000, maxTreesLow: 1200, treesMaxAglM: 30000 },
  vehicleNight: { fill: [0.2, 0.22, 0.27], rim: [0.55, 0.78, 1.0], rimDay: 0.15, rimNight: 0.75 },
  stars: { count: 7000, seed: 5, galacticTiltDeg: 62, brightness: 1.0 }, // skybox at infinity
  nearStars: { count: 1800, seed: 9, galacticTiltDeg: 62, brightness: 0.7, shell: [6000, 30000] }, // parallax shell
  dust: { count: 900, seed: 13, cell: 3, brightness: 0.22 }, // specks wrapped around the eye (fly mode)
  orbitColor: [0.55, 0.7, 1.0, 0.32],
  fovDeg: 45,
  initialView: 'vehicle', // camera follows the designed vehicle by default
  showLabels: true,
  showOrbits: true,
  showAtmoLayers: true, // atmosphere layer rings and labels (scene/atmosphereLayers.js)
  maxPixelRatio: 1.5,
};

// texture: height in px of each equirect bake (width = 2x); segments: sphere latitude bands.
// 'low' is picked automatically on weak machines; override with ?quality=high in the URL.
export const qualityPresets = {
  low: { texture: 512, segments: 48, starScale: 0.6 },
  medium: { texture: 1024, segments: 96, starScale: 1.0 },
  high: { texture: 2048, segments: 160, starScale: 1.0 },
};

// Camera views, keys 1..9 in this order.
//
// Fly views (mode: 'fly') start the first-person camera. The eye is placed relative to `anchor`
// in a frame aimed at `lookAt`: f = unit vector anchor -> lookAt, r = horizontal right of f, u = up.
//   eye = anchor - f * back + r * side + u * up      (all in visual units)
// The camera looks toward `lookAt`; `aim` (0..1) turns it toward the anchor's centre so both
// bodies fit in frame (0 = straight at lookAt). sideTowardSun flips r to the sunlit limb;
// horizonUp levels the horizon (camera up = away from the anchor's centre).
// Use mode 'fly' for "floating in space" shots.
//
// Orbit views circle `target`; distance is in visual units from the target's centre.
// yawDeg is measured from the direction to the Sun: 0 = fully lit side, 90 = half lit, 180 = night.
export const cameraViews = [
  // distanceRadii: distance in multiples of the target's radius (the vehicle's size comes from the design).
  // Vehicle views: yaw/pitch in the vehicle frame (+x nose, +y away from Earth): pitch > 0 looks down on it.
  { id: 'vehicle', label: 'Araç', target: 'vehicle', distanceRadii: 3.2, yawDeg: 60, pitchDeg: 18 },
  { id: 'vehicle-earth', label: 'Araç + Dünya', target: 'vehicle', distanceRadii: 14, yawDeg: 20, pitchDeg: 32 },
  { id: 'float', label: 'Uzayda süzül', mode: 'fly', anchor: 'moon', lookAt: 'earth', back: 5.5, side: 2.4, up: 0.7, aim: 0.5 },
  { id: 'moon-horizon', label: 'Ay ufku', mode: 'fly', anchor: 'moon', lookAt: 'earth', back: 0, side: 1.03, up: 0, aim: 0.1, sideTowardSun: true, horizonUp: true },
  { id: 'moon', label: 'Ay', target: 'moon', distance: 3.6, yawDeg: 65, pitchDeg: 8 },
  // Ground view: fly camera altitudeM above the mission's launch site (nearest land), looking at the horizon.
  { id: 'ground', label: 'Yeryüzü', mode: 'fly', ground: 'earth', altitudeM: 1800, lookDownDeg: 6, morningDeg: 45 },
  { id: 'earth-moon', label: 'Dünya–Ay', target: 'earth', distance: 120, yawDeg: 50, pitchDeg: 28 },
  { id: 'earth', label: 'Dünya', target: 'earth', distance: 12, yawDeg: -45, pitchDeg: 12 },
  { id: 'mars', label: 'Mars', target: 'mars', distance: 9, yawDeg: 40, pitchDeg: 10 },
  { id: 'system', label: 'İç sistem', target: 'sun', distance: 3400, yawDeg: 20, pitchDeg: 38 },
];
