// Scene-wide settings: time, lighting, stars, quality presets and camera views.

export const sceneConfig = {
  timeScaleDaysPerSecond: 0.05, // simulated days per real second for the ambient motion
  startDay: 0,
  ambient: [0.018, 0.018, 0.024], // fill light so night sides are not pure black
  stars: { count: 7000, seed: 5, galacticTiltDeg: 62, brightness: 1.0 },
  orbitColor: [0.55, 0.7, 1.0, 0.22],
  fovDeg: 45,
  initialView: 'moon',
  showLabels: true,
  showOrbits: true,
  maxPixelRatio: 1.5,
};

// texture: height in px of each equirect bake (width = 2x); segments: sphere latitude bands.
// 'low' is picked automatically on weak machines; override with ?quality=high in the URL.
export const qualityPresets = {
  low: { texture: 512, segments: 48, starScale: 0.6 },
  medium: { texture: 1024, segments: 96, starScale: 1.0 },
  high: { texture: 2048, segments: 160, starScale: 1.0 },
};

// Camera views. `target` is a body id; distance is in visual units from the target's centre.
// yawDeg is measured from the direction to the Sun: 0 = fully lit side, 90 = half lit, 180 = night.
// Keys 1..9 select views in this order.
export const cameraViews = [
  { id: 'moon', label: 'Ay', target: 'moon', distance: 3.6, yawDeg: 65, pitchDeg: 8 },
  { id: 'moon-close', label: 'Ay (yakın)', target: 'moon', distance: 2.3, yawDeg: 80, pitchDeg: 20 },
  { id: 'orbiter', label: 'Yörünge aracı', target: 'lunar-orbiter', distance: 0.35, yawDeg: -30, pitchDeg: 15 },
  { id: 'earth-moon', label: 'Dünya–Ay', target: 'earth', distance: 120, yawDeg: 50, pitchDeg: 28 },
  { id: 'earth', label: 'Dünya', target: 'earth', distance: 12, yawDeg: -45, pitchDeg: 12 },
  { id: 'mars', label: 'Mars', target: 'mars', distance: 9, yawDeg: 40, pitchDeg: 10 },
  { id: 'venus', label: 'Venüs', target: 'venus', distance: 13, yawDeg: 35, pitchDeg: 10 },
  { id: 'system', label: 'İç sistem', target: 'sun', distance: 3400, yawDeg: 20, pitchDeg: 38 },
];
