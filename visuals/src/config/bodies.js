// Celestial bodies and spacecraft shown in the scene. Edit this file to customise the scene.
//
// Units are *visual units*: 1 unit = the Moon's radius. Radii keep real ratios (Earth 3.67,
// Mars 1.95 ...); orbital distances and periods are compressed so everything fits on screen.
// None of these values feed the physics engine (physics/); they only drive the pictures.
//
// Fields
//   id, name          unique key / label shown in the HUD
//   kind              'star' | 'body' (default) | 'craft' | 'vehicle' (the designed rocket)
//   parent            id of the body this one orbits (omit for a fixed position)
//   position          fixed world position when there is no parent
//   radius            visual radius; `shape` [x, y, z] stretches it into an ellipsoid
//   realRadiusKm      real radius, used by bridge/simBridge.js to convert physics metres
//   orbit             { radius, periodDays, phaseDeg, inclinationDeg, nodeDeg } circular, visual only
//   spin              { periodDays, tiltDeg, phaseDeg } or { lockedToParent: true } (tidal lock)
//                     or { prograde: true } (nose along the orbital velocity)
//   texture           { type: 'moon' | 'earth' | 'mars' | 'venus' | 'rocky', seed, ...recipe params }
//                     or { url: 'assets/textures/x.jpg' } for an image (see README)
//   material          { bump, wrap, spec, specPower, tint, emissive, detail }
//   clouds            { seed, coverage, scale, speed } extra transparent shell (texture type 'clouds')
//   atmosphere        { color, scale, intensity, power } additive rim glow shell, or
//                     { scattering: { heightKm, rayleigh[3], rayleighHeightKm, mie, mieHeightKm,
//                       mieG, sunPower } } physically based Rayleigh + Mie single scattering
//   detail            'high' | 'normal' | 'low' mesh density relative to the quality preset
//   model             craft only: key in config/models.js;  size: craft scale in visual units
//   glow, light       star only: corona billboard and the light it emits

export const bodies = [
  {
    id: 'sun',
    name: 'Güneş',
    kind: 'star',
    position: [0, 0, 0],
    radius: 40,
    realRadiusKm: 696340,
    glow: { color: [1.0, 0.86, 0.6], size: 340 },
    light: { color: [1.0, 0.97, 0.92], intensity: 1.15 },
  },
  {
    id: 'earth',
    name: 'Dünya',
    parent: 'sun',
    radius: 3.67,
    realRadiusKm: 6371,
    orbit: { radius: 1200, periodDays: 365.25, phaseDeg: 200 },
    // sidereal day 86 164.09 s = 2π / physics OMEGA_EARTH: the scene and the physics turn the Earth alike
    spin: { periodDays: 0.9972695602168143, tiltDeg: 23.44 },
    texture: { type: 'earth', seed: 7 },
    material: { bump: 0.6, wrap: 0.04, spec: 0.55, specPower: 36 },
    // Close-up ground (terrain/): heights in metres, drawn below maxAltitudeKm.
    terrain: { maxHeightM: 8800, maxAltitudeKm: 400 },
    clouds: { seed: 11, coverage: 0.52, scale: 1.003, speed: 1.2 }, // ~19 km: below the 100 km scattering shell
    // Physically based single scattering (renderer scatter pass) instead of a rim glow.
    // Sea-level coefficients per km (Rayleigh for 680/550/440 nm), scale heights in km.
    atmosphere: {
      scattering: {
        heightKm: 100, rayleigh: [0.0058, 0.0135, 0.0331], rayleighHeightKm: 8,
        mie: 0.021, mieHeightKm: 1.2, mieG: 0.76, sunPower: 13,
        groundExposure: 3.5, // sunPower multiplier near the ground (sky seen from below)
      },
    },
    detail: 'high',
  },
  {
    id: 'moon',
    name: 'Ay',
    parent: 'earth',
    radius: 1.0,
    realRadiusKm: 1737.4,
    orbit: { radius: 60, periodDays: 27.32, phaseDeg: 45, inclinationDeg: 5.14 }, // near new moon at day 0: Earth gibbous from the Moon
    spin: { lockedToParent: true },
    texture: { type: 'moon', seed: 3, craters: 1600, mariaAmount: 0.3, craterDepth: 1.6 },
    // detail: close-up tile (see README); fade is in Moon radii from the camera.
    material: { bump: 2.2, wrap: 0.0, detail: { scale: 48, strength: 0.35, bump: 1.2, fade: 0.6 } },
    detail: 'high',
  },
  {
    id: 'lunar-orbiter',
    name: 'Ay yörünge aracı',
    kind: 'craft',
    parent: 'moon',
    model: 'probe',
    size: 0.05,
    orbit: { radius: 1.45, periodDays: 0.5, inclinationDeg: 88, phaseDeg: 40 },
    spin: { lockedToParent: true },
  },
  {
    id: 'earth-sat',
    name: 'Alçak yörünge uydusu',
    kind: 'craft',
    parent: 'earth',
    model: 'probe',
    size: 0.09,
    orbit: { radius: 4.5, periodDays: 0.3, inclinationDeg: 51.6, phaseDeg: 120 },
    spin: { lockedToParent: true },
  },
  {
    // The designed vehicle (design panel). Size, shape and name come from the design at runtime
    // (radius/meshScale are filled in by main.js). Until physics drives it via simBridge it
    // flies a decorative ~400 km circular orbit, nose first.
    id: 'vehicle',
    name: 'Araç',
    kind: 'vehicle',
    parent: 'earth',
    radius: 0.00001,
    orbit: { radius: 3.67 * (6371 + 400) / 6371, periodDays: 5, // slow on purpose: ~100 s per lap at the default time scale
    inclinationDeg: 28.5, phaseDeg: 300 },
    spin: { prograde: true },
  },
  {
    id: 'venus',
    name: 'Venüs',
    parent: 'sun',
    radius: 3.48,
    realRadiusKm: 6051.8,
    orbit: { radius: 860, periodDays: 224.7, phaseDeg: 235, inclinationDeg: 3.39 },
    spin: { periodDays: -243, tiltDeg: 2.6 },
    texture: { type: 'venus', seed: 23 },
    material: { bump: 0, wrap: 0.2 },
    atmosphere: { color: [1.0, 0.85, 0.55], scale: 1.03, intensity: 1.0, power: 3.0 },
  },
  {
    id: 'mars',
    name: 'Mars',
    parent: 'sun',
    radius: 1.95,
    realRadiusKm: 3389.5,
    orbit: { radius: 1650, periodDays: 687, phaseDeg: 175, inclinationDeg: 1.85 },
    spin: { periodDays: 1.026, tiltDeg: 25.19 },
    texture: { type: 'mars', seed: 17, craters: 300 },
    material: { bump: 1.0, wrap: 0.05 },
    atmosphere: { color: [1.0, 0.6, 0.4], scale: 1.02, intensity: 0.5, power: 4.0 },
  },
  {
    id: 'phobos',
    name: 'Phobos',
    parent: 'mars',
    radius: 0.13, // ~20x real size so it is visible
    shape: [1.35, 1.0, 0.85],
    realRadiusKm: 11.1,
    orbit: { radius: 5.4, periodDays: 0.319, inclinationDeg: 1.1 },
    spin: { lockedToParent: true },
    texture: { type: 'rocky', seed: 21, craters: 140 },
    material: { bump: 1.5 },
    detail: 'low',
  },
  {
    id: 'deimos',
    name: 'Deimos',
    parent: 'mars',
    radius: 0.08,
    shape: [1.2, 1.0, 0.9],
    realRadiusKm: 6.2,
    orbit: { radius: 13.5, periodDays: 1.263, inclinationDeg: 1.8, phaseDeg: 140 },
    spin: { lockedToParent: true },
    texture: { type: 'rocky', seed: 29, craters: 90, color: [0.5, 0.45, 0.4] },
    material: { bump: 1.2 },
    detail: 'low',
  },
];
