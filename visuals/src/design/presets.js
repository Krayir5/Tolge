// Starting designs. Components are listed from the nose (top) to the tail (bottom).
// Units: lengths/diameters [m], wall/thickness [mm], mass [kg], thrust [kN], Isp [s],
// fill [%], pressureBar [bar]. `stage` 1 is the bottom stage (burns first).
// Payload: carried mass (no material), counted in mass/CM but not in the raw-material breakdown.
// `overlap` [m]: the component extends upward over the one above it (e.g. an interstage that
// encloses the upper-stage engine). Fins attach at the base of the nearest tank/body above them.

export const presets = {
  // Ready-made orbital launcher for the jury demo, tuned with the physics engine: passively stable
  // (fins put the CP > 1 caliber behind the CG at lift-off), survives Max-Q, stage 1 separates near
  // 110 km, the fairing (the nose over the satellite) goes above the air, a long vacuum burn of the
  // 70 kN upper stage inserts into ~397 × 408 km for the 400 km LEO target, then the satellite is
  // released. Same document as visuals/src/design/orbital_satellite_launcher.json (Python flight test,
  // tests/test_orbital_launcher_preset.py); visuals.test.mjs keeps the two identical.
  orbital_satellite_launcher: {
    name: 'Orbital Satellite Launcher (LEO Demo)',
    components: [
      { type: 'nose', name: 'Faydalı yük kaportası', stage: 2, length: 3.4, diameter: 1.6, wall: 4, material: 'cfrp' },
      { type: 'payload', name: 'Uydu', stage: 2, length: 1.6, diameter: 1.6, mass: 300 },
      { type: 'tank', name: '2. kademe tankı', stage: 2, length: 5.2, diameter: 1.6, wall: 3.5, material: 'al2195', propellant: 'lox-rp1', fill: 96, pressureBar: 3 },
      { type: 'engine', name: '2. kademe vakum motoru', stage: 2, length: 1.6, diameter: 1.2, mass: 190, material: 'inconel718', thrust: 70, isp: 345 },
      { type: 'body', name: 'Ara kademe', stage: 1, length: 2.0, diameter: 1.8, wall: 4, material: 'cfrp', overlap: 1.6 },
      { type: 'tank', name: '1. kademe tankı', stage: 1, length: 15.5, diameter: 1.8, wall: 5, material: 'al2219', propellant: 'lox-rp1', fill: 97, pressureBar: 3.5 },
      { type: 'engine', name: '1. kademe motoru', stage: 1, length: 1.8, diameter: 1.6, mass: 1000, material: 'inconel718', thrust: 760, isp: 290 },
      { type: 'fins', name: 'Dengeleyici kanatçıklar', stage: 1, count: 4, root: 3.5, tip: 1.5, span: 2.4, thickness: 14, material: 'al2219' },
    ],
  },
  // Heavy 2-stage launcher for a space-station core module (2 t), tuned with the physics engine the
  // same way: 2700 kN stage 1 (T/W ≈ 1.5 at lift-off) with large fins (CP > 1 caliber behind the
  // CG), stage 1 off near 89 km, the 4.6 m fairing at 110 km, a 240 kN / 348 s vacuum stage inserts
  // into ~398 × 403 km for the 400 km LEO target and releases the module, which stays in orbit
  // (scene/orbiters.js, physics/orbiter.py). Same document as
  // visuals/src/design/space_station_launcher.json (tests/test_station_launcher_preset.py).
  space_station_launcher: {
    name: 'Space Station Module Launcher (LEO Demo)',
    components: [
      { type: 'nose', name: 'Modül kaportası', stage: 2, length: 4.6, diameter: 2.6, wall: 5, material: 'cfrp' },
      { type: 'payload', name: 'Uzay istasyonu çekirdek modülü', stage: 2, length: 4.0, diameter: 2.6, mass: 2000 },
      { type: 'tank', name: '2. kademe tankı', stage: 2, length: 7.5, diameter: 2.6, wall: 4, material: 'al2195', propellant: 'lox-rp1', fill: 96, pressureBar: 3 },
      { type: 'engine', name: '2. kademe vakum motoru', stage: 2, length: 2.0, diameter: 1.6, mass: 480, material: 'inconel718', thrust: 240, isp: 348 },
      { type: 'body', name: 'Ara kademe', stage: 1, length: 2.6, diameter: 2.8, wall: 5, material: 'cfrp', overlap: 2.0 },
      { type: 'tank', name: '1. kademe tankı', stage: 1, length: 22, diameter: 2.8, wall: 6, material: 'al2219', propellant: 'lox-rp1', fill: 97, pressureBar: 3.5 },
      { type: 'engine', name: '1. kademe motoru', stage: 1, length: 2.4, diameter: 2.4, mass: 2900, material: 'inconel718', thrust: 2700, isp: 292 },
      { type: 'fins', name: 'Dengeleyici kanatçıklar', stage: 1, count: 4, root: 6.0, tip: 2.4, span: 4.0, thickness: 20, material: 'al2219' },
    ],
  },
  'iki-kademe': {
    name: 'Tölge-1',
    components: [
      { type: 'nose', name: 'Burun konisi', stage: 2, length: 3.2, diameter: 1.6, wall: 3, material: 'cfrp' },
      { type: 'payload', name: 'Faydalı yük', stage: 2, length: 1.5, diameter: 1.6, mass: 350 },
      { type: 'tank', name: '2. kademe tankı', stage: 2, length: 3.6, diameter: 1.6, wall: 3.5, material: 'al2195', propellant: 'lox-rp1', fill: 95, pressureBar: 3 },
      { type: 'engine', name: '2. kademe motoru', stage: 2, length: 1.4, diameter: 1.1, mass: 160, material: 'inconel718', thrust: 80, isp: 340 },
      { type: 'body', name: 'Ara kademe', stage: 1, length: 1.8, diameter: 1.6, wall: 4, material: 'cfrp', overlap: 1.4 },
      { type: 'tank', name: '1. kademe tankı', stage: 1, length: 15, diameter: 1.8, wall: 5, material: 'al2219', propellant: 'lox-rp1', fill: 97, pressureBar: 3.5 },
      { type: 'engine', name: '1. kademe motoru', stage: 1, length: 1.8, diameter: 1.6, mass: 950, material: 'inconel718', thrust: 650, isp: 285 },
      { type: 'fins', name: 'Kanatçıklar', stage: 1, count: 4, root: 1.6, tip: 0.7, span: 0.9, thickness: 12, material: 'al2219' },
    ],
  },
  // Lise model roketi: 1.4 m × 100 mm, ~2.9 kg, 350 N APCP motor (2.8 s), dual-deploy parachutes:
  // a 0.25 m drogue at apogee (~1.5 km) and a 1.2 m main at 250 m; lands at ~2–3 m/s. Flown passively
  // off an 85° rail (config/visual_design.py model-rocket profile); tests/test_model_rocket_recovery.py.
  'lise-model-roketi': {
    name: 'Lise Model Roket (Paraşütlü)',
    components: [
      { type: 'nose', name: 'Burun konisi', stage: 1, length: 0.3, diameter: 0.1, wall: 2, material: 'gfrp' },
      { type: 'payload', name: 'Altimetre + GPS', stage: 1, length: 0.12, diameter: 0.1, mass: 0.4 },
      { type: 'recovery', name: 'Sürüklenme paraşütü', stage: 1, length: 0.18, diameter: 0.1, wall: 1.5, material: 'gfrp', chuteDiameter: 0.25, cd: 1.5, chuteMass: 0.04, deployAltM: 0, maxQkPa: 1.5, inflationS: 0.8 },
      { type: 'recovery', name: 'Ana paraşüt', stage: 1, length: 0.25, diameter: 0.1, wall: 1.5, material: 'gfrp', chuteDiameter: 1.2, cd: 1.55, chuteMass: 0.18, deployAltM: 250, maxQkPa: 0.6, inflationS: 1.5 },
      { type: 'body', name: 'Aviyonik bölmesi', stage: 1, length: 0.2, diameter: 0.1, wall: 1.5, material: 'gfrp' },
      { type: 'tank', name: 'Katı yakıt motoru', stage: 1, length: 0.3, diameter: 0.1, wall: 1.5, material: 'al2219', propellant: 'apcp', fill: 15, pressureBar: 40 },
      { type: 'fins', name: 'Kanatçıklar', stage: 1, count: 4, root: 0.25, tip: 0.1, span: 0.15, thickness: 3, material: 'gfrp' },
      { type: 'engine', name: 'Lüle', stage: 1, length: 0.08, diameter: 0.06, mass: 0.15, material: 'ss304l', thrust: 0.35, isp: 180 },
    ],
  },
  'sonda-roketi': {
    name: 'Tölge-S',
    components: [
      { type: 'nose', name: 'Burun konisi', stage: 1, length: 1.0, diameter: 0.3, wall: 3, material: 'gfrp' },
      { type: 'body', name: 'Faydalı yük bölmesi', stage: 1, length: 1.2, diameter: 0.3, wall: 3, material: 'al2219' },
      { type: 'tank', name: 'Katı yakıt motoru gövdesi', stage: 1, length: 3.5, diameter: 0.3, wall: 4, material: 'al2219', propellant: 'apcp', fill: 85, pressureBar: 60 },
      { type: 'engine', name: 'Lüle', stage: 1, length: 0.4, diameter: 0.26, mass: 12, material: 'ss304l', thrust: 22, isp: 240 },
      { type: 'fins', name: 'Kanatçıklar', stage: 1, count: 4, root: 0.5, tip: 0.2, span: 0.25, thickness: 6, material: 'al2219' },
    ],
  },
};

export const defaultPreset = 'iki-kademe';
