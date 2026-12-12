// The single launch site (`main_base`, scene/mainBase.js), target-orbit presets and the default mission.
// One compact map only: no other sites, no site list, no picking a place on the globe. The base sits
// on a coastal latitude (28.6° N) so the usual orbits are reachable; azimuthRange [deg from north]
// is its range-safety corridor.

export const MAIN_BASE = { id: 'main_base', name: 'Ana üs', country: '', lat: 28.608, lon: -80.604, elevationM: 3, azimuthRange: [35, 120] };
export const sites = [MAIN_BASE];

// perigee/apogee altitudes [km], inclination [deg]
export const orbitPresets = {
  leo: { name: 'Alçak Dünya yörüngesi (400 km)', perigeeKm: 400, apogeeKm: 400, inclinationDeg: 28.5 },
  iss: { name: 'ISS yörüngesi', perigeeKm: 415, apogeeKm: 420, inclinationDeg: 51.6 },
  sso: { name: 'Güneş eşzamanlı (600 km)', perigeeKm: 600, apogeeKm: 600, inclinationDeg: 97.8 },
  gto: { name: 'Yerdurağan transfer (GTO)', perigeeKm: 200, apogeeKm: 35786, inclinationDeg: 28.5 },
  suborbital: { name: 'Alt yörünge sınaması', perigeeKm: 160, apogeeKm: 200, inclinationDeg: 30 },
};

export const defaultMission = {
  siteId: 'main_base',
  orbitPreset: 'leo',
  orbit: { perigeeKm: 400, apogeeKm: 400, inclinationDeg: 28.7 }, // LEO raised to the base's latitude
  environment: {
    temperatureC: 22, // ground air temperature
    windSpeed: 5, // m/s, mean ground wind
    gustSpeed: 8, // m/s
    windFromDeg: 90, // meteorological: direction the wind blows from
    upperWindSpeed: 30, // m/s, peak jet-stream wind near max-Q (~12 km)
    precipitation: false,
    gravityModel: 'j2', // same keys as physics/vehicle.py Dynamics.gravity: 'j2' | 'two_body' | 'none'
    earthRotation: true,
  },
  pitchKickDeg: 2, // physics/scenario.py DesignParams.pitch_kick_deg
};

// Lowest inclination reachable by direct ascent from a site: its latitude (launch due east).
export const minInclination = (site) => Math.ceil(Math.abs(site.lat) * 10) / 10;

// Apply an orbit preset, raising its inclination to what the site can reach directly.
export function applyOrbitPreset(mission, key) {
  const p = orbitPresets[key];
  mission.orbitPreset = key;
  mission.orbit = { perigeeKm: p.perigeeKm, apogeeKm: p.apogeeKm, inclinationDeg: Math.max(p.inclinationDeg, minInclination(siteOf(mission))) };
  return mission;
}

// Always the main base (a saved mission from an older version may still name another site).
export function siteOf() {
  return MAIN_BASE;
}
