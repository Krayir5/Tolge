// Launch sites, target-orbit presets and the default mission.
// Coordinates are rounded public values. azimuthRange [deg from north] is the approximate range-safety
// corridor where it is well known; null means "not checked".

export const sites = [
  { id: 'ksc', name: 'Kennedy LC-39A', country: 'ABD', lat: 28.608, lon: -80.604, elevationM: 3, azimuthRange: [35, 120] },
  { id: 'vsfb', name: 'Vandenberg SLC-4E', country: 'ABD', lat: 34.632, lon: -120.611, elevationM: 30, azimuthRange: [140, 210] },
  { id: 'kourou', name: 'Kourou ELA', country: 'Fransız Guyanası', lat: 5.239, lon: -52.768, elevationM: 10, azimuthRange: null },
  { id: 'baikonur', name: 'Baykonur', country: 'Kazakistan', lat: 45.92, lon: 63.342, elevationM: 90, azimuthRange: null },
  { id: 'tanegashima', name: 'Tanegashima', country: 'Japonya', lat: 30.40, lon: 130.97, elevationM: 20, azimuthRange: null },
  { id: 'sriharikota', name: 'Sriharikota', country: 'Hindistan', lat: 13.72, lon: 80.23, elevationM: 5, azimuthRange: null },
  { id: 'mahia', name: 'Mahia LC-1', country: 'Yeni Zelanda', lat: -39.26, lon: 177.86, elevationM: 30, azimuthRange: null },
  { id: 'sinop', name: 'Sinop (deneme alanı, yaklaşık)', country: 'Türkiye', lat: 42.0, lon: 35.1, elevationM: 30, azimuthRange: null },
];

// perigee/apogee altitudes [km], inclination [deg]
export const orbitPresets = {
  leo: { name: 'Alçak Dünya yörüngesi (400 km)', perigeeKm: 400, apogeeKm: 400, inclinationDeg: 28.5 },
  iss: { name: 'ISS yörüngesi', perigeeKm: 415, apogeeKm: 420, inclinationDeg: 51.6 },
  sso: { name: 'Güneş eşzamanlı (600 km)', perigeeKm: 600, apogeeKm: 600, inclinationDeg: 97.8 },
  gto: { name: 'Yerdurağan transfer (GTO)', perigeeKm: 200, apogeeKm: 35786, inclinationDeg: 28.5 },
  suborbital: { name: 'Alt yörünge sınaması', perigeeKm: 160, apogeeKm: 200, inclinationDeg: 30 },
};

export const defaultMission = {
  siteId: 'ksc',
  customSite: { name: 'Özel konum', lat: 40.0, lon: 30.0, elevationM: 100, azimuthRange: null },
  orbitPreset: 'leo',
  orbit: { perigeeKm: 400, apogeeKm: 400, inclinationDeg: 28.7 }, // LEO raised to Kennedy's latitude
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

export function siteOf(mission) {
  return mission.siteId === 'custom' ? { id: 'custom', ...mission.customSite } : sites.find((s) => s.id === mission.siteId) || sites[0];
}
