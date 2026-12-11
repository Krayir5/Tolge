// Mission pre-flight analysis: launch site, weather, gravity and target orbit.
// Pure functions, SI units inside, no DOM, no physics engine. Constants match physics/constants.py.
// These are first-order planning numbers (ISA atmosphere, typical ascent losses); the flight
// itself will be simulated by physics/ once it is connected.

export const MU = 3.986004418e14; // m^3/s^2
export const RE = 6378137.0; // m, equatorial radius
export const OMEGA = 7.2921159e-5; // rad/s
export const G0 = 9.80665;
const DEG = Math.PI / 180;
const R_AIR = 287.05287; // J/(kg K)

// Typical ascent losses for a small launcher [m/s] (gravity, drag, steering). Shown as an estimate.
export const ASCENT_LOSSES = { gravity: 1300, drag: 150, steering: 100 };

// International Standard Atmosphere up to 20 km with a temperature offset dT [K]
// (ISA+dT convention: pressure follows the standard profile, density follows the real temperature).
export function isa(hM, dT = 0) {
  const h = Math.min(Math.max(hM, 0), 20000);
  const g = G0, L = 0.0065, T0 = 288.15, P0 = 101325;
  let Tstd, p;
  if (h <= 11000) {
    Tstd = T0 - L * h;
    p = P0 * (Tstd / T0) ** (g / (R_AIR * L));
  } else {
    Tstd = 216.65;
    p = 22632.06 * Math.exp((-g * (h - 11000)) / (R_AIR * Tstd));
  }
  const T = Tstd + dT;
  return { T, p, rho: p / (R_AIR * T), a: Math.sqrt(1.4 * R_AIR * T) };
}

// WGS-84 normal gravity (Somigliana) at geodetic latitude, with the free-air correction.
export function localGravity(latDeg, hM = 0) {
  const s2 = Math.sin(latDeg * DEG) ** 2;
  const g0 = (9.7803253359 * (1 + 0.00193185265241 * s2)) / Math.sqrt(1 - 0.00669437999013 * s2);
  return g0 - 3.086e-6 * hM;
}

// Eastward ground speed from Earth's rotation [m/s].
export const rotationSpeed = (latDeg) => OMEGA * RE * Math.cos(latDeg * DEG);

// Orbit from perigee/apogee altitudes [km].
export function orbitElements(perigeeKm, apogeeKm) {
  const rp = RE + perigeeKm * 1000, ra = RE + apogeeKm * 1000, a = (rp + ra) / 2;
  return {
    a, e: (ra - rp) / (ra + rp),
    period: 2 * Math.PI * Math.sqrt(a ** 3 / MU),
    vPerigee: Math.sqrt(MU * (2 / rp - 1 / a)),
    vApogee: Math.sqrt(MU * (2 / ra - 1 / a)),
    vCircular: Math.sqrt(MU / rp),
  };
}

// Launch azimuths (deg from north, 0..360) for a target inclination, direct ascent.
// Two branches: northbound and southbound. Picks the one inside `range` when given.
// Returns null when the inclination is below the site latitude (needs a dog-leg / plane change).
export function launchAzimuth(latDeg, incDeg, vOrbit, range = null) {
  const c = Math.cos(incDeg * DEG) / Math.cos(latDeg * DEG);
  if (Math.abs(c) > 1) return null;
  const branches = [Math.asin(c), Math.PI - Math.asin(c)].map((inertial) => {
    // Rotating frame: subtract the ground speed the rocket already has.
    const vx = vOrbit * Math.sin(inertial) - rotationSpeed(latDeg), vy = vOrbit * Math.cos(inertial);
    return {
      inertialDeg: wrap360(inertial / DEG), groundDeg: wrap360(Math.atan2(vx, vy) / DEG),
      rotationGain: rotationSpeed(latDeg) * Math.sin(inertial),
    };
  });
  return (range && branches.find((b) => inRange(b.groundDeg, range))) || branches[0];
}

const wrap360 = (a) => ((a % 360) + 360) % 360;

// Wind components relative to the flight azimuth. Direction is meteorological: where it blows FROM.
export function windComponents(speed, fromDeg, azimuthDeg) {
  const rel = (fromDeg - azimuthDeg) * DEG;
  return { head: speed * Math.cos(rel), cross: speed * Math.sin(rel) };
}

const sev = { go: 0, warn: 1, nogo: 2 };

// Full pre-flight assessment. mission: see defaultMission in sites.js; vehicle: analyzeDesign() result.
export function assessMission(mission, site, vehicle) {
  const env = mission.environment, orb = mission.orbit;
  const elev = site.elevationM || 0;
  const atm = isa(elev, env.temperatureC + 273.15 - isa(elev).T);
  const g = localGravity(site.lat, elev);
  const el = orbitElements(orb.perigeeKm, orb.apogeeKm);
  const az = launchAzimuth(site.lat, orb.inclinationDeg, el.vPerigee, site.azimuthRange);
  const rotationGain = az && env.earthRotation ? az.rotationGain : 0;
  const losses = ASCENT_LOSSES.gravity + ASCENT_LOSSES.drag * (atm.rho / 1.225) + ASCENT_LOSSES.steering;
  const required = el.vPerigee + losses - rotationGain;
  const available = vehicle && vehicle.ok ? vehicle.totals.dvTotal : 0;
  const wind = az ? windComponents(env.windSpeed, env.windFromDeg, az.groundDeg) : { head: 0, cross: env.windSpeed };
  const m0 = vehicle && vehicle.ok ? vehicle.stages[0].m0 : 0;
  const tw = vehicle && vehicle.ok && m0 > 0 ? vehicle.stages[0].thrust / (m0 * g) : 0;

  const checks = [];
  const add = (status, label, detail) => checks.push({ status, label, detail });
  const fmt = (v, d = 0) => v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d });

  if (!vehicle || !vehicle.ok) add('nogo', 'Araç', 'Tasarımda hata var.');
  else add(tw >= 1.2 ? 'go' : tw > 1 ? 'warn' : 'nogo', 'Kalkış T/W', `${fmt(tw, 2)} (yerel g = ${fmt(g, 4)} m/s²)`);
  if (!az) add('nogo', 'Yörünge eğimi', `${fmt(orb.inclinationDeg, 1)}° < enlem ${fmt(Math.abs(site.lat), 1)}°: doğrudan ulaşılamaz, düzlem değişimi gerekir.`);
  else if (site.azimuthRange && !inRange(az.groundDeg, site.azimuthRange)) {
    add('nogo', 'Fırlatma yönü', `${fmt(az.groundDeg, 1)}° bu üssün güvenli koridoru dışında (${site.azimuthRange[0]}°–${site.azimuthRange[1]}°).`);
  } else add('go', 'Fırlatma yönü', `${fmt(az.groundDeg, 1)}° (kuzeyden)`);
  if (orb.perigeeKm < 160) add('nogo', 'Yerberi', `${fmt(orb.perigeeKm)} km: atmosfer sürtünmesiyle hızla düşer (> ~160 km gerekir).`);
  else if (orb.perigeeKm < 250) add('warn', 'Yerberi', `${fmt(orb.perigeeKm)} km: kısa ömürlü yörünge.`);
  const margin = available - required;
  add(margin >= 300 ? 'go' : margin >= 0 ? 'warn' : 'nogo', 'Δv bütçesi',
    `gerekli ~${fmt(required / 1000, 2)} km/s, araç ${fmt(available / 1000, 2)} km/s (pay ${fmt(margin)} m/s)`);
  const gust = Math.max(env.gustSpeed, env.windSpeed);
  add(gust > 15 ? 'nogo' : gust > 10 ? 'warn' : 'go', 'Yer rüzgârı',
    `${fmt(env.windSpeed, 1)} m/s, hamle ${fmt(gust, 1)} m/s · yan bileşen ${fmt(Math.abs(wind.cross), 1)} m/s`);
  add(env.upperWindSpeed > 70 ? 'nogo' : env.upperWindSpeed > 50 ? 'warn' : 'go', 'Üst rüzgâr (~12 km)',
    `${fmt(env.upperWindSpeed)} m/s: maks-Q bölgesinde yanal yük`);
  const t = env.temperatureC;
  add(t < -10 || t > 45 ? 'nogo' : t < 2 || t > 37 ? 'warn' : 'go', 'Yer sıcaklığı',
    `${fmt(t, 1)} °C · hava yoğunluğu ${fmt(atm.rho, 3)} kg/m³ (ISA'ya göre %${fmt((atm.rho / isa(elev).rho - 1) * 100, 1)})`);
  add(env.precipitation ? 'nogo' : 'go', 'Yağış / yıldırım', env.precipitation ? 'Var: fırlatma yapılmaz.' : 'Yok');

  const status = checks.reduce((w, c) => (sev[c.status] > sev[w] ? c.status : w), 'go');
  return { status, checks, atm, g, orbit: el, azimuth: az, wind, tw, dv: { required, available, margin, losses, rotationGain, insertion: el.vPerigee } };
}

export function inRange(az, [a, b]) {
  const x = wrap360(az);
  return a <= b ? x >= a && x <= b : x >= a || x <= b; // range may wrap through north
}
