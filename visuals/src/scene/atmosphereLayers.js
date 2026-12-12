// Earth's atmosphere in layers, for the scene (rings at the limb, labels), the HUD and the
// flight panel: which layer a height is in, and the standard air there.
//
//   troposphere   0 → tropopause (~17 km at the equator, ~8 km at the poles): weather, clouds
//   stratosphere  → 50 km: temperature rises again, ozone layer 15–35 km
//   mesosphere    → 85 km: coldest air (~−90 °C), meteors burn up
//   thermosphere  → ~600 km: thin and hot (up to ~1000 °C), aurora, the ISS (~400 km);
//                 Kármán line (100 km) is the usual edge of space
//   exosphere     → ~10 000 km: atoms escaping to space
// Air: US Standard Atmosphere 1976 up to 86 km; above it a log-interpolated table of typical
// (mean solar activity) temperature and density. Display only; the physics engine has its own.

export const LAYERS = [
  { id: 'troposphere', name: 'Troposfer', base: 0, top: 12000, color: [0.45, 0.75, 1.0],
    note: 'Hava olayları, bulutlar; yükseldikçe 6,5 °C/km soğur' },
  { id: 'stratosphere', name: 'Stratosfer', base: 12000, top: 50000, color: [0.55, 0.6, 1.0],
    note: 'Ozon tabakası (15–35 km), sıcaklık yeniden artar; hava balonları' },
  { id: 'mesosphere', name: 'Mezosfer', base: 50000, top: 85000, color: [0.7, 0.5, 1.0],
    note: 'En soğuk katman (~−90 °C); meteorlar burada yanar' },
  { id: 'thermosphere', name: 'Termosfer', base: 85000, top: 600000, color: [1.0, 0.55, 0.45],
    note: 'Çok seyrek ama ~1000 °C; kutup ışıkları, ISS (~400 km)' },
  { id: 'exosphere', name: 'Ekzosfer', base: 600000, top: 10000000, color: [0.85, 0.85, 0.85],
    note: 'Atomlar uzaya kaçar; uyduların çoğu' },
];
// Marked heights inside the layers.
export const MARKS = [
  { id: 'ozone', name: 'Ozon tabakası', alt: 25000, color: [0.6, 0.85, 0.7] },
  { id: 'karman', name: 'Kármán hattı (uzayın sınırı)', alt: 100000, color: [1.0, 0.85, 0.4] },
];

// Tropopause height [m] at a latitude [deg]: ~17 km at the equator, ~8 km at the poles.
export const tropopauseM = (latDeg = 45) => 17000 - 9000 * Math.sin((latDeg * Math.PI) / 180) ** 2;

// Layer at a height [m] (and latitude, which moves the tropopause): a LAYERS entry with that
// tropopause as the troposphere top / stratosphere base. Below 0 m: the troposphere.
export function layerAt(hM, latDeg = 45) {
  const tp = tropopauseM(latDeg);
  if (hM < tp) return { ...LAYERS[0], top: tp };
  if (hM < LAYERS[1].top) return { ...LAYERS[1], base: tp };
  return LAYERS.slice(2).find((l) => hM < l.top) || LAYERS[LAYERS.length - 1];
}

// US76: base geopotential height [m], base temperature [K], lapse [K/m], base pressure [Pa].
const US76 = [
  [0, 288.15, -0.0065, 101325],
  [11000, 216.65, 0, 22632.06],
  [20000, 216.65, 0.001, 5474.889],
  [32000, 228.65, 0.0028, 868.0187],
  [47000, 270.65, 0, 110.9063],
  [51000, 270.65, -0.0028, 66.93887],
  [71000, 214.65, -0.002, 3.956420],
  [84852, 186.87, 0, 0.3734],
];
// Above 86 km: [height m, T K, density kg/m³] (typical, mean solar activity).
const HIGH = [
  [86000, 186.87, 6.958e-6], [100000, 195, 5.6e-7], [120000, 360, 2.2e-8], [150000, 634, 2.1e-9],
  [200000, 855, 2.5e-10], [300000, 976, 1.9e-11], [400000, 996, 2.8e-12], [500000, 999, 5.2e-13],
  [600000, 1000, 1.1e-13], [800000, 1000, 1.1e-14], [1000000, 1000, 3e-15], [10000000, 1000, 1e-20],
];
const R_AIR = 287.053, G0 = 9.80665;

// Standard air at a height [m]: { T [K], p [Pa], rho [kg/m³] }.
export function airAt(hM) {
  const h = Math.max(hM, 0);
  if (h < 86000) {
    const H = (6356766 * h) / (6356766 + h); // geometric -> geopotential
    let k = US76.length - 1;
    while (US76[k][0] > H) k--;
    const [hb, Tb, L, pb] = US76[k], dh = H - hb, T = Tb + L * dh;
    const p = L === 0 ? pb * Math.exp((-G0 * dh) / (R_AIR * Tb)) : pb * (T / Tb) ** (-G0 / (R_AIR * L));
    return { T, p, rho: p / (R_AIR * T) };
  }
  let k = 0;
  while (k < HIGH.length - 2 && HIGH[k + 1][0] <= h) k++;
  const [h0, T0, r0] = HIGH[k], [h1, T1, r1] = HIGH[k + 1];
  const f = Math.min((h - h0) / (h1 - h0), 1);
  const T = T0 + (T1 - T0) * f, rho = Math.exp(Math.log(r0) + (Math.log(r1) - Math.log(r0)) * f);
  return { T, p: rho * R_AIR * T, rho };
}

// Outline of a sphere (centre c, radius r) seen from `eye`: the circle of tangent points.
// -> { center, radius, normal (unit, toward the eye) } or null when the eye is inside.
export function limbCircle(c, r, eye) {
  const d = [eye[0] - c[0], eye[1] - c[1], eye[2] - c[2]], D = Math.hypot(...d);
  if (D <= r) return null;
  const n = d.map((v) => v / D), k = (r * r) / D;
  return { center: [c[0] + n[0] * k, c[1] + n[1] * k, c[2] + n[2] * k], radius: r * Math.sqrt(1 - (r * r) / (D * D)), normal: n };
}

// Turkish one-liner for a height: "Stratosfer · 24 km · −52 °C · 2,9 kPa".
export function describeHeight(hM, latDeg = 45) {
  const l = layerAt(hM, latDeg), a = airAt(hM);
  const km = hM >= 100000 ? Math.round(hM / 1000).toLocaleString('tr-TR') : (hM / 1000).toLocaleString('tr-TR', { maximumFractionDigits: 1 });
  const p = a.p >= 1000 ? `${(a.p / 1000).toLocaleString('tr-TR', { maximumFractionDigits: 1 })} kPa` : `${a.p.toPrecision(2).replace('.', ',')} Pa`;
  return `${l.name} · ${km} km · ${Math.round(a.T - 273.15).toLocaleString('tr-TR')} °C · ${p}`;
}
