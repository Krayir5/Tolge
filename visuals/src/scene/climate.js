// Flight conditions from the launch location: a typical-day climate built from latitude,
// continent, landforms (terrain/continents.js) and ground height, as a physics weather mapping
// (physics/environment.py Weather, schema mergen.weather/1, sent inline as a run's "weather").
//
// Rules of thumb, not a forecast:
//   temperature  ~28 °C at the equator falling toward the poles, −6.5 °C/km with height,
//                hotter in deserts, far colder on ice sheets → delta_T against ISA at sea level
//   air          the engine's pad sits at sea level: a high site gets its thin air as
//                pressure_scale × density_scale = exp(−h / 8.4 km) (engine limits 0.8–1.2, 0.5–1.5)
//   wind         trade winds (from E) below 25°, westerlies 35–62°, polar easterlies beyond,
//                roaring Southern Ocean westerlies, katabatic outflow off Antarctica;
//                stronger and gustier over mountains, dusty gusts in deserts; jet stream aloft
//   cloud, rain  showers over rainforests, overcast and drizzle in wet mid-latitudes;
//                icing where that cloud is below freezing
// Placed winds over the pad (placements.js windToWeather) replace the climate's surface wind.

import { continentAt, featuresAt, geoAt, latLonToDir } from '../terrain/continents.js';

const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
const smooth = (a, b, x) => {
  const t = clamp((x - a) / (b - a), 0, 1);
  return t * t * (3 - 2 * t);
};
const COMPASS = ['K', 'KD', 'D', 'GD', 'G', 'GB', 'B', 'KB'];
export const compassPoint = (deg) => COMPASS[Math.round((((deg % 360) + 360) % 360) / 45) % 8];
const tr = (v, d = 0) => v.toLocaleString('tr-TR', { maximumFractionDigits: d, minimumFractionDigits: d });

// lat, lon [deg]; heightM: ground height there. Returns { continent, place, features, tempC,
// weather, lines }: weather is the physics mapping, lines a short Turkish summary.
export function climateAt(lat, lon, heightM = 0) {
  const g = geoAt(...latLonToDir(lat, lon));
  const continent = continentAt(lat, lon), features = featuresAt(lat, lon);
  const absLat = Math.abs(lat), south = lat < 0, h = Math.max(heightM, 0);
  const antarctic = !!continent && continent.id === 'antarctica';
  const kinds = new Set(features.map((f) => f.kind));

  // Temperature at the ground [°C].
  let tSea = 28 - 0.0072 * lat * lat; // 28 equator, ~13 at 45°, −30 at the poles
  tSea += g.dry * 8 - g.wet * 2; // deserts hot, rainforests a little milder
  tSea -= g.ice * (antarctic ? 22 : 12); // ice sheets
  const tempC = tSea - 6.5 * (h / 1000);
  const deltaT = tSea - 15; // ISA: 15 °C at sea level, same lapse rate

  // Prevailing surface wind (from-direction [deg], speed [m/s]).
  let from, speed;
  if (antarctic) { // katabatic: cold air drains off the plateau, from the pole's side
    from = 180;
    speed = 8 + 10 * smooth(-75, -68, lat);
  } else if (absLat < 25) {
    [from, speed] = [south ? 120 : 60, 6];
  } else if (absLat < 35) { // horse latitudes: light, turning
    [from, speed] = [south ? 300 : 240, 4];
  } else if (absLat < 62) { // westerlies; Southern Ocean and Patagonia roar
    [from, speed] = [south ? 290 : 260, south && absLat > 42 ? 13 : 8];
  } else {
    [from, speed] = [south ? 120 : 70, 7];
  }
  speed *= (1 + 0.8 * g.mount) * (1 - 0.35 * g.wet); // mountain winds; canopy calms the surface
  let gust = 1 + speed * 0.15 + g.mount * 3 + g.dry * 2.5;

  // Jet stream (sub-tropical / polar front) over the mid-latitudes.
  const jet = 45 * smooth(18, 32, absLat) * (1 - smooth(55, 70, absLat));

  // Cloud and rain.
  const wetness = g.wet * (1 - g.dry);
  let cloudBase = 0, cloudTop = 0, lwc = 0, rain = 0, rainTop = 0;
  if (wetness > 0.5 && absLat < 25) { // tropical showers
    [cloudBase, cloudTop, lwc, rain, rainTop] = [600, 9000, 0.6, 8 * wetness, 5000];
    gust += 2;
  } else if (wetness > 0.25 && absLat >= 35 && absLat < 65) { // mid-latitude overcast
    [cloudBase, cloudTop, lwc, rain, rainTop] = [500, 3500, 0.35, 1.5, 3000];
  }
  // Supercooled cloud: below freezing at the cloud base gives icing in the engine.
  const icing = cloudTop > 0 && tempC - 6.5 * (cloudBase / 1000) < 2;

  const thin = Math.exp(-h / 8400), ps = clamp(thin, 0.8, 1.2);
  const weather = {
    schema: 'mergen.weather/1',
    label: 'Konuma göre',
    surface_wind_mps: clamp(speed, 0, 40), wind_from_deg: from,
    shear_exponent: g.mount > 0.3 ? 0.2 : 0.143, boundary_layer_m: g.dry > 0.5 ? 2500 : 1000,
    gust_sigma_mps: clamp(gust * 0.5, 0, 20), gust_top_m: g.dry > 0.5 ? 4000 : 2500, gust_length_m: 400,
    jet_mps: jet, jet_alt_m: 11000, jet_width_m: 3000, jet_from_deg: south ? 280 : 260,
    delta_T: clamp(deltaT, -60, 60), pressure_scale: ps, density_scale: clamp(thin / ps, 0.5, 1.5),
    cloud_base_m: cloudBase, cloud_top_m: cloudTop, lwc_gm3: icing ? Math.max(lwc, 0.5) : lwc,
    rain_rate_mmh: rain, rain_top_m: rainTop,
  };

  // Air density relative to ISA sea level: p/p0 · T0/T.
  const rho = thin * (288.15 / (273.15 + tempC));
  const place = features.length ? features[0].name : (continent ? continent.name : 'Açık deniz');
  const lines = [
    `${tr(tempC)} °C · hava yoğunluğu %${tr(rho * 100)}${h > 300 ? ` · ${tr(h)} m rakım` : ''}`,
    `Rüzgâr ${tr(weather.surface_wind_mps)} m/s, ${compassPoint(from)}'den · hamle σ ${tr(weather.gust_sigma_mps, 1)} m/s`,
    jet > 5 ? `Jet akımı ~11 km'de ${tr(jet)} m/s` : null,
    cloudTop > 0 ? `${icing ? 'Buzlanmalı bulut' : 'Bulut'} ${tr(cloudBase / 1000, 1)}–${tr(cloudTop / 1000, 1)} km, yağış ${tr(rain)} mm/sa` : null,
    kinds.has('desert') ? 'Kuru, tozlu, ısıl hamleler' : null,
    kinds.has('ice') ? 'Buz örtüsü: çok soğuk, yoğun hava' : null,
  ].filter(Boolean);
  return { continent, place, features, tempC, weather, lines };
}

// Site weather for a flight: the climate, with the winds placed over the pad (a
// placements.js windToWeather mapping, or null) in place of its surface wind.
export function siteWeather(climate, placed) {
  if (!placed) return { ...climate, placed: false };
  const { surface_wind_mps, wind_from_deg, shear_exponent, boundary_layer_m, shear_layers, gust_sigma_mps } = placed;
  const weather = { ...climate.weather, surface_wind_mps, wind_from_deg, shear_exponent, boundary_layer_m, shear_layers,
    gust_sigma_mps: Math.max(gust_sigma_mps, climate.weather.gust_sigma_mps), label: 'Konuma göre + sahnedeki rüzgâr' };
  const tr = (v) => v.toLocaleString('tr-TR', { maximumFractionDigits: 0 });
  const lines = climate.lines.map((l) => (l.startsWith('Rüzgâr ')
    ? `Rüzgâr (senin) ${tr(surface_wind_mps)} m/s, ${compassPoint(wind_from_deg)}'den (${tr(wind_from_deg)}°)` : l));
  return { ...climate, weather, lines, placed: true };
}
