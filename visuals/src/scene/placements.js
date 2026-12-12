// Things on Earth listed in "Yerleştir": vehicles and environment components such as wind.
// Vehicles are not placed by hand: they always stand on the main base's pad (main.js
// pinToBase, scene/mainBase.js); only components such as wind go where the user clicks. Plain data plus helpers; main.js turns each entry into a scene node and the
// editor (ui/placePanel.js) is generated from the field specs below.
//
// Entry: { id, type, dir: [x,y,z] unit vector in Earth's body frame, heightM: ground height
//          there [m], ...one value per field of its type, vehicle?: 'current' | preset key }
//
// To add a component type: add an entry to placementTypes (label + fields). It shows up in the
// "Ekle" list, gets an editor, is saved, and appears as a marker on the ground. Give it a
// drawing in render/renderer.js (see _drawWinds) if it needs more than a label.

import { DEG, cross, dot, normalize, sub } from '../core/math.js';

export const PLACEMENTS_KEY = 'mergen.placements.v1';

// Field: { key, label, unit, min, max, step, value (default), hint? }
export const placementTypes = {
  vehicle: {
    label: 'Araç',
    fields: [
      { key: 'headingDeg', label: 'Yön', unit: '°', min: 0, max: 359, step: 1, value: 0, hint: 'kuzeyden saat yönünde; eğim bu yöne yatar' },
      { key: 'tiltDeg', label: 'Eğim', unit: '°', min: 0, max: 90, step: 1, value: 0, hint: 'dikeyden' },
    ],
  },
  wind: {
    label: 'Rüzgâr',
    fields: [
      { key: 'fromDeg', label: 'Yön (estiği yer)', unit: '°', min: 0, max: 359, step: 1, value: 270, hint: '0 kuzeyden, 90 doğudan eser' },
      { key: 'speedMs', label: 'Hız', unit: 'm/s', min: 0, max: 60, step: 0.5, value: 8 },
      { key: 'elevationDeg', label: 'Dikey açı', unit: '°', min: -45, max: 45, step: 1, value: 0, hint: '+ yukarı, − aşağı eser' },
      { key: 'gustMs', label: 'Hamle', unit: 'm/s', min: 0, max: 30, step: 0.5, value: 3, hint: 'hızın üstüne gelen ani artış' },
      { key: 'radiusM', label: 'Etki yarıçapı', unit: 'm', min: 20, max: 5000, step: 10, value: 400 },
      { key: 'topM', label: 'Etki yüksekliği', unit: 'm', min: 10, max: 3000, step: 10, value: 300 },
    ],
  },
};

const clampField = (f, v) => {
  const n = Number(v);
  return Number.isFinite(n) ? Math.min(Math.max(n, f.min), f.max) : f.value;
};

// at: { dir, heightM } from a terrain pick. extra: e.g. { vehicle: 'current' }.
export function newPlacement(type, at, extra = {}) {
  const spec = placementTypes[type];
  if (!spec) throw new Error(`unknown placement type "${type}"`);
  const p = { id: `${type}-${Date.now().toString(36)}${Math.random().toString(36).slice(2, 6)}`, type, dir: normalize(at.dir), heightM: at.heightM || 0, ...extra };
  for (const f of spec.fields) p[f.key] = f.value;
  return p;
}

// Set one field, clamped to its range (bad input falls back to the default).
export function setField(p, key, value) {
  const f = placementTypes[p.type].fields.find((x) => x.key === key);
  if (f) p[key] = clampField(f, value);
}

// Saved list -> valid entries only (unknown types, broken positions dropped; fields clamped).
export function sanitizePlacements(list) {
  if (!Array.isArray(list)) return [];
  return list.filter((p) => p && placementTypes[p.type] && Array.isArray(p.dir) && p.dir.length === 3 && p.dir.every(Number.isFinite) && typeof p.id === 'string')
    .map((p) => {
      const out = { ...p, dir: normalize(p.dir), heightM: Number.isFinite(p.heightM) ? p.heightM : 0 };
      for (const f of placementTypes[p.type].fields) out[f.key] = clampField(f, p[f.key]);
      return out;
    });
}

// Wind velocity in the local east/north/up frame [m/s]. fromDeg is where it blows FROM,
// clockwise from north (weather convention: 270 = westerly, blowing toward the east).
export function windVectorENU(w) {
  const to = (w.fromDeg + 180) * DEG, el = w.elevationDeg * DEG;
  const h = w.speedMs * Math.cos(el);
  return [h * Math.sin(to), h * Math.cos(to), w.speedMs * Math.sin(el)];
}

// Wind drawn with the mouse: pressed on the ground at `center`, dragged to the ground point
// `target` (unit directions, Earth body frame), `px` screen pixels long. The wind blows toward
// the drag; 8 px per m/s, up to the field's 60 m/s. -> { fromDeg, speedMs }
export const WIND_PX_PER_MS = 8;
export function windFromDrag(center, target, px) {
  const c = normalize(center);
  let east = cross([0, 1, 0], c);
  east = Math.hypot(...east) < 1e-9 ? [1, 0, 0] : normalize(east); // at a pole: any east
  const north = cross(c, east), d = sub(normalize(target), c);
  const toward = Math.atan2(dot(d, east), dot(d, north)) / DEG;
  return {
    fromDeg: Math.round((((toward + 180) % 360) + 360) % 360) % 360,
    speedMs: Math.min(Math.round((px / WIND_PX_PER_MS) * 2) / 2, 60),
  };
}

const smooth = (a, b, x) => {
  const t = Math.min(Math.max((x - a) / (b - a), 0), 1);
  return t * t * (3 - 2 * t);
};

// Wind at a point: sum of every wind component covering it, east/north/up [m/s]. dir: unit
// vector (body frame), aglM: height above the ground, R: planet radius [m]. Each component fades
// out over the outer 20 % of its radius and height. Meant for the simulation once it is
// connected (window.mergenVisuals.windAt); the visuals do not move anything with it.
export function windAt(list, dir, aglM, R) {
  const d = normalize(dir), sum = [0, 0, 0];
  for (const w of list) {
    if (w.type !== 'wind') continue;
    const distM = Math.acos(Math.min(1, dot(d, w.dir))) * R;
    const f = (1 - smooth(0.8 * w.radiusM, w.radiusM, distM)) * (1 - smooth(0.8 * w.topM, w.topM, aglM));
    if (f <= 0) continue;
    const v = windVectorENU(w);
    for (let i = 0; i < 3; i++) sum[i] += v[i] * f;
  }
  return sum;
}

// Placed winds over a launch pad as a physics weather mapping (physics/environment.py Weather,
// sent inline as a run's "weather"). Same convention (from-direction, clockwise from north).
// Speed is constant up to the zone top and fades out over its top 20 % through a shear layer,
// as windAt does; gusts become turbulence σ ≈ peak / 2. The engine's wind is horizontal and the
// same all around the pad, so the vertical angle and the zone's edge are dropped.
// null: no wind over the pad.
export function windToWeather(list, dir, R) {
  const d = normalize(dir);
  const over = list.filter((w) => w.type === 'wind' && Math.acos(Math.min(1, dot(d, w.dir))) * R < w.radiusM);
  const [e, n] = windAt(list, d, 10, R), speed = Math.min(Math.hypot(e, n), 80); // engine limit 80 m/s
  if (!over.length || speed < 0.05) return null;
  const from = ((Math.atan2(-e, -n) / DEG) % 360 + 360) % 360;
  const top = Math.max(...over.map((w) => w.topM)), gust = Math.max(...over.map((w) => w.gustMs || 0));
  return {
    label: 'Sahnedeki rüzgâr', surface_wind_mps: speed, wind_from_deg: from, shear_exponent: 0, boundary_layer_m: 10,
    gust_sigma_mps: gust / 2,
    shear_layers: [{ alt_m: 0.9 * top, thickness_m: 0.2 * top, delta_mps: -speed, from_deg: from }],
  };
}
