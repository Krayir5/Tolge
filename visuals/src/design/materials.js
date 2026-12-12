// Raw material and propellant library for the design analysis.
//
// Values are typical handbook figures for quick sizing, not certified design data:
//   density    [kg/m^3]
//   yield      [MPa] tensile yield (for composites: a typical design tensile strength)
//   pricePerKg [USD/kg] rough raw-stock price, ONLY a placeholder for relative cost comparison
// Edit or extend freely; ids are referenced by the rocket design.

export const materials = {
  al2219: { name: 'Alüminyum 2219-T87', density: 2840, yield: 393, pricePerKg: 8, color: [0.78, 0.79, 0.8] },
  al2195: { name: 'Al-Li 2195', density: 2710, yield: 560, pricePerKg: 25, color: [0.82, 0.82, 0.84] },
  ti64: { name: 'Titanyum Ti-6Al-4V', density: 4430, yield: 880, pricePerKg: 35, color: [0.6, 0.6, 0.63] },
  ss304l: { name: 'Paslanmaz çelik 304L', density: 7900, yield: 210, pricePerKg: 4, color: [0.86, 0.87, 0.9] },
  cfrp: { name: 'Karbon fiber (CFRP)', density: 1600, yield: 600, pricePerKg: 60, color: [0.16, 0.16, 0.18] },
  gfrp: { name: 'Cam elyaf (GFRP)', density: 1850, yield: 250, pricePerKg: 10, color: [0.9, 0.9, 0.86] },
  inconel718: { name: 'Inconel 718', density: 8190, yield: 1030, pricePerKg: 50, color: [0.45, 0.42, 0.4] },
};

// Bulk density of the propellant load at a typical mixture ratio (both tanks lumped together).
export const propellants = {
  'lox-rp1': { name: 'LOX / RP-1', density: 1030, ispHint: 300 },
  'lox-ch4': { name: 'LOX / Metan', density: 830, ispHint: 330 },
  'lox-lh2': { name: 'LOX / LH2', density: 360, ispHint: 430 },
  'n2o4-udmh': { name: 'N2O4 / UDMH', density: 1180, ispHint: 310 },
  apcp: { name: 'Katı (APCP)', density: 1770, ispHint: 260 },
};

export const componentTypes = {
  nose: 'Burun konisi',
  tank: 'Tank / gövde',
  body: 'Gövde / ara kademe',
  payload: 'Faydalı yük',
  engine: 'Motor',
  fins: 'Kanatçıklar',
  recovery: 'Paraşüt bölmesi',
};
