// Editable fields and new-part defaults per component type, shared by the "Üretim" workshop
// (ui/workshop.js inspector) and the tests. [key, label, unit, kind] (kind: num | int | material | propellant)

export const FIELDS = {
  nose: [['length', 'Uzunluk', 'm'], ['diameter', 'Taban çapı', 'm'], ['wall', 'Et kalınlığı', 'mm'], ['material', 'Malzeme', '', 'material']],
  payload: [['length', 'Uzunluk', 'm'], ['diameter', 'Çap', 'm'], ['mass', 'Kütle', 'kg'], ['overlap', 'Bindirme', 'm']],
  tank: [['length', 'Uzunluk', 'm'], ['diameter', 'Çap', 'm'], ['wall', 'Et kalınlığı', 'mm'], ['material', 'Malzeme', '', 'material'],
    ['propellant', 'Yakıt', '', 'propellant'], ['fill', 'Doluluk', '%'], ['pressureBar', 'Tank basıncı', 'bar']],
  body: [['length', 'Uzunluk', 'm'], ['diameter', 'Çap', 'm'], ['wall', 'Et kalınlığı', 'mm'], ['material', 'Malzeme', '', 'material'], ['overlap', 'Bindirme', 'm']],
  engine: [['length', 'Uzunluk', 'm'], ['diameter', 'Lüle çıkış çapı', 'm'], ['mass', 'Kütle', 'kg'], ['material', 'Malzeme', '', 'material'],
    ['thrust', 'İtki', 'kN'], ['isp', 'Isp', 's']],
  // a body tube holding a parachute: deployAltM 0 = at apogee (the avionics), else on the way down
  recovery: [['length', 'Uzunluk', 'm'], ['diameter', 'Çap', 'm'], ['wall', 'Et kalınlığı', 'mm'], ['material', 'Malzeme', '', 'material'],
    ['chuteDiameter', 'Paraşüt çapı', 'm'], ['cd', 'Sürükleme katsayısı', 'C_D'], ['chuteMass', 'Paraşüt kütlesi', 'kg'],
    ['deployAltM', 'Açılma irtifası (0: tepe noktası)', 'm'], ['maxQkPa', 'Açılma q sınırı', 'kPa'], ['inflationS', 'Şişme süresi', 's']],
  fins: [['count', 'Adet', '', 'int'], ['root', 'Kök veter', 'm'], ['tip', 'Uç veter', 'm'], ['span', 'Açıklık', 'm'],
    ['thickness', 'Kalınlık', 'mm'], ['material', 'Malzeme', '', 'material']],
};

export const DEFAULTS = {
  nose: { length: 2, diameter: 1.2, wall: 3, material: 'cfrp' },
  payload: { length: 1, diameter: 1.2, mass: 100 },
  tank: { length: 5, diameter: 1.2, wall: 4, material: 'al2219', propellant: 'lox-rp1', fill: 95, pressureBar: 3 },
  body: { length: 1, diameter: 1.2, wall: 3, material: 'cfrp' },
  engine: { length: 1.2, diameter: 0.9, mass: 150, material: 'inconel718', thrust: 100, isp: 300 },
  fins: { count: 4, root: 1, tip: 0.4, span: 0.6, thickness: 10, material: 'al2219' },
  recovery: { length: 0.3, diameter: 0.1, wall: 1.5, material: 'gfrp', chuteDiameter: 1.2, cd: 1.5, chuteMass: 0.15,
    deployAltM: 0, maxQkPa: 1, inflationS: 1 },
};

