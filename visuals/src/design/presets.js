// Starting designs. Components are listed from the nose (top) to the tail (bottom).
// Units: lengths/diameters [m], wall/thickness [mm], mass [kg], thrust [kN], Isp [s],
// fill [%], pressureBar [bar]. `stage` 1 is the bottom stage (burns first).
// Payload: carried mass (no material), counted in mass/CM but not in the raw-material breakdown.
// `overlap` [m]: the component extends upward over the one above it (e.g. an interstage that
// encloses the upper-stage engine). Fins attach at the base of the nearest tank/body above them.

export const presets = {
  'iki-kademe': {
    name: 'Mergen-1',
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
  'sonda-roketi': {
    name: 'Mergen-S',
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
