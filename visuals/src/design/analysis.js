// Static design analysis of a rocket: geometry (dimension analysis), raw material breakdown,
// mass properties (mass, centre of mass, inertia) and first-order performance estimates.
// Pure functions, no DOM, no physics engine: the simulation itself stays in physics/.
//
// Body frame matches physics/: +x along the vehicle axis toward the nose, origin at the base
// (bottom of the lowest component). Thin-wall approximations throughout; the numbers are for
// sizing and comparison, not certification.

import { materials as defaultMaterials, propellants as defaultPropellants } from './materials.js';

export const G0 = 9.80665;
const PI = Math.PI;

const tr = (v, d) => v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d });
const CANOPY_PRICE_PER_KG = 40;     // ripstop nylon canopy, lines and shock cord [$/kg]
const HOSTS = new Set(['tank', 'body', 'recovery']);    // tube sections fins can mount on
const positive = (v) => typeof v === 'number' && Number.isFinite(v) && v > 0;

// Checks inputs; returns a list of human-readable errors (empty = valid).
export function validateDesign(design, lib = {}) {
  const mats = lib.materials || defaultMaterials, props = lib.propellants || defaultPropellants;
  const errors = [];
  if (!design.components || design.components.length === 0) errors.push('Tasarımda bileşen yok.');
  (design.components || []).forEach((c, i) => {
    const tag = `${i + 1}. ${c.name || c.type}`;
    const need = (key, label) => { if (!positive(c[key])) errors.push(`${tag}: ${label} pozitif olmalı.`); };
    if (c.type !== 'payload' && !mats[c.material]) errors.push(`${tag}: bilinmeyen malzeme "${c.material}".`);
    if (!Number.isInteger(c.stage) || c.stage < 1) errors.push(`${tag}: kademe 1 veya daha büyük tam sayı olmalı.`);
    if (c.type === 'fins') {
      need('count', 'adet'); need('root', 'kök veter'); need('span', 'açıklık'); need('thickness', 'kalınlık');
      if (!(c.tip >= 0)) errors.push(`${tag}: uç veter 0 veya daha büyük olmalı.`);
      return;
    }
    need('length', 'uzunluk'); need('diameter', 'çap');
    if (c.type === 'recovery') {
      need('chuteDiameter', 'paraşüt çapı'); need('cd', 'sürükleme katsayısı');
      for (const [k, label] of [['chuteMass', 'paraşüt kütlesi'], ['deployAltM', 'açılma irtifası'], ['inflationS', 'şişme süresi']]) {
        if (c[k] !== undefined && !(c[k] >= 0)) errors.push(`${tag}: ${label} 0 veya daha büyük olmalı.`);
      }
      if (c.maxQkPa !== undefined && !positive(c.maxQkPa)) errors.push(`${tag}: açılma q sınırı pozitif olmalı.`);
    }
    if (c.type === 'engine') {
      need('mass', 'kütle'); need('thrust', 'itki'); need('isp', 'Isp');
    } else if (c.type === 'payload') {
      need('mass', 'kütle');
    } else {
      need('wall', 'et kalınlığı');
      if (positive(c.wall) && positive(c.diameter) && c.wall / 1000 >= c.diameter / 2) errors.push(`${tag}: et kalınlığı yarıçaptan büyük.`);
    }
    if (c.type === 'tank') {
      if (!props[c.propellant]) errors.push(`${tag}: bilinmeyen yakıt "${c.propellant}".`);
      if (!(c.fill >= 0 && c.fill <= 100)) errors.push(`${tag}: doluluk 0–100 % olmalı.`);
      if (!(c.pressureBar >= 0)) errors.push(`${tag}: basınç 0 veya daha büyük olmalı.`);
    }
    if (c.overlap !== undefined && !(c.overlap >= 0 && c.overlap < c.length)) errors.push(`${tag}: bindirme 0 ile uzunluk arasında olmalı.`);
  });
  return errors;
}

// Stack the components bottom-up and return { xBase, xTop } per component index.
export function layoutStack(components) {
  const pos = new Array(components.length);
  let x = 0;
  for (let i = components.length - 1; i >= 0; i--) {
    const c = components[i];
    if (c.type === 'fins') continue;
    pos[i] = { xBase: x, xTop: x + c.length };
    x = pos[i].xTop - (c.overlap || 0);
  }
  // Fins sit at the base of the nearest tank/body (or recovery bay) listed above them.
  components.forEach((c, i) => {
    if (c.type !== 'fins') return;
    let host = -1;
    for (let j = i - 1; j >= 0; j--) if (HOSTS.has(components[j].type)) { host = j; break; }
    if (host < 0) for (let j = i + 1; j < components.length; j++) if (HOSTS.has(components[j].type)) { host = j; break; }
    const hp = host >= 0 ? pos[host] : { xBase: 0 };
    pos[i] = { xBase: hp.xBase, xTop: hp.xBase, host, hostRadius: host >= 0 ? components[host].diameter / 2 : 0 };
  });
  return pos;
}

// Geometry and mass of one component. Inertia: ax = about the vehicle axis, tr = transverse,
// both about the component's own centre of mass.
function analyzeComponent(c, p, mats, props) {
  const mat = mats[c.material] || { density: 1, pricePerKg: 0 };
  const out = {
    name: c.name, type: c.type, stage: c.stage, material: c.material,
    xBase: p.xBase, xTop: p.xTop, length: c.type === 'fins' ? 0 : c.length, diameter: c.diameter || 0,
    structMass: 0, materialVolume: 0, wettedArea: 0, internalVolume: 0, cmX: p.xBase, ax: 0, tr: 0,
    prop: null, hoop: null,
  };
  const r = (c.diameter || 0) / 2, t = (c.wall || 0) / 1000, L = c.length || 0;
  if (c.type === 'nose') {
    const area = PI * r * Math.hypot(r, L); // cone lateral area
    out.materialVolume = area * t;
    out.structMass = out.materialVolume * mat.density;
    out.cmX = p.xBase + L / 3; // thin conical shell: centroid at 1/3 height from the base
    out.ax = (out.structMass * r * r) / 2;
    out.tr = out.structMass * (r * r / 4 + (L * L) / 18);
    out.wettedArea = area;
    out.internalVolume = (PI * (r - t) ** 2 * L) / 3;
  } else if (c.type === 'tank' || c.type === 'body' || c.type === 'recovery') {
    const shell = PI * c.diameter * L, ends = c.type === 'tank' ? 2 * PI * r * r : 0;
    out.materialVolume = (shell + ends) * t;
    out.structMass = out.materialVolume * mat.density;
    out.cmX = p.xBase + L / 2;
    out.ax = out.structMass * r * r;
    out.tr = out.structMass * (r * r / 2 + (L * L) / 12);
    out.wettedArea = shell;
    const ri = r - t;
    out.internalVolume = PI * ri * ri * L;
    if (c.type === 'tank') {
      const f = c.fill / 100, h = L * f; // settled propellant fills the bottom of the tank
      const mp = out.internalVolume * f * props[c.propellant].density;
      if (mp > 0) {
        out.prop = {
          mass: mp, cmX: p.xBase + h / 2,
          ax: (mp * ri * ri) / 2, tr: mp * (ri * ri / 4 + (h * h) / 12),
        };
      }
      // Thin-wall hoop stress sigma = p r / t, safety factor against yield.
      const sigma = (c.pressureBar * 1e5 * r) / t / 1e6;
      out.hoop = { stressMPa: sigma, safety: sigma > 0 ? mat.yield / sigma : Infinity };
    }
  } else if (c.type === 'engine') {
    out.structMass = c.mass;
    out.materialVolume = c.mass / mat.density;
    out.cmX = p.xBase + 0.6 * L; // chamber/turbomachinery sit above the nozzle
    const re = 0.6 * r;
    out.ax = 0.5 * c.mass * re * re;
    out.tr = (c.mass * (3 * re * re + L * L)) / 12;
  } else if (c.type === 'payload') {
    // Payload is carried mass, not vehicle raw material: excluded from the material breakdown.
    out.payloadMass = c.mass;
    out.cmX = p.xBase + L / 2;
    out.ax = 0.5 * c.mass * r * r;
    out.tr = (c.mass * (3 * r * r + L * L)) / 12;
  } else if (c.type === 'fins') {
    const tip = c.tip || 0, areaOne = ((c.root + tip) / 2) * c.span;
    out.materialVolume = c.count * areaOne * (c.thickness / 1000);
    out.structMass = out.materialVolume * mat.density;
    out.wettedArea = 2 * c.count * areaOne;
    const rc = p.hostRadius + (c.span * (c.root + 2 * tip)) / (3 * (c.root + tip || 1)); // trapezoid centroid
    out.cmX = p.xBase + 0.45 * c.root;
    out.ax = out.structMass * rc * rc;
    out.tr = (out.structMass * rc * rc) / 2 + (out.structMass * c.root * c.root) / 12;
    out.finCentroidRadius = rc;
  }
  out.cost = out.structMass * mat.pricePerKg;
  if (c.type === 'recovery') {                // the folded canopy and shock cord sit mid-bay
    const mc = c.chuteMass > 0 ? c.chuteMass : 0;
    out.structMass += mc;
    out.tr += mc * (L * L) / 12;
    out.cost += mc * CANOPY_PRICE_PER_KG;
    out.chute = { cdArea: (c.cd || 0) * PI * (c.chuteDiameter / 2) ** 2, mass: mc };
  }
  return out;
}

export function analyzeDesign(design, lib = {}) {
  const mats = lib.materials || defaultMaterials, props = lib.propellants || defaultPropellants;
  const errors = validateDesign(design, { materials: mats, propellants: props });
  if (errors.length) return { ok: false, errors };
  const comps = design.components;
  const pos = layoutStack(comps);
  const parts = comps.map((c, i) => analyzeComponent(c, pos[i], mats, props));

  // Mass properties: every structure and propellant load as a point set on the axis.
  const masses = [];
  for (const p of parts) {
    masses.push({ m: p.structMass + (p.payloadMass || 0), x: p.cmX, ax: p.ax, tr: p.tr });
    if (p.prop) masses.push({ m: p.prop.mass, x: p.prop.cmX, ax: p.prop.ax, tr: p.prop.tr });
  }
  const total = masses.reduce((s, q) => s + q.m, 0);
  const cmX = masses.reduce((s, q) => s + q.m * q.x, 0) / total;
  const Ixx = masses.reduce((s, q) => s + q.ax, 0);
  const Iyy = masses.reduce((s, q) => s + q.tr + q.m * (q.x - cmX) ** 2, 0); // parallel axis theorem

  const dryMass = parts.reduce((s, p) => s + p.structMass, 0); // vehicle structure only
  const payloadMass = parts.reduce((s, p) => s + (p.payloadMass || 0), 0);
  const propMass = parts.reduce((s, p) => s + (p.prop ? p.prop.mass : 0), 0);
  const length = Math.max(...parts.map((p) => p.xTop));
  const bodyParts = parts.filter((p) => p.type !== 'fins');
  const maxDiameter = Math.max(...bodyParts.map((p) => p.diameter));
  const finSpan = Math.max(0, ...comps.map((c, i) => (c.type === 'fins' ? 2 * (pos[i].hostRadius + c.span) : 0)));

  // Raw material breakdown.
  const byMat = new Map();
  for (const p of parts) {
    if (p.type === 'payload') continue;
    const e = byMat.get(p.material) || { id: p.material, name: mats[p.material].name, mass: 0, volume: 0, cost: 0 };
    e.mass += p.structMass;
    e.volume += p.materialVolume;
    e.cost += p.cost;
    byMat.set(p.material, e);
  }
  const materialsOut = [...byMat.values()].map((e) => ({ ...e, share: e.mass / dryMass })).sort((a, b) => b.mass - a.mass);
  const byProp = new Map();
  comps.forEach((c, i) => {
    if (!parts[i].prop) return;
    const e = byProp.get(c.propellant) || { id: c.propellant, name: props[c.propellant].name, mass: 0, volume: 0 };
    e.mass += parts[i].prop.mass;
    e.volume += parts[i].prop.mass / props[c.propellant].density;
    byProp.set(c.propellant, e);
  });

  // Staging: stage k carries every component with stage >= k and burns its own propellant.
  const stageIds = [...new Set(comps.map((c) => c.stage))].sort((a, b) => a - b);
  const stages = stageIds.map((k) => {
    const idx = comps.map((c, i) => i).filter((i) => comps[i].stage >= k);
    const m0 = idx.reduce((s, i) => s + parts[i].structMass + (parts[i].payloadMass || 0) + (parts[i].prop ? parts[i].prop.mass : 0), 0);
    const prop = idx.filter((i) => comps[i].stage === k).reduce((s, i) => s + (parts[i].prop ? parts[i].prop.mass : 0), 0);
    const engines = comps.filter((c) => c.type === 'engine' && c.stage === k);
    const thrust = engines.reduce((s, e) => s + e.thrust * 1000, 0);
    const isp = thrust > 0 ? thrust / engines.reduce((s, e) => s + (e.thrust * 1000) / e.isp, 0) : 0;
    const mf = m0 - prop;
    const mdot = isp > 0 ? thrust / (isp * G0) : 0;
    return {
      stage: k, m0, mf, prop, thrust, isp,
      burnTime: mdot > 0 ? prop / mdot : 0,
      dv: isp > 0 && mf > 0 ? isp * G0 * Math.log(m0 / mf) : 0,
      tw: thrust / (m0 * G0),
    };
  });

  const totals = {
    length, maxDiameter, finSpan, fineness: length / maxDiameter,
    wettedArea: parts.reduce((s, p) => s + p.wettedArea, 0),
    tankVolume: parts.filter((p) => p.type === 'tank').reduce((s, p) => s + p.internalVolume, 0),
    dryMass, payloadMass, propMass, totalMass: total,
    structuralFraction: dryMass / total, payloadFraction: payloadMass / total, massRatio: total / (total - propMass),
    cmX, cmFromNose: length - cmX, Ixx, Iyy,
    rawCost: materialsOut.reduce((s, e) => s + e.cost, 0),
    dvTotal: stages.reduce((s, st) => s + st.dv, 0),
  };

  const warnings = [];
  if (totals.fineness > 25) warnings.push(`İncelik oranı ${tr(totals.fineness, 1)}: çok ince, eğilme/burkulma riski.`);
  if (totals.fineness < 6) warnings.push(`İncelik oranı ${tr(totals.fineness, 1)}: kısa ve kalın, sürükleme yüksek.`);
  if (stages[0] && stages[0].tw < 1.2) warnings.push(`Kalkış itki/ağırlık oranı ${tr(stages[0].tw, 2)}: en az ~1,2 önerilir.`);
  for (const p of parts) {
    if (p.hoop && p.hoop.safety < 1.5) warnings.push(`${p.name}: çember gerilmesi ${tr(p.hoop.stressMPa, 0)} MPa, güvenlik katsayısı ${tr(p.hoop.safety, 2)} (< 1,5).`);
  }
  for (const st of stages) if (st.thrust === 0) warnings.push(`${st.stage}. kademede motor yok.`);

  return {
    ok: true, errors: [], layout: pos, components: parts, totals, materials: materialsOut,
    propellants: [...byProp.values()], stages, warnings,
    physics: toPhysicsParts(comps, parts, pos),
  };
}

// Export in the shape of physics/mass_properties.Part and physics/vehicle.Engine so the
// simulation can be fed later: masses [kg], cm [m] in the body frame (origin at the base),
// inertia [kg m^2] about each part's own CM, thrust [N].
export function toPhysicsParts(comps, parts, pos) {
  const out = { frame: 'body: +x toward the nose, origin at the base', parts: [], engines: [] };
  const diag = (a, b) => [[a, 0, 0], [0, b, 0], [0, 0, b]];
  comps.forEach((c, i) => {
    const p = parts[i];
    if (c.type === 'fins') {
      const mOne = p.structMass / c.count;
      for (let k = 0; k < c.count; k++) {
        const ang = (2 * PI * k) / c.count, rc = p.finCentroidRadius;
        const lx = c.root, ly = c.span, lz = c.thickness / 1000;
        out.parts.push({
          name: `${c.name} ${k + 1}`, mass: mOne, cm: [p.cmX, rc * Math.cos(ang), rc * Math.sin(ang)],
          // box inertia in the fin's own axes (chord, span, thickness); fine for first sizing
          inertia_cm: [[mOne * (ly * ly + lz * lz) / 12, 0, 0], [0, mOne * (lx * lx + lz * lz) / 12, 0], [0, 0, mOne * (lx * lx + ly * ly) / 12]],
          propellant: false,
        });
      }
      return;
    }
    out.parts.push({ name: c.name, mass: p.structMass + (p.payloadMass || 0), cm: [p.cmX, 0, 0], inertia_cm: diag(p.ax, p.tr), propellant: false });
    if (p.prop) out.parts.push({ name: `${c.name} yakıtı`, mass: p.prop.mass, cm: [p.prop.cmX, 0, 0], inertia_cm: diag(p.prop.ax, p.prop.tr), propellant: true });
    if (c.type === 'engine') {
      out.engines.push({ name: c.name, stage: c.stage, thrust: c.thrust * 1000, isp: c.isp, nozzle: [pos[i].xBase, 0, 0], direction: [1, 0, 0] });
    }
  });
  return out;
}
