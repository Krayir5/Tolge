// Post-flight damage estimate for the wreck drawn in the scene and the "Hasar raporu" card.
// Visual only: it reads what the physics engine already reported — the touchdown entry
// (physics/ground.py: speed, outcome landing | hard landing | crash, impact_energy_kJ), the
// flight's impacts and detachments and whether fuel was left at touchdown — and spreads it over the design's
// components by distance from the end that hit the ground. It computes no physics.
//
// Pure functions, no DOM / GL: node tests import them.

export const DAMAGE_STATES = [
  [0.08, 'Sağlam', 'ok'],
  [0.35, 'Hafif hasarlı', 'warn'],
  [0.7, 'Ağır hasarlı', 'bad'],
  [Infinity, 'Parçalandı', 'bad'],
];
export const stateOf = (level) => DAMAGE_STATES.find(([max]) => level < max);

const clamp01 = (v) => Math.min(Math.max(v, 0), 1);
// Deterministic 0..1 noise from a few numbers (same wreck every time for the same flight).
export function hash(...v) {
  let h = 2166136261;
  for (const x of v) {
    h ^= Math.round(x * 1000) | 0;
    h = Math.imul(h, 16777619);
    h ^= h >>> 13;
  }
  return ((h >>> 0) % 10007) / 10007;
}

// How hard the whole vehicle hit, 0..1, from the touchdown speed and the engine's verdict.
export function severity(outcome, speed) {
  if (outcome === 'crash') return Math.min(0.97, 0.66 + 0.31 * clamp01(Math.log10(Math.max(speed, 15) / 15)));
  if (outcome === 'hard landing') return 0.3 + 0.3 * clamp01((speed - 9) / 6);
  return 0.25 * clamp01((speed - 3) / 6);
}

const CONTACT = { tail: 'kuyruk', nose: 'burun', side: 'yan' };

// args: { design, analysis, events, nose (unit ENU nose at contact), fuelLeft, finParts }
// fuelLeft: propellant still on board at touchdown (fuelLeftIn(frame)): a crash then burns.
// finParts: physics part names that are fins (flightPanel's partAngles keys).
// Returns null when the flight did not end on the ground (stopped in the air).
export function assessDamage({ design, analysis, events, nose = [0, 0, 1], fuelLeft = false, finParts = [] }) {
  const td = events.find((e) => e.kind === 'proximity' && e.event === 'touchdown');
  if (!td || !analysis || !analysis.ok) return null;
  const outcome = td.outcome || 'landing', speed = td.speed || 0;
  const s = severity(outcome, speed), crash = outcome === 'crash';
  const u = nose[2];
  const contact = u > 0.4 ? 'tail' : u < -0.4 ? 'nose' : 'side';
  const L = analysis.totals.length;
  const finSet = new Set(finParts);

  const parts = design.components.map((c, i) => {
    const p = analysis.layout[i];
    const xc = c.type === 'fins' ? p.xBase + c.root / 2 : (p.xBase + p.xTop) / 2;
    const d = contact === 'tail' ? xc / L : contact === 'nose' ? 1 - xc / L : 0.5;
    let level = contact === 'side' ? s * (0.75 + 0.25 * hash(i, speed)) : s * (1 - (crash ? 0.45 : 0.8) * d);
    if (c.type === 'fins' && contact !== 'nose') level += 0.2 * s + 0.1; // they stick out: first to bend
    if (c.type === 'engine' && contact === 'tail') level += 0.15 * s;
    const cause = level > 0.08 ? (crash ? 'Yere çarpma' : 'İniş') : '';
    return { i, name: c.name, type: c.type, level: clamp01(level), cause, fire: false };
  });

  // In-flight damage the engine reported (ui/server.py event_summary).
  const coreIndex = Math.max(0, design.components.findIndex((c) => c.type !== 'fins'));
  const finIndex = design.components.findIndex((c) => c.type === 'fins');
  const partOf = (name) => (finSet.has(name) && finIndex >= 0 ? finIndex : coreIndex);
  let lostInFlight = 0;
  for (const e of events) {
    if (e.kind === 'impact') {
      const q = parts[partOf(e.part)];
      q.level = clamp01(Math.max(q.level, e.fractured ? 0.6 : q.level + 0.2));
      q.cause = /bird/.test(e.label || '') ? 'Kuş çarpması' : 'Enkaz çarpması';
    } else if (e.kind === 'detach' || e.kind === 'aero_overload') {
      const q = parts[partOf(e.part)];
      lostInFlight++;
      q.level = 1;
      q.cause = e.kind === 'aero_overload' ? 'Uçuşta aşırı yükle koptu' : 'Uçuşta koptu';
    }
  }

  // Fire: a crash with propellant still on board.
  const fire = crash && fuelLeft;
  if (fire) {
    for (const q of parts) {
      if (q.type !== 'tank' && q.type !== 'engine') continue;
      q.fire = true;
      q.level = clamp01(Math.max(q.level, 0.75));
      q.cause = 'Yakıt yangını';
    }
  }

  for (const q of parts) {
    const [, state, tone] = stateOf(q.level);
    Object.assign(q, { state, tone });
  }
  const worst = Math.max(...parts.map((q) => q.level));
  let verdict, tone;
  if (crash) [verdict, tone] = [fire ? 'Kaza: araç yere çakıldı ve yandı' : 'Kaza: araç yere çakıldı', 'bad'];
  else if (outcome === 'hard landing') [verdict, tone] = ['Sert iniş: araç hasar gördü', 'warn'];
  else if (worst < 0.35) [verdict, tone] = ['Güvenli iniş', 'ok'];
  else [verdict, tone] = ['İniş: bazı parçalar hasarlı', 'warn'];
  if (lostInFlight && tone === 'ok') tone = 'warn';
  return {
    outcome, verdict, tone, speed, energyKJ: td.impact_energy_kJ || 0, t: td.t || 0,
    contact, contactName: CONTACT[contact], severity: s, fire, lostInFlight, worst, parts,
  };
}

// Propellant left in a telemetry frame (ui/server.py): tanks more than 2% full for designs with a
// propulsion model, otherwise (lumped propellant) the motor still burning.
export function fuelLeftIn(f) {
  if (!f) return false;
  const tanks = f.propulsion && f.propulsion.tanks;
  if (tanks) return Object.values(tanks).some((t) => t.role !== 'rcs' && t.fill > 0.02);
  return f.thrust_kn > 0;
}

// Green -> yellow -> red for a damage level (the report's side view and bars), as [r, g, b] 0..255.
export function damageColor(level) {
  const t = clamp01(level);
  const a = t < 0.5 ? [0.3, 0.78, 0.4] : [0.95, 0.75, 0.2], b = t < 0.5 ? [0.95, 0.75, 0.2] : [0.9, 0.22, 0.18];
  const k = t < 0.5 ? t * 2 : (t - 0.5) * 2;
  return a.map((v, j) => Math.round((v + (b[j] - v) * k) * 255));
}
