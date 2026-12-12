// Live component damage for the vehicle schematic HUD (ui/stressHud.js): each component of the
// flown design (nose, bodies, tanks, engines, fins, payload / crew module) gets a stress level,
// its load as a fraction of what breaks it (1 = failure), from what the physics engine streams:
//
//   frame.stress (visuals/server.py FlightRun._stress, physics/structure.py load_fractions):
//     fins          aero normal load / joint strength, per fin (the model that tears fins off)
//     nose_bending  root bending moment / allowable (the model that breaks up the nose)
//     nose_thermal  radiative-equilibrium wall temperature / the material's service temperature
//                   (diagnostics/design_check.py thermal_limit)
//     g_axial, max_g  axial load factor vs the design's limit load; failure taken at the usual
//                   1.5 ultimate factor (diagnostics/design_check.py BENDING_SF)
//     breakup       the structural breakup entry (the vehicle came apart: every part failed)
//   frame.crew      passengers' G vs their tolerance, injury / fatal
//   frame.recovery  parachute stages (ui/server.py _recovery_frame) and the "recovery" events: a
//                   recovery bay shows its canopy's opening load (q at opening / the canopy's q
//                   limit), overloaded above the limit, torn (failed) above 2× (physics/crew.py)
//   events          impacts, torn-off fins (detach / aero_overload), fuel leaks, staging and
//                   fairing separation (planned: shown detached, not damaged), breakup
//   landing         the touchdown damage (scene/damage.js assessDamage)
//   findings        the diagnostics report's findings (diagnostics/design_check.py flight_findings):
//                   the root cause shown on the part they name
//
// The level kept is the peak seen so far (damage stays). Pure functions: no DOM / GL.

export const G_ULTIMATE = 1.5;
export const STRESS_BANDS = [
  [0.5, 'Sağlam', 'ok'],
  [0.75, 'Zorlanıyor', 'warn'],
  [1, 'Ağır yük', 'hot'],
  [Infinity, 'Kritik', 'bad'],
];
const STATUS_NAMES = { failed: 'Koptu / kırıldı', detached: 'Ayrıldı' };

const fin = (v) => (Number.isFinite(v) ? v : 0);
const pct = (v) => `%${Math.round(fin(v) * 100)}`;
const tr = (v, d = 0) => (Number.isFinite(v) ? v.toLocaleString('tr-TR', { maximumFractionDigits: d, minimumFractionDigits: d }) : '–');
export const slug = (s) => String(s || '').toLowerCase().replace(/[^a-z0-9]+/g, '');

// Neutral green -> yellow -> orange as the load nears failure, bright red at and past it; a
// failed part dark red, a part that left by design (stage, fairing) a dim grey. [r, g, b] 0..255.
export function stressColor(level, status = 'ok') {
  if (status === 'failed') return [112, 22, 26];
  if (status === 'detached') return [64, 70, 84];
  const t = Math.max(0, fin(level));
  if (t >= 1) return [255, 42, 36];
  const stops = [[0, [70, 176, 104]], [0.5, [92, 190, 110]], [0.62, [236, 214, 64]], [0.82, [246, 150, 40]], [1, [250, 96, 34]]];
  let k = 1;
  while (k < stops.length - 1 && t > stops[k][0]) k++;
  const [a0, c0] = stops[k - 1], [a1, c1] = stops[k];
  const u = Math.min(1, Math.max(0, (t - a0) / (a1 - a0)));
  return c0.map((v, j) => Math.round(v + (c1[j] - v) * u));
}

export function bandOf(level, status = 'ok') {
  if (status !== 'ok') return [STATUS_NAMES[status], status === 'failed' ? 'bad' : 'off'];
  const [, name, tone] = STRESS_BANDS.find(([max]) => fin(level) < max);
  return [name, tone];
}

// --- bird strikes (physics/birds.py: zone, energy_kJ, severity, fractured) ---------------------
export const ZONE_NAMES = { nose: 'burun', body: 'gövde', fin: 'kanatçık', engine: 'motor bölmesi' };
export const BIRD_CRIT_KJ = 25;
// Component index (design.components) each zone lands on; null where the design has no such part.
export function birdZoneIndex(comps) {
  const find = (pred) => { const i = comps.findIndex(pred); return i < 0 ? null : i; };
  const lastOf = (type) => { for (let i = comps.length - 1; i >= 0; i--) if (comps[i].type === type) return i; return null; };
  const core = find((c) => c.type !== 'fins');
  const nose = find((c) => c.type === 'nose') ?? core;
  const body = find((c) => c.type === 'tank' || c.type === 'body' || c.type === 'payload') ?? core;
  return { nose, body, fin: find((c) => c.type === 'fins') ?? body, engine: lastOf('engine') ?? body };
}
// Damage level of a bird hit: a broken joint or a certification-class energy is critical (≥ 1),
// otherwise it grows with the energy, from 0.4 (a glancing hit) to 0.9.
export function birdLevel(e) {
  if (e.fractured || e.severity === 'CRIT') return 1;
  return Math.min(0.9, 0.4 + 0.5 * fin(e.energy_kJ) / BIRD_CRIT_KJ);
}
export function birdDetail(e) {
  return `t=${tr(e.t, 1)} s · ${tr(e.bird_mass, 1)} kg kuş, ${tr(e.rel_speed)} m/s, ${tr(e.energy_kJ, 1)} kJ, ${tr(e.alt_m)} m` +
    (e.fractured ? ` · ${e.part} bağlantısı kırıldı` : e.severity === 'CRIT' ? ' · sertifika enerjisinin üstünde' : ' · yapı dayandı');
}

// Peaks per component, kept across frames of one flight.
export function createStressTrack() {
  return { peak: [], cause: [], detail: [], chutes: [] };
}

// --- parachutes (physics/crew.py recovery stages) ------------------------------------------------
export const CHUTE_STATE = { stowed: 'Katlı', open: 'Açık', overload: 'Aşırı yüklendi', torn: 'Yırtıldı' };
// The physics stage of the k-th recovery bay: by its name (the builder names stages after the bay,
// the preset model names the bay after the stage's label), else in order.
export function bayStage(c, k, stages) {
  return stages.find((s) => (c.physicsName && s.name === c.physicsName) || slug(s.label) === slug(c.name) || slug(s.name) === slug(c.name))
    || stages[k] || null;
}
// { ratio, cause, detail, failed } of a recovery bay from its stage and its opening event.
export function chuteLoad(stage, ev) {
  const st = (ev && ev.state) || (stage && stage.state) || 'stowed';
  if (st === 'stowed' || st === 'none') return { ratio: 0, cause: '', detail: 'paraşüt katlı, açılmayı bekliyor', failed: false, state: 'stowed' };
  const q = fin((ev && ev.q_kpa) ?? (stage && stage.q_kpa));
  const lim = (ev && ev.max_q_kpa) ?? (stage && stage.max_q_kpa);
  const r = lim > 0 ? q / lim : 0;
  const how = `${ev && ev.manual ? 'elle' : 'otomatik'} açıldı${ev && Number.isFinite(ev.t) ? ` t=${tr(ev.t, 1)} s` : ''}` +
    `${ev && Number.isFinite(ev.alt) ? `, ${tr(ev.alt)} m` : ''} · açılma q ${tr(q, 2)} kPa${lim > 0 ? ` / sınır ${tr(lim, 2)} kPa` : ''}`;
  if (st === 'torn') return { ratio: Math.max(1.5, r), cause: 'Paraşüt yırtıldı', detail: `${how} · alanın %25'i kaldı (physics/crew.py TORN_AREA_FRACTION)`, failed: true, state: st };
  if (st === 'overload') return { ratio: 0.9, cause: 'Paraşüt aşırı yüklendi', detail: how, failed: false, state: st };
  return { ratio: Math.min(r, 0.49), cause: 'Paraşüt açılma yükü', detail: how, failed: false, state: st };
}

// Which diagnostics findings concern a component: those naming it, else by finding code and type.
const CODE_TYPES = {
  nose_breakup: ['nose'], nose_bending: ['nose'], thermal_limit: ['nose'], oversized_nose: ['nose'],
  aero_overload: ['fins'], structural_failure: ['fins', 'body'], tank_pressure: ['tank'],
  crew_limit: ['payload'], static_margin: ['fins'], thrust_to_weight: ['engine'],
};
function findingsFor(c, findings) {
  return findings.filter((f) => (f.components || []).some((n) => n && slug(n) === slug(c.name)) ||
    (!(f.components || []).length && (CODE_TYPES[f.code] || []).includes(c.type)));
}

// args: { design, frame, events, track, allFins, hiddenStages, hiddenNames, landing, findings, crewTolG }
// allFins: every fin part name of the flown physics design (the first frame's `parts`).
// hiddenStages: jettisoned stage numbers; hiddenNames: separated physics part names (fairing).
// Returns { parts: [{ i, name, type, stage, current, level, status, state, tone, cause, detail,
// findings }], worst, integrity (0..1), brokeUp }.
export function componentStress({
  design, frame = null, events = [], track = createStressTrack(), allFins = [], hiddenStages = new Set(),
  hiddenNames = new Set(), landing = null, findings = [], crewTolG = 0,
}) {
  const s = (frame && frame.stress) || {};
  const finLoads = s.fins || {};
  const live = frame && Array.isArray(frame.parts) ? frame.parts : Object.keys(finLoads);
  // Fins torn off (an event names them), not those that left with a jettisoned stage.
  const torn = new Set(events.filter((e) => (e.kind === 'detach' || e.kind === 'aero_overload') && e.part).map((e) => e.part));
  const lostFins = allFins.filter((n) => !live.includes(n) && torn.has(n));
  const brokeUp = Boolean(s.breakup) || events.some((e) => e.kind === 'breakup');
  const comps = design.components || [];
  const nFinSets = comps.filter((c) => c.type === 'fins').length;
  const coreIndex = Math.max(0, comps.findIndex((c) => c.type !== 'fins'));
  const leakT = events.find((e) => e.kind === 'leak');
  const g = fin(s.g_axial), gRatio = s.max_g > 0 ? Math.abs(g) / (s.max_g * G_ULTIMATE) : 0;
  const crew = frame && frame.crew;
  const birdIndex = birdZoneIndex(comps);
  if (frame && frame.recovery && Array.isArray(frame.recovery.stages)) track.chutes = frame.recovery.stages;
  const chuteStages = track.chutes || [];
  const bays = comps.map((c, i) => (c.type === 'recovery' ? i : -1)).filter((i) => i >= 0);

  const parts = comps.map((c, i) => {
    const src = [];                              // { ratio, cause, detail }
    let status = 'ok';
    const add = (ratio, cause, detail = '') => src.push({ ratio: Math.max(0, fin(ratio)), cause, detail });
    if (c.type === 'nose') {
      if (s.nose_bending != null) add(s.nose_bending, 'Burun eğilme momenti', `kök momenti taşıma sınırının ${pct(s.nose_bending)}'i · hücum ${tr(s.alpha_deg, 1)}°, q ${tr(s.q_kpa, 1)} kPa`);
      if (s.nose_thermal != null) add(s.nose_thermal, 'Burun ısınması', `duvar ≈ ${tr(s.wall_K)} K / malzeme sınırı ${tr(s.limit_K)} K`);
    }
    if (c.type === 'fins') {
      const names = Object.keys(finLoads);
      if (names.length) {
        const worst = names.reduce((a, b) => (finLoads[b] > finLoads[a] ? b : a));
        add(finLoads[worst], 'Kanatçık aerodinamik yükü', `en yüklü ${worst}: bağlantı dayanımının ${pct(finLoads[worst])}'i`);
      }
      if (lostFins.length && nFinSets) {
        if (lostFins.length >= allFins.length) status = 'failed';
        add(1, 'Kanatçık koptu', `${lostFins.length}/${allFins.length} kanatçık uçuşta koptu (${lostFins.join(', ')})`);
      }
    }
    if (c.type !== 'fins' && s.max_g > 0) {
      add(gRatio, 'Eksenel yük (G)', `${tr(g, 1)} g · tasarım sınırı ${tr(s.max_g, 1)} g (kırılma ≈ ×${G_ULTIMATE})`);
    }
    if (c.type === 'recovery') {
      const stage = bayStage(c, bays.indexOf(i), chuteStages);
      const ev = stage && events.find((e) => e.kind === 'recovery' && e.stage === stage.name);
      const L = chuteLoad(stage, ev);
      if (L.cause) add(L.ratio, L.cause, L.detail);
      if (L.failed) status = 'failed';
    }
    if (c.type === 'tank' && leakT) add(0.8, 'Yakıt sızıntısı', `t=${tr(leakT.t, 1)} s'den beri tank sızdırıyor`);
    if (c.type === 'payload' && crew) {
      if (crewTolG > 0) add(fin(crew.g) / crewTolG, 'Yolcu G yükü', `${tr(crew.g, 1)} g / dayanım ${tr(crewTolG, 1)} g`);
      if (crew.worst === 'injury') add(0.85, 'Yolcu yaralandı', 'mürettebat sınırı aşıldı');
      if (crew.worst === 'fatal') add(1.2, 'Ölümcül yük', 'mürettebat sınırı aşıldı');
    }
    for (const e of events) {
      if (e.kind === 'impact' && e.zone) {             // the player's bird strike: on the zone it hit
        if (birdIndex[e.zone] === i) add(birdLevel(e), `Kuş çarpması (${ZONE_NAMES[e.zone] || e.zone})`, birdDetail(e));
        continue;
      }
      const onMe = e.part && (allFins.includes(e.part) ? c.type === 'fins' : i === coreIndex);
      if (e.kind === 'impact' && onMe) add(e.fractured ? 1 : 0.6, /bird/.test(e.label || '') ? 'Kuş çarpması' : 'Enkaz çarpması', `t=${tr(e.t, 1)} s, ${e.part}`);
      if (e.kind === 'detach' && e.part && !allFins.includes(e.part) && slug(e.part) === slug(c.name)) {
        status = 'failed';
        add(1, 'Parça koptu', `t=${tr(e.t, 1)} s`);
      }
    }
    if (landing && landing.parts && landing.parts[i]) {
      const q = landing.parts[i];
      if (q.level > 0.08) add(q.level >= 0.7 ? Math.max(1, q.level) : q.level, q.cause || 'Yere çarpma', `${q.state}${q.fire ? ', yanıyor' : ''}`);
      if (q.level >= 0.7) status = 'failed';
    }
    if (brokeUp) {
      status = 'failed';
      const b = s.breakup || events.find((e) => e.kind === 'breakup') || {};
      add(1.5, c.type === 'nose' ? 'Yapısal parçalanma: burun kırıldı' : 'Yapısal parçalanma',
        `structural_breakup t=${tr(b.t, 1)} s${b.alt != null ? `, ${tr(b.alt / 1000, 1)} km` : ''}`);
    }
    const mine = findingsFor(c, findings);
    for (const f of mine) add(f.severity === 'critical' ? 1 : 0.8, f.title, f.message);
    if (status === 'ok' && (hiddenStages.has(c.stage) || hiddenNames.has(slug(c.name)))) status = 'detached';

    const now = src.reduce((a, b) => (b.ratio > a.ratio ? b : a), { ratio: 0, cause: '', detail: '' });
    if (!(track.peak[i] >= now.ratio)) {
      track.peak[i] = now.ratio;
      track.cause[i] = now.cause;
      track.detail[i] = now.detail;
    }
    const level = track.peak[i] || 0;
    const [state, tone] = bandOf(level, status);
    return {
      i, name: c.name, type: c.type, stage: c.stage, current: now.ratio, level, status, state, tone,
      cause: track.cause[i] || '', detail: track.detail[i] || '', now: now.cause, nowDetail: now.detail,
      findings: mine.map((f) => ({ code: f.code, severity: f.severity, title: f.title, message: f.message, fix: f.fix })),
    };
  });
  const scored = parts.filter((p) => p.status !== 'detached');
  const worst = Math.max(0, ...scored.map((p) => (p.status === 'failed' ? 1 : Math.min(p.level, 1))));
  // Integrity: a failed part counts as lost, one loaded past its limit as half lost; load below
  // the limit is stress, not damage.
  const integrity = scored.length ? 1 - scored.reduce((a, p) => a + (p.status === 'failed' ? 1 : p.level >= 1 ? 0.5 : 0), 0) / scored.length : 1;
  return { parts, worst, integrity: Math.max(0, Math.min(1, integrity)), brokeUp };
}
