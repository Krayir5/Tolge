// Flight console log: one compact line per entry, throttled, capped. DOM-free (node tests import it);
// main.js feeds it the physics events and draws it (flightLogHtml) only when it changed.
//
//   T+  85.2s  WARN  2×·troposfer·Dünya  Yakıt sızıntısı: 2. kademe tankı · 2,0 kg/s  ×3
//   ^ t_sim    ^ level ^ context (speed · layer / phase · SOI)  ^ message · metric   ^ merged repeats
//
// - Repeats: an entry whose key (level + kind + message with its numbers stripped) was logged less
//   than throttleS of simulation time ago is merged into that line (×N, latest values kept) instead of
//   adding a line: a flapping warning at 3× substeps stays one line.
// - Terminal: end(kind, ...) writes one summary line (landed, impact, structural_breakup,
//   mission_complete, aborted) and the log takes nothing more until clear().
// - Cap: a ring buffer of `cap` lines (default 200); the oldest drop out. entries(filter) gives the
//   lines oldest first, ALL / WARN (WARN + CRIT) / CRIT.

export const LEVELS = ['INFO', 'WARN', 'CRIT'];
export const FILTERS = ['ALL', 'WARN', 'CRIT'];
const RANK = { INFO: 0, WARN: 1, CRIT: 2 };
export const TERMINAL_TR = {
  landed: 'yere indi', hard_impact: 'sert iniş', impact: 'yere çakıldı', structural_breakup: 'yapısal parçalanma',
  mission_complete: 'görev tamam', aborted: 'durduruldu', ended: 'uçuş bitti',
};

const finite = (v) => typeof v === 'number' && Number.isFinite(v);
const num = (v, d = 1) => (finite(v) ? v.toLocaleString('tr-TR', { minimumFractionDigits: d, maximumFractionDigits: d }) : '–');

// Severity of a physics event (physics/*.py log entries, as main.js receives them).
export function eventLevel(e) {
  if (!e) return 'INFO';
  switch (e.kind) {
    case 'breakup': case 'aero_overload': case 'detach': return 'CRIT';
    case 'impact': return e.severity === 'CRIT' || e.fractured ? 'CRIT' : 'WARN';   // bird: physics/birds.py severity
    case 'crew': return e.severity === 'fatal' ? 'CRIT' : e.severity === 'ok' ? 'INFO' : 'WARN';
    case 'proximity':
      if (e.event === 'collision') return 'CRIT';
      if (e.event === 'touchdown') return e.outcome === 'crash' ? 'CRIT' : e.outcome === 'hard landing' ? 'WARN' : 'INFO';
      return 'WARN';
    case 'clock': return e.reason === 'anomaly' ? 'CRIT' : 'WARN';
    // parachutes (physics/crew.py): torn above 2× the canopy's q limit, overloaded above it; a
    // manual command with nothing left to open, or an opening before apogee, is worth a look
    case 'recovery': return e.state === 'torn' ? 'CRIT' : e.state === 'overload' || e.state === 'none' || e.before_apogee ? 'WARN' : 'INFO';
    case 'leak': case 'icing': case 'weather': case 'throttle': return 'WARN';
    case 'orbit': return e.orbit === 'orbit' ? 'INFO' : 'WARN';
    case 'exhaust': return e.regime === 'sputtering_flameout' || e.regime === 'fuel_leak_vent' ? 'WARN' : 'INFO';
    default: return 'INFO';
  }
}

// The component / metric worth a glance, if the event has one.
export function eventMetric(e) {
  if (!e) return '';
  if (e.part) return String(e.part);
  if (e.tank) return String(e.tank);
  if (finite(e.q_kpa)) return `q ${num(e.q_kpa, 1)} kPa`;
  if (finite(e.speed)) return `${num(e.speed, 1)} m/s`;
  if (finite(e.alt)) return `${num(e.alt / 1000, 1)} km`;
  return '';
}

// Messages differing only in their numbers are the same message (key for merging repeats).
const keyOf = (level, kind, msg) => `${level}|${kind || ''}|${String(msg).replace(/[-+]?\d[\d.,]*/g, '#')}`;

// One line, fixed columns: "T+  85.2s  WARN  ctx  message · metric  ×3".
export function formatLine(e) {
  const t = finite(e.t) ? `${e.t.toFixed(1)}s` : '–';
  const msg = String(e.msg || '').replace(/\s*\n\s*/g, ' ').trim();
  const metric = e.metric && !msg.includes(e.metric) ? ` · ${e.metric}` : '';
  return `T+${t.padStart(7)}  ${(e.level || 'INFO').padEnd(4)}  ${e.ctx ? `${e.ctx}  ` : ''}${msg}${metric}` +
    (e.count > 1 ? `  ×${e.count}` : '');
}

// Context column: speed · layer or phase · SOI body, from what the scene already knows.
export function contextOf({ speed, layer, phase, soi } = {}) {
  const sp = speed === 'auto' ? 'hızlı' : finite(speed) && speed > 0 ? `${num(speed, speed < 10 && speed % 1 ? 1 : 0)}×` : '';
  return [sp, layer || phase || '', soi && soi !== 'earth' ? soi : ''].filter(Boolean).join('·');
}

export function createFlightLog({ cap = 200, throttleS = 5 } = {}) {
  const N = Math.max(1, cap | 0);
  let buf = new Array(N), head = 0, size = 0, seq = 0;
  let recent = new Map();                         // key -> entry (still in the buffer)
  let ended = null;
  const counts = { INFO: 0, WARN: 0, CRIT: 0 };
  const log = {
    version: 0,                                    // bumps on every visible change: redraw only then
    get size() { return size; },
    get ended() { return ended; },
    counts,
    // entry: { t, level, msg, kind?, ctx?, metric? } -> the stored (or merged) entry, or null
    push(entry) {
      if (ended || !entry || !entry.msg) return null;
      const level = RANK[entry.level] !== undefined ? entry.level : 'INFO';
      const key = keyOf(level, entry.kind, entry.msg);
      const prev = recent.get(key);
      const t = finite(entry.t) ? entry.t : (prev ? prev.t : 0);
      if (prev && !prev.dropped && t - prev.tLast < throttleS && t >= prev.tLast - 1e-9) {
        prev.count += 1;
        prev.tLast = t;
        prev.msg = entry.msg;                      // latest values
        if (entry.metric) prev.metric = entry.metric;
        if (entry.ctx) prev.ctx = entry.ctx;
        log.version++;
        return prev;
      }
      const e = { t, tLast: t, level, kind: entry.kind || '', msg: String(entry.msg), ctx: entry.ctx || '',
        metric: entry.metric || '', count: 1, id: ++seq, key };
      if (size === N) {                            // full: the oldest leaves
        const old = buf[head];
        if (recent.get(old.key) === old) recent.delete(old.key);
        old.dropped = true;                        // never merged into again
      } else size++;
      buf[head] = e;
      head = (head + 1) % N;
      recent.set(key, e);
      counts[level]++;
      log.version++;
      return e;
    },
    // text: the caller's readable message (it already names the part / value); without it the raw
    // label plus the event's key metric.
    event(ev, ctx = '', text = null) {
      return log.push({ t: ev && ev.t, level: eventLevel(ev), kind: ev && ev.kind, ctx,
        msg: text || (ev && (ev.label || ev.kind)) || '', metric: text ? '' : eventMetric(ev) });
    },
    // The one summary line at a terminal state; later pushes are ignored.
    end(kind, { t, ctx = '', detail = '' } = {}) {
      if (ended) return null;
      const level = kind === 'impact' || kind === 'structural_breakup' ? 'CRIT' : kind === 'aborted' || kind === 'hard_impact' ? 'WARN' : 'INFO';
      const name = TERMINAL_TR[kind] || kind;
      const tally = `${counts.WARN} uyarı, ${counts.CRIT} kritik`;
      const e = log.push({ t, level, kind: 'terminal', ctx, msg: `■ SON: ${name}${detail ? ` · ${detail}` : ''} · ${tally}` });
      ended = kind;
      return e;
    },
    entries(filter = 'ALL') {
      const min = filter === 'CRIT' ? 2 : filter === 'WARN' ? 1 : 0;
      const out = [];
      for (let i = 0; i < size; i++) {
        const e = buf[(head - size + i + N) % N];
        if (RANK[e.level] >= min) out.push(e);
      }
      return out;
    },
    lines(filter = 'ALL') { return log.entries(filter).map(formatLine); },
    clear() {
      buf = new Array(N); head = 0; size = 0; recent = new Map(); ended = null;
      counts.INFO = counts.WARN = counts.CRIT = 0;
      log.version++;
    },
  };
  return log;
}

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);

// The log box: filter buttons and the lines (newest at the bottom). show: how many lines to draw
// (the rest stay in the buffer; a long DOM list is what slows a low-end PC).
export function flightLogHtml(log, filter = 'ALL', show = 60) {
  const all = log.entries(filter);
  const rows = all.slice(-show).map((e) => { const l = esc(formatLine(e)); return `<li class="lv-${e.level.toLowerCase()}" title="${l}">${l}</li>`; }).join('');
  const btns = FILTERS.map((f) => `<button type="button" data-extra="logfilter:${f}" class="${f === filter ? 'active' : ''}"` +
    ` aria-pressed="${f === filter}">${f}${f !== 'ALL' && log.counts[f] ? ` ${f === 'WARN' ? log.counts.WARN + log.counts.CRIT : log.counts.CRIT}` : ''}</button>`).join('');
  const more = all.length > show ? `<li class="lv-more">… ${all.length - show} eski satır (en fazla ${log.size})</li>` : '';
  return `<div class="flog-bar"><span>Uçuş günlüğü</span>${btns}</div><ol class="flog-lines">${more}${rows || '<li class="lv-empty">—</li>'}</ol>`;
}
