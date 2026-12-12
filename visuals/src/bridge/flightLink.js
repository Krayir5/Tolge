// Link to the physics engine through visuals/server.py, which serves ui/server.py's API:
//   GET /api/config[?design=], GET /api/designs?kind=rocket, GET /api/weather?kind=weather,
//   POST /api/runs {design, params, events, t_end, speed, weather, low_power},
//   GET /api/runs/<id>/stream (SSE: nominal | frame | event | done | report | error | end),
//   POST /api/runs/<id>/trigger {type: bird|debris|detach, part}, POST /api/runs/<id>/stop,
//   POST /api/runs/<id>/clock {paused?, speed?} (pause / resume / 1×–3×: physics/clock.py).
// Frames carry `enu` (m from the pad, East/North/altitude), `enu3` (straight-line Earth-fixed
// offset, for drawing) and `axes_enu` ([nose, starboard] unit vectors in the same frame). Served without the API (serve.mjs, static hosting) config() is null.
//
// handlers: { nominal, frame, event, done, report, error } each (data) => void; end() when the stream closes.

export function createFlightLink(handlers) {
  let es = null, runId = null;
  const post = async (url, body) => {
    const r = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
    return r.json();
  };
  const close = () => {
    if (es) es.close();
    es = null;
  };
  const get = async (url) => {
    try {
      const r = await fetch(url);
      return r.ok ? await r.json() : null;
    } catch {
      return null;
    }
  };
  return {
    config: (design) => get(`/api/config${design ? `?design=${encodeURIComponent(design)}` : ''}`),
    designs: async () => ((await get('/api/designs?kind=rocket')) || { designs: [] }).designs.filter((d) => !d.error && d.kind === 'rocket'),
    // The 3D designer's rocket -> physics design (config/visual_design.py); returns { design, doc }.
    async registerVisual(design) {
      const r = await post('/api/designs/visual', { design });
      if (!r.ok) throw new Error(r.error || 'tasarım fizik motoruna çevrilemedi');
      return r;
    },
    // Pre-launch checks of the designer's rocket (diagnostics/design_check.py): { findings, blocked }.
    async checkVisual(design) {
      try {
        return await post('/api/designs/visual/check', { design });
      } catch {
        return null;            // no physics server (static hosting): only the in-browser analysis
      }
    },
    weathers: async () => ((await get('/api/weather?kind=weather')) || { weather: [] }).weather.filter((w) => !w.error && w.name[0] !== '_'),
    async start(body) {
      close();
      const { id, error } = await post('/api/runs', body);
      if (!id) throw new Error(error || 'uçuş başlatılamadı');
      runId = id;
      es = new EventSource(`/api/runs/${id}/stream`);
      for (const kind of ['nominal', 'frame', 'event', 'done', 'report']) {
        es.addEventListener(kind, (e) => handlers[kind] && handlers[kind](JSON.parse(e.data)));
      }
      // 'error' is both the server's event (with data) and a dropped connection (no data).
      // The stream replays from the start on reconnect, so a drop ends it here.
      es.addEventListener('error', (e) => {
        if (!es) return;
        close();
        handlers.error && handlers.error(e.data ? JSON.parse(e.data) : { reason: 'fizik sunucusuyla bağlantı koptu' });
        handlers.end && handlers.end();
      });
      es.addEventListener('end', () => {
        close();
        handlers.end && handlers.end();
      });
      return id;
    },
    stop() {
      return runId ? post(`/api/runs/${runId}/stop`) : null;
    },
    // The run's one clock: { paused: true } holds physics, attitude, Earth and weather at t_sim;
    // { speed: 2 } runs them all at 2× real time from now on.
    setClock(body) {
      return runId && es ? post(`/api/runs/${runId}/clock`, body) : null;
    },
    // params: the event's own fields (physics/scenario.py), e.g. { mass, speed, angle_deg }.
    trigger(type, part, params = {}) {
      return runId ? post(`/api/runs/${runId}/trigger`, { ...params, type, part }) : null;
    },
    get running() {
      return Boolean(es);
    },
  };
}
