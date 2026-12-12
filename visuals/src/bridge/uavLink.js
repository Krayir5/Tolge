// Link to the live UAV / drone session (ui/uav_run.py through visuals/server.py):
//   POST /api/uav {design, weather, elevation_m, speed, low_power, birds} -> {id}
//   GET  /api/runs/<id>/stream (SSE: uav | frame | event | done | error | end)
//   POST /api/runs/<id>/control {throttle, pitch, roll, yaw, mode, cmd}
//   POST /api/runs/<id>/trigger {type: 'bird', part?}, /clock {paused?, speed?}, /stop
// Stick updates are coalesced: at most one request in flight, the newest values win.
//
// handlers: { uav, frame, event, done, error, end } each (data) => void.

export function createUavLink(handlers) {
  let es = null, runId = null, inFlight = false, queued = null;
  const post = async (url, body) => {
    const r = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
    const j = await r.json();
    if (!r.ok) throw new Error(j.error || `HTTP ${r.status}`);
    return j;
  };
  const close = () => {
    if (es) es.close();
    es = null;
  };
  async function pump() {
    if (inFlight || !queued || !runId) return;
    const body = queued;
    queued = null;
    inFlight = true;
    try {
      await post(`/api/runs/${runId}/control`, body);
    } catch (err) {
      handlers.error && handlers.error({ reason: `kumanda gönderilemedi: ${err.message}`, soft: true });
    } finally {
      inFlight = false;
      if (queued) pump();
    }
  }
  return {
    async start(body) {
      close();
      const { id, error } = await post('/api/uav', body);
      if (!id) throw new Error(error || 'İHA oturumu başlatılamadı');
      runId = id;
      es = new EventSource(`/api/runs/${id}/stream`);
      for (const kind of ['uav', 'frame', 'event', 'done']) {
        es.addEventListener(kind, (e) => handlers[kind] && handlers[kind](JSON.parse(e.data)));
      }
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
    // sticks / mode: merged into the next request
    control(body) {
      queued = { ...(queued || {}), ...body };
      pump();
    },
    // takeoff / land: sent at once (never dropped by the merge)
    command(cmd) {
      return runId ? post(`/api/runs/${runId}/control`, { cmd }) : null;
    },
    setClock(body) {
      return runId && es ? post(`/api/runs/${runId}/clock`, body) : null;
    },
    bird(part = null) {
      return runId ? post(`/api/runs/${runId}/trigger`, { type: 'bird', part }) : null;
    },
    stop() {
      const id = runId;
      return id ? post(`/api/runs/${id}/stop`).catch(() => null) : null;
    },
    get running() {
      return Boolean(es);
    },
  };
}
