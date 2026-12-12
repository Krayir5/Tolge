// CPU fallback when WebGL is unavailable: a top-down 2D canvas view of the same scene graph
// (x-z plane), centred on the focused body. Uses the same config and scene.js motion.
import { drawnInViewport } from './render/visibility.js';

export function startFallback2d(canvas, scene, getState) {
  const ctx = canvas.getContext('2d');
  const colors = { sun: '#ffd27a', earth: '#4f8fd8', moon: '#bdbab4', mars: '#c8643a', venus: '#e3c58a' };
  function draw() {
    const { focusId, zoom } = getState();
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, w, h);
    const focus = scene.byId.get(focusId) || scene.nodes[0];
    const s = Math.min(w, h) / 2 / zoom;
    const toScreen = (p) => [w / 2 + (p[0] - focus.position[0]) * s, h / 2 + (p[2] - focus.position[2]) * s];
    ctx.strokeStyle = 'rgba(140,180,255,0.25)';
    for (const n of scene.nodes) {
      if (!n.cfg.orbit || !n.cfg.parent || n.cfg.ground || !drawnInViewport(n)) continue;
      const c = toScreen(scene.byId.get(n.cfg.parent).position);
      ctx.beginPath();
      ctx.arc(c[0], c[1], n.cfg.orbit.radius * s, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.font = '12px system-ui, sans-serif';
    for (const n of scene.nodes) {
      if (!drawnInViewport(n)) continue;
      const [x, y] = toScreen(n.position);
      const r = Math.max((n.cfg.radius || 0) * s, 2);
      ctx.fillStyle = colors[n.cfg.id] || (n.cfg.kind === 'craft' ? '#fff' : '#999');
      ctx.beginPath();
      ctx.arc(x, y, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#ccc';
      ctx.fillText(n.cfg.name, x + r + 4, y - 4);
    }
  }
  return draw;
}
