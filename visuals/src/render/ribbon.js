// A path as one continuous camera-facing ribbon (renderer.js _ribbon). Pure: tests import it.
//
// pts: camera-relative points (the eye at the origin). halfWidth(p): half width at a point, in
// the same units (a fixed pixel width grows with distance). Returns flat triangle positions
// [x,y,z, ...]: two triangles per segment, and neighbouring segments share their edge vertices
// (each point's side is the mean of its two segments' sides), so the line has no gaps at bends,
// no overlapping triangles doubling its alpha, and no dashes. Long paths are thinned to at most
// `maxPts` points; the thinning keeps the first and last point and is anchored at the start, so
// a growing path keeps its earlier points (no shimmer frame to frame).
import { add, sub, scale, cross, length } from '../core/math.js';

export function ribbonStrip(pts, halfWidth, maxPts = 1200) {
  if (!pts || pts.length < 2) return [];
  const step = Math.ceil(pts.length / maxPts);
  const P = [];
  for (let k = 0; k < pts.length; k++) {
    if (k % step && k !== pts.length - 1) continue;
    const p = pts[k];
    if (!p.every(Number.isFinite)) continue;
    if (P.length && length(sub(p, P[P.length - 1])) === 0) continue;   // repeated point
    P.push(p);
  }
  if (P.length < 2) return [];
  // side of each segment: across the line, facing the eye
  const segSide = [];
  for (let k = 1; k < P.length; k++) {
    const sd = cross(sub(P[k], P[k - 1]), P[k - 1]), l = length(sd);
    segSide.push(l > 0 ? scale(sd, 1 / l) : null);
  }
  const side = P.map((_, k) => {
    const a = segSide[k - 1] || null, b = segSide[k] || null;
    let s = a && b ? add(a, b) : a || b;
    if (!s) return null;
    const l = length(s);
    if (l < 0.2) s = a || b;                 // a hairpin: one side, not a vanishing mean
    else s = scale(s, 1 / l);
    // keep the half width across the joint (miter), capped so sharp turns do not spike
    const c = a && b ? Math.max(0.5, Math.abs(s[0] * a[0] + s[1] * a[1] + s[2] * a[2])) : 1;
    return scale(s, 1 / c);
  });
  const v = [];
  for (let k = 1; k < P.length; k++) {
    const sa = side[k - 1], sb = side[k];
    if (!sa || !sb) continue;
    const a = P[k - 1], b = P[k], wa = halfWidth(a), wb = halfWidth(b);
    const a0 = add(a, scale(sa, wa)), a1 = add(a, scale(sa, -wa)), b0 = add(b, scale(sb, wb)), b1 = add(b, scale(sb, -wb));
    v.push(...a0, ...a1, ...b1, ...a0, ...b1, ...b0);
  }
  return v;
}
