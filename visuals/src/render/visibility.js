// What the viewport draws (renderer.js, fallback2d.js): celestial bodies (the physical environment),
// the ACTIVE physics vehicle only (main.js sets cfg.active on vehicle nodes: the placement being flown,
// else the designer's rocket on its pad) and craft only while the physics bridge drives them
// (node.external). Decorative orbiting craft, the designer rocket's decorative orbit, other placed
// rockets and background props are not drawn. No DOM / GL here, so node tests can import it.
export const drawnInViewport = (node) => {
  const k = node.cfg.kind;
  if (k === 'vehicle' || k === 'pad') return node.cfg.active === true;   // the pad under the active rocket
  if (k === 'craft') return Boolean(node.external);
  return true;
};
