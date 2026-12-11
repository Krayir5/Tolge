instructions: >
  Develop and test a modular Satellite & Space Mission simulation optimized
  for low-end PCs. Enforce mathematical consistency: RK4 integration,
  impulse/fracture mechanics, dynamic updates to mass, center of mass, and
  inertia tensor (parallel axis theorem), aerodynamic/circulation roll-yaw
  deviation, and residual-based design fault diagnostics. Keep visuals
  lightweight (2D/3D plots, simple geometry/detachment) with automatic CPU
  fallback. Run unit tests after each module change.

kill: >
  Terminate the process immediately if execution exceeds 30s, memory crosses
  the low-end cap, or NaN/numerical divergence occurs; log the last state and
  error metrics.
