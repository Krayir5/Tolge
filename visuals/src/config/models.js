// Spacecraft models built from boxes (cheap to draw on low-end GPUs).
// Units are model units; the body config's `size` scales the whole model.
// +z is the nadir side (points at the parent body when spin.lockedToParent is set).

export const models = {
  probe: [
    { size: [1.0, 1.0, 1.3], offset: [0, 0, 0], color: [0.85, 0.68, 0.32], spec: 0.6 }, // bus (gold foil)
    { size: [2.6, 0.04, 1.0], offset: [1.85, 0, 0], color: [0.12, 0.18, 0.42], spec: 0.9 }, // solar panel
    { size: [2.6, 0.04, 1.0], offset: [-1.85, 0, 0], color: [0.12, 0.18, 0.42], spec: 0.9 },
    { size: [0.5, 0.12, 0.12], offset: [0.75, 0, 0], color: [0.7, 0.7, 0.72], spec: 0.3 }, // panel arms
    { size: [0.5, 0.12, 0.12], offset: [-0.75, 0, 0], color: [0.7, 0.7, 0.72], spec: 0.3 },
    { size: [0.7, 0.7, 0.08], offset: [0, 0, 0.75], color: [0.9, 0.9, 0.92], spec: 0.4 }, // antenna dish
    { size: [0.08, 0.08, 0.35], offset: [0, 0, 0.95], color: [0.6, 0.6, 0.62], spec: 0.2 },
  ],
};
