// Ready-to-fly UAV / drone presets of the Üretim builder (scene/uav.js UAV_FIELDS, physics/uav.py
// UavDesign). Mergen-K4 is physics/uav.py's default design; tests/test_uav.py flies all three.
export const uavPresets = {
  k4_gozcu: {
    name: 'Mergen-K4 Gözcü', blurb: 'Dört rotorlu keşif İHA\'sı · 3,9 kg · ~29 dk',
    rotors: 4, arm_m: 0.45, rotor_d_m: 0.38, motor_max_thrust_n: 32, motor_mass_kg: 0.12, frame_mass_kg: 1.6,
    battery_wh: 222, battery_mass_kg: 1.35, camera_mass_kg: 0.45, camera_fov_deg: 84, rain_limit_mmh: 15,
    wing_area_m2: 0, wing_mass_kg: 0, max_tilt_deg: 30, max_speed_mps: 16,
  },
  h6_tasiyici: {
    name: 'Mergen-H6 Taşıyıcı', blurb: 'Altı rotor: bir rotor kaybında uçmayı sürdürür · ağır kamera',
    rotors: 6, arm_m: 0.62, rotor_d_m: 0.46, motor_max_thrust_n: 45, motor_mass_kg: 0.2, frame_mass_kg: 3.2,
    battery_wh: 444, battery_mass_kg: 2.7, camera_mass_kg: 1.4, camera_fov_deg: 70, rain_limit_mmh: 25,
    wing_area_m2: 0, wing_mass_kg: 0, max_tilt_deg: 28, max_speed_mps: 14,
  },
  v4_kanatli: {
    name: 'Mergen-V4 Kanatlı', blurb: 'Dikey kalkışlı, kanat destekli: ileri uçuşta daha az güç',
    rotors: 4, arm_m: 0.5, rotor_d_m: 0.4, motor_max_thrust_n: 40, motor_mass_kg: 0.14, frame_mass_kg: 1.9,
    battery_wh: 266, battery_mass_kg: 1.6, camera_mass_kg: 0.35, camera_fov_deg: 90, rain_limit_mmh: 12,
    wing_area_m2: 0.55, wing_mass_kg: 0.6, max_tilt_deg: 32, max_speed_mps: 22,
  },
};
