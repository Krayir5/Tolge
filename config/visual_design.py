"""3B sahnenin araç tasarımı → fizik motorunun tasarım dosyası (mergen.design/1).

The 3D designer (visuals/src/design) describes a rocket as a stack of components from the
nose down: nose, payload, tank, body, engine, fins, each with a ``stage`` (1 = bottom, burns
first). This module turns that into a physics design the engine can fly:

* mass properties follow visuals/src/design/analysis.js (thin-wall shells, same materials),
  in a body frame whose origin is the initial centre of mass (+x toward the nose);
* each liquid tank is split into an oxidizer tank (upper) and a fuel tank (lower) at the
  propellant's mixture ratio; a solid tank is one grain;
* each fin becomes a lifting surface with a finite-aspect-ratio lift slope;
* stage k's components carry ``"stage": k`` and are jettisoned when stage k burns out; the
  top stage's parts stay. Stage 1's engines are the top-level engine (rated at sea level);
  upper-stage engines go to ``propulsion.stages`` (vacuum rated);
* attitude control is a rate damper sized from the vehicle (no guidance: the pitch kick and
  the airflow make a gravity turn).

Limitation: all stages share one propellant (the physics model has one propellant per vehicle).
"""
from __future__ import annotations

import math

MATERIALS = {  # kg/m³, same table as visuals/src/design/materials.js
    "al2219": 2840, "al2195": 2710, "ti64": 4430, "ss304l": 7900, "cfrp": 1600, "gfrp": 1850, "inconel718": 8190,
}
YIELD_MPA = {"al2219": 393, "al2195": 560, "ti64": 880, "ss304l": 210, "cfrp": 600, "gfrp": 250, "inconel718": 1030}   # yield strength
MODULUS_GPA = {"al2219": 73, "al2195": 78, "ti64": 114, "ss304l": 193, "cfrp": 70, "gfrp": 25, "inconel718": 200}   # Young's modulus
BUCKLING_KNOCKDOWN = 0.3      # σ_cr = 0.3 E t / r (classical 0.6 with the usual ×0.5 knockdown)


def nose_moment_allowable(diameter: float, wall_mm: float, material: str) -> float:
    """Root bending moment a nose shell carries before it yields or buckles, N·m:
    min(σ_y, 0.3·E·t/r)·π r² t (thin-walled tube, no safety factor)."""
    r, t = diameter / 2, wall_mm / 1000
    sig = min(YIELD_MPA[material] * 1e6, BUCKLING_KNOCKDOWN * MODULUS_GPA[material] * 1e9 * t / r)
    return sig * math.pi * r * r * t


PROPELLANTS = {  # visual id → (physics propellant, bulk density used by the 3D analysis)
    "lox-rp1": ("lox_rp1", 1030), "lox-ch4": ("lox_ch4", 830), "lox-lh2": ("lox_lh2", 360),
    "n2o4-udmh": ("nto_mmh", 1180), "apcp": ("apcp", 1770),
}
PI = math.pi


def _slug(s: str) -> str:
    out = "".join(ch if ch.isalnum() else "_" for ch in s.lower()).strip("_")
    return out or "part"


HOSTS = ("tank", "body", "recovery")      # tube sections fins can mount on (analysis.js HOSTS)
# a recovery bay ("Paraşüt bölmesi"): a body tube holding a parachute (visuals/src/design/fields.js)
RECOVERY_DEFAULTS = {"cd": 1.5, "chuteMass": 0.0, "deployAltM": 0.0, "maxQkPa": None, "inflationS": 1.0}
SAFE_TOUCHDOWN_MPS = 6.5                  # model / high-power rocket practice: ≤ 6–7 m/s under the main
HARD_IMPACT_MPS = 12.0


def layout(comps):
    """Stack bottom-up like analysis.js layoutStack: [{xBase, xTop, host?, hostRadius?}]."""
    pos = [None] * len(comps)
    x = 0.0
    for i in range(len(comps) - 1, -1, -1):
        c = comps[i]
        if c["type"] == "fins":
            continue
        pos[i] = {"xBase": x, "xTop": x + c["length"]}
        x = pos[i]["xTop"] - c.get("overlap", 0.0)
    for i, c in enumerate(comps):
        if c["type"] != "fins":
            continue
        host = next((j for j in range(i - 1, -1, -1) if comps[j]["type"] in HOSTS), None)
        if host is None:
            host = next((j for j in range(i + 1, len(comps)) if comps[j]["type"] in HOSTS), None)
        hp = pos[host] if host is not None else {"xBase": 0.0}
        pos[i] = {"xBase": hp["xBase"], "xTop": hp["xBase"], "host": host,
                  "hostRadius": comps[host]["diameter"] / 2 if host is not None else 0.0}
    return pos


def _validate(design):
    errs = []
    comps = design.get("components") if isinstance(design, dict) else None
    if not isinstance(comps, list) or not comps:
        return ["design has no components"]
    for i, c in enumerate(comps):
        tag = f"{i + 1}. {c.get('name') or c.get('type')}"
        if c.get("type") not in ("nose", "payload", "tank", "body", "engine", "fins", "recovery"):
            errs.append(f"{tag}: unknown type {c.get('type')!r}")
            continue
        if not (isinstance(c.get("stage"), int) and c["stage"] >= 1):
            errs.append(f"{tag}: stage must be a whole number ≥ 1")
        keys = {"fins": ("count", "root", "span", "thickness"), "engine": ("length", "diameter", "mass", "thrust", "isp"),
                "payload": ("length", "diameter", "mass")}.get(c["type"], ("length", "diameter", "wall"))
        for k in keys:
            v = c.get(k)
            if not (isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0):
                errs.append(f"{tag}: {k} must be a finite positive number (got {v!r})")
        if c["type"] == "recovery":
            for k in ("chuteDiameter", "cd"):
                v = c.get(k, RECOVERY_DEFAULTS.get(k))
                if not (isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0):
                    errs.append(f"{tag}: {k} must be a finite positive number (got {v!r})")
            v = c.get("maxQkPa")
            if v is not None and not (isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0):
                errs.append(f"{tag}: maxQkPa must be a finite positive number (got {v!r})")
        for k in ("tip", "sweep", "overlap", "fill", "pressureBar", "chuteMass", "deployAltM", "inflationS"):     # optional, may be zero
            v = c.get(k)
            if v is not None and not (isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v >= 0):
                errs.append(f"{tag}: {k} must be a finite number ≥ 0 (got {v!r})")
        if c["type"] != "fins" and isinstance(c.get("wall"), (int, float)) and isinstance(c.get("diameter"), (int, float)) \
                and c["type"] not in ("engine", "payload") and c["wall"] / 1000 >= c["diameter"] / 2:
            errs.append(f"{tag}: wall ({c['wall']} mm) must be thinner than the radius")
        if c["type"] == "tank":
            if not (isinstance(c.get("fill"), (int, float)) and 0 <= c["fill"] <= 100):
                errs.append(f"{tag}: fill must be 0–100 % (got {c.get('fill')!r})")
            if not isinstance(c.get("pressureBar"), (int, float)):
                errs.append(f"{tag}: pressureBar must be given (bar, ≥ 0)")
        if c["type"] not in ("payload",) and c.get("material") not in MATERIALS:
            errs.append(f"{tag}: unknown material {c.get('material')!r}")
        if c["type"] == "tank" and c.get("propellant") not in PROPELLANTS:
            errs.append(f"{tag}: unknown propellant {c.get('propellant')!r}")
    return errs


def to_physics_design(design: dict, name: str = "my_design", label: str | None = None) -> dict:
    """mergen.design/1 rocket document for a 3D-designer rocket. Raises ValueError on bad input."""
    from physics.propulsion import PROPELLANTS as PHYS
    errs = _validate(design)
    if errs:
        raise ValueError("; ".join(errs))
    comps = design["components"]
    pos = layout(comps)
    stages = sorted({c["stage"] for c in comps})
    top = stages[-1]
    props = {PROPELLANTS[c["propellant"]][0] for c in comps if c["type"] == "tank"}
    if len(props) != 1:
        raise ValueError("every tank must use the same propellant (the physics model has one per vehicle); "
                         f"found {', '.join(sorted(props)) or 'none'}")
    prop_name = props.pop()
    pp = PHYS[prop_name]
    biprop = pp["type"] in ("liquid_biprop", "cryogenic")
    for k in stages:
        if not any(c["type"] == "engine" and c["stage"] == k for c in comps):
            raise ValueError(f"stage {k} has no engine")
        if not any(c["type"] == "tank" and c["stage"] == k for c in comps):
            raise ValueError(f"stage {k} has no propellant tank")

    # ---- parts in the base frame (x from the bottom), then shifted to the initial CM
    parts = []          # dicts: name, type, stage, mass, x, inertia {…}, extra
    tanks = []          # (component name, role, stage)
    fins = []
    chutes = []         # recovery bays, nose first
    used = set()

    def uniq(s):
        base = _slug(s)
        n, k = base, 2
        while n in used:
            n, k = f"{base}_{k}", k + 1
        used.add(n)
        return n

    for c, p in zip(comps, pos):
        r, L = c.get("diameter", 0.0) / 2, c.get("length", 0.0)
        t = c.get("wall", 0.0) / 1000
        rho = MATERIALS.get(c.get("material"), 1.0)
        st = c["stage"]
        if c["type"] == "nose":
            m = PI * r * math.hypot(r, L) * t * rho
            parts.append({"name": uniq(c["name"]), "kind": "structure", "stage": st, "mass": m, "nose": True,
                          "x": p["xBase"] + L / 3, "inertia": {"shape": "cylinder", "radius": r, "length": L}})
        elif c["type"] in ("body", "tank", "recovery"):
            ends = 2 * PI * r * r if c["type"] == "tank" else 0.0
            m = (PI * 2 * r * L + ends) * t * rho
            if c["type"] == "recovery":
                m += float(c.get("chuteMass", RECOVERY_DEFAULTS["chuteMass"]))
                chutes.append(c)
            parts.append({"name": uniq(c["name"]), "kind": "structure", "stage": st, "mass": m,
                          "x": p["xBase"] + L / 2, "inertia": {"shape": "cylinder", "radius": r, "length": L}})
            if c["type"] == "tank":
                ri = r - t
                vol = PI * ri * ri * L
                fill = min(max(c.get("fill", 100) / 100, 0.0), 1.0)
                if biprop:
                    mr = pp["mixture_ratio"]
                    v_ox = mr / pp["density_ox"]
                    v_f = 1.0 / pp["density_fuel"]
                    m_unit = vol / (v_ox + v_f)            # kg of fuel when full
                    L_f = L * v_f / (v_ox + v_f)
                    for role, mass, xc, Ls in (("fuel", m_unit, p["xBase"] + L_f / 2, L_f),
                                               ("oxidizer", m_unit * mr, p["xBase"] + L_f + (L - L_f) / 2, L - L_f)):
                        nm = uniq(f"{c['name']} {'lox' if role == 'oxidizer' else 'fuel'}")
                        parts.append({"name": nm, "kind": "propellant", "stage": st, "mass": mass, "x": xc,
                                      "inertia": {"shape": "cylinder", "radius": ri, "length": Ls}, "fill": fill})
                        tanks.append((nm, role, fill))
                else:
                    nm = uniq(f"{c['name']} grain")
                    parts.append({"name": nm, "kind": "propellant", "stage": st, "mass": vol * pp["density"],
                                  "x": p["xBase"] + L / 2, "inertia": {"shape": "cylinder", "radius": ri, "length": L},
                                  "fill": fill})
                    tanks.append((nm, "propellant", fill))
        elif c["type"] == "payload":
            parts.append({"name": uniq(c["name"]), "kind": "payload", "stage": st, "mass": c["mass"],
                          "x": p["xBase"] + L / 2, "inertia": {"shape": "cylinder", "radius": r, "length": L}})
        elif c["type"] == "engine":
            parts.append({"name": uniq(c["name"]), "kind": "structure", "stage": st, "mass": c["mass"],
                          "x": p["xBase"] + 0.6 * L, "inertia": {"shape": "cylinder", "radius": 0.6 * r, "length": L},
                          "engine": c, "nozzle_x": p["xBase"]})
        elif c["type"] == "fins":
            tip = c.get("tip", 0.0)
            area = (c["root"] + tip) / 2 * c["span"]
            m_one = area * c["thickness"] / 1000 * rho
            rc = p["hostRadius"] + c["span"] * (c["root"] + 2 * tip) / (3 * (c["root"] + tip))
            ar = c["span"] ** 2 / area
            cn = 2 * PI * ar / (2 + math.sqrt(4 + ar * ar))
            mac = (c["root"] + tip) / 2
            for k in range(int(c["count"])):
                a = 2 * PI * k / c["count"]
                nm = uniq(f"{c['name']} {k + 1}")
                fins.append(nm)
                parts.append({"name": nm, "kind": "fin", "stage": st, "mass": m_one,
                              "x": p["xBase"] + c["root"] - 0.25 * mac,
                              "yz": [rc * math.cos(a), rc * math.sin(a)],
                              "inertia": {"shape": "box", "size": [c["root"], c["span"], c["thickness"] / 1000]},
                              "fin": {"normal": [0.0, round(-math.sin(a), 12), round(math.cos(a), 12)],
                                      "chord": mac, "span": c["span"], "cn_alpha": cn, "cant_sign": 1}})

    def full_mass(q):
        return q["mass"] * (q.get("fill", 1.0) if q["kind"] == "propellant" else 1.0)
    M0 = sum(full_mass(q) for q in parts)
    x0 = sum(full_mass(q) * q["x"] for q in parts) / M0        # initial CM: body origin
    length = max(p["xTop"] for p in pos if p is not None)

    # the core (receives the CM-offset parameter) is a top-stage payload, else the top stage's heaviest part
    cand = [q for q in parts if q["stage"] == top and q["kind"] in ("payload", "structure")]
    core = max(cand, key=lambda q: (q["kind"] == "payload", q["mass"]))
    components = []
    for q in parts:
        c = {"name": q["name"], "type": "core" if q is core else q["kind"], "mass": round(q["mass"], 6),
             "position": [round(q["x"] - x0, 6), *(q.get("yz") or [0.0, 0.0])], "inertia": q["inertia"]}
        if q["kind"] == "fin":
            c["fin"] = q["fin"]
            c["joint_strength"] = "fin_strength"
        if q["stage"] < top and q is not core:
            c["stage"] = q["stage"]
        elif q["kind"] == "propellant" and top > 1:
            c["stage"] = q["stage"]
        components.append(c)

    # ---- engines
    def stage_engine(k):
        es = [q for q in parts if q.get("engine") and q["stage"] == k]
        F = sum(q["engine"]["thrust"] * 1000 for q in es)
        isp = F / sum(q["engine"]["thrust"] * 1000 / q["engine"]["isp"] for q in es)
        noz = min(q["nozzle_x"] for q in es) - x0
        return F, isp, noz
    F1, isp1, noz1 = stage_engine(stages[0])
    ratio = pp["isp_vac"] / pp["isp_sl"]
    upper = []
    for k in stages[1:]:
        F, isp, noz = stage_engine(k)
        upper.append({"stage": k, "thrust": F, "isp_vac": isp, "isp_sl": round(isp / ratio, 3),
                      "exit_pressure_kpa": 5.0, "nozzle": [round(noz, 6), 0.0, 0.0]})
    # stage numbers must run 1, 2, …: renumber if the designer skipped some
    renum = {k: i + 1 for i, k in enumerate(stages)}
    for c in components:
        if "stage" in c:
            c["stage"] = renum[c["stage"]]
    for u in upper:
        u["stage"] = renum[u["stage"]]

    r_max = max(c.get("diameter", 0.0) for c in comps if c["type"] != "fins") / 2
    nose = next(((c, p) for c, p in zip(comps, pos) if c["type"] == "nose"), None)
    cp_x = (nose[1]["xTop"] - 0.466 * nose[0]["length"] - x0) if nose else (length - x0)
    # roll inertia (smallest axis) bounds the rate-damper gain: k·dt/Ixx ≪ 2 keeps the explicit step stable
    Ixx = sum(full_mass(q) * (0.5 * q["inertia"]["radius"] ** 2 if q["inertia"]["shape"] == "cylinder"
                              else sum(v * v for v in q.get("yz", [0.0, 0.0]))) for q in parts)
    torque = 0.05 * F1 * abs(noz1)                                 # ≈ 3° of thrust vector on the nozzle-to-CM arm
    doc = {
        "schema": "mergen.design/1", "kind": "rocket", "name": name,
        "label": label or design.get("name") or name,
        "description": "Converted from the 3D scene designer (config/visual_design.py): "
                       f"{len(stages)} stage(s), {prop_name}, {M0 / 1000:.1f} t at lift-off.",
        "params": {"control_torque_max": round(torque, 3), "pitch_kick_deg": 1.0, "fin_strength": 2e5},
        "engine": {"thrust": F1, "isp": isp1, "nozzle": [round(noz1, 6), 0.0, 0.0], "direction": [1.0, 0.0, 0.0]},
        "aero": {"ref_area": PI * r_max * r_max, "cd": 0.35, "cp": [round(cp_x, 6), 0.0, 0.0]},
        "geometry": {"nose_x": round(length - x0, 6), "length": length, "rail_m": max(length, 10.0),
                     **({"nose_length": nose[0]["length"],
                         "nose_moment_max": round(nose_moment_allowable(nose[0]["diameter"], nose[0]["wall"], nose[0]["material"]), 3)}
                        if nose and nose[0].get("material") in YIELD_MPA else {})},
        "control": {"mode": "gravity_turn", "natural_frequency": 2.5, "damping": 0.7, "steer_after_mps": 60.0, "rate_damper_gain": round(max(2.0 * Ixx, 1.0), 3)},
        "mission": {"t_end": 600.0, "dt": 0.05},
        "components": components,
        "propulsion": {
            "propellant": prop_name, "isp_sl": isp1, "isp_vac": round(isp1 * ratio, 3),
            "throttle": {"min": 1.0} if pp["type"] == "solid" else {"min": 0.6, "max_q_kpa": 40.0, "max_g": 5.0},
            "slosh": pp["type"] != "solid",
            "tanks": [{"component": n, "role": r, "load_fraction": max(f, 1e-6)} for n, r, f in tanks],
            "stages": upper, "stage_delay_s": 2.0,
        },
    }
    # separations: the top-stage nose cone covering a payload is its fairing (two halves, off above the
    # air); the payload is the satellite, released after orbit insertion; stages part on springs
    sat = [q["name"] for q in parts if q["kind"] == "payload" and q["stage"] == top]
    sep = {"stage_dv_mps": 1.0, "ignition_delay_s": 2.0 if upper else 0.0}
    if sat and core["kind"] == "payload":
        noses = [q["name"] for q in parts if q["stage"] == top and q["kind"] == "structure" and q.get("nose")]
        if noses:
            sep["fairing"] = {"parts": noses, "alt_km": 110.0, "q_max_kpa": 0.1, "dv_mps": 2.0, "pieces": 2}
        # what stays in orbit after deployment (physics/orbiter.py): a station module or a satellite
        from physics.orbiter import payload_kind
        pays = [c for c in comps if c.get("type") == "payload" and int(c.get("stage", 1) or 1) == top]
        kind = "station" if any(payload_kind(c.get("name", "")) == "station" for c in pays) \
            or payload_kind(design.get("name", "")) == "station" else "satellite"
        sep["payload"] = {"parts": sat, "delay_s": 10.0, "dv_mps": 0.6, "observe_s": 20.0, "kind": kind,
                          "diameter_m": max((float(c["diameter"]) for c in pays), default=1.0),
                          "name": str(pays[0].get("name") or "Uydu") if pays else "Uydu"}
    if upper or "payload" in sep:
        doc["separation"] = sep
    if chutes:
        doc["recovery"] = recovery_section(chutes)
        if not upper and pp["type"] == "solid":
            # a single-stage solid rocket with parachutes is a model / sounding rocket: passive and
            # fin-stabilised off a short rail at 85° (like designs/presets/high_school_model_rocket.json),
            # not steered through a gravity turn; it comes back down, so the run lasts to touchdown
            doc["params"].update(control_torque_max=0.0, pitch_kick_deg=5.0)
            doc["control"] = {"rate_damper_gain": 0.0}
            doc["geometry"]["rail_m"] = round(max(1.5, 1.2 * length), 3)
            doc["mission"]["t_end"] = 900.0
    if pp["type"] == "solid":
        del doc["propulsion"]["throttle"]
    if not upper:
        del doc["propulsion"]["stages"]
    return doc


def recovery_section(bays) -> dict:
    """physics recovery section (physics/crew.py RecoveryStage) from the designer's recovery bays:
    apogee stages first, then by deployment altitude, highest first (the order they open)."""
    stages, used = [], set()
    for c in bays:
        g = {**RECOVERY_DEFAULTS, **{k: v for k, v in c.items() if v is not None}}
        name = base = _slug(c.get("name") or "chute") or "chute"
        k = 2
        while name in used:
            name, k = f"{base}_{k}", k + 1
        used.add(name)
        st = {"name": name, "label": str(c.get("name") or "Paraşüt"),
              "cd_area_m2": round(float(g["cd"]) * PI * (float(g["chuteDiameter"]) / 2) ** 2, 6),
              "deploy": "apogee" if not g["deployAltM"] else {"altitude_m": float(g["deployAltM"])},
              "inflation_s": float(g["inflationS"])}
        if g.get("maxQkPa"):
            st["max_q_kpa"] = float(g["maxQkPa"])
        stages.append(st)
    stages.sort(key=lambda s: (s["deploy"] != "apogee", -(s["deploy"]["altitude_m"] if s["deploy"] != "apogee" else 0)))
    return {"safe_touchdown_mps": SAFE_TOUCHDOWN_MPS, "hard_impact_mps": HARD_IMPACT_MPS, "stages": stages}


# ---- physics design → scene model (the reverse direction, for drawing only) ---------------------

_VIS_PROPELLANT = {"lox_rp1": "lox-rp1", "lox_ch4": "lox-ch4", "lox_lh2": "lox-lh2", "n2o4_udmh": "n2o4-udmh",
                   "lox-rp1": "lox-rp1", "lox-ch4": "lox-ch4", "lox-lh2": "lox-lh2", "n2o4-udmh": "n2o4-udmh"}


def to_visual_design(d, mass_kg: float | None = None) -> dict | None:
    """A scene-designer model (visuals/src/design) of a physics rocket design (a loaded
    config Design), so the 3D scene draws the vehicle that is actually flown. Drawing only: the
    stack keeps the physics length, diameter (aero reference area), propellant grain/tank spans,
    nozzle and fin geometry; wall thicknesses and materials are representative. Components are
    listed nose first. ``mass_kg``: the lift-off mass to report (the drawing's own estimate is not
    the physics mass). Returns None for non-rocket designs."""
    if getattr(d, "kind", None) != "rocket":
        return None
    g, aero, eng = d.section("geometry"), d.section("aero"), d.section("engine")
    L = float(g["length"])
    top = float(g["nose_x"])
    base = top - L
    D = 2.0 * math.sqrt(float(aero["ref_area"]) / math.pi)
    prop = d.section("propulsion") or {}
    fuel = _VIS_PROPELLANT.get(str(prop.get("propellant", "")).lower(), "apcp" if not prop else "lox-rp1")
    stage = lambda c: int(c.get("stage", 1) or 1)          # noqa: E731

    nose_L = min(max(2.5 * D, 0.12 * L), 0.3 * L)
    noz = float(eng.get("nozzle", [base])[0]) if eng else base
    eng_L = min(max(noz - base, 0.06 * L, 0.5 * D), 0.15 * L)
    lo_lim, hi_lim = base + eng_L, top - nose_L                  # the space between nozzle and nose

    spans = []                                                   # propellant grains / tanks, top first
    for c in d.components("propellant"):
        inn = c.get("inertia", {})
        ln = float(inn.get("length", 0.3 * L)) if inn.get("shape") == "cylinder" else 0.3 * L
        x = float(c["position"][0])
        a, b = max(x - ln / 2, lo_lim), min(x + ln / 2, hi_lim)
        if b - a > 0.02 * L:
            spans.append((b, a, c))
    spans.sort(key=lambda s: -s[0])

    wall = max(round(D * 2.0, 2), 1.0)                           # mm, ~0.2 % of the diameter
    comps = [{"type": "nose", "name": "Burun konisi", "stage": max([stage(c) for c in d.components()] or [1]),
              "length": round(nose_L, 4), "diameter": round(D, 4), "wall": wall, "material": "gfrp" if D < 0.5 else "cfrp"}]
    cursor = hi_lim
    # parachutes: recovery bays under the nose, in the free tube above the propellant
    rstages = (d.section("recovery") or {}).get("stages") or []
    if rstages:
        free = cursor - (spans[0][0] if spans else lo_lim)
        bay = min(0.12 * L, free / len(rstages))
        if bay > 0.02 * L:
            for s in rstages:
                cd = 1.5
                dep = s.get("deploy", "apogee")
                comps.append({"type": "recovery", "name": s.get("label") or s["name"], "stage": comps[0]["stage"],
                              "length": round(bay, 4), "diameter": round(D, 4), "wall": wall, "material": "gfrp",
                              "chuteDiameter": round(2 * math.sqrt(float(s["cd_area_m2"]) / (cd * math.pi)), 3), "cd": cd,
                              "chuteMass": 0.0, "deployAltM": 0.0 if dep == "apogee" else float(dep["altitude_m"]),
                              "maxQkPa": s.get("max_q_kpa"), "inflationS": float(s.get("inflation_s", 1.0)),
                              "physicsName": s["name"]})
                cursor -= bay

    def body(upto, st, name="Gövde"):
        if cursor - upto > 1e-3:
            comps.append({"type": "body", "name": name, "stage": st, "length": round(cursor - upto, 4),
                          "diameter": round(D, 4), "wall": wall, "material": "al2219"})

    for b, a, c in spans:
        if b < cursor - 1e-3:
            body(b, stage(c))
        b = min(b, cursor)
        if b - a <= 1e-3:
            continue
        comps.append({"type": "tank", "name": c.get("name", "yakıt"), "stage": stage(c), "length": round(b - a, 4),
                      "diameter": round(D, 4), "wall": wall, "material": "al2219", "propellant": fuel,
                      "fill": 100, "pressureBar": 60 if fuel == "apcp" else 3})
        cursor = a
    body(lo_lim, 1, "Kuyruk gövdesi")
    cursor = lo_lim

    fins = d.components("fin")
    if fins:
        f = fins[0]
        size = f.get("inertia", {}).get("size", [0, 0, 0.005])
        chord, span = float(f["fin"]["chord"]), float(f["fin"]["span"])
        comps.append({"type": "fins", "name": "Kanatçıklar", "stage": stage(f), "count": len(fins),
                      "root": round(chord, 4), "tip": round(0.5 * chord, 4), "span": round(span, 4),
                      "thickness": round(max(float(size[2]) * 1000, 1.0), 2), "material": "al2219"})
    comps.append({"type": "engine", "name": "Motor / lüle", "stage": 1, "length": round(eng_L, 4),
                  "diameter": round(0.8 * D, 4), "mass": 1.0, "material": "ss304l",
                  "thrust": float(eng.get("thrust", 1.0)) / 1000 if eng else 1.0, "isp": float(eng.get("isp", 200)) if eng else 200})
    return {"name": d.summary().get("label") or d.name, "components": comps, "source": "physics",
            "lengthM": L, "massKg": mass_kg}
