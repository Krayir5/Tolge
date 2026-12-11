"""Design-file schema ``mergen.design/1`` and its validator.

One schema covers rockets, satellites and stations. SI units throughout
(kg, m, N, s, W, K). Body axes are those of the physics code: rocket x = nose,
satellite x = boresight, station x = ram / z = nadir.

Top level::

    schema: mergen.design/1          (required)
    kind: rocket | satellite | station
    name: lower_case_id              (required; file stem by convention)
    label, description: text
    extends: <preset name or path>   (custom files: start from another design)
    params: {<design parameter>: number}     defaults of the kind's design dataclass
    ui_ranges: {<parameter>: [min, max, step]}
    components: [component, ...]

    rocket:    engine {thrust, isp, nozzle[3], direction[3]}, aero {ref_area, cd, cp[3]},
               geometry {nose_x, length}, control {rate_damper_gain},
               mission {t_end, dt, hazards: [hazard]}, crew {...}, recovery {stages: [...]}

Crew (rockets)::

    crew:
      crew_mode: crewed | uncrewed          (uncrewed: passengers are ignored entirely)
      impact_injury_mps, impact_fatal_mps   touchdown / collision speed thresholds (m/s)
      passengers:
        - name, mass_kg, pos_m[3]           seat position (body frame, m); adds a part (parallel axis)
          g_tol_max                         fatal sustained felt load (g, |a|/g0)
          g_dose_limit                      fatal cumulative dose ∫ max(0, n − 1 g) dt (g·s)
          g_injury, dose_injury             injury thresholds (default 70 % of the fatal ones)
          g_pulse_max                       fatal short-pulse load from impacts (g, default 40)
          inertia                           optional, default seated occupant box 0.5 × 0.45 × 0.9 m

    recovery: {stages: [{name, cd_area_m2, deploy: apogee | {altitude_m: h}, inflation_s}]}
    hazard:   {name, center_enu[3] (m from the pad), radius_m, near_miss_m, velocity_enu[3]}
    station:   ports {<name>: {point[3], normal[3]}}, thruster {x}

Component::

    name, mass, position[3], inertia      (required)
    type             kind-specific role (see COMPONENT_TYPES); "propellant" marks propellant
    joint_strength   N, detachment threshold (absent / null = welded, cannot detach)
    fin              rocket fins: {normal[3], chord, span, cn_alpha, cant_sign: ±1}
    drag_area, drag_centroid[3]                 station ram-facing area (m²)
    sun_area, sun_centroid[3], reflectivity     satellite sun-facing area (m²)
    draw             {lx, ly} footprint for the 2-D views (m)

    inertia: {shape: cylinder, radius, length}  axis = body x
             {shape: box, size: [x, y, z]}
             {shape: sphere, radius} | {shape: point} | {tensor: 3×3 about the part CM}

Numbers that are design parameters may instead name the parameter
(``joint_strength: fin_strength``) or scale it (``{param: array_area, scale: 0.6366}``);
they then follow fault injection and parameter fitting.

In a file with ``extends``, components are merged by name: same name → listed
fields replace the base ones, ``remove: true`` → deleted, new name → appended.
``params``, ``ui_ranges``, ``engine``, ``aero``… are merged key by key.
"""
from __future__ import annotations

import difflib
import math
import re
from dataclasses import fields

SCHEMA_ID = "mergen.design/1"
KINDS = ("rocket", "satellite", "station")
NAME_RE = re.compile(r"^[a-z0-9][a-z0-9_\-]{0,63}$")

COMPONENT_TYPES = {
    "rocket": {"core", "propellant", "fin", "payload", "structure"},
    "satellite": {"body", "array", "antenna", "door", "payload", "structure"},
    "station": {"module", "truss", "array", "radiator", "propellant", "structure"},
}
COMPONENT_KEYS = {"name", "type", "mass", "position", "inertia", "joint_strength", "fin", "drag_area",
                  "drag_centroid", "sun_area", "sun_centroid", "reflectivity", "draw", "note"}
KIND_COMPONENT_KEYS = {"rocket": {"fin"}, "station": {"drag_area", "drag_centroid"},
                       "satellite": {"sun_area", "sun_centroid", "reflectivity"}}
COMMON_TOP = {"schema", "kind", "name", "label", "description", "extends", "params", "ui_ranges", "components",
              "environment"}
KIND_TOP = {"rocket": {"engine", "aero", "geometry", "control", "mission", "crew", "recovery"},
            "satellite": set(), "station": {"ports", "thruster"}}

# design-parameter sign rules (everything else with a positive default must be > 0)
SIGNED_PARAMS = {"fin_cant_deg", "cm_offset_y", "thrust_misalign_deg", "launch_lat_deg", "atm_delta_T",
                 "pitch_kick_deg", "beta_deg", "truss_cte", "thruster_offset_z", "crew_mass_kg"}
ZERO_OK_PARAMS = {"control_torque_max", "heater_max_w", "instrument_dissipation_w", "base_load_w",
                  "test_window_load_w", "snap_torque", "acq_error_deg", "mli_conductance", "reboost_thrust",
                  "radiator_alpha", "cabin_heater_max_w", "inclination_deg", "inclination", "body_cd_scale",
                  "fin_cn_alpha_scale"}
FRACTION_PARAMS = {"array_eff", "array_cos", "shell_alpha", "shell_eps", "radiator_eps", "radiator_alpha",
                   "albedo", "array_degradation"}


class DesignError(ValueError):
    """Invalid design file; ``problems`` lists every issue as 'path: message'."""

    def __init__(self, source: str, problems: list[str], what: str = "design"):
        self.source, self.problems = source, list(problems)
        head = f"{source}: invalid {what} ({len(problems)} problem{'s' * (len(problems) != 1)})"
        super().__init__(head + "".join(f"\n  - {p}" for p in problems))


def param_fields(kind: str) -> dict:
    """Design-parameter names and dataclass defaults of a kind (imported lazily: no cycle)."""
    if kind == "rocket":
        from physics.scenario import DesignParams as cls
    elif kind == "satellite":
        from physics.satellite.model import SatDesign as cls
    elif kind == "station":
        from physics.station.config import StationDesign as cls
    else:
        raise KeyError(kind)
    return {f.name: f.default for f in fields(cls) if f.name != "preset"}


def hint(name, known) -> str:
    """' — did you mean …?' for a near miss, else the full list of known names."""
    close = difflib.get_close_matches(str(name), list(known), n=3, cutoff=0.6)
    if close:
        return f" — did you mean {', '.join(close)}?"
    return f" (known: {', '.join(sorted(known))})"


def is_number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


class Validator:
    def __init__(self, doc: dict):
        self.doc, self.problems = doc, []
        self.kind = doc.get("kind") if isinstance(doc, dict) else None
        self.params = {}

    def err(self, path, msg):
        self.problems.append(f"{path}: {msg}")

    # ---- scalars ------------------------------------------------------------
    def number(self, path, v, *, gt=None, ge=None, le=None, ref_ok=False, required=True):
        if v is None:
            if required:
                self.err(path, "is required")
            return False
        if ref_ok and isinstance(v, (str, dict)):
            return self.ref(path, v)
        if not is_number(v):
            self.err(path, f"must be a number (got {v!r})")
            return False
        if not math.isfinite(v):
            self.err(path, f"must be finite (got {v})")
            return False
        if gt is not None and not v > gt:
            self.err(path, f"must be > {gt:g} (got {v:g})")
        elif ge is not None and not v >= ge:
            self.err(path, f"must be ≥ {ge:g} (got {v:g})")
        elif le is not None and not v <= le:
            self.err(path, f"must be ≤ {le:g} (got {v:g})")
        return True

    def ref(self, path, v):
        """Parameter reference: 'name' or {param: name, scale: k}."""
        if isinstance(v, dict):
            extra = set(v) - {"param", "scale"}
            if extra:
                self.err(path, f"unknown keys {sorted(extra)} in parameter reference")
            name = v.get("param")
            if "scale" in v:
                self.number(path + ".scale", v["scale"], gt=0)
        else:
            name = v
        if not isinstance(name, str) or name not in self.params:
            self.err(path, f"refers to unknown design parameter {name!r}{hint(name, self.params)}")
            return False
        return True

    def vec3(self, path, v, required=True, nonzero=False):
        if v is None:
            if required:
                self.err(path, "is required")
            return
        if not isinstance(v, list) or len(v) != 3:
            self.err(path, f"must be a list of 3 numbers (got {v!r})")
            return
        ok = all(self.number(f"{path}[{i}]", x) for i, x in enumerate(v))
        if ok and nonzero and not any(x != 0 for x in v):
            self.err(path, "must not be the zero vector")

    def mapping(self, path, v, allowed=None, required=True):
        if v is None:
            if required:
                self.err(path, "is required")
            return False
        if not isinstance(v, dict):
            self.err(path, f"must be a mapping (got {type(v).__name__})")
            return False
        if allowed is not None:
            for k in sorted(set(v) - set(allowed)):
                self.err(f"{path}.{k}" if path else k, "unknown key" + hint(k, allowed).replace("(known:", "(allowed:"))
        return True

    # ---- document -----------------------------------------------------------
    def run(self):
        d = self.doc
        if not isinstance(d, dict):
            self.err("(document)", "must be a mapping at the top level")
            return self.problems
        if d.get("schema") != SCHEMA_ID:
            self.err("schema", f"must be {SCHEMA_ID!r} (got {d.get('schema')!r})")
        if self.kind not in KINDS:
            self.err("kind", f"must be one of {', '.join(KINDS)} (got {self.kind!r})")
            return self.problems
        name = d.get("name")
        if not isinstance(name, str) or not NAME_RE.match(name):
            self.err("name", f"must be a lower-case id [a-z0-9_-] (got {name!r})")
        for k in ("label", "description"):
            if k in d and not isinstance(d[k], str):
                self.err(k, "must be text")
        self.mapping("", d, COMMON_TOP | KIND_TOP[self.kind])
        self._params()
        self._components()
        getattr(self, f"_{self.kind}")()
        self._environment()
        return self.problems

    def _environment(self):
        """environment: {weather, space_weather: preset name | file | inline mapping,
        weather_limits, space_weather_limits: design envelope}."""
        e = self.doc.get("environment")
        keys = {"weather", "space_weather", "weather_limits", "space_weather_limits"}
        if not self.mapping("environment", e, keys, required=False):
            return
        from physics import environment as env
        for k, kind in (("weather", "weather"), ("space_weather", "space_weather")):
            v = e.get(k)
            if v is None:
                continue
            if isinstance(v, dict):
                try:
                    env.resolve(v, f"environment.{k}", kind)       # own keys, then the extends chain
                except DesignError as exc:
                    for prob in exc.problems:
                        self.err(f"environment.{k}.{prob.split(': ', 1)[0]}", prob.split(": ", 1)[1])
            elif not isinstance(v, str) or not v:
                self.err(f"environment.{k}", f"must be a preset name, a file path or a mapping (got {v!r})")
        for k, defaults in (("weather_limits", env.WEATHER_LIMITS), ("space_weather_limits", env.SPACE_WEATHER_LIMITS)):
            lim = e.get(k)
            if not self.mapping(f"environment.{k}", lim, set(defaults), required=False):
                continue
            for key, val in lim.items():
                path = f"environment.{k}.{key}"
                if key not in defaults:
                    continue                                  # reported as an unknown key above
                if isinstance(defaults[key], bool):
                    if not isinstance(val, bool):
                        self.err(path, f"must be true or false (got {val!r})")
                elif isinstance(defaults[key], list):
                    if not (isinstance(val, list) and len(val) == 2 and all(is_number(x) for x in val)) \
                            or not val[0] <= val[1]:
                        self.err(path, f"must be [low, high] with low ≤ high (got {val!r})")
                else:
                    self.number(path, val, gt=0)

    def _params(self):
        known = param_fields(self.kind)
        self.params = dict(known)
        p = self.doc.get("params", {})
        if not self.mapping("params", p, required=False):
            return
        for k, v in p.items():
            path = f"params.{k}"
            if k not in known:
                self.err(path, f"unknown design parameter for a {self.kind}{hint(k, known)}")
                continue
            if not self.number(path, v):
                continue
            default = known[k]
            if k in FRACTION_PARAMS:
                self.number(path, v, ge=0, le=1)
            if k in SIGNED_PARAMS or not (is_number(default) and default > 0):
                continue
            self.number(path, v, ge=0) if k in ZERO_OK_PARAMS else self.number(path, v, gt=0)
        r = self.doc.get("ui_ranges", {})
        if self.mapping("ui_ranges", r, required=False):
            for k, v in r.items():
                path = f"ui_ranges.{k}"
                if k not in known:
                    self.err(path, "unknown design parameter")
                elif not (isinstance(v, list) and len(v) == 3 and all(is_number(x) and math.isfinite(x) for x in v)):
                    self.err(path, f"must be [min, max, step] (got {v!r})")
                elif not (v[0] < v[1] and v[2] > 0):
                    self.err(path, f"needs min < max and step > 0 (got {v!r})")

    def _inertia(self, path, v):
        if not self.mapping(path, v):
            return
        if "tensor" in v:
            self.mapping(path, v, {"tensor"})
            T = v["tensor"]
            if not (isinstance(T, list) and len(T) == 3 and all(isinstance(r, list) and len(r) == 3 for r in T)):
                self.err(path + ".tensor", "must be a 3×3 list of numbers")
                return
            if not all(self.number(f"{path}.tensor[{i}][{j}]", T[i][j]) for i in range(3) for j in range(3)):
                return
            if any(abs(T[i][j] - T[j][i]) > 1e-9 * max(1.0, abs(T[i][j])) for i in range(3) for j in range(3)):
                self.err(path + ".tensor", "must be symmetric")
                return
            import numpy as np
            ev = np.linalg.eigvalsh(np.array(T, float))
            tol = 1e-9 * max(1.0, float(ev.max()))
            if ev.min() < -tol:
                self.err(path + ".tensor", f"must be positive semi-definite (eigenvalues {ev.round(6).tolist()})")
            elif ev[0] + ev[1] < ev[2] - tol:
                self.err(path + ".tensor", "violates the triangle inequality of principal moments (not a physical body)")
            return
        shape = v.get("shape")
        need = {"cylinder": {"radius", "length"}, "box": {"size"}, "sphere": {"radius"}, "point": set()}
        if shape not in need:
            self.err(path + ".shape", f"must be one of cylinder, box, sphere, point, or give 'tensor' (got {shape!r})")
            return
        self.mapping(path, v, need[shape] | {"shape"})
        for k in need[shape] - {"size"}:
            self.number(f"{path}.{k}", v.get(k), gt=0)
        if shape == "box":
            s = v.get("size")
            if not (isinstance(s, list) and len(s) == 3):
                self.err(path + ".size", f"must be [x, y, z] (got {s!r})")
            else:
                for i, x in enumerate(s):
                    self.number(f"{path}.size[{i}]", x, gt=0)

    def _components(self):
        comps = self.doc.get("components")
        if not isinstance(comps, list) or not comps:
            self.err("components", "must be a non-empty list")
            return
        types = COMPONENT_TYPES[self.kind]
        allowed = COMPONENT_KEYS - set().union(*KIND_COMPONENT_KEYS.values()) | KIND_COMPONENT_KEYS[self.kind]
        seen = set()
        for i, c in enumerate(comps):
            path = f"components[{i}]"
            name = c.get("name") if isinstance(c, dict) else None
            if isinstance(name, str) and name:
                path = f"components[{i}] ({name})"
            if not self.mapping(path, c, allowed):
                continue
            if isinstance(name, str) and name:
                if name in seen:
                    self.err(path + ".name", "duplicate component name")
                seen.add(name)
            else:
                self.err(path + ".name", "is required (non-empty text)")
            t = c.get("type", "structure")
            if t not in types:
                self.err(path + ".type", f"must be one of {', '.join(sorted(types))} for a {self.kind} (got {t!r})")
            self.number(path + ".mass", c.get("mass"), gt=0, ref_ok=True)
            self.vec3(path + ".position", c.get("position"))
            self._inertia(path + ".inertia", c.get("inertia"))
            if c.get("joint_strength") is not None:
                if t == "propellant":
                    self.err(path + ".joint_strength", "propellant cannot detach")
                self.number(path + ".joint_strength", c["joint_strength"], gt=0, ref_ok=True)
            if "fin" in c:
                if t != "fin":
                    self.err(path + ".fin", "only components of type 'fin' carry fin aerodynamics")
                f = c["fin"]
                if self.mapping(path + ".fin", f, {"normal", "chord", "span", "cn_alpha", "cant_sign"}):
                    self.vec3(path + ".fin.normal", f.get("normal"), nonzero=True)
                    for k in ("chord", "span", "cn_alpha"):
                        self.number(f"{path}.fin.{k}", f.get(k), gt=0)
                    if f.get("cant_sign") not in (-1, 1):
                        self.err(path + ".fin.cant_sign", f"must be +1 or -1 (got {f.get('cant_sign')!r})")
            elif t == "fin":
                self.err(path + ".fin", "is required for a fin (normal, chord, span, cn_alpha, cant_sign)")
            if "drag_area" in c:
                self.number(path + ".drag_area", c["drag_area"], ge=0, ref_ok=True)
            if "sun_area" in c:
                self.number(path + ".sun_area", c["sun_area"], ge=0, ref_ok=True)
            if "reflectivity" in c:
                self.number(path + ".reflectivity", c["reflectivity"], ge=0, le=1)
            for k in ("drag_centroid", "sun_centroid"):
                if k in c:
                    self.vec3(f"{path}.{k}", c[k])
            if "draw" in c and self.mapping(path + ".draw", c["draw"], {"lx", "ly"}):
                for k in ("lx", "ly"):
                    self.number(f"{path}.draw.{k}", c["draw"].get(k), gt=0)

    def _count(self, t):
        return sum(isinstance(c, dict) and c.get("type", "structure") == t for c in self.doc.get("components") or [])

    def _rocket(self):
        d = self.doc
        e = d.get("engine")
        if self.mapping("engine", e, {"thrust", "isp", "nozzle", "direction"}):
            self.number("engine.thrust", e.get("thrust"), gt=0)
            self.number("engine.isp", e.get("isp"), gt=0)
            self.vec3("engine.nozzle", e.get("nozzle"))
            self.vec3("engine.direction", e.get("direction"), nonzero=True)
        a = d.get("aero")
        if self.mapping("aero", a, {"ref_area", "cd", "cp"}):
            self.number("aero.ref_area", a.get("ref_area"), gt=0)
            self.number("aero.cd", a.get("cd"), ge=0)
            self.vec3("aero.cp", a.get("cp"))
        g = d.get("geometry")
        if self.mapping("geometry", g, {"nose_x", "length", "rail_m"}):
            self.number("geometry.nose_x", g.get("nose_x"))
            self.number("geometry.length", g.get("length"), gt=0)
            if "rail_m" in g:
                self.number("geometry.rail_m", g["rail_m"], gt=0)
        if self.mapping("control", d.get("control"), {"rate_damper_gain"}, required=False):
            self.number("control.rate_damper_gain", d["control"].get("rate_damper_gain"), ge=0)
        m = d.get("mission")
        if self.mapping("mission", m, {"t_end", "dt", "hazards"}, required=False):
            if "t_end" in m:
                self.number("mission.t_end", m.get("t_end"), gt=0)
            if "dt" in m:
                self.number("mission.dt", m.get("dt"), gt=0, le=0.2)
            self._hazards("mission.hazards", m.get("hazards", []))
        self._crew()
        self._recovery()
        if self._count("core") != 1:
            self.err("components", f"a rocket needs exactly one component of type 'core' (found {self._count('core')})")
        if self._count("propellant") < 1:
            self.err("components", "a rocket needs at least one component of type 'propellant'")

    def _hazards(self, path, hz):
        if not isinstance(hz, list):
            self.err(path, "must be a list")
            return
        names = set()
        for i, h in enumerate(hz):
            p = f"{path}[{i}]"
            if not self.mapping(p, h, {"name", "center_enu", "radius_m", "near_miss_m", "velocity_enu"}):
                continue
            if not isinstance(h.get("name"), str) or not h["name"]:
                self.err(p + ".name", "is required (non-empty text)")
            elif h["name"] in names:
                self.err(p + ".name", "duplicate hazard name")
            names.add(h.get("name"))
            self.vec3(p + ".center_enu", h.get("center_enu"))
            self.number(p + ".radius_m", h.get("radius_m"), gt=0)
            if "near_miss_m" in h:
                self.number(p + ".near_miss_m", h["near_miss_m"], ge=0)
            if "velocity_enu" in h:
                self.vec3(p + ".velocity_enu", h["velocity_enu"])

    def _crew(self):
        c = self.doc.get("crew")
        keys = {"crew_mode", "passengers", "impact_injury_mps", "impact_fatal_mps"}
        if not self.mapping("crew", c, keys, required=False):
            return
        mode = c.get("crew_mode", "crewed")
        if mode not in ("crewed", "uncrewed"):
            self.err("crew.crew_mode", f"must be 'crewed' or 'uncrewed' (got {mode!r})")
        for k in ("impact_injury_mps", "impact_fatal_mps"):
            if k in c:
                self.number(f"crew.{k}", c[k], gt=0)
        if all(is_number(c.get(k)) for k in ("impact_injury_mps", "impact_fatal_mps")) \
                and c["impact_injury_mps"] > c["impact_fatal_mps"]:
            self.err("crew.impact_injury_mps", "must not exceed impact_fatal_mps")
        pax = c.get("passengers", [])
        if not isinstance(pax, list):
            self.err("crew.passengers", "must be a list")
            return
        if mode == "crewed" and not pax:
            self.err("crew.passengers", "a crewed vehicle needs at least one passenger")
        comp_names = {x.get("name") for x in self.doc.get("components") or [] if isinstance(x, dict)}
        seen = set()
        allowed = {"name", "mass_kg", "pos_m", "g_tol_max", "g_dose_limit", "g_injury", "dose_injury",
                   "g_pulse_max", "inertia", "note"}
        for i, p in enumerate(pax):
            path = f"crew.passengers[{i}]"
            name = p.get("name") if isinstance(p, dict) else None
            if isinstance(name, str) and name:
                path += f" ({name})"
            if not self.mapping(path, p, allowed):
                continue
            if not (isinstance(name, str) and name):
                self.err(path + ".name", "is required (non-empty text)")
            elif name in seen or name in comp_names:
                self.err(path + ".name", "must be unique among passengers and components")
            seen.add(name)
            self.number(path + ".mass_kg", p.get("mass_kg"), gt=0)
            if is_number(p.get("mass_kg")) and p["mass_kg"] > 500:
                self.err(path + ".mass_kg", f"{p['mass_kg']:g} kg is not a person (max 500 kg incl. suit and seat)")
            self.vec3(path + ".pos_m", p.get("pos_m"))
            self.number(path + ".g_tol_max", p.get("g_tol_max"), gt=1)
            self.number(path + ".g_dose_limit", p.get("g_dose_limit"), gt=0)
            for k, ref in (("g_injury", "g_tol_max"), ("dose_injury", "g_dose_limit")):
                if k in p and self.number(f"{path}.{k}", p[k], gt=0) and is_number(p.get(ref)) and p[k] > p[ref]:
                    self.err(f"{path}.{k}", f"must not exceed {ref} ({p[ref]:g})")
            if "g_pulse_max" in p:
                self.number(path + ".g_pulse_max", p["g_pulse_max"], gt=1)
            if "inertia" in p:
                self._inertia(path + ".inertia", p["inertia"])

    def _recovery(self):
        r = self.doc.get("recovery")
        if not self.mapping("recovery", r, {"stages"}, required=False):
            return
        st = r.get("stages")
        if not isinstance(st, list) or not st:
            self.err("recovery.stages", "must be a non-empty list")
            return
        for i, s in enumerate(st):
            p = f"recovery.stages[{i}]"
            if not self.mapping(p, s, {"name", "cd_area_m2", "deploy", "inflation_s"}):
                continue
            if not isinstance(s.get("name"), str) or not s["name"]:
                self.err(p + ".name", "is required (non-empty text)")
            self.number(p + ".cd_area_m2", s.get("cd_area_m2"), gt=0)
            self.number(p + ".inflation_s", s.get("inflation_s", 1.0), ge=0)
            dep = s.get("deploy", "apogee")
            if isinstance(dep, dict):
                if self.mapping(p + ".deploy", dep, {"altitude_m"}):
                    self.number(p + ".deploy.altitude_m", dep.get("altitude_m"), gt=0)
            elif dep != "apogee":
                self.err(p + ".deploy", f"must be 'apogee' or {{altitude_m: h}} (got {dep!r})")

    def _satellite(self):
        if self._count("body") < 1:
            self.err("components", "a satellite needs at least one component of type 'body'")
        if self._count("array") < 1:
            self.err("components", "a satellite needs at least one solar array (type 'array')")

    def _station(self):
        d = self.doc
        ports = d.get("ports", {})
        if self.mapping("ports", ports, required=False):
            for k, p in ports.items():
                if self.mapping(f"ports.{k}", p, {"point", "normal"}):
                    self.vec3(f"ports.{k}.point", p.get("point"))
                    self.vec3(f"ports.{k}.normal", p.get("normal"), nonzero=True)
        t = d.get("thruster")
        if self.mapping("thruster", t, {"x"}):
            self.number("thruster.x", t.get("x"))
        for kind_, need in (("array", "a solar array"), ("radiator", "a radiator")):
            if self._count(kind_) < 1:
                self.err("components", f"a station needs at least {need} (type '{kind_}')")
        if self._count("propellant") != 1:
            self.err("components", f"a station needs exactly one 'propellant' component (found {self._count('propellant')})")


def validate(doc: dict, source: str = "<design>") -> None:
    problems = Validator(doc).run()
    if problems:
        raise DesignError(source, problems)
