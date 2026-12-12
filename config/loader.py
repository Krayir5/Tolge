"""Load, merge and validate design files; build mass-property parts from them.

    from config import load_design, list_designs
    d = load_design("station")                       # built-in preset by name
    d = load_design("designs/custom/my_station.json")  # or any file path
    d = load_design("my_station")                    # file stem in designs/custom/

Search order for a bare name: designs registered in memory (``register_design``),
``designs/presets/<name>.{json,yaml,yml}``, then ``designs/custom/``; extra folders can
be added with the ``MERGEN_DESIGN_PATH`` environment variable (``os.pathsep``-separated).
A custom file may not reuse a preset name; use ``extends`` to start from a preset.

Parsing is stdlib-only (json + the YAML subset in ``config.miniyaml``); results are
cached per file and modification time.
"""
from __future__ import annotations

import copy
import json
import os
import threading
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .miniyaml import YamlError
from .miniyaml import loads as yaml_loads
from .schema import COMPONENT_TYPES, KINDS, SCHEMA_ID, DesignError, validate

ROOT = Path(__file__).resolve().parent.parent / "designs"
PRESET_DIR = ROOT / "presets"
CUSTOM_DIR = ROOT / "custom"
EXTS = (".json", ".yaml", ".yml")
MAX_FILE_BYTES = 1 << 20          # 1 MiB: design files are small; refuse anything larger

_LOCK = threading.RLock()
_CACHE: dict = {}                  # (path, mtime_ns) -> Design
_REGISTRY: dict = {}               # name -> Design (in-memory, e.g. uploaded from the UI)


# ---------------------------------------------------------------- reading

def _reject_constant(tok):
    raise ValueError(f"{tok} is not allowed in design files (numbers must be finite)")


def read_file(path: Path) -> dict:
    path = Path(path)
    if path.suffix.lower() not in EXTS:
        raise DesignError(str(path), [f"unsupported file type {path.suffix!r} (use {', '.join(EXTS)})"])
    try:
        if path.stat().st_size > MAX_FILE_BYTES:
            raise DesignError(str(path), [f"file larger than {MAX_FILE_BYTES // 1024} KiB"])
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        raise DesignError(str(path), ["file not found"]) from None
    return parse_text(text, str(path), yaml=path.suffix.lower() != ".json")


def parse_text(text: str, source: str = "<text>", yaml: bool = False) -> dict:
    try:
        doc = yaml_loads(text) if yaml else json.loads(text, parse_constant=_reject_constant)
    except (json.JSONDecodeError, YamlError, ValueError) as exc:
        raise DesignError(source, [f"cannot parse: {exc}"]) from None
    if not isinstance(doc, dict):
        raise DesignError(source, ["top level must be a mapping"])
    return doc


# ---------------------------------------------------------------- lookup

def search_dirs() -> list[Path]:
    extra = [Path(p) for p in os.environ.get("MERGEN_DESIGN_PATH", "").split(os.pathsep) if p]
    return [PRESET_DIR, CUSTOM_DIR, *extra]


def _is_path(ref: str) -> bool:
    return any(sep in ref for sep in ("/", "\\")) or ref.lower().endswith(EXTS)


def find_file(name: str) -> Path | None:
    for d in search_dirs():
        for ext in EXTS:
            p = d / f"{name}{ext}"
            if p.is_file():
                return p
    return None


def preset_names() -> list[str]:
    return sorted({p.stem for ext in EXTS for p in PRESET_DIR.glob(f"*{ext}")})


# ---------------------------------------------------------------- merging (extends)

_MERGE_SECTIONS = ("params", "ui_ranges", "engine", "aero", "geometry", "control", "mission", "ports", "thruster",
                   "crew", "recovery", "environment", "propulsion")


def merge(base: dict, child: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in child.items():
        if k in ("extends",):
            continue
        if k == "components":
            out["components"] = _merge_components(out.get("components", []), v)
        elif k == "crew" and isinstance(v, dict) and isinstance(out.get(k), dict):
            c = {**out[k], **copy.deepcopy({x: y for x, y in v.items() if x != "passengers"})}
            if "passengers" in v:                  # merged by name like components
                c["passengers"] = _merge_components(out[k].get("passengers", []), v["passengers"])
            out[k] = c
        elif k in _MERGE_SECTIONS and isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = {**out[k], **copy.deepcopy(v)}
        else:
            out[k] = copy.deepcopy(v)
    return out


def _merge_components(base: list, child) -> list:
    if not isinstance(child, list):
        return child                      # validation reports the type error
    out = [dict(c) for c in base]
    index = {c.get("name"): i for i, c in enumerate(out)}
    removed = set()
    for c in child:
        if not isinstance(c, dict) or c.get("name") not in index:
            out.append(copy.deepcopy(c))
            continue
        i = index[c["name"]]
        if c.get("remove"):
            removed.add(i)
            continue
        out[i] = {**out[i], **copy.deepcopy({k: v for k, v in c.items() if k != "remove"})}
    return [c for i, c in enumerate(out) if i not in removed]


def resolve(doc: dict, source: str, _chain: tuple = ()) -> dict:
    """Follow ``extends`` (presets, files or registered designs) and merge."""
    parent = doc.get("extends")
    if parent is None:
        return {k: v for k, v in doc.items() if k != "extends"}
    if not isinstance(parent, str):
        raise DesignError(source, [f"extends: must be a design name or path (got {parent!r})"])
    if parent in _chain or len(_chain) > 8:
        raise DesignError(source, [f"extends: circular or too deep chain {' → '.join(_chain + (parent,))}"])
    base = load_design(parent, _chain=_chain + (doc.get("name", source),))
    if doc.get("kind", base.kind) != base.kind:
        raise DesignError(source, [f"kind: {doc.get('kind')!r} cannot extend the {base.kind} {base.name!r}"])
    merged = merge(base.doc, doc)
    merged.setdefault("kind", base.kind)
    merged["extends"] = base.name
    return merged


# ---------------------------------------------------------------- the design object

SEATED_OCCUPANT = {"shape": "box", "size": [0.5, 0.45, 0.9]}     # m, person in a seat (own CM inertia)


def inertia_tensor(spec: dict, mass: float) -> np.ndarray:
    from physics.mass_properties import box_inertia, cylinder_inertia
    if "tensor" in spec:
        return np.array(spec["tensor"], float)
    shape = spec["shape"]
    if shape == "cylinder":
        return cylinder_inertia(mass, spec["radius"], spec["length"])
    if shape == "box":
        return box_inertia(mass, *spec["size"])
    if shape == "sphere":
        return np.eye(3) * (0.4 * mass * spec["radius"] ** 2)
    return np.zeros((3, 3))


@dataclass(frozen=True, eq=False)
class Design:
    name: str
    kind: str
    label: str
    description: str
    source: str
    doc: dict = field(repr=False)
    is_preset: bool = False
    ref: str = ""            # what load_design() needs to find it again (name or absolute path)

    # -- params -----------------------------------------------------------------
    def params(self) -> dict:
        return dict(self.doc.get("params", {}))

    def section(self, key: str, default=None):
        return self.doc.get(key, {} if default is None else default)

    def components(self, type: str | None = None) -> list[dict]:
        return [c for c in self.doc["components"] if type is None or c.get("type", "structure") == type]

    def names(self, *types: str) -> tuple:
        return tuple(c["name"] for c in self.doc["components"] if c.get("type", "structure") in types)

    def component(self, name: str) -> dict:
        for c in self.doc["components"]:
            if c["name"] == name:
                return c
        raise KeyError(f"{self.name}: no component {name!r}")

    @staticmethod
    def value(v, params):
        """Resolve a number or a design-parameter reference against a design dataclass."""
        if v is None or isinstance(v, (int, float)):
            return None if v is None else float(v)
        if isinstance(v, str):
            return float(getattr(params, v))
        return float(v.get("scale", 1.0)) * float(getattr(params, v["param"]))

    # -- mass properties ----------------------------------------------------------
    def parts(self, params, joint_strength=None, offsets: dict | None = None):
        """physics Parts for the given design dataclass. ``joint_strength`` overrides the
        threshold of every detachable component; ``offsets`` shifts named positions."""
        from physics.mass_properties import Part
        out = []
        for c in self.doc["components"]:
            m = self.value(c["mass"], params)
            pos = np.array(c["position"], float)
            if offsets and c["name"] in offsets:
                pos = pos + offsets[c["name"]]
            js = self.value(c.get("joint_strength"), params)
            if js is not None and joint_strength is not None:
                js = float(joint_strength)
            out.append(Part(c["name"], m, pos, inertia_tensor(c["inertia"], m),
                            propellant=c.get("type") == "propellant",
                            joint_strength=np.inf if js is None else js))     # absent = welded
        extra = float(getattr(params, "crew_mass_kg", 0.0) or 0.0)    # per-person mass offset (design parameter)
        for p in self.passengers():
            m = float(p["mass_kg"]) + extra
            out.append(Part(p["name"], m, np.array(p["pos_m"], float),
                            inertia_tensor(p.get("inertia", SEATED_OCCUPANT), m)))
        return out

    def passengers(self) -> list[dict]:
        """Passengers on board (empty unless ``crew.crew_mode`` is crewed)."""
        c = self.doc.get("crew") or {}
        if c.get("crew_mode", "crewed") != "crewed":
            return []
        return list(c.get("passengers", []))

    @property
    def crewed(self) -> bool:
        return bool(self.passengers())

    def assembly(self, params, **kw):
        from physics.mass_properties import Assembly
        return Assembly(self.parts(params, **kw))

    def summary(self) -> dict:
        comps = self.doc["components"]
        mass = sum(c["mass"] for c in comps if isinstance(c["mass"], (int, float)))
        mass += sum(p["mass_kg"] for p in self.passengers())
        return {"name": self.name, "kind": self.kind, "label": self.label, "description": self.description,
                "crewed": self.crewed, "passengers": len(self.passengers()),
                "source": self.source, "ref": self.ref, "preset": self.is_preset, "extends": self.doc.get("extends"),
                "components": len(comps), "fixed_mass_kg": mass}

    def to_dict(self) -> dict:
        return copy.deepcopy(self.doc)


def _build(doc: dict, source: str, is_preset: bool, chain=(), ref: str | None = None) -> Design:
    if not isinstance(doc, dict):
        raise DesignError(source, ["top level must be a mapping"])
    if doc.get("schema") != SCHEMA_ID:
        raise DesignError(source, [f"schema: must be {SCHEMA_ID!r} (got {doc.get('schema')!r})"])
    merged = resolve(doc, source, chain)
    validate(merged, source)
    return Design(merged["name"], merged["kind"], merged.get("label", merged["name"]),
                  merged.get("description", ""), source, merged, is_preset, ref or merged["name"])


def load_design(ref, kind: str | None = None, _chain: tuple = ()) -> Design:
    """Load a design by name or path (or pass a Design through)."""
    if isinstance(ref, Design):
        d = ref
    else:
        ref = str(ref)
        with _LOCK:
            d = _REGISTRY.get(ref)
        if d is None:
            path = Path(ref) if _is_path(ref) else find_file(ref)
            if path is None:
                known = ", ".join(n["name"] for n in list_designs()) or "none"
                raise DesignError(ref, [f"no design named {ref!r} (available: {known})"])
            d = _load_path(path.resolve(), _chain)
    if kind is not None and d.kind != kind:
        raise DesignError(d.source, [f"kind: expected a {kind} design, {d.name!r} is a {d.kind}"])
    return d


def _load_path(path: Path, chain=()) -> Design:
    try:
        key = (str(path), path.stat().st_mtime_ns)
    except FileNotFoundError:
        raise DesignError(str(path), ["file not found"]) from None
    with _LOCK:
        if key in _CACHE:
            return _CACHE[key]
    is_preset = path.parent == PRESET_DIR.resolve()
    doc = read_file(path)
    found = find_file(path.stem)
    ref = path.stem if found is not None and found.resolve() == path else str(path)
    d = _build(doc, _display(path), is_preset, chain, ref)
    if not is_preset and d.name in preset_names():
        raise DesignError(d.source, [f"name: {d.name!r} is a built-in preset; give the custom design its own "
                                     f"name and use 'extends: {d.name}' to start from it"])
    with _LOCK:
        _CACHE[key] = d
    return d


def _display(path: Path) -> str:
    try:
        return str(path.relative_to(ROOT.parent))
    except ValueError:
        return str(path)


def register_design(doc: dict, source: str = "<uploaded>") -> Design:
    """Validate an in-memory design (e.g. uploaded in the UI) and make it loadable by name."""
    if isinstance(doc, dict) and isinstance(doc.get("extends"), str) and _is_path(doc["extends"]):
        raise DesignError(source, ["extends: an uploaded design may only extend a design by name, not a file path"])
    d = _build(copy.deepcopy(doc), source, False)
    if d.name in preset_names():
        raise DesignError(source, [f"name: {d.name!r} is a built-in preset; choose another name"])
    with _LOCK:
        _REGISTRY[d.name] = d
    return d


def list_designs(kind: str | None = None) -> list[dict]:
    """Presets, custom files and registered designs; invalid files are listed with their error."""
    seen, out = set(), []
    for d in search_dirs():
        if not d.is_dir():
            continue
        for p in sorted(d.iterdir()):
            if p.suffix.lower() not in EXTS or p.stem in seen:
                continue
            seen.add(p.stem)
            try:
                s = _load_path(p.resolve()).summary()
            except DesignError as exc:
                if _is_weather_file(p):
                    seen.discard(p.stem)
                    continue                                   # weather file kept beside designs
                s = {"name": p.stem, "kind": None, "source": _display(p), "preset": d == PRESET_DIR,
                     "error": str(exc)}
            out.append(s)
    with _LOCK:
        out += [d.summary() for n, d in _REGISTRY.items() if n not in seen]
    return [s for s in out if kind is None or s.get("kind") in (kind, None)]


def _is_weather_file(p) -> bool:
    try:
        return read_file(p).get("schema") == "mergen.weather/1"
    except DesignError:
        return False


def clear_cache():
    from physics import environment
    environment.clear_cache()
    with _LOCK:
        _CACHE.clear()
        _REGISTRY.clear()


__all__ = ["Design", "DesignError", "load_design", "list_designs", "register_design", "parse_text", "read_file",
           "merge", "COMPONENT_TYPES", "KINDS", "SCHEMA_ID", "PRESET_DIR", "CUSTOM_DIR", "clear_cache"]
