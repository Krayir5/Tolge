"""Design files: presets, custom overrides, validation errors, YAML subset, physics wiring."""
import copy
import json
import math

import numpy as np
import pytest

from config import DesignError, clear_cache, list_designs, load_design, parse_text, register_design, validate
from config.loader import merge
from config.miniyaml import YamlError, _Parser
from physics.satellite import SatDesign, build_assembly
from physics.satellite.model import sun_surfaces
from physics.scenario import DesignParams, Scenario, build_vehicle
from physics.station import StationDesign, build_station, run_station
from physics.station.config import drag_surfaces, layout

PRESETS = {"sounding_rocket": "rocket", "high_school_rocket": "rocket", "university_rocket": "rocket",
           "hst_satellite": "satellite", "space_station": "station"}


@pytest.fixture(autouse=True)
def _fresh_registry():
    clear_cache()
    yield
    clear_cache()


def _problems(doc, source="t"):
    with pytest.raises(DesignError) as e:
        register_design(doc, source)
    return "\n".join(e.value.problems)


def _station():
    return copy.deepcopy(load_design("space_station").doc)


# ---------------------------------------------------------------- presets & backward compatibility

def test_all_presets_and_examples_load_without_errors():
    listed = {d["name"]: d for d in list_designs()}
    for name, kind in PRESETS.items():
        assert listed[name]["kind"] == kind and listed[name]["preset"], listed[name]
    assert not [d for d in listed.values() if d.get("error")]
    assert {"station_third_radiator", "sounding_rocket_heavy_payload"} <= set(listed)
    assert all(d["kind"] == "rocket" for d in list_designs("rocket"))


@pytest.mark.parametrize("build, ref_mass, ref_cm, ref_I", [
    (lambda: build_vehicle(DesignParams()).assembly, 2880.0, [-0.6805555555555556, 0, 0],
     [[513.7026666666666, 0, 0], [0, 13579.363777777779, 0], [0, 0, 13581.761111111113]]),
    (lambda: build_assembly(), 9970.0, [-0.02457372116349047, 0, 0.015045135406218655],
     [[46917.87239635573, 0, -1038.6860581745236], [0, 152299.4768346707, 0], [-1038.6860581745236, 0, 176825.9711049816]]),
    (lambda: build_station(), 120000.0, [-5.428571428571427, 0, -0.9],
     [[11895351.333333332, 0, 0], [0, 7794892.761904766, 0], [0, 0, 19010261.428571437]]),
], ids=["sounding_rocket", "hst_satellite", "space_station"])
def test_legacy_presets_reproduce_the_former_hardcoded_mass_properties(build, ref_mass, ref_cm, ref_I):
    mp = build().properties()
    assert mp.mass == ref_mass
    np.testing.assert_allclose(mp.cm, ref_cm, rtol=1e-12, atol=1e-12)
    np.testing.assert_allclose(mp.inertia, ref_I, rtol=1e-12, atol=1e-6)


def test_default_dataclasses_equal_their_presets_and_round_trip():
    for cls, name in ((DesignParams, "sounding_rocket"), (SatDesign, "hst_satellite"), (StationDesign, "space_station")):
        assert cls() == cls.from_preset(name)
        d = cls.from_preset(name).with_(**{next(iter(load_design(name).params())): 1.234})
        assert cls.from_dict(d.to_dict()) == d                  # preset travels with the parameters


def test_legacy_module_constants_still_work():
    from physics.scenario import FINS
    from physics.satellite.model import ARRAYS as SAT_ARRAYS
    from physics.station.config import ARRAYS, PORTS, PROPELLANT, RADIATORS, THRUSTER_POINT_X, XT
    assert FINS == ("fin_py", "fin_my", "fin_pz", "fin_mz")
    assert SAT_ARRAYS == ("solar_array_p", "solar_array_m")
    assert ARRAYS == ("array_p1", "array_p2", "array_s1", "array_s2") and RADIATORS == ("radiator_p", "radiator_s")
    assert PROPELLANT == "propellant" and THRUSTER_POINT_X == -20.0 and XT == pytest.approx(-5.428571428571429)
    np.testing.assert_allclose(PORTS["fwd"][0], [12.75, 0, 0])


def test_parameter_references_follow_fault_injection():
    d = StationDesign(array_joint_strength=1234.0, array_area=100.0)
    asm = build_station(d)
    assert asm.part("array_p1").joint_strength == 1234.0 and asm.part("node").joint_strength == math.inf
    assert drag_surfaces(d)["array_p1"][0] == pytest.approx(2 / math.pi * 100.0)
    s = SatDesign(array_area=20.0)
    assert [a for a, _, _ in sun_surfaces(build_assembly(s), s)][1:] == [20.0, 20.0]
    v = build_vehicle(DesignParams(fin_strength=777.0, cm_offset_y=0.01))
    assert v.assembly.part("fin_py").joint_strength == 777.0 and v.assembly.part("core").cm[1] == 0.01


@pytest.mark.parametrize("name, apogee", [("high_school_rocket", (800, 2000)), ("university_rocket", (3000, 7000))])
def test_hobby_rocket_presets_fly_stably(name, apogee):
    p = DesignParams.from_preset(name)
    r = Scenario(p, t_end=p.design.section("mission")["t_end"]).run()
    alt = np.linalg.norm(r.y[:, :3], axis=1) - np.linalg.norm(r.y[0, :3])
    assert apogee[0] < alt.max() < apogee[1]
    assert not r.events and np.isfinite(r.y).all()            # no fin lost to its own flight loads


# ---------------------------------------------------------------- custom designs (extends)

def test_custom_station_adds_a_radiator_and_overrides_params():
    d = StationDesign.from_preset("station_third_radiator")
    assert d.radiator_area == 45.0 and d.cd == StationDesign().cd
    assert layout(d).radiators == ("radiator_p", "radiator_s", "radiator_z")
    assert build_station(d).properties().mass == pytest.approx(120000.0 + 800.0 + 500.0)
    r = run_station(d, 600.0)
    assert np.isfinite(r.y).all()


def test_custom_rocket_adds_payload_and_modifies_a_fin():
    p = DesignParams.from_preset("sounding_rocket_heavy_payload")
    asm = build_vehicle(p).assembly
    assert asm.properties().mass == pytest.approx(2880.0 + 120.0) and p.fin_strength == 80000.0
    assert p.design.component("fin_mz")["fin"]["chord"] == 0.9
    assert p.design.component("fin_py")["fin"]["chord"] == 0.8


def test_extends_merge_semantics_remove_modify_add():
    base = load_design("sounding_rocket").doc
    child = {"components": [{"name": "fin_mz", "remove": True}, {"name": "core", "mass": 900.0},
                            {"name": "ballast", "mass": 5.0, "position": [5, 0, 0], "inertia": {"shape": "point"}}],
             "params": {"fin_strength": 1e4}, "engine": {"thrust": 50e3}}
    m = merge(base, child)
    names = [c["name"] for c in m["components"]]
    assert "fin_mz" not in names and names[-1] == "ballast" and names[0] == "core"
    assert m["components"][0]["mass"] == 900.0 and m["components"][0]["inertia"]["radius"] == 0.6
    assert m["params"]["fin_strength"] == 1e4 and m["params"]["thrust_scale"] == 1.0
    assert m["engine"] == {**base["engine"], "thrust": 50e3}


def test_three_finned_custom_rocket_flies():
    d = register_design({"schema": "mergen.design/1", "name": "three_fins", "extends": "sounding_rocket",
                         "components": [{"name": "fin_mz", "remove": True}]})
    p = DesignParams.from_preset(d.name)
    r = Scenario(p, t_end=2.0).run()
    assert len(build_vehicle(p).surfaces) == 3 and np.isfinite(r.y).all()


def test_custom_file_in_search_path_and_circular_extends(tmp_path, monkeypatch):
    monkeypatch.setenv("MERGEN_DESIGN_PATH", str(tmp_path))
    (tmp_path / "a_loop.json").write_text(json.dumps({"schema": "mergen.design/1", "name": "a_loop", "extends": "b_loop"}))
    (tmp_path / "b_loop.json").write_text(json.dumps({"schema": "mergen.design/1", "name": "b_loop", "extends": "a_loop"}))
    with pytest.raises(DesignError, match="circular"):
        load_design("a_loop")
    (tmp_path / "space_station.json").write_text(json.dumps({**_station(), "label": "shadow"}))
    clear_cache()
    assert load_design("space_station").label != "shadow"          # presets win the name lookup
    (tmp_path / "shadow.json").write_text(json.dumps({**_station(), "name": "space_station"}))
    with pytest.raises(DesignError, match="built-in preset"):
        load_design(str(tmp_path / "shadow.json"))
    (tmp_path / "mine.json").write_text(json.dumps({"schema": "mergen.design/1", "name": "mine", "extends": "space_station",
                                                    "params": {"cd": 2.5}}))
    assert StationDesign.from_preset("mine").cd == 2.5
    assert StationDesign.from_preset(str(tmp_path / "mine.json")).preset == "mine"


def test_unknown_design_and_wrong_kind_are_reported():
    with pytest.raises(DesignError, match="no design named 'nope'.*space_station"):
        load_design("nope")
    with pytest.raises(DesignError, match="expected a station design"):
        StationDesign.from_preset("sounding_rocket")
    assert "cannot extend" in _problems({"schema": "mergen.design/1", "name": "x", "kind": "rocket", "extends": "space_station"})


# ---------------------------------------------------------------- validation

@pytest.mark.parametrize("mutate, expected", [
    (lambda d: d["components"][0].update(mass=-5.0), "components[0] (node).mass: must be > 0 (got -5)"),
    (lambda d: d["components"][0].update(mass=float("nan")), "must be finite (got nan)"),
    (lambda d: d["components"][0].pop("position"), "(node).position: is required"),
    (lambda d: d["components"][0].update(position=[0, 0]), "must be a list of 3 numbers"),
    (lambda d: d["components"][0].update(mas=1.0), "(node).mas: unknown key"),
    (lambda d: d["components"][1].update(name="node"), "duplicate component name"),
    (lambda d: d["components"][0].update(type="fin"), "must be one of"),
    (lambda d: d["components"][0].update(inertia={"shape": "cylinder", "radius": 1.0}), "inertia.length: is required"),
    (lambda d: d["components"][0].update(inertia={"shape": "box", "size": [1, 0, 1]}), "inertia.size[1]: must be > 0"),
    (lambda d: d["components"][0].update(inertia={"tensor": [[1, 0, 0], [0, 1, 0], [0, 0, 5]]}), "triangle inequality"),
    (lambda d: d["components"][0].update(inertia={"tensor": [[1, 2, 0], [0, 1, 0], [0, 0, 1]]}), "must be symmetric"),
    (lambda d: d["components"][0].update(inertia={"tensor": [[1, 0, 0], [0, -1, 0], [0, 0, 1]]}), "positive semi-definite"),
    (lambda d: d["components"][4].update(joint_strength=100.0), "propellant cannot detach"),
    (lambda d: d["components"][6].update(joint_strength=0.0), "joint_strength: must be > 0"),
    (lambda d: d["components"][6].update(joint_strength="array_strenght"), "did you mean array_joint_strength"),
    (lambda d: d["components"][6].update(drag_area={"param": "array_area", "scale": -1}), "scale: must be > 0"),
    (lambda d: d["params"].update(radiator_area=0.0), "params.radiator_area: must be > 0"),
    (lambda d: d["params"].update(radiator_eps=1.2), "params.radiator_eps: must be ≤ 1"),
    (lambda d: d["params"].update(warp=1.0), "params.warp: unknown design parameter for a station"),
    (lambda d: d["params"].update(cd="high"), "params.cd: must be a number"),
    (lambda d: d["params"].update(cd=True), "params.cd: must be a number"),
    (lambda d: d.update(ui_ranges={"cd": [3, 1, 0.1]}), "needs min < max"),
    (lambda d: d["ports"]["fwd"].update(normal=[0, 0, 0]), "ports.fwd.normal: must not be the zero vector"),
    (lambda d: d.pop("thruster"), "thruster: is required"),
    (lambda d: d.update(components=[c for c in d["components"] if c.get("type") != "radiator"]), "at least a radiator"),
    (lambda d: d.update(schema="mergen.design/0"), "schema: must be 'mergen.design/1'"),
    (lambda d: d.update(name="Bad Name"), "name: must be a lower-case id"),
    (lambda d: d.update(engine={}), "engine: unknown key"),
])
def test_validation_reports_clear_problems(mutate, expected):
    doc = _station()
    doc["name"] = "test_station"
    mutate(doc)
    assert expected in _problems(doc)


def test_rocket_specific_validation():
    doc = copy.deepcopy(load_design("sounding_rocket").doc)
    doc["name"] = "r"
    doc["engine"]["isp"] = 0
    doc["components"][2].pop("fin")
    doc["components"][0]["type"] = "structure"
    p = _problems(doc)
    assert "engine.isp: must be > 0" in p and "(fin_py).fin: is required for a fin" in p
    assert "exactly one component of type 'core'" in p


def test_all_problems_are_reported_at_once():
    doc = _station()
    doc.update(name="many")
    doc["components"][0]["mass"] = 0
    doc["components"][1]["position"] = "here"
    doc["params"]["cd"] = -1
    assert len(_problems(doc).splitlines()) == 3


def test_json_nan_and_garbage_are_rejected_at_parse_time():
    with pytest.raises(DesignError, match="NaN is not allowed"):
        parse_text('{"schema": "mergen.design/1", "x": NaN}', "a.json")
    with pytest.raises(DesignError, match="cannot parse"):
        parse_text('{"schema": ', "a.json")
    with pytest.raises(DesignError, match="top level must be a mapping"):
        parse_text("[1, 2]", "a.json")


def test_uploaded_design_cannot_extend_a_file_path():
    assert "only extend a design by name" in _problems({"schema": "mergen.design/1", "name": "x",
                                                         "extends": "/etc/hosts.json"})


def test_standalone_validate_accepts_presets():
    for name in PRESETS:
        validate(load_design(name).doc, name)


# ---------------------------------------------------------------- YAML subset

def test_yaml_subset_matches_json():
    text = """
# comment
schema: mergen.design/1
name: y_test            # trailing comment
extends: space_station
label: "Quoted: with colon"
params:
  cd: 2.4
  beta_deg: -10
components:
  - name: pod
    type: module
    mass: 1.5e3
    position: [1.0, -2, 3e-1]
    inertia: {shape: box, size: [1, 2, 3]}
    draw: {lx: 2, ly: 1}
  - name: radiator_s
    remove: true
flags:
- a
- 'b # not a comment'
empty:
nulls: ~
"""
    got = _Parser(text).parse()
    assert got["label"] == "Quoted: with colon" and got["params"] == {"cd": 2.4, "beta_deg": -10}
    assert got["components"][0] == {"name": "pod", "type": "module", "mass": 1500.0, "position": [1.0, -2, 0.3],
                                    "inertia": {"shape": "box", "size": [1, 2, 3]}, "draw": {"lx": 2, "ly": 1}}
    assert got["components"][1] == {"name": "radiator_s", "remove": True}
    assert got["flags"] == ["a", "b # not a comment"] and got["empty"] is None and got["nulls"] is None
    doc = {k: v for k, v in got.items() if k not in ("flags", "empty", "nulls")}
    d = register_design(doc)
    assert "pod" in d.names("module") and "radiator_s" not in d.names("radiator")


@pytest.mark.parametrize("text, msg", [
    ("a:\n\tb: 1", "tabs are not allowed"),
    ("a: 1\n   b: 2", "unexpected indentation"),
    ("a: 1\na: 2", "duplicate key"),
    ("a: &anchor 1", "unsupported YAML feature"),
    ("a: [1, 2", "expected ',' or ']'"),
])
def test_yaml_errors_have_line_numbers(text, msg):
    with pytest.raises(YamlError, match=msg) as e:
        _Parser(text).parse()
    assert "line" in str(e.value)


def test_yaml_file_errors_surface_as_design_errors():
    with pytest.raises(DesignError, match="cannot parse: line 2"):
        parse_text("a: 1\n  b: 2\n", "x.yaml", yaml=True)
