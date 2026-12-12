"""Pre-launch design checks and post-flight limit findings, as short structured findings for the UI.

Each finding: {code, severity ("critical" | "warning"), title, message, components [names], params {…},
fix, source ("design" | "flight")}. ``critical`` pre-launch findings block a launch from the 3D scene.

Pre-launch (``prelaunch_findings``, a few ms, no flight):
    invalid input / conversion       the designer's rocket cannot be turned into a physics design
    static_margin                    CP ahead of CG or margin < 1 caliber; an unstable rocket with
                                     thrust-vector control is a warning while its authority exceeds the
                                     max-q gust moment q Σ(C_Nα A) α_g (x_cp − x_cg), else critical:
                                     x_cp = (C_Nα,body A x_body + Σ C_Nα,fin S n_z² x_fin) / (same without x),
                                     margin = (x_cg − x_cp) / D at lift-off (full tanks)
    nose_bending                     nose cone root bending at max-q with a gust angle α_g:
                                     N = q A_nose C_Nα α_g at the cone's CP (0.534 L above its base),
                                     M = N · 0.534 L  vs  M_allow = min(σ_y, 0.3 E t/r)/1.5 · π r² t
                                     (thin-wall section: yield or local shell buckling)
    oversized_nose                   nose wider than the stage below it (hammerhead: bending + CP forward)
    thrust_to_weight                 lift-off T/W < 1 (critical) or < 1.2 (warning)
    tank_pressure                    hoop stress p r / t vs yield: safety factor < 1 critical, < 1.5 warning
    slenderness                      L/D > 25: bending / buckling risk

Post-flight (``flight_findings``, from a diagnostics.report.DiagnosisReport and the SimResult):
    crew limits (G, injury), structural / aero overloads, separation & insertion faults, the deviation
    root cause, nose-cap thermal limit (radiative-equilibrium wall temperature from the peak stagnation
    heat flux vs the nose material's service temperature) and, after a satellite deployment, the
    satellite's thermal / power verification checks (physics.separation.handoff_verification).
"""
from __future__ import annotations

import math

import numpy as np

from config.visual_design import BUCKLING_KNOCKDOWN, MATERIALS, MODULUS_GPA, YIELD_MPA, layout, nose_moment_allowable

MAX_SERVICE_K = {"al2219": 450, "al2195": 450, "ti64": 700, "ss304l": 1100, "cfrp": 450, "gfrp": 420,
                 "inconel718": 1250}   # K, short-duration skin service temperature
MAT_NAMES = {"al2219": "Al 2219", "al2195": "Al-Li 2195", "ti64": "Ti-6Al-4V", "ss304l": "304L steel",
             "cfrp": "CFRP", "gfrp": "GFRP", "inconel718": "Inconel 718"}
SEPARATION_TITLES = {
    "premature_separation": "Erken kademe ayrılması", "late_separation": "Geç kademe ayrılması",
    "insufficient_separation": "Yetersiz ayrılma itkisi", "asymmetric_separation": "Asimetrik ayrılma (tip-off)",
    "fairing_early": "Burun kaplaması erken atıldı", "fairing_late": "Burun kaplaması geç atıldı",
    "fairing_never": "Burun kaplaması atılmadı", "fairing_asymmetric": "Burun kaplaması asimetrik itildi",
    "fairing_recontact": "Kaplama yarımları araca yaklaştı", "payload_weak": "Uydu zayıf itildi",
    "payload_tipoff": "Uydu yüksek dönmeyle ayrıldı", "not_deployed": "Uydu bırakılmadı",
    "no_insertion": "Yörüngeye girilemedi", "missed_insertion": "Hedef yörünge kaçırıldı",
    "short_lived_orbit": "Yörünge ömrü kısa",
}
EMISSIVITY = 0.8
SIGMA_SB = 5.670374e-8
DESIGN_Q_KPA = 40.0           # max-q the designer's rockets are throttled to (config.visual_design)
GUST_ALPHA_DEG = 5.0          # design gust angle of attack at max-q
BENDING_SF = 1.5
G0 = 9.80665


def _f(code, severity, title, message, components=(), params=None, fix="", source="design"):
    return {"code": code, "severity": severity, "title": title, "message": message,
            "components": list(components), "params": params or {}, "fix": fix, "source": source}


def _sev(v, crit, warn, lower_is_bad=True):
    if lower_is_bad:
        return "critical" if v < crit else "warning" if v < warn else None
    return "critical" if v > crit else "warning" if v > warn else None


# ------------------------------------------------------------------ pre-launch

def geometry_findings(vd: dict) -> list:
    """Checks on the designer's component list alone (no physics model needed)."""
    out = []
    comps = vd.get("components") or []
    try:
        pos = layout(comps)
    except (KeyError, TypeError):
        return out
    body = [c for c in comps if c.get("type") not in ("fins",)]
    length = max((p["xTop"] for p, c in zip(pos, comps) if p and c.get("type") != "fins"), default=0.0)
    dmax = max((c.get("diameter", 0.0) for c in body), default=0.0)
    for i, c in enumerate(comps):
        name = c.get("name") or c.get("type")
        if c.get("type") == "nose":
            below = next((comps[j] for j in range(i + 1, len(comps)) if comps[j].get("type") in ("tank", "body", "recovery", "payload")), None)
            if below and c["diameter"] > 1.05 * below["diameter"]:
                out.append(_f("oversized_nose", "warning", "Burun konisi alttaki gövdeden geniş",
                              f"{name}: taban çapı {c['diameter']:.2f} m, altındaki {below.get('name')} "
                              f"{below['diameter']:.2f} m (çekiç başlı): eğilme momenti ve basınç merkezi öne kayar.",
                              [name, below.get("name")], {"nose_diameter_m": c["diameter"], "below_diameter_m": below["diameter"]},
                              f"Burun taban çapını {below['diameter']:.2f} m'ye indirin veya altına aynı çapta bir gövde koyun."))
        if c.get("type") == "tank" and c.get("wall", 0) > 0 and c.get("material") in YIELD_MPA:
            r, t = c["diameter"] / 2, c["wall"] / 1000
            sigma = c.get("pressureBar", 0.0) * 1e5 * r / t / 1e6
            sf = YIELD_MPA[c["material"]] / sigma if sigma > 0 else math.inf
            sev = _sev(sf, 1.0, 1.5)
            if sev:
                need = c.get("pressureBar", 0.0) * 1e5 * r * 1.5 / (YIELD_MPA[c["material"]] * 1e6) * 1000
                out.append(_f("tank_pressure", sev, "Tank et kalınlığı basınca yetmiyor",
                              f"{name}: çember gerilmesi {sigma:.0f} MPa, {MAT_NAMES[c['material']]} akma "
                              f"{YIELD_MPA[c['material']]} MPa → güvenlik katsayısı {sf:.2f} (≥ 1,5 gerekli).",
                              [name], {"hoop_MPa": round(sigma, 1), "safety_factor": round(sf, 2)},
                              f"Et kalınlığını ≥ {need:.1f} mm yapın veya tank basıncını düşürün."))
    if dmax > 0 and length / dmax > 25:
        out.append(_f("slenderness", "warning", "Araç çok ince (L/D > 25)",
                      f"İncelik oranı {length / dmax:.1f}: eğilme ve burkulma riski.", [],
                      {"fineness": round(length / dmax, 1)}, "Çapı artırın veya kademeleri kısaltın."))
    return out


def static_margin(dyn, y0) -> dict:
    """Lift-off static margin of a physics vehicle: CG, CP (body + fins in the pitch plane), calibers."""
    veh = dyn.vehicle
    props = veh.mass_props(y0)
    body = veh.body
    D = 2.0 * math.sqrt(body.ref_area / math.pi)
    w = [body.cn_alpha * body.ref_area]
    x = [float(body.cp[0])]
    for s in veh.surfaces:
        k = s.cn_alpha * s.area * float(s.normal[2]) ** 2
        if k > 0:
            w.append(k)
            x.append(float(s.cp[0]))
    x_cp = float(np.dot(w, x) / np.sum(w))
    x_cg = float(props.cm[0])
    return {"x_cg": x_cg, "x_cp": x_cp, "diameter": D, "calibers": (x_cg - x_cp) / D,
            "fin_share": float(np.sum(w[1:]) / np.sum(w)), "normal_force_slope": float(np.sum(w))}


def physics_findings(vd: dict, doc: dict, scenario) -> list:
    """Checks that need the physics model: static margin, nose bending, thrust-to-weight."""
    out = []
    sim = scenario.simulation()
    dyn, y0 = sim.dyn, sim.y
    comps = vd["components"]
    fins = [c.get("name") or "Kanatçıklar" for c in comps if c.get("type") == "fins"]
    sm = static_margin(dyn, y0)
    active = doc.get("control", {}).get("mode") == "gravity_turn"
    authority = float(doc.get("params", {}).get("control_torque_max", 0.0)) if active else 0.0
    if sm["calibers"] < 1.0:
        # destabilising moment at max-q with a gust: q Σ(C_Nα A) α_g |x_cp − x_cg|
        w_tot = sm["normal_force_slope"]
        M_aero = DESIGN_Q_KPA * 1e3 * w_tot * math.radians(GUST_ALPHA_DEG) * max(sm["x_cp"] - sm["x_cg"], 0.0)
        unstable = sm["calibers"] < 0
        if unstable and active and M_aero <= authority:
            sev, title = "warning", "Aerodinamik olarak kararsız: itki vektör kontrolüne bağımlı"
            extra = (f" Aktif kontrol yetkisi {authority / 1e3:.0f} kN·m, Max-Q'da hamlede bozucu moment "
                     f"{M_aero / 1e3:.0f} kN·m: kontrol tutabiliyor ama arıza payı yok.")
        elif unstable:
            sev, title = "critical", "Basınç merkezi ağırlık merkezinin önünde (kararsız)"
            extra = (f" Max-Q'da hamlede bozucu moment {M_aero / 1e3:.0f} kN·m, kontrol yetkisi "
                     f"{authority / 1e3:.0f} kN·m: araç devrilir." if active else " Aktif kontrol yok: araç devrilir.")
        else:
            sev, title, extra = "warning", "Statik kararlılık payı düşük", ""
        out.append(_f("static_margin", sev, title,
                      f"Kalkışta statik pay {sm['calibers']:+.2f} kalibre (≥ 1 önerilir): basınç merkezi ağırlık "
                      f"merkezinin {abs(sm['x_cp'] - sm['x_cg']):.2f} m {'önünde' if sm['x_cp'] > sm['x_cg'] else 'arkasında'}. "
                      f"Kanatçıklar normal kuvvetin %{100 * sm['fin_share']:.0f}'ini taşıyor." + extra,
                      fins or ["gövde"], {"static_margin_cal": round(sm["calibers"], 2),
                                          "cp_minus_cg_m": round(sm["x_cp"] - sm["x_cg"], 3),
                                          "destabilizing_kNm": round(M_aero / 1e3, 1), "control_kNm": round(authority / 1e3, 1)},
                      ("Kanatçık açıklığını veya kök veterini büyütün, kanatçıkları tabana yaklaştırın ya da ağırlık "
                       "merkezini öne alın (yükü yukarı taşıyın)." if fins else
                       "Kanatçık ekleyin (alt kademeye 3–4 adet) veya ağırlık merkezini öne alın.")
                      + (" Ya da motor itkisini (kontrol yetkisi ∝ itki) artırın." if sev == "critical" and active else "")))
    # thrust-to-weight at lift-off
    thrust = float(doc["engine"]["thrust"])
    m0 = float(y0[13])
    tw = thrust / (m0 * G0)
    sev = _sev(tw, 1.0, 1.2)
    if sev:
        eng = [c.get("name") for c in comps if c.get("type") == "engine" and c.get("stage") == min(x["stage"] for x in comps)]
        out.append(_f("thrust_to_weight", sev, "Kalkış itki/ağırlık oranı yetersiz",
                      f"T/W = {tw:.2f} ({thrust / 1e3:.0f} kN / {m0 / 1e3:.1f} t): "
                      + ("araç rampadan kalkamaz." if tw < 1 else "kalkış yavaş, yerçekimi kaybı yüksek (≥ 1,2 önerilir)."),
                      eng, {"thrust_to_weight": round(tw, 2), "thrust_kN": round(thrust / 1e3, 1), "mass_t": round(m0 / 1e3, 2)},
                      f"1. kademe itkisini ≥ {1.25 * m0 * G0 / 1e3:.0f} kN yapın veya kalkış kütlesini azaltın."))
    # nose cone root bending at max-q with a gust
    pos = layout(comps)
    for c, p in zip(comps, pos):
        if c.get("type") != "nose" or c.get("material") not in YIELD_MPA:
            continue
        r, L, t = c["diameter"] / 2, c["length"], c["wall"] / 1000
        arm = 0.534 * L
        N = DESIGN_Q_KPA * 1e3 * math.pi * r * r * 2.0 * math.radians(GUST_ALPHA_DEG)
        M = N * arm
        sig_y = YIELD_MPA[c["material"]] * 1e6
        sig_cr = BUCKLING_KNOCKDOWN * MODULUS_GPA[c["material"]] * 1e9 * t / r      # thin-shell local buckling
        sig_allow = min(sig_y, sig_cr) / BENDING_SF
        M_allow = sig_allow * math.pi * r * r * t
        if M > M_allow:
            t_yield = M * BENDING_SF / (sig_y * math.pi * r * r)
            t_buck = math.sqrt(M * BENDING_SF / (BUCKLING_KNOCKDOWN * MODULUS_GPA[c["material"]] * 1e9 * math.pi * r))
            need = max(t_yield, t_buck) * 1000
            mode = "yerel burkulma" if sig_cr < sig_y else "akma"
            out.append(_f("nose_bending", "critical", "Burun konisinde aşırı eğilme momenti",
                          f"{c.get('name')}: Max-Q'da ({DESIGN_Q_KPA:.0f} kPa, {GUST_ALPHA_DEG:.0f}° hamle) kök eğilme momenti "
                          f"{M / 1e3:.1f} kN·m, izin verilen {M_allow / 1e3:.1f} kN·m ({MAT_NAMES[c['material']]}, "
                          f"{c['wall']:.1f} mm, ölçüt {mode}, SF {BENDING_SF}).",
                          [c.get("name")], {"bending_kNm": round(M / 1e3, 2), "allowable_kNm": round(M_allow / 1e3, 2),
                                            "diameter_m": c["diameter"], "wall_mm": c["wall"], "mode": mode},
                          f"Burun et kalınlığını ≥ {need:.1f} mm yapın, daha sağlam malzeme seçin veya burun çapını küçültün."))
    return out


def prelaunch_findings(vd: dict) -> tuple:
    """(findings, physics design summary or None) for a 3D-designer rocket."""
    import hashlib
    import json

    from config import DesignError, register_design
    from config.visual_design import _slug, to_physics_design
    from physics.scenario import DesignParams, Scenario
    out = geometry_findings(vd)
    h = hashlib.sha1(json.dumps(vd, sort_keys=True).encode()).hexdigest()[:8]
    name = f"visual_{_slug(str(vd.get('name', 'design')))}_{h}"
    try:
        doc = to_physics_design(vd, name, label=f"{vd.get('name', 'Tasarım')} (3B tasarım)")
        d = register_design(doc, source="<3D designer>")
    except DesignError as exc:
        probs = getattr(exc, "problems", None) or [str(exc)]
        return out + [_f("design_invalid", "critical", "Tasarım fizik modeline çevrilemiyor", p, [], {},
                         "Hatalı alanı düzeltin.") for p in probs], None
    except ValueError as exc:
        return out + [_f("design_invalid", "critical", "Tasarım fizik modeline çevrilemiyor", str(exc),
                         _components_in(str(exc), vd), {}, _fix_for(str(exc)))], None
    out += physics_findings(vd, doc, Scenario.for_design(DesignParams.from_preset(d.ref), t_end=1.0))
    return out, d.summary()


def _components_in(msg, vd):
    return [c.get("name") for c in vd.get("components") or [] if c.get("name") and c["name"] in msg]


def _fix_for(msg):
    if "no engine" in msg:
        return "Bu kademeye bir motor ekleyin."
    if "no propellant tank" in msg:
        return "Bu kademeye bir yakıt tankı ekleyin."
    if "same propellant" in msg:
        return "Bütün tanklarda aynı yakıtı seçin."
    return "Belirtilen alanı düzeltin."


# ------------------------------------------------------------------ post-flight

def flight_findings(report, result, design=None, vd: dict | None = None) -> list:
    """Limit violations seen in a flight (DiagnosisReport + SimResult)."""
    out = []
    crew = getattr(report, "crew", None)
    if crew is not None and getattr(crew, "anomaly", False):
        rc = crew.root_cause or {}
        out.append(_f("crew_limit", "critical", "Mürettebat sınırı aşıldı", rc.get("summary", crew.text().splitlines()[0]),
                      rc.get("components", []) or [], {k: rc[k] for k in ("kind",) if k in rc},
                      "; ".join(getattr(crew, "recommendations", []) or []) or "Yük profilini ve kurtarma sistemini gözden geçirin.",
                      "flight"))
    for e in getattr(report, "events", []) or []:
        if e.get("kind") == "impact" and e.get("fractured"):
            out.append(_f("structural_failure", "critical", "Yapısal kırılma",
                          f"{e.get('label')} t={e['t']:.1f} s: {e.get('part')} tepe yük {e['peak_force_N'] / 1e3:.1f} kN > "
                          f"bağlantı dayanımı {e['joint_strength_N'] / 1e3:.1f} kN.", [e.get("part")],
                          {"peak_kN": round(e["peak_force_N"] / 1e3, 1)}, "Bağlantı dayanımını artırın.", "flight"))
    for e in (result.events if result is not None else []) or []:
        if e.get("kind") == "detach" and e.get("cause") == "aero_overload":
            out.append(_f("aero_overload", "critical", "Aerodinamik aşırı yük: parça koptu",
                          f"t={e['t']:.1f} s: {e.get('part')} aerodinamik yükle koptu.", [e.get("part")], {},
                          "Kanatçık dayanımını artırın veya Max-Q'yu düşürün (gaz kısma).", "flight"))
        if e.get("kind") == "breakup":
            nose = next((c.get("name") for c in (vd or {}).get("components") or [] if c.get("type") == "nose"), "Burun konisi")
            out.append(_f("nose_breakup", "critical", "Uçuşta burun konisi kırıldı",
                          f"t={e['t']:.1f} s, {e['alt'] / 1e3:.1f} km: hücum açısı {e['alpha_deg']:.0f}°, q {e['q_pa'] / 1e3:.1f} kPa → "
                          f"kök eğilme momenti {e['moment_Nm'] / 1e3:.1f} kN·m > taşıma sınırı {e['allowable_Nm'] / 1e3:.1f} kN·m. Araç parçalandı.",
                          [nose], {"moment_kNm": round(e["moment_Nm"] / 1e3, 2), "allowable_kNm": round(e["allowable_Nm"] / 1e3, 2),
                                   "alpha_deg": round(e["alpha_deg"], 1), "q_kpa": round(e["q_pa"] / 1e3, 2)},
                          "Burnu kısaltın veya et kalınlığını artırın; statik payı düzeltin ki hücum açısı büyümesin.", "flight"))
    sep = getattr(report, "separation", None)
    for f in (sep.findings if sep is not None else []):
        if f.get("severity") in ("critical", "warning"):
            out.append(_f(f["kind"], f["severity"], SEPARATION_TITLES.get(f["kind"], f.get("title") or f["kind"]),
                          f.get("summary", ""), [], {},
                          f.get("recommendation") or "Ayrılma ve güdüm ayarlarını gözden geçirin.", "flight"))
    atm = getattr(report, "atmosphere", None)
    if atm is not None and vd:
        nose = next((c for c in vd.get("components") or [] if c.get("type") == "nose"), None)
        lh, q = atm.peak("max_heat_kw_m2")
        if nose and nose.get("material") in MAX_SERVICE_K and q > 0:
            Tw = (q * 1e3 / (EMISSIVITY * SIGMA_SB)) ** 0.25
            lim = MAX_SERVICE_K[nose["material"]]
            if Tw > lim:
                better = [MAT_NAMES[k] for k, v in sorted(MAX_SERVICE_K.items(), key=lambda kv: kv[1]) if v >= Tw]
                out.append(_f("thermal_limit", "warning", "Burun ucu ısıl sınırı aşıldı",
                              f"{nose.get('name')}: durma noktası tepe ısı akısı {q:.0f} kW/m² ({lh}) → ışınımsal denge "
                              f"yüzey sıcaklığı ≈ {Tw:.0f} K, {MAT_NAMES[nose['material']]} sınırı {lim} K "
                              "(ihtiyatlı tahmin: kısa süreli ısınmada et kalınlığı ısıyı bir süre emer).", [nose.get("name")],
                              {"heat_flux_kw_m2": round(q, 1), "wall_K": round(Tw), "limit_K": lim},
                              (f"Burun ucuna ısı koruması (ablatif / mantar kaplama) ekleyin veya burun malzemesini "
                               f"{better[0]} yapın; daha dik tırmanış ısınmayı azaltır." if better
                               else "Burun ucuna ısı kalkanı ekleyin veya tırmanışı dikleştirin."), "flight"))
    handoff = (getattr(result, "separation", None) or {}).get("handoff") if result is not None else None
    if handoff and handoff.get("escape"):
        out.append(_f("payload_escape", "warning", "Yük Dünya'dan kaçış yörüngesinde",
                      f"Üst kademe yakıtını bitirene kadar yaktı: yük {handoff.get('perigee_km', 0):.0f} km'den "
                      f"geçen kaçış yörüngesine (e = {handoff.get('eccentricity', 0):.2f}) bırakıldı, yörüngeye girmedi.",
                      ["uydu"], {"eccentricity": handoff.get("eccentricity")},
                      "Görev panelinden hedef yörünge seçerek fırlatın: güdüm motoru yörüngede keser.", "flight"))
    elif handoff:
        try:
            from physics.separation import handoff_verification
            v = handoff_verification(handoff)
            for c in v.failed():
                sub = (c.subsystem or "").lower()
                if "power" not in sub and "therm" not in sub:
                    continue                 # HST-specific pointing / optics checks do not apply to any payload
                kind = "power_limit" if "power" in sub else "thermal_limit"
                out.append(_f(kind, "warning", f"Uydu doğrulaması ({c.subsystem}): {c.name}",
                              f"{c.name} = {c.value:.4g} {c.unit} (sınır {c.limit}), ulaşılan yörüngede.",
                              ["uydu"], {"value": c.value, "limit": c.limit, "subsystem": c.subsystem},
                              "Uydu güç/ısıl tasarımını veya hedef yörüngeyi gözden geçirin.", "flight"))
        except Exception:                 # noqa: BLE001 — the verification is advisory here
            pass
    rc = getattr(report, "root_cause", None) or {}
    if getattr(report, "anomaly", False) and rc.get("kind") not in (None, "none", "dispersion") and not out:
        out.append(_f("flight_deviation", "warning", "Uçuşta tasarım kaynaklı sapma", rc.get("summary", ""),
                      [rc["design_parameter"]] if rc.get("design_parameter") else [], {"layer": rc.get("layer")},
                      "; ".join(getattr(report, "recommendations", []) or []) or "Teşhis raporuna bakın.", "flight"))
    return out
