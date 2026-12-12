"""Sphere-of-influence (patched conics) summary of a flight: which body's gravity dominated, and
where the trajectory's reference switched (physics.soi.SoiMonitor)."""
from __future__ import annotations

from dataclasses import dataclass, field

NAMES = {"earth": "Earth", "moon": "Moon", "sun": "Sun", "venus": "Venus", "mars": "Mars"}


@dataclass
class SoiReport:
    final_body: str = "earth"
    transitions: list = field(default_factory=list)   # {"t", "from", "to", "r_rel_km", "v_rel_kms", "soi_km"}
    max_range_km: float = 0.0

    @classmethod
    def from_summary(cls, s: dict | None) -> "SoiReport | None":
        if not s:
            return None
        return cls(s.get("body", "earth"), [dict(e) for e in s.get("transitions", [])],
                   float(s.get("max_range_km", 0.0)))

    @property
    def left_earth(self) -> bool:
        return bool(self.transitions)

    def to_dict(self):
        return {"final_body": self.final_body, "transitions": self.transitions,
                "max_range_km": self.max_range_km, "left_earth": self.left_earth}

    def text(self):
        if not self.transitions:
            return (f"GRAVITY (patched conics): Earth SOI throughout "
                    f"(max range {self.max_range_km:,.0f} km).")
        L = [f"GRAVITY (patched conics): {len(self.transitions)} SOI transition(s), "
             f"ends in the {NAMES.get(self.final_body, self.final_body)} SOI."]
        for e in self.transitions:
            L.append(f"  t={e['t']:.0f}s {NAMES.get(e['from'], e['from'])} → {NAMES.get(e['to'], e['to'])}: "
                     f"{e['r_rel_km']:,.0f} km, {e['v_rel_kms']:.2f} km/s relative")
        return "\n".join(L)


def diagnose_soi(result) -> SoiReport | None:
    """SoiReport of a SimResult, or None when the flight did not run with patched-conics gravity."""
    return SoiReport.from_summary(getattr(result, "soi", None))
