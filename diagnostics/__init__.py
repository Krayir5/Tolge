"""Residual-based design fault diagnostics.

    from diagnostics import diagnose
    report = diagnose(nominal_result, actual_result, scenario)
    print(report.text())
"""
from .report import DiagnosisReport, diagnose  # noqa: F401
from .residuals import CHANNELS, compute_residuals  # noqa: F401
from .subsystems import MissionDiagnosis, SubsystemReport, classify_mission, diagnose_verification  # noqa: F401
from .station import StationReport, diagnose_station  # noqa: F401
from .crew import CrewReport, diagnose_crew  # noqa: F401
from .propulsion import PropulsionReport, diagnose_propulsion  # noqa: F401
from .separation import SeparationReport, diagnose_separation  # noqa: F401
from .atmosphere import AtmosphereReport, layer_exposure  # noqa: F401
from .soi import SoiReport, diagnose_soi  # noqa: F401
