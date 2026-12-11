"""Residual-based design fault diagnostics.

    from diagnostics import diagnose
    report = diagnose(nominal_result, actual_result, scenario)
    print(report.text())
"""
from .report import DiagnosisReport, diagnose  # noqa: F401
from .residuals import CHANNELS, compute_residuals  # noqa: F401
