"""Satellite test & verification phase (HST-style): orbital thermal cycling and
structural expansion, pointing stability with inherited mass properties,
optical alignment, and power/test-window budget.

    from physics.satellite import SatDesign, run_verification
    res = run_verification(SatDesign())
    print(res.summary())
"""
from .campaign import Check, VerificationResult, inherit_from, orbital_event, run_verification  # noqa: F401
from .model import SAT_PARAM_SPECS, SatDesign, TestLimits, build_assembly  # noqa: F401
