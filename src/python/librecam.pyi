"""Type stubs for the librecam Python module (src/python/module.cpp).

Kept by hand and checked against the module source by tools/api/command_parity.py: the same
functions, the same argument names.
"""

from typing import Any

import numpy as np
import numpy.typing as npt

def version() -> str:
    """Library version string."""

def normalize_project(project_json: str) -> str:
    """Validate a project JSON string and return it in canonical form."""

def solve(
    project_json: str,
    loss: str = "none",
    loss_scale_px: float = 2.0,
    max_iterations: int = 100,
    fix_intrinsics: bool = False,
) -> tuple[str, dict[str, Any]]:
    """Bundle-adjust a project (needs initial poses and points).

    Returns (solved_project_json, summary). The summary has status, iterations, initial_cost,
    final_cost, rms_px, seconds and residuals_px, a NumPy array with 2 values per observation.
    """
