"""Ensure repository root is at sys.path[0] for pytest imports."""

from __future__ import annotations

import sys
from pathlib import Path

SUBPROJECT_ROOT = str(Path(__file__).resolve().parents[1])
if sys.path[0] != SUBPROJECT_ROOT:
    sys.path.insert(0, SUBPROJECT_ROOT)
