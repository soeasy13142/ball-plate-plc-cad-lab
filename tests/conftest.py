"""Ensure projects/ball-plate takes import priority over the root elevator bridge/ package."""

from __future__ import annotations

import sys
from pathlib import Path

SUBPROJECT_ROOT = str(Path(__file__).resolve().parents[1])
if sys.path[0] != SUBPROJECT_ROOT:
    sys.path.insert(0, SUBPROJECT_ROOT)
