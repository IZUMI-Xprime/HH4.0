"""Shared fixtures/import path for vision tests."""

from __future__ import annotations

import sys
from pathlib import Path

VISION_DIR = Path(__file__).resolve().parents[2] / "vision"
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))
