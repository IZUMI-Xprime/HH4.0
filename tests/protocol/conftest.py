"""Shared backend test setup."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

BACKEND_DIR = Path(__file__).resolve().parents[2] / "dashboard" / "backend"
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from main import BackendSettings, make_app  # noqa: E402


@pytest.fixture
def backend(tmp_path):
    settings = BackendSettings(mode="simulate", data_dir=tmp_path, log_enabled=False)
    app = make_app(settings)
    with TestClient(app) as client:
        yield client, app
