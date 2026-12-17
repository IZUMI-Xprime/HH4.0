"""Backend test helpers (kept separate from conftest to avoid import clashes)."""

from __future__ import annotations

import time


def wait_until(predicate, timeout: float = 5.0, interval: float = 0.03):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = predicate()
        if last:
            return last
        time.sleep(interval)
    return last


def telemetry(client) -> dict:
    return client.get("/api/telemetry").json()["data"]


def cmd(client, payload: dict) -> dict:
    response = client.post("/api/command", json=payload)
    assert response.status_code == 200, response.text
    return response.json()


def snapshot(client) -> dict:
    """Force a fresh simulator telemetry frame and return it."""
    cmd(client, {"command": "GET_STATUS"})
    return telemetry(client)


def wait_telemetry(client, predicate, timeout: float = 6.0):
    def check():
        t = telemetry(client)
        return t if predicate(t) else None

    return wait_until(check, timeout=timeout)


def fingers_by_id(t: dict) -> dict:
    return {f["id"]: f for f in t["fingers"]}


def wait_recorded(angle: float, tolerance: float = 0.8):
    return lambda t: all(abs(f["commanded_position"] - angle) <= tolerance and not f["moving"]
                         for f in t["fingers"])


def wait_finger(client, fid: int, angle: float, tolerance: float = 0.8, timeout: float = 6.0):
    return wait_telemetry(
        client,
        lambda t: fingers_by_id(t)[fid]["commanded_position"] == pytest_approx(angle, tolerance)
        and not fingers_by_id(t)[fid]["moving"],
        timeout=timeout,
    )


class pytest_approx:
    """Tiny tolerance wrapper so helpers do not need pytest imported."""

    def __init__(self, value: float, tolerance: float):
        self.value = value
        self.tolerance = tolerance

    def __eq__(self, other):
        try:
            return abs(float(other) - self.value) <= self.tolerance
        except (TypeError, ValueError):
            return False


def ws_read_until(ws, wanted_type: str, limit: int = 120, match=None) -> dict:
    for _ in range(limit):
        msg = ws.receive_json()
        if msg.get("type") == wanted_type and (match is None or match(msg)):
            return msg
    raise AssertionError(f"did not receive {wanted_type!r} within {limit} frames")
