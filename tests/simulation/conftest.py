"""Shared pytest fixtures for 6-DOF closed-loop SIL test suites."""

from __future__ import annotations

import pytest

from simulation.adapters.sil_bridge import AutopilotSILBridge


@pytest.fixture(scope="session")
def autopilot_bridge() -> AutopilotSILBridge:
    return AutopilotSILBridge()
