"""Firmware enum mappings and verified bitmasks matching C99 headers."""

from __future__ import annotations

ARM_STATES: dict[int, str] = {
    0: "BOOT_INIT",
    1: "PREARM_FAIL",
    2: "DISARMED",
    3: "ARMED",
    4: "FAILSAFE_ACTIVE",
    5: "EMERGENCY_STOP",
}

FLIGHT_MODES: dict[int, str] = {
    0: "DISARMED",
    1: "MANUAL",
    2: "ALTITUDE_HOLD",
    3: "POSITION_HOLD",
    4: "AUTONOMOUS",
    5: "RETURN_TO_HOME",
    6: "LAND",
    7: "DEGRADED",
    8: "EMERGENCY_STOP",
}

MODE_NAME_TO_ID: dict[str, int] = {
    "MANUAL": 1,
    "ALTITUDE_HOLD": 2,
    "POSITION_HOLD": 3,
}

SETPOINT_OWNERS: dict[int, str] = {
    0: "NONE",
    1: "RC_MANUAL",
    2: "ALT_CTL",
    3: "POS_CTL",
    4: "MISSION",
    5: "FAILSAFE",
}

RTL_STATES: dict[int, str] = {
    0: "IDLE",
    1: "CLIMB_TO_SAFE_ALT",
    2: "CRUISE_HOME",
    3: "FINAL_HOVER",
    4: "HANDOFF_TO_LAND",
    5: "ABORTED",
}

LAND_STATES: dict[int, str] = {
    0: "IDLE",
    1: "ALIGN_HOLD",
    2: "FAST_DESCENT",
    3: "FINAL_APPROACH",
    4: "TOUCHDOWN_CONFIRM",
    5: "COMPLETE",
    6: "ABORTED",
}

NAV_STATES: dict[int, str] = {
    0: "UNINIT",
    1: "INITIALIZING",
    2: "HEALTHY",
    3: "DEGRADED_NO_GNSS",
    4: "DEGRADED_NO_BARO",
    5: "DEGRADED_ATTITUDE",
    6: "FAULT",
}

FAILSAFE_FLAGS: list[tuple[int, str]] = [
    (1 << 0, "LOW_BATT_WARN"),
    (1 << 1, "LOW_BATT_CRIT"),
    (1 << 2, "RC_LOSS"),
    (1 << 3, "GCS_LOSS"),
    (1 << 4, "GNSS_LOSS"),
    (1 << 5, "IMU_FAULT"),
    (1 << 6, "ATTITUDE_LIMIT"),
    (1 << 7, "WATCHDOG"),
    (1 << 8, "MISSION_ABORT"),
    (1 << 9, "BATT_FAULT"),
    (1 << 10, "ATTITUDE_FAULT"),
]


def decode_failsafe_flags(mask: int) -> list[str]:
    """Decode a C99 VP_FS_* bitmask into stable human-readable labels."""
    return [label for bit, label in FAILSAFE_FLAGS if (mask & bit) != 0]
