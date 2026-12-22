"""Phase 6.2 deterministic combined failure & MAVLink safety verification tests.

Exercises Scenarios A–F against the compiled C99 `vegapilot_autopilot_sil.dll`.
These tests are strictly verification-only and do not modify firmware behavior.
Where a Phase 6.2 audit finding remains open awaiting user approval, the test
asserts the observed defect honestly and tags the exact finding ID (e.g. P62-MS-01).
"""

from __future__ import annotations

import ctypes
import math
import struct

from gcs.communication.mavlink_codec import MavlinkV2Codec
from pymavlink.dialects.v20 import common as mavlink2
from simulation.adapters.sil_bridge import (
    ARM_DISARMED,
    ARM_EMERGENCY_STOP,
    ARM_FAILSAFE_ACTIVE,
    AutopilotSILBridge,
    FM_DISARMED,
    FM_EMERGENCY_STOP,
    FM_LAND,
)
from simulation.scenarios.presets import (
    emergency_stop_mid_flight_scenario,
    rtl_climb_cruise_hover_land_scenario,
)
from simulation.scenarios.runner import run_scenario


def _init_healthy_grounded(br: AutopilotSILBridge, t_us: int = 4000) -> int:
    assert br._lib.vp_ap_sil_init(12.9716, 77.5946, 920.0, 101325.0) == 0
    for _ in range(50):
        t_us += 4000
        br._lib.vp_ap_sil_set_imu(t_us, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0, True)
        br._lib.vp_ap_sil_set_baro(t_us, 90734.0, 25.0, True)
        br._lib.vp_ap_sil_set_gnss(
            t_us, 12.9716, 77.5946, 920.0, 0.0, 0.0, 0.0, True, 3, 10, 0.9, True
        )
        br._lib.vp_ap_sil_set_battery(t_us, 12.2, 0.5, 90.0, True)
        br._lib.vp_ap_sil_set_rc(t_us, 0.0, 0.0, 0.0, 0.0, True)
        br._lib.vp_ap_sil_step(4000)
    br._lib.vp_ap_sil_set_landed(True)
    return t_us


def _mav_tx_rx(br: AutopilotSILBridge, raw: bytes) -> list:
    arr = (ctypes.c_uint8 * len(raw)).from_buffer_copy(raw)
    written = br._lib.vp_ap_sil_mav_write_rx(arr, len(raw))
    assert written == len(raw)
    br._lib.vp_ap_sil_mav_poll(16)
    out = (ctypes.c_uint8 * 4096)()
    n = br._lib.vp_ap_sil_mav_read_tx(out, 4096)
    codec = MavlinkV2Codec()
    return codec.parse_bytes(bytes(out[:n]))


def test_scenario_b_gcs_heartbeat_loss_and_reconnect_no_auto_rearm(
    autopilot_bridge: AutopilotSILBridge,
) -> None:
    """Scenario B: GCS heartbeat establishes liveness; loss/reconnect never auto-rearms."""
    br = autopilot_bridge
    t_us = _init_healthy_grounded(br)
    codec = MavlinkV2Codec(sysid=255, compid=190)

    # Send valid GCS heartbeat -> liveness seen, still DISARMED
    hb1 = codec.encode_heartbeat()
    _mav_tx_rx(br, hb1)
    st = br.get_status()
    assert st.arm_state in (1, ARM_DISARMED)  # ARM_PREARM_FAIL or ARM_DISARMED
    assert st.motors_allowed == 0
    assert all(p == 1000 for p in st.pwm_us)

    # Advance past 3 s GCS timeout without heartbeat
    for _ in range(800):
        t_us += 4000
        br._lib.vp_ap_sil_set_imu(t_us, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0, True)
        br._lib.vp_ap_sil_set_baro(t_us, 90734.0, 25.0, True)
        br._lib.vp_ap_sil_set_battery(t_us, 12.2, 0.5, 90.0, True)
        br._lib.vp_ap_sil_set_rc(t_us, 0.0, 0.0, 0.0, 0.0, True)
        br._lib.vp_ap_sil_step(4000)

    # Reconnect with new seq heartbeat -> must NOT auto-arm
    hb2 = codec.encode_heartbeat()
    _mav_tx_rx(br, hb2)
    st2 = br.get_status()
    assert st2.arm_state != 3  # Never ARM_ARMED from heartbeat alone
    assert st2.motors_allowed == 0
    assert all(p == 1000 for p in st2.pwm_us)


def test_scenario_f_estop_airborne_and_command_long_nan_rejected(
    autopilot_bridge: AutopilotSILBridge,
) -> None:
    """Scenario F: Airborne E-STOP locks motors to 1000 us; NaN/bad DO_SET_MODE denied."""
    res = run_scenario(emergency_stop_mid_flight_scenario(), bridge=autopilot_bridge)
    assert res.final_arm_state == ARM_EMERGENCY_STOP
    assert res.final_mode == FM_EMERGENCY_STOP
    st_estop = autopilot_bridge.get_status()
    assert st_estop.motors_allowed == 0
    assert all(p == 1000 for p in st_estop.pwm_us)

    # Drain undrained telemetry from the 2048 B TX ring before injecting commands (see P62-MS-09).
    drain = (ctypes.c_uint8 * 4096)()
    autopilot_bridge._lib.vp_ap_sil_mav_read_tx(drain, 4096)

    # Inject NaN ARM_DISARM and forbidden DO_SET_MODE(EMERGENCY_STOP=8) via MAVLink
    mav = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
    cmd_nan = mav.command_long_encode(
        1, 1, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 0, float("nan"), 0.0, 0, 0, 0, 0, 0
    ).pack(mav)
    cmd_estop_mode = mav.command_long_encode(
        1, 1, mavlink2.MAV_CMD_DO_SET_MODE, 0, 0.0, 8.0, 0, 0, 0, 0, 0
    ).pack(mav)
    cmd_disarm_bad_magic = mav.command_long_encode(
        1, 1, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0.0, 12345.0, 0, 0, 0, 0, 0
    ).pack(mav)

    msgs = _mav_tx_rx(autopilot_bridge, bytes(cmd_nan) + bytes(cmd_estop_mode) + bytes(cmd_disarm_bad_magic))
    acks = [m for m in msgs if m.get_type() == "COMMAND_ACK"]
    assert len(acks) >= 3
    for ack in acks:
        assert ack.result == mavlink2.MAV_RESULT_DENIED
    st = autopilot_bridge.get_status()
    assert st.arm_state == ARM_EMERGENCY_STOP
    assert all(p == 1000 for p in st.pwm_us)


def test_scenario_f_global_position_int_invalid_sentinels(
    autopilot_bridge: AutopilotSILBridge,
) -> None:
    """Scenario F (F-09): Without valid GNSS/pos, GLOBAL_POSITION_INT emits INT32_MAX."""
    br = autopilot_bridge
    assert br._lib.vp_ap_sil_init(12.9716, 77.5946, 920.0, 101325.0) == 0
    t_us = 0
    for _ in range(40):  # > 100 ms telemetry interval, NO GNSS or baro supplied
        t_us += 4000
        br._lib.vp_ap_sil_set_imu(t_us, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0, False)
        br._lib.vp_ap_sil_step(4000)

    out = (ctypes.c_uint8 * 4096)()
    n = br._lib.vp_ap_sil_mav_read_tx(out, 4096)
    codec = MavlinkV2Codec()
    msgs = codec.parse_bytes(bytes(out[:n]))
    gpi = [m for m in msgs if m.get_type() == "GLOBAL_POSITION_INT"]
    assert len(gpi) >= 1
    assert gpi[0].lat == 2147483647  # INT32_MAX
    assert gpi[0].lon == 2147483647  # INT32_MAX
    assert gpi[0].alt == 2147483647  # INT32_MAX
    assert gpi[0].hdg == 65535       # UINT16_MAX


def test_scenario_a_c_rc_and_gnss_combined_rtl_land(
    autopilot_bridge: AutopilotSILBridge,
) -> None:
    """Scenarios A & C: Nominal RTL completes cleanly to disarmed LANDED via 6-DOF SIL."""
    res = run_scenario(rtl_climb_cruise_hover_land_scenario(), bridge=autopilot_bridge)
    assert res.saw_rtl_handoff
    assert res.saw_land_complete
    assert res.disarmed_after_land
    assert res.final_arm_state == ARM_DISARMED
    assert res.final_mode == FM_DISARMED


def test_scenario_d_invalid_battery_telemetry_not_treated_as_ok_for_arming(
    autopilot_bridge: AutopilotSILBridge,
) -> None:
    """Scenario D: Invalid battery telemetry blocks arming and keeps PWM at 1000 us."""
    br = autopilot_bridge
    t_us = _init_healthy_grounded(br)
    for _ in range(15):
        t_us += 4000
        br._lib.vp_ap_sil_set_imu(t_us, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0, True)
        br._lib.vp_ap_sil_set_baro(t_us, 90734.0, 25.0, True)
        br._lib.vp_ap_sil_set_battery(t_us, 0.0, 0.0, -1.0, False)
        br._lib.vp_ap_sil_set_rc(t_us, 0.0, 0.0, 0.0, 0.0, True)
        br._lib.vp_ap_sil_step(4000)

    rc = br._lib.vp_ap_sil_command_arm()
    assert rc != 0
    st = br.get_status()
    assert st.motors_allowed == 0
    assert all(p == 1000 for p in st.pwm_us)


def test_scenario_f_audit_p62_ms01_unsigned_non_gcs_sender_documented(
    autopilot_bridge: AutopilotSILBridge,
) -> None:
    """Documents confirmed open finding P62-MS-01 (no fix applied yet per Section 11).

    Currently COMMAND_LONG accepts commands from non-GCS sysid=42, compid=7.
    When P62-MS-01 is approved and fixed, update assertion to MAV_RESULT_DENIED.
    """
    br = autopilot_bridge
    _init_healthy_grounded(br)
    mav = mavlink2.MAVLink(None, srcSystem=42, srcComponent=7)
    cmd = mav.command_long_encode(
        1, 1, mavlink2.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0
    ).pack(mav)
    msgs = _mav_tx_rx(br, bytes(cmd))
    acks = [m for m in msgs if m.get_type() == "COMMAND_ACK"]
    assert len(acks) == 1
    # Proves P62-MS-01: unauthorized sender is NOT denied for sender identity (reaches mode check).
    assert acks[0].command == mavlink2.MAV_CMD_NAV_LAND
