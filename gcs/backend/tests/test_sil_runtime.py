"""Unit and closed-loop integration tests for SilRuntime."""

from __future__ import annotations

import asyncio
import math
import sys
from pathlib import Path

import pytest

_BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(_BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(_BACKEND_DIR))

from app.schemas.simulation import SimulationCommandRequest, SimulationFaultRequest  # noqa: E402
from app.services.sil_runtime import SilRuntime, SilRuntimeStateError  # noqa: E402


def test_missing_dll_reports_unavailable_without_crashing(tmp_path: Path) -> None:
    missing = tmp_path / "nonexistent_vegapilot_autopilot_sil.dll"
    rt = SilRuntime(dll_path=missing)

    assert rt.dll_loaded is False
    assert rt.status == "STOPPED"
    assert rt.last_error is not None

    status = rt.get_status()
    assert status.dll_loaded is False
    assert status.status == "STOPPED"
    assert status.capabilities["arm_supported"] is False
    assert status.capabilities["mission_upload_supported"] is False

    tel = rt.get_telemetry()
    assert tel.data_source == "UNAVAILABLE"
    assert tel.connection_state == "DISCONNECTED"
    assert tel.sim_time_us is None
    assert tel.armed_state is None
    assert tel.motors_allowed is None
    assert tel.position.lat_deg is None
    assert tel.position.lon_deg is None
    assert tel.actuators.pwm_us is None
    assert tel.battery.source == "UNAVAILABLE"
    assert tel.battery.voltage_v is None
    assert tel.gnss.source == "UNAVAILABLE"
    assert tel.gnss.fix_type is None
    assert tel.sensor_health.imu.state == "UNAVAILABLE"
    assert tel.sensor_health.barometer.state == "UNAVAILABLE"
    assert tel.sensor_health.gnss.state == "UNAVAILABLE"
    assert tel.sensor_health.magnetometer.state == "UNAVAILABLE"
    assert tel.sensor_health.rc.state == "UNAVAILABLE"
    assert tel.failsafe.capabilities.mission_upload_supported is False

    # Starting with missing DLL transitions cleanly to ERROR instead of crashing
    start_status = rt.start(preset="free_flight")
    assert start_status.status == "ERROR"
    assert start_status.dll_loaded is False
    alerts = rt.drain_alerts()
    assert any(a["severity"] == "ERROR" and a["category"] == "SIMULATION" for a in alerts)

    cmd_res = rt.execute_command({"command": "arm"})
    assert cmd_res.accepted is False
    assert cmd_res.fw_status_code == -2


def test_presets_metadata_and_dll_loaded() -> None:
    rt = SilRuntime()
    assert rt.dll_loaded is True

    presets = rt.list_presets()
    preset_ids = {p.id for p in presets}
    assert preset_ids == {
        "free_flight",
        "hover_and_step",
        "rtl_full",
        "rtl_headwind_gust",
        "rtl_gnss_outage",
        "landing_baro_sag",
        "estop_cut",
        "motor_degradation",
    }
    by_id = {p.id: p for p in presets}
    assert by_id["free_flight"].events_count == 0
    assert by_id["rtl_full"].events_count >= 5
    assert by_id["rtl_full"].duration_s == pytest.approx(52.0)


def test_lifecycle_transitions_and_state_guards() -> None:
    rt = SilRuntime()
    assert rt.dll_loaded is True

    with pytest.raises(SilRuntimeStateError):
        rt.pause()
    with pytest.raises(SilRuntimeStateError):
        rt.resume()
    with pytest.raises(SilRuntimeStateError):
        rt.inject_faults({"baro_bias_m": 0.5})

    st = rt.start(
        preset="free_flight",
        speed_multiplier=2.0,
        wind_ned_mps=[1.5, -0.5, 0.0],
        noise_enabled=False,
    )
    assert st.status == "RUNNING"
    assert st.preset == "free_flight"
    assert st.speed_multiplier == pytest.approx(2.0)
    assert st.wind_ned_mps == pytest.approx([1.5, -0.5, 0.0])

    tel = rt.get_telemetry()
    assert tel.data_source == "SIM_SIL"
    assert tel.connection_state == "CONNECTED"
    assert tel.armed_state == "DISARMED"
    assert tel.motors_allowed is False
    assert tel.actuators.pwm_us == [1000, 1000, 1000, 1000]
    assert tel.home_position is None

    assert rt.step_chunk(50) == 50
    assert rt.get_status().elapsed_sim_s == pytest.approx(0.2, abs=1e-6)

    paused = rt.pause()
    assert paused.status == "PAUSED"
    assert rt.step_chunk(25) == 0
    assert rt.get_status().elapsed_sim_s == pytest.approx(0.2, abs=1e-6)

    resumed = rt.resume()
    assert resumed.status == "RUNNING"
    assert rt.step_chunk(25) == 25
    assert rt.get_status().elapsed_sim_s == pytest.approx(0.3, abs=1e-6)

    rt.inject_faults({"wind_ned_mps": [4.0, 4.0, 0.0], "baro_bias_m": 1.2})
    reset_st = rt.reset()
    assert reset_st.status == "RUNNING"
    assert reset_st.elapsed_sim_s == pytest.approx(0.0)
    assert reset_st.wind_ned_mps == pytest.approx([1.5, -0.5, 0.0])
    assert reset_st.faults["baro_bias_m"] == pytest.approx(0.0)

    stopped = rt.stop()
    assert stopped.status == "STOPPED"
    assert rt.step_chunk(10) == 0
    assert rt.get_telemetry().data_source == "UNAVAILABLE"
    assert rt.get_telemetry().connection_state == "DISCONNECTED"
    # Idempotent stop
    assert rt.stop().status == "STOPPED"


def test_wgs84_geodetic_projection_and_stale_detection() -> None:
    now_ms = [1_000_000]
    rt = SilRuntime(stale_threshold_ms=1500, time_ms_fn=lambda: now_ms[0])
    rt.start(preset="hover_and_step", noise_enabled=False)

    # Step 18.0 seconds @ 250 Hz -> vehicle flies to (8 m N, -4 m E, 8 m AGL)
    executed = rt.step_chunk(4500)
    assert executed == 4500

    tel = rt.get_telemetry()
    assert tel.connection_state == "CONNECTED"
    assert tel.data_source == "SIM_SIL"
    assert tel.battery.source == "SIMULATED_PLANT"
    assert tel.gnss.source == "SIMULATED_PLANT"
    assert tel.mission.firmware_accepted is False
    assert tel.home_position is not None
    assert tel.position.north_m is not None
    assert tel.position.east_m is not None
    assert tel.position.lat_deg is not None
    assert tel.position.lon_deg is not None
    assert tel.position.relative_altitude_m is not None

    assert tel.position.north_m == pytest.approx(8.0, abs=1.0)
    assert tel.position.east_m == pytest.approx(-4.0, abs=1.0)
    assert tel.position.relative_altitude_m == pytest.approx(8.0, abs=0.75)

    # Verify geodetic projection matches WGS-84 tangent-plane formulas around (13.0, 77.5)
    lat0 = 13.0
    lon0 = 77.5
    sin_lat = math.sin(math.radians(lat0))
    denom = 1.0 - 0.00669437999014 * sin_lat * sin_lat
    sqrt_d = math.sqrt(denom)
    rn = (6378137.0 * (1.0 - 0.00669437999014)) / (denom * sqrt_d)
    rm_cos = (6378137.0 / sqrt_d) * math.cos(math.radians(lat0))
    expected_lat = lat0 + math.degrees(tel.position.north_m / rn)
    expected_lon = lon0 + math.degrees(tel.position.east_m / rm_cos)
    assert tel.position.lat_deg == pytest.approx(expected_lat, abs=1e-7)
    assert tel.position.lon_deg == pytest.approx(expected_lon, abs=1e-7)

    # Sensor timestamps must be populated from simulated suite
    assert tel.sensor_health.imu.state == "HEALTHY"
    assert tel.sensor_health.imu.last_sample_us is not None
    assert tel.sensor_health.gnss.last_sample_us is not None

    # Advancing wall clock past stale_threshold_ms without stepping triggers STALE
    now_ms[0] += 1600
    assert rt.get_telemetry().connection_state == "STALE"
    rt.step_chunk(1)
    assert rt.get_telemetry().connection_state == "CONNECTED"
    rt.stop()


def test_commands_strictly_through_bridge_and_m1_safety() -> None:
    rt = SilRuntime()
    rt.start(preset="free_flight", noise_enabled=False)

    assert rt.execute_command({"command": "set_home"}).accepted is True
    assert rt.get_telemetry().home_position is not None

    arm_res = rt.execute_command(SimulationCommandRequest(command="arm"))
    assert arm_res.accepted is True
    assert arm_res.fw_status_code == 0

    mode_res = rt.execute_command({"command": "mode", "mode_name": "POSITION_HOLD"})
    assert mode_res.accepted is True

    sp_res = rt.execute_command(
        {"command": "setpoint_ned", "north_m": 4.0, "east_m": 3.0, "alt_m": 5.0, "yaw_deg": 0.0}
    )
    assert sp_res.accepted is True

    # Invalid partial command payload returns accepted=False cleanly
    bad_mode = rt.execute_command({"command": "mode"})
    assert bad_mode.accepted is False
    assert bad_mode.fw_status_code == -1

    bad_sp = rt.execute_command({"command": "setpoint_ned", "north_m": 1.0})
    assert bad_sp.accepted is False
    assert bad_sp.fw_status_code == -1

    # Climb & fly toward setpoint
    rt.step_chunk(1750)  # 7.0 s
    tel_air = rt.get_telemetry()
    assert tel_air.armed_state == "ARMED"
    assert tel_air.motors_allowed is True
    assert tel_air.position.relative_altitude_m is not None
    assert tel_air.position.relative_altitude_m > 2.5

    # E-STOP cuts motors immediately and locks M1 authorization while airborne
    estop_res = rt.execute_command({"command": "emergency_stop"})
    assert estop_res.accepted is True
    tel_estop = rt.get_telemetry()
    assert tel_estop.armed_state == "EMERGENCY_STOP"
    assert tel_estop.motors_allowed is False
    assert tel_estop.actuators.pwm_us == [1000, 1000, 1000, 1000]
    assert tel_estop.failsafe.emergency_stop is True
    # Mode manager updates active_mode to EMERGENCY_STOP on the next 250 Hz tick
    rt.step_chunk(1)
    assert rt.get_telemetry().flight_mode == "EMERGENCY_STOP"

    # M1 safety must reject clearing E-STOP or re-arming while airborne
    clr_air = rt.execute_command({"command": "clear_emergency_stop"})
    assert clr_air.accepted is False
    assert clr_air.fw_status_code == -5  # VP_ERR_SAFETY_LOCK
    arm_blocked = rt.execute_command({"command": "arm"})
    assert arm_blocked.accepted is False
    assert rt.get_telemetry().motors_allowed is False

    # On pad, clear_emergency_stop succeeds once landed=True
    rt.reset()
    assert rt.execute_command({"command": "emergency_stop"}).accepted is True
    assert rt.execute_command({"command": "arm"}).accepted is False
    assert rt.execute_command({"command": "clear_emergency_stop"}).accepted is True
    # Verify command rejection when stopped
    rt.stop()
    stopped_cmd = rt.execute_command({"command": "arm"})
    assert stopped_cmd.accepted is False
    assert stopped_cmd.fw_status_code == -2

    # Verify manual disarm on pad, mode switches (MANUAL / ALTITUDE_HOLD), rtl, and land
    rt.start(preset="free_flight", noise_enabled=False)
    assert rt.execute_command({"command": "set_home"}).accepted is True
    assert rt.execute_command({"command": "arm"}).accepted is True
    assert rt.execute_command({"command": "mode", "mode_name": "MANUAL"}).accepted is True
    assert rt.execute_command({"command": "mode", "mode_name": "ALTITUDE_HOLD"}).accepted is True
    assert rt.execute_command({"command": "mode", "mode_name": "POSITION_HOLD"}).accepted is True
    assert rt.execute_command({"command": "setpoint_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 4.0}).accepted is True
    rt.step_chunk(750)  # climb 3.0 s
    assert rt.execute_command({"command": "rtl"}).accepted is True
    rt.step_chunk(50)
    assert rt.execute_command({"command": "land"}).accepted is True
    assert rt.execute_command({"command": "disarm", "force_emergency_disarm": True}).accepted is True
    assert rt.get_telemetry().armed_state == "DISARMED"
    rt.stop()


def test_fault_injections_and_alert_draining() -> None:
    rt = SilRuntime()
    rt.start(preset="free_flight", noise_enabled=False)
    rt.drain_alerts()  # clear initial start alert

    rt.execute_command({"command": "set_home"})
    rt.execute_command({"command": "arm"})
    rt.execute_command({"command": "mode", "mode_name": "POSITION_HOLD"})
    rt.execute_command({"command": "setpoint_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 5.0})
    rt.step_chunk(750)  # 3.0 s hover

    # Inject baro bias, wind, motor efficiency, and battery voltage override
    st = rt.inject_faults(
        SimulationFaultRequest(
            wind_ned_mps=[2.0, -1.0, 0.0],
            baro_bias_m=0.8,
            motor_index=0,
            motor_eff_scale=0.85,
            batt_soc=0.40,
            batt_override_v=14.1,
        )
    )
    assert st.wind_ned_mps == pytest.approx([2.0, -1.0, 0.0])
    assert st.faults["baro_bias_m"] == pytest.approx(0.8)
    assert st.faults["motor_eff_scale"][0] == pytest.approx(0.85)
    assert st.faults["batt_override_v"] == pytest.approx(14.1)

    rt.step_chunk(50)
    tel = rt.get_telemetry()
    assert tel.battery.voltage_v == pytest.approx(14.1, abs=0.05)
    assert "bias +0.80 m" in (tel.sensor_health.barometer.detail or "")

    # Clear battery override
    st_clr = rt.inject_faults({"clear_batt_override": True})
    assert st_clr.faults["batt_override_v"] is None

    # Inject GNSS outage -> C99 nav degrades and raises GNSS_LOSS
    rt.inject_faults({"gnss_valid": False, "gnss_jump_ned_m": [5.0, -5.0]})
    rt.step_chunk(600)  # 2.4 s > GNSS timeout
    tel_gnss = rt.get_telemetry()
    assert tel_gnss.sensor_health.gnss.state == "FAULT"
    assert tel_gnss.gnss.nav_healthy is False
    assert "GNSS_LOSS" in tel_gnss.failsafe.active_labels

    # Inject motor partial args -> ValueError
    with pytest.raises(ValueError):
        rt.inject_faults({"motor_index": 1})

    # Inject mag, baro, batt, rc faults while paused/running and inspect sensor health
    rt.inject_faults({"mag_valid": False, "baro_valid": False, "batt_valid": False, "rc_link_ok": False})
    rt.step_chunk(50)
    tel_multi = rt.get_telemetry()
    assert tel_multi.sensor_health.magnetometer.state == "FAULT"
    assert tel_multi.sensor_health.barometer.state == "FAULT"
    assert tel_multi.sensor_health.rc.state == "FAULT"
    assert "BATT_FAULT" in tel_multi.failsafe.active_labels
    assert "RC_LOSS" in tel_multi.failsafe.active_labels

    # Clear recoverable faults and inject imu_valid=False + watchdog trip -> immediate C99 EMERGENCY_STOP
    rt.inject_faults({"imu_valid": False, "watchdog_tripped": True})
    rt.step_chunk(5)
    tel_wdt = rt.get_telemetry()
    assert tel_wdt.sensor_health.imu.state == "FAULT"
    assert tel_wdt.armed_state == "EMERGENCY_STOP"
    assert tel_wdt.motors_allowed is False
    assert tel_wdt.actuators.pwm_us == [1000, 1000, 1000, 1000]
    assert "WATCHDOG" in tel_wdt.failsafe.active_labels

    alerts = rt.drain_alerts()
    assert len(alerts) >= 4
    assert any(a["severity"] == "CRITICAL" and "EMERGENCY STOP" in a["message"] for a in alerts)
    assert any("GNSS_LOSS" in a["message"] for a in alerts)
    # Second drain returns empty list
    assert rt.drain_alerts() == []
    rt.stop()


def test_preset_rtl_and_estop_timelines() -> None:
    rt = SilRuntime()

    # Run estop_cut timeline (8.0s)
    rt.start(preset="estop_cut", noise_enabled=False)
    rt.drain_alerts()
    rt.step_chunk(950)  # 3.8 s (airborne before E-STOP at 4.0 s)
    pre_estop = rt.get_telemetry()
    assert pre_estop.armed_state == "ARMED"
    assert (pre_estop.position.relative_altitude_m or 0.0) > 1.5

    rt.step_chunk(100)  # crosses 4.0 s -> 4.2 s
    post_estop = rt.get_telemetry()
    assert post_estop.armed_state == "EMERGENCY_STOP"
    assert post_estop.actuators.pwm_us == [1000, 1000, 1000, 1000]
    estop_alerts = rt.drain_alerts()
    assert any(a["severity"] == "CRITICAL" for a in estop_alerts)

    # Run rtl_full timeline (52.0s = 13000 steps) with default sensor noise matching presets.py
    rt.start(preset="rtl_full", noise_enabled=True)
    rt.drain_alerts()
    rt.step_chunk(13000)
    final_tel = rt.get_telemetry()
    assert final_tel.armed_state == "DISARMED"
    assert final_tel.flight_mode == "DISARMED"
    assert final_tel.landed_confirmed is True
    assert final_tel.motors_allowed is False
    assert (final_tel.position.relative_altitude_m or 0.0) < 0.25

    rtl_alerts = rt.drain_alerts()
    msgs = [a["message"] for a in rtl_alerts]
    assert any("RTL state changed" in m and "CRUISE_HOME" in m for m in msgs)
    assert any("Touchdown confirmed" in m for m in msgs)
    rt.stop()


def test_preset_rtl_gnss_outage_falls_back_to_land() -> None:
    rt = SilRuntime()
    rt.start(preset="rtl_gnss_outage", noise_enabled=True)
    rt.drain_alerts()
    rt.step_chunk(10500)  # 42.0 s

    final_tel = rt.get_telemetry()
    assert final_tel.armed_state == "DISARMED"
    assert final_tel.landed_confirmed is True
    assert final_tel.sensor_health.gnss.state == "FAULT"
    assert "GNSS_LOSS" in final_tel.failsafe.active_labels
    alerts = rt.drain_alerts()
    assert any("GNSS_LOSS" in a["message"] for a in alerts)
    rt.stop()


@pytest.mark.asyncio
async def test_asyncio_runner_loop_drives_sil_and_stops_cleanly() -> None:
    rt = SilRuntime()
    telemetry_frames = []
    alert_batches = []

    rt.start(preset="free_flight", speed_multiplier=2.0, noise_enabled=False)
    await rt.start_loop(
        tick_hz=50.0,
        on_telemetry=lambda t: telemetry_frames.append(t),
        on_alerts=lambda a: alert_batches.extend(a),
    )
    # Idempotent second call
    await rt.start_loop(tick_hz=50.0)

    await asyncio.sleep(0.18)
    await rt.stop_loop()
    # Idempotent stop_loop
    await rt.stop_loop()

    assert rt.get_status().elapsed_sim_s > 0.10
    assert len(telemetry_frames) >= 1
    assert any(a["category"] == "SIMULATION" for a in alert_batches)
    rt.stop()
