cmake_minimum_required(VERSION 3.20)
project(vegapilot VERSION 0.2.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(VEGAPILOT_TARGET "SIM" CACHE STRING "Build target: SIM or ARIES_V3")
set_property(CACHE VEGAPILOT_TARGET PROPERTY STRINGS "SIM" "ARIES_V3")

if(MSVC)
    add_compile_options(/W4 /WX)
else()
    add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion)
endif()

# Platform-independent C99 firmware core (shared identically by SIM and future target)
add_library(vegapilot_core STATIC
    firmware/core/vp_core.c
    firmware/core/vp_scheduler.c
    firmware/mixer/vp_mixer.c
    firmware/failsafe/vp_arming.c
)

target_include_directories(vegapilot_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/core
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/mixer
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/failsafe
)

if(VEGAPILOT_TARGET STREQUAL "SIM")
    target_compile_definitions(vegapilot_core PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    add_library(vegapilot_hal_sim STATIC
        firmware/hal/vp_hal_sim.c
    )
    target_include_directories(vegapilot_hal_sim PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/core
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/hal
    )
    target_compile_definitions(vegapilot_hal_sim PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # Hardware-independent M2 driver foundation & simulation/mock backends
    add_library(vegapilot_drivers STATIC
        firmware/drivers/vp_driver_common.c
        firmware/drivers/imu/vp_imu_sim.c
        firmware/drivers/barometer/vp_baro_sim.c
        firmware/drivers/magnetometer/vp_mag_sim.c
        firmware/drivers/gnss/vp_gnss_sim.c
        firmware/drivers/rc/vp_rc_sim.c
    )
    target_include_directories(vegapilot_drivers PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/include
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/drivers/imu
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/drivers/barometer
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/drivers/magnetometer
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/drivers/gnss
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/drivers/rc
    )
    target_link_libraries(vegapilot_drivers PUBLIC vegapilot_core)
    target_compile_definitions(vegapilot_drivers PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # M2-B1 Portable C99 sensor-processing modules (LPF, gyro bias cal, accel validation, IMU pipeline)
    add_library(vegapilot_sensors STATIC
        firmware/sensors/vp_lpf.c
        firmware/sensors/vp_imu_calib.c
        firmware/sensors/vp_imu_proc.c
    )
    target_include_directories(vegapilot_sensors PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/sensors
    )
    target_link_libraries(vegapilot_sensors PUBLIC vegapilot_core vegapilot_drivers)
    target_compile_definitions(vegapilot_sensors PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # M2-B2/B3 Portable C99 attitude & navigation estimator modules
    add_library(vegapilot_estimator STATIC
        firmware/estimator/vp_quat.c
        firmware/estimator/vp_ahrs.c
        firmware/estimator/vp_baro_proc.c
        firmware/estimator/vp_gnss_proc.c
        firmware/estimator/vp_nav_est.c
    )
    target_include_directories(vegapilot_estimator PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/estimator
    )
    target_link_libraries(vegapilot_estimator PUBLIC vegapilot_core vegapilot_drivers vegapilot_sensors)
    target_compile_definitions(vegapilot_estimator PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # M2-B4.1/B4.2 Portable C99 cascaded rate, attitude, altitude, and position controllers
    add_library(vegapilot_control STATIC
        firmware/control/vp_pid.c
        firmware/control/vp_rate_ctl.c
        firmware/control/vp_att_ctl.c
        firmware/control/vp_thrust_alloc.c
        firmware/control/vp_alt_ctl.c
        firmware/control/vp_pos_ctl.c
    )
    target_include_directories(vegapilot_control PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/control
    )
    target_link_libraries(vegapilot_control PUBLIC vegapilot_core vegapilot_sensors vegapilot_estimator)
    target_compile_definitions(vegapilot_control PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # M2-B4.3 Portable C99 flight-mode manager & supervisory controller
    add_library(vegapilot_flight_modes STATIC
        firmware/flight_modes/vp_mode_manager.c
    )
    target_include_directories(vegapilot_flight_modes PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/flight_modes
    )
    target_link_libraries(vegapilot_flight_modes PUBLIC vegapilot_core vegapilot_estimator vegapilot_control)
    target_compile_definitions(vegapilot_flight_modes PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # M2-B5.1/B5.2 Portable C99 autonomous mission, RTL & controlled landing navigation modules
    add_library(vegapilot_navigation STATIC
        firmware/navigation/mission/vp_mission.c
        firmware/navigation/rtl/vp_rtl.c
        firmware/navigation/landing/vp_land.c
    )
    target_include_directories(vegapilot_navigation PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/navigation/mission
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/navigation/rtl
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/navigation/landing
    )
    target_link_libraries(vegapilot_navigation PUBLIC vegapilot_core vegapilot_estimator vegapilot_control vegapilot_flight_modes)
    target_compile_definitions(vegapilot_navigation PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # M1 Safety SIL shared library (.dll on Windows) for existing M1 safety & GCS tests
    add_library(vegapilot_sil SHARED
        firmware/core/vp_sil_api.c
    )
    target_link_libraries(vegapilot_sil PRIVATE vegapilot_core vegapilot_hal_sim)
    target_compile_definitions(vegapilot_sil PRIVATE VEGAPILOT_SIL_BUILD_DLL=1 VEGAPILOT_DESKTOP_SIL=1)
    set_target_properties(vegapilot_sil PROPERTIES PREFIX "")

    # Phase 6 Portable C99 transport-independent MAVLink v2 communication layer
    add_library(vegapilot_comm STATIC
        firmware/communication/src/vp_ringbuf.c
        firmware/communication/src/vp_mavlink.c
        firmware/communication/src/vp_mission_proto.c
        firmware/communication/src/vp_comm.c
    )
    target_include_directories(vegapilot_comm PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/communication/include
    )
    target_link_libraries(vegapilot_comm PUBLIC vegapilot_core vegapilot_estimator vegapilot_flight_modes vegapilot_navigation)
    target_compile_definitions(vegapilot_comm PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # M2 Full Autopilot + RTL + Controlled Landing SIL shared library (.dll on Windows)
    add_library(vegapilot_autopilot_sil SHARED
        firmware/core/vp_autopilot_sil_api.c
    )
    target_link_libraries(vegapilot_autopilot_sil PRIVATE
        vegapilot_core
        vegapilot_hal_sim
        vegapilot_drivers
        vegapilot_sensors
        vegapilot_estimator
        vegapilot_control
        vegapilot_flight_modes
        vegapilot_navigation
        vegapilot_comm
    )
    target_compile_definitions(vegapilot_autopilot_sil PRIVATE VEGAPILOT_AP_SIL_BUILD_DLL=1 VEGAPILOT_DESKTOP_SIL=1)
    set_target_properties(vegapilot_autopilot_sil PROPERTIES PREFIX "")

    # C Unit Tests
    enable_testing()
    set(VP_UNIT_TESTS
        test_scheduler
        test_mixer
        test_arming
        test_hal_sim
        test_sensor_drivers
        test_sensor_processing
        test_estimator
        test_nav_estimator
        test_control
        test_alt_pos_control
        test_flight_modes
        test_mission
        test_rtl
        test_landing
        test_rtl_land_safety
        test_recovery_auth
        test_ringbuf
        test_mavlink
        test_mission_proto
        test_comm_link
    )
    foreach(t ${VP_UNIT_TESTS})
        add_executable(${t} tests/unit/${t}.c)
        target_link_libraries(${t} PRIVATE "$<LINK_GROUP:RESCAN,vegapilot_core,vegapilot_hal_sim,vegapilot_drivers,vegapilot_sensors,vegapilot_estimator,vegapilot_control,vegapilot_flight_modes,vegapilot_navigation,vegapilot_comm>")
        target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests/unit)
        add_test(NAME ${t} COMMAND ${t})
    endforeach()

elseif(VEGAPILOT_TARGET STREQUAL "ARIES_V3")
    message(FATAL_ERROR "ARIES_V3 target build is gated until Phase 7 physical hardware and SDK verification.")
else()
    message(FATAL_ERROR "Unsupported VEGAPILOT_TARGET='${VEGAPILOT_TARGET}'. Expected SIM or ARIES_V3.")
endif()
