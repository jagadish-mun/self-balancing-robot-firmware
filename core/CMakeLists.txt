# Hardware-free firmware core. Built for both host and target.
add_library(core STATIC
  control/balance_controller.cpp
  control/motor_mixer.cpp
  control/pid.cpp
  estimation/complementary_filter.cpp
  estimation/kalman_pitch.cpp
  estimation/imu_calibration.cpp
  safety/fault_monitor.cpp
  safety/state_machine.cpp
  telemetry/protocol.cpp
  timing/deadline_monitor.cpp
)
target_include_directories(core PUBLIC ${PROJECT_SOURCE_DIR})
fw_firmware_options(core)
