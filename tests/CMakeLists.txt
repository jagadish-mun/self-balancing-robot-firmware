# One executable per test file; add new ones to this list.
set(BB_TESTS
  test_smoke
  test_pid
  test_complementary_filter
  test_kalman_pitch
  test_imu_calibration
  test_deadline_monitor
  test_fault_monitor
  test_state_machine
  test_handoff
  test_motor_mixer
  test_balance_controller
  test_closed_loop
  test_protocol
  test_platform_logic
  test_mpu6050
)

foreach(t ${BB_TESTS})
  add_executable(${t} ${t}.cpp)
  fw_target_options(${t})
  target_include_directories(${t} PRIVATE ${PROJECT_SOURCE_DIR})
  target_link_libraries(${t} PRIVATE sim drivers GTest::gtest_main)
  gtest_discover_tests(${t})
endforeach()

# Host tool (tools/protocol.py) shares golden frames with test_protocol.cpp.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME py_protocol
           COMMAND ${Python3_EXECUTABLE} -m unittest discover -s ${PROJECT_SOURCE_DIR}/tools -p "test_*.py")
endif()
