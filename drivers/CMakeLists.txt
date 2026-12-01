# Device drivers: hardware-free (abstract bus), built for host tests and the target.
add_library(drivers STATIC mpu6050.cpp)
target_include_directories(drivers PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(drivers PUBLIC core)
fw_firmware_options(drivers)
