# STM32F411 firmware image (CLAUDE.md section 11). Vendor files come from tools/fetch_third_party.sh.
set(TP ${PROJECT_SOURCE_DIR}/third_party)
if(NOT EXISTS ${TP}/cmsis_device_f4/Include/stm32f411xe.h)
  message(FATAL_ERROR "third_party/ is missing: run tools/fetch_third_party.sh")
endif()

set(VENDOR_SOURCES
  ${TP}/cmsis_device_f4/Source/Templates/gcc/startup_stm32f411xe.s
  ${TP}/cmsis_device_f4/Source/Templates/system_stm32f4xx.c
)
# Vendor code is compiled as-is, without our -Werror warning set.
set_source_files_properties(${VENDOR_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")

# Code shared by every image built for this board.
set(PLATFORM_SOURCES board.cpp i2c_dma.cpp uart_dma.cpp flash_store.cpp stm32_hal.cpp syscalls.cpp
    ${VENDOR_SOURCES})
target_compile_options(core PRIVATE -fstack-usage)

# stm32_image(<name> <main source>): <name>.elf / .bin / .map in the build directory.
function(stm32_image name main_src)
  add_executable(${name} ${main_src} ${PLATFORM_SOURCES})
  set_target_properties(${name} PROPERTIES SUFFIX ".elf" RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
  target_compile_definitions(${name} PRIVATE STM32F411xE HSE_VALUE=25000000U)
  target_include_directories(${name} SYSTEM PRIVATE
    ${TP}/cmsis_device_f4/Include ${TP}/cmsis_core/Include ${TP}/stm32f4xx_ll/Inc)
  target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR})
  fw_firmware_options(${name})
  # Per-function stack usage (.su files) for the control path, and a link map.
  target_compile_options(${name} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-fstack-usage>)
  target_link_libraries(${name} PRIVATE core drivers)
  target_link_options(${name} PRIVATE
    -T${CMAKE_CURRENT_SOURCE_DIR}/stm32f411ce.ld
    --specs=nosys.specs
    -nostartfiles  # ST's Reset_Handler is the entry; newlib's crt0 (exit/stdio/malloc) is not linked
    -Wl,-Map=${CMAKE_BINARY_DIR}/${name}.map
    -Wl,--print-memory-usage)
  add_custom_command(TARGET ${name} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary ${name}.elf ${name}.bin
    COMMAND ${CMAKE_SIZE} ${name}.elf
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "${name}.bin + size")
endfunction()

stm32_image(firmware main.cpp)             # the robot
stm32_image(firmware_imu bringup_imu.cpp)  # IMU bring-up: streams IMU_RAW, motors can never run
stm32_image(firmware_bench main.cpp)       # full control loop + timing, motor outputs forced OFF
target_compile_definitions(firmware_bench PRIVATE BENCH_MOTORS_DISABLED)
