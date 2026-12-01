# Cross toolchain for STM32F411 (Cortex-M4F, single-precision FPU).
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Found on PATH, or in the usual install locations: the no-sudo unpack in ~/.local (see
# CLAUDE.md section 11) or the Homebrew cask / Arm installer under /Applications.
file(GLOB _arm_app_bins "/Applications/ArmGNUToolchain/*/arm-none-eabi/bin")
find_program(ARM_GCC arm-none-eabi-gcc
             HINTS "$ENV{HOME}/.local/arm-gnu-toolchain/bin" ${_arm_app_bins} REQUIRED)
get_filename_component(_arm_bin "${ARM_GCC}" DIRECTORY)

set(CMAKE_C_COMPILER "${_arm_bin}/arm-none-eabi-gcc")
set(CMAKE_CXX_COMPILER "${_arm_bin}/arm-none-eabi-g++")
set(CMAKE_ASM_COMPILER "${_arm_bin}/arm-none-eabi-gcc")
set(CMAKE_OBJCOPY "${_arm_bin}/arm-none-eabi-objcopy")
set(CMAKE_SIZE "${_arm_bin}/arm-none-eabi-size")

# No host executables can run; test compiles as static libs.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(CMAKE_C_FLAGS_INIT "${MCU_FLAGS} -ffunction-sections -fdata-sections")
set(CMAKE_CXX_FLAGS_INIT "${MCU_FLAGS} -ffunction-sections -fdata-sections")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${MCU_FLAGS} -Wl,--gc-sections --specs=nano.specs")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
