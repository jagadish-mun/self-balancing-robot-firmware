cmake_minimum_required(VERSION 3.25)

set(TARGET "host" CACHE STRING "Build target: host | stm32f411")
set_property(CACHE TARGET PROPERTY STRINGS host stm32f411)

project(balance_bot LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(cmake/warnings.cmake)
add_subdirectory(core)
add_subdirectory(drivers)

if("${TARGET}" STREQUAL "host")
  # Sanitizers on everything in the host build (CLAUDE.md section 11).
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)

  include(FetchContent)
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SYSTEM)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  enable_testing()
  include(GoogleTest)
  add_subdirectory(sim)
  add_subdirectory(tests)
elseif("${TARGET}" STREQUAL "stm32f411")
  enable_language(ASM)  # vendor startup file
  add_subdirectory(platform/stm32f411)
else()
  message(FATAL_ERROR "Unknown TARGET '${TARGET}' (expected host or stm32f411)")
endif()
