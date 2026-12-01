# Host-only: plant model, simulated HAL and scenario runner (library), plus the CLI.
add_library(sim STATIC
  pendulum_model.cpp
  scenario.cpp
  ${PROJECT_SOURCE_DIR}/platform/host_sim/sim_hal.cpp
)
target_include_directories(sim PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(sim PUBLIC core)
fw_target_options(sim)

add_executable(sim_main sim_main.cpp)
target_link_libraries(sim_main PRIVATE sim)
fw_target_options(sim_main)
