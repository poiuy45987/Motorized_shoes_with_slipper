cmake_minimum_required(VERSION 3.16)
project(motorized_shoe_cpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include)

add_executable(motorized_shoe_app
  src/main.cpp
  src/can_utils.cpp
  src/canopen_utils.cpp
  src/gait_fsm.cpp
  src/config.cpp
  src/data_logger.cpp
  src/keyboard_input.cpp
  src/read_can_interpret_imu_node.cpp
  src/gait_phase_detection_node.cpp
  src/send_can_command_to_elmo_node.cpp
  src/read_can_malfunction_from_elmo_node.cpp
)

target_link_libraries(motorized_shoe_app pthread)

add_executable(motorized_shoe_imu_gait_app
  src/main_imu_gait.cpp
  src/can_utils.cpp
  src/gait_fsm.cpp
  src/config.cpp
  src/data_logger.cpp
  src/read_can_interpret_imu_node.cpp
  src/gait_phase_detection_node.cpp
)

target_link_libraries(motorized_shoe_imu_gait_app pthread)

add_executable(motorized_shoe_slip_app
  src/main_slip.cpp
  src/can_utils.cpp
  src/canopen_utils.cpp
  src/gait_fsm.cpp
  src/config.cpp
  src/data_logger.cpp
  src/keyboard_input.cpp
  src/read_can_interpret_imu_node.cpp
  src/gait_phase_detection_node.cpp
  src/send_can_command_to_elmo_node.cpp
  src/read_can_malfunction_from_elmo_node.cpp
  src/slip_perturbation_node.cpp
  src/stance_estimator.cpp
)

target_link_libraries(motorized_shoe_slip_app pthread)

add_executable(motorized_shoe_schedule_app
  src/main_schedule.cpp
  src/slip_schedule.cpp
  src/can_utils.cpp
  src/canopen_utils.cpp
  src/gait_fsm.cpp
  src/config.cpp
  src/data_logger.cpp
  src/keyboard_input.cpp
  src/read_can_interpret_imu_node.cpp
  src/gait_phase_detection_node.cpp
  src/send_can_command_to_elmo_node.cpp
  src/read_can_malfunction_from_elmo_node.cpp
  src/slip_perturbation_node.cpp
  src/stance_estimator.cpp
)

target_link_libraries(motorized_shoe_schedule_app pthread)

add_executable(send_zero_velocity_to_elmo
  src/send_zero_velocity_to_elmo.cpp
  src/can_utils.cpp
  src/canopen_utils.cpp
)

target_link_libraries(send_zero_velocity_to_elmo pthread)

add_executable(disable_elmo_drive
  src/disable_elmo_drive.cpp
  src/can_utils.cpp
  src/canopen_utils.cpp
)

target_link_libraries(disable_elmo_drive pthread)

# Offline gait-FSM replay against logged IMU samples (no CAN, no hardware).
add_executable(gait_fsm_replay
  tools/gait_fsm_replay.cpp
  src/gait_fsm.cpp
  src/config.cpp
)

# Offline check of the slip-schedule runner against simulated slip nodes.
add_executable(slip_schedule_sim
  tools/slip_schedule_sim.cpp
  src/slip_schedule.cpp
  src/gait_fsm.cpp
  src/config.cpp
)

# Bench actuator-tracking test: timer-driven slip bursts, no IMU / gait FSM
# (config/bench_tests.yaml, docs/bench_session.md).
add_executable(wrlshoe_bench
  src/main_bench.cpp
  src/can_utils.cpp
  src/canopen_utils.cpp
  src/config.cpp
  src/gait_fsm.cpp
  src/data_logger.cpp
  src/keyboard_input.cpp
  src/send_can_command_to_elmo_node.cpp
  src/read_can_malfunction_from_elmo_node.cpp
)

target_link_libraries(wrlshoe_bench pthread)
