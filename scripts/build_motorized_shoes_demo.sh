#!/usr/bin/env bash
# Builds build/motorized_shoes_demo_app from scripts/motorized_shoes_demo.cpp and
# the existing node sources in src/ (same sources and flags as
# motorized_shoe_slip_app in CMakeLists.txt, which is left untouched).
#
#   ./scripts/build_motorized_shoes_demo.sh
#   sudo ./build/motorized_shoes_demo_app
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p build

CXX="${CXX:-g++}"
"$CXX" -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude \
  scripts/motorized_shoes_demo.cpp \
  src/can_utils.cpp \
  src/canopen_utils.cpp \
  src/gait_fsm.cpp \
  src/config.cpp \
  src/data_logger.cpp \
  src/keyboard_input.cpp \
  src/read_can_interpret_imu_node.cpp \
  src/gait_phase_detection_node.cpp \
  src/send_can_command_to_elmo_node.cpp \
  src/read_can_malfunction_from_elmo_node.cpp \
  -o build/motorized_shoes_demo_app -pthread

echo "built: $ROOT/build/motorized_shoes_demo_app"
