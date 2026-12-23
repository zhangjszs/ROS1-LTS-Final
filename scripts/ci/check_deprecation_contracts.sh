#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

FAIL=0

match_pattern() {
  local pattern="$1"
  local file="$2"
  if command -v rg >/dev/null 2>&1; then
    rg -q --fixed-strings "$pattern" "$file"
  else
    grep -F -q "$pattern" "$file"
  fi
}

check_contains() {
  local file="$1"
  local pattern="$2"
  local label="$3"
  if ! match_pattern "$pattern" "$file"; then
    echo "[FAIL] ${label}: missing '${pattern}'"
    FAIL=1
  fi
}

check_not_contains() {
  local file="$1"
  local pattern="$2"
  local label="$3"
  if match_pattern "$pattern" "$file"; then
    echo "[FAIL] ${label}: should not contain '${pattern}'"
    FAIL=1
  fi
}

check_common_legacy_removed() {
  local file="$1"
  local label="$2"
  check_not_contains "$file" '<arg name="publish_legacy_cmd_topic"' "${label}"
  check_not_contains "$file" '<arg name="subscribe_legacy_topics"' "${label}"
}

check_vehicle_legacy_removed() {
  local file="$1"
  local label="$2"
  check_not_contains "$file" '<arg name="subscribe_legacy_cmd_topic"' "${label}"
}

main() {
  local missions=(
    "${ROOT_DIR}/src/fsd_launch/launch/trackdrive.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/autocross.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/skidpad.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/acceleration.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/ebs_test.launch"
  )

  for mission in "${missions[@]}"; do
    echo "[INFO] checking removed legacy topics: ${mission##*/}"
    check_common_legacy_removed "$mission" "${mission##*/}"
    check_vehicle_legacy_removed "$mission" "${mission##*/}"
  done

  local full_sim="${ROOT_DIR}/src/fsd_launch/launch/simulation/full_simulation.launch"
  echo "[INFO] checking removed legacy topics: ${full_sim##*/}"
  check_common_legacy_removed "$full_sim" "${full_sim##*/}"

  local mission_stack="${ROOT_DIR}/src/fsd_launch/launch/subsystems/mission_stack.launch"
  echo "[INFO] checking removed mission stack legacy topics"
  check_not_contains "$mission_stack" '<arg name="publish_legacy_cmd_topic"' "mission_stack"
  check_not_contains "$mission_stack" '<arg name="subscribe_legacy_topics"' "mission_stack"
  check_not_contains "$mission_stack" '<arg name="subscribe_legacy_cmd_topic"' "mission_stack"

  local control_subsystem="${ROOT_DIR}/src/fsd_launch/launch/subsystems/control.launch"
  local control_entry="${ROOT_DIR}/src/control_ros/launch/controler.launch"
  echo "[INFO] checking control file-fallback defaults"
  check_contains "$control_subsystem" '<arg name="enable_file_mode_fallback" default="false"' "control_subsystem"
  check_contains "$control_subsystem" '<arg name="enable_external_stop_file" default="false"' "control_subsystem"
  check_contains "$control_entry" '<arg name="enable_file_mode_fallback" default="false"' "control_entry"
  check_contains "$control_entry" '<arg name="enable_external_stop_file" default="false"' "control_entry"

  local viz_launch="${ROOT_DIR}/src/fsd_visualization/launch/visualization.launch"
  echo "[INFO] checking visualization legacy path compatibility defaults"
  check_contains "$viz_launch" '<arg name="enable_legacy_partial_full" default="false"' "visualization"
  check_contains "$viz_launch" '<param name="compat/enable_legacy_partial_full" value="$(arg enable_legacy_partial_full)"' "visualization"

  local stage2_missions=(
    "${ROOT_DIR}/src/fsd_launch/launch/trackdrive.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/autocross.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/skidpad.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/acceleration.launch"
    "${ROOT_DIR}/src/fsd_launch/launch/ebs_test.launch"
  )
  echo "[INFO] checking mission launches are wired via mission_stack"
  for mission in "${stage2_missions[@]}"; do
    check_contains "$mission" 'subsystems/mission_stack.launch' "${mission##*/}"
    check_not_contains "$mission" 'subsystems/perception.launch' "${mission##*/}"
    check_not_contains "$mission" 'subsystems/localization.launch' "${mission##*/}"
    check_not_contains "$mission" 'subsystems/planning.launch' "${mission##*/}"
    check_not_contains "$mission" 'subsystems/control.launch' "${mission##*/}"
    check_not_contains "$mission" 'subsystems/vehicle.launch' "${mission##*/}"
  done

  if [[ "$FAIL" -ne 0 ]]; then
    echo "[RESULT] deprecation contract check FAILED"
    exit 1
  fi

  echo "[RESULT] deprecation contract check PASSED"
}

main "$@"
