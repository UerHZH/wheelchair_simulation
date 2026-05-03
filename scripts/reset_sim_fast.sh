#!/usr/bin/env bash
# Fast simulation reset helper.
#
# Default behavior now prefers an in-process reset that keeps the current
# Gazebo/RViz GUI session alive. A full teardown + relaunch path is retained
# as a fallback for cases where the running stack is unhealthy or services are
# unavailable.
#
# Usage examples:
#   bash scripts/reset_sim_fast.sh
#   bash scripts/reset_sim_fast.sh --mode relaunch
#   bash scripts/reset_sim_fast.sh --run-lqr true --target-sender false
#   bash scripts/reset_sim_fast.sh --keep-paused --target-pos 1.0 --target-yaw 0.2

# set -euo pipefail  # Disabled: causes terminal exit on Ctrl+C during ROS2 commands

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
ENV_SCRIPT="${WORKSPACE_ROOT}/scripts/use_sim_env.sh"
PID_FILE="/tmp/wheelchair_sim_fast_launch.pid"
LOG_FILE="/tmp/wheelchair_sim_fast_launch.log"

RUN_LQR="true"
RUN_CASCADE="false"
TARGET_SENDER="false"
TARGET_POS="0.0"
TARGET_YAW="0.0"
GAZEBO_GUI="true"
RUN_RVIZ="true"
KEEP_PAUSED="false"
GAZEBO_VERBOSE="false"
GAZEBO_SOFTWARE_RENDERING="true"
WAIT_TIMEOUT="90"
PAUSE_AFTER_READY="false"
RESET_MODE="in_process"
INITIAL_X="0.0"
INITIAL_Y="0.0"
INITIAL_Z="0.45"
INITIAL_ROLL_DEG="0.0"
INITIAL_PITCH_DEG="0.0"
INITIAL_YAW_DEG="0.0"

EXTRA_LAUNCH_ARGS=()

usage() {
  cat <<EOF
Fast simulation reset helper.

This script prefers an in-process reset that keeps the currently running
Gazebo/RViz windows alive. Use --mode relaunch to force a full stack restart.

Options:
  --mode <in_process|relaunch>     Reset strategy (default: in_process)
  --initial-x <m>                  Episode reset X position (default: 0.0)
  --initial-y <m>                  Episode reset Y position (default: 0.0)
  --initial-z <m>                  Episode reset Z position (default: 0.45)
  --initial-roll-deg <deg>         Episode reset roll (default: 0.0)
  --initial-pitch-deg <deg>        Episode reset pitch (default: 0.0)
  --initial-yaw-deg <deg>          Episode reset yaw (default: 0.0)
  --run-lqr <true|false>           Launch LQR controller (default: true)
  --run-cascade <true|false>       Launch cascade controller (default: false)
  --target-sender <true|false>    Launch built-in target sender (default: false)
  --target-pos <m>                Target sender position (default: 0.0)
  --target-yaw <rad>              Target sender yaw (default: 0.0)
  --gazebo-gui <true|false>       Enable Gazebo GUI (default: true)
  --run-rviz <true|false>         Enable RViz (default: true)
  --gazebo-verbose <true|false>   Enable verbose Gazebo logs (default: false)
  --software-rendering <true|false>
                                  Enable Gazebo software rendering (default: true)
  --keep-paused                   Pause physics after readiness checks pass
  --wait-timeout <sec>            Readiness timeout in seconds (default: 90)
  --launch-arg <name:=value>      Extra argument passed through to sim.launch.py
  -h, --help                      Show this help

Examples:
  bash scripts/reset_sim_fast.sh
  bash scripts/reset_sim_fast.sh --run-lqr true --target-sender false
  bash scripts/reset_sim_fast.sh --keep-paused --launch-arg world_file:=/tmp/custom.world
EOF
}

bool_arg() {
  case "$1" in
    true|false) ;;
    *)
      echo "[reset] Expected true|false, got: $1" >&2
      exit 2
      ;;
  esac
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)
      case "$2" in
        in_process|relaunch) RESET_MODE="$2" ;;
        *) echo "[reset] Expected mode in_process|relaunch, got: $2" >&2; exit 2 ;;
      esac
      shift 2 ;;
    --initial-x) INITIAL_X="$2"; shift 2 ;;
    --initial-y) INITIAL_Y="$2"; shift 2 ;;
    --initial-z) INITIAL_Z="$2"; shift 2 ;;
    --initial-roll-deg) INITIAL_ROLL_DEG="$2"; shift 2 ;;
    --initial-pitch-deg) INITIAL_PITCH_DEG="$2"; shift 2 ;;
    --initial-yaw-deg) INITIAL_YAW_DEG="$2"; shift 2 ;;
    --run-lqr) bool_arg "$2"; RUN_LQR="$2"; shift 2 ;;
    --run-cascade) bool_arg "$2"; RUN_CASCADE="$2"; shift 2 ;;
    --target-sender) bool_arg "$2"; TARGET_SENDER="$2"; shift 2 ;;
    --target-pos) TARGET_POS="$2"; shift 2 ;;
    --target-yaw) TARGET_YAW="$2"; shift 2 ;;
    --gazebo-gui) bool_arg "$2"; GAZEBO_GUI="$2"; shift 2 ;;
    --run-rviz) bool_arg "$2"; RUN_RVIZ="$2"; shift 2 ;;
    --gazebo-verbose) bool_arg "$2"; GAZEBO_VERBOSE="$2"; shift 2 ;;
    --software-rendering) bool_arg "$2"; GAZEBO_SOFTWARE_RENDERING="$2"; shift 2 ;;
    --wait-timeout) WAIT_TIMEOUT="$2"; shift 2 ;;
    --keep-paused) KEEP_PAUSED="true"; PAUSE_AFTER_READY="true"; shift 1 ;;
    --launch-arg) EXTRA_LAUNCH_ARGS+=("$2"); shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[reset] Unknown arg: $1" >&2; usage; exit 2 ;;
  esac
done

if [[ ! -f "${ENV_SCRIPT}" ]]; then
  echo "[reset] Missing environment helper: ${ENV_SCRIPT}" >&2
  exit 1
fi

if ! command -v ros2 >/dev/null 2>&1; then
  echo "[reset] ros2 command not found. Please source ROS 2 first." >&2
  exit 1
fi

source_safe_setup() {
  local setup_file="$1"
  if [[ -f "${setup_file}" ]]; then
    set +u
    # shellcheck disable=SC1090
    source "${setup_file}"
    set -u
  fi
}

# Keep every restart on the same ROS graph.
# shellcheck disable=SC1090
source "${ENV_SCRIPT}"
source_safe_setup "${WORKSPACE_ROOT}/install/setup.bash"

call_empty_service() {
  local service="$1"
  ros2 service call "${service}" std_srvs/srv/Empty "{}" >/dev/null 2>&1
}

publish_zero_cmd_vel() {
  timeout 3s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
    >/dev/null 2>&1 || true
}

publish_zero_target() {
  timeout 3s ros2 topic pub --once /target_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: 'odom'}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" \
    >/dev/null 2>&1 || true
}

set_pose_reset_params() {
  ros2 param set /episode_reset_manager initial_x "${INITIAL_X}" >/dev/null 2>&1 || return 1
  ros2 param set /episode_reset_manager initial_y "${INITIAL_Y}" >/dev/null 2>&1 || return 1
  ros2 param set /episode_reset_manager initial_z "${INITIAL_Z}" >/dev/null 2>&1 || return 1
  ros2 param set /episode_reset_manager initial_roll_deg "${INITIAL_ROLL_DEG}" >/dev/null 2>&1 || return 1
  ros2 param set /episode_reset_manager initial_pitch_deg "${INITIAL_PITCH_DEG}" >/dev/null 2>&1 || return 1
  ros2 param set /episode_reset_manager initial_yaw_deg "${INITIAL_YAW_DEG}" >/dev/null 2>&1 || return 1
}

have_topic() {
  local topic="$1"
  ros2 topic list 2>/dev/null | grep -Fxq "${topic}"
}

have_service() {
  local service="$1"
  ros2 service list 2>/dev/null | grep -Fxq "${service}"
}

have_node() {
  local node="$1"
  ros2 node list 2>/dev/null | grep -Fxq "${node}"
}

wait_for_node() {
  local node="$1"
  local deadline="$2"
  while (( SECONDS < deadline )); do
    if have_node "${node}"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

wait_for_any_service() {
  local deadline="$1"
  shift
  local service
  while (( SECONDS < deadline )); do
    for service in "$@"; do
      if have_service "${service}"; then
        printf '%s\n' "${service}"
        return 0
      fi
    done
    sleep 1
  done
  return 1
}

wait_for_service() {
  local service="$1"
  local deadline="$2"
  while (( SECONDS < deadline )); do
    if have_service "${service}"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

wait_for_topic() {
  local topic="$1"
  local deadline="$2"
  while (( SECONDS < deadline )); do
    if have_topic "${topic}"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

wait_for_topic_sample() {
  local topic="$1"
  local deadline="$2"
  while (( SECONDS < deadline )); do
    if timeout 5s ros2 topic echo --once "${topic}" >/dev/null 2>&1; then
      return 0
    fi
    sleep 1
  done
  return 1
}

wait_for_controller_state() {
  local controller="$1"
  local deadline="$2"
  while (( SECONDS < deadline )); do
    if ros2 control list_controllers 2>/dev/null | python3 -c 'import re, sys
controller = sys.argv[1]
text = sys.stdin.read()
text = re.sub(r"\x1b\[[0-9;]*m", "", text)
for line in text.splitlines():
    parts = line.split()
    if len(parts) >= 3 and parts[0] == controller and parts[-1] == "active":
        raise SystemExit(0)
raise SystemExit(1)
' "${controller}"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

resolve_service() {
  local deadline="$1"
  shift
  wait_for_any_service "${deadline}" "$@"
}

in_process_reset() {
  local deadline=$((SECONDS + WAIT_TIMEOUT))
  local pause_service
  local unpause_service
  local reset_service

  echo "[reset] waiting for in-process reset services"
  wait_for_node "/gazebo" "${deadline}" || {
    echo "[reset] /gazebo node not reachable for in-process reset" >&2
    return 1
  }

  pause_service="$(resolve_service "${deadline}" "/gazebo/pause_physics" "/pause_physics")" || {
    echo "[reset] pause_physics service not reachable" >&2
    return 1
  }
  unpause_service="$(resolve_service "${deadline}" "/gazebo/unpause_physics" "/unpause_physics")" || {
    echo "[reset] unpause_physics service not reachable" >&2
    return 1
  }
  reset_service="$(resolve_service "${deadline}" "/gazebo/reset_world" "/reset_world" "/gazebo/reset_simulation" "/reset_simulation")" || {
    echo "[reset] reset_world/reset_simulation service not reachable" >&2
    return 1
  }
  wait_for_service "/torque_bridge/reset_episode" "${deadline}" || {
    echo "[reset] /torque_bridge/reset_episode not reachable" >&2
    return 1
  }
  wait_for_service "/episode_reset_manager/reset_episode_pose" "${deadline}" || {
    echo "[reset] /episode_reset_manager/reset_episode_pose not reachable" >&2
    return 1
  }
  wait_for_service "/episode_reset_manager/set_parameters" "${deadline}" || {
    echo "[reset] /episode_reset_manager/set_parameters not reachable" >&2
    return 1
  }
  if [[ "${RUN_LQR}" == "true" ]]; then
    wait_for_service "/lqr_controller/reset_episode" "${deadline}" || {
      echo "[reset] /lqr_controller/reset_episode not reachable" >&2
      return 1
    }
  fi

  publish_zero_cmd_vel
  publish_zero_target

  if ! set_pose_reset_params; then
    echo "[reset] failed to configure episode reset pose" >&2
    return 1
  fi

  echo "[reset] pausing physics via ${pause_service}"
  call_empty_service "${pause_service}" || {
    echo "[reset] failed to pause physics" >&2
    return 1
  }

  echo "[reset] resetting Gazebo world via ${reset_service}"
  call_empty_service "${reset_service}" || {
    echo "[reset] failed to reset gazebo world" >&2
    return 1
  }

  echo "[reset] setting episode reset pose"
  call_empty_service "/episode_reset_manager/reset_episode_pose" || {
    echo "[reset] failed to reset gazebo pose" >&2
    return 1
  }

  echo "[reset] resetting torque_bridge state"
  call_empty_service "/torque_bridge/reset_episode" || {
    echo "[reset] failed to reset torque_bridge" >&2
    return 1
  }

  if [[ "${RUN_LQR}" == "true" ]]; then
    echo "[reset] resetting lqr_controller state"
    call_empty_service "/lqr_controller/reset_episode" || {
      echo "[reset] failed to reset lqr_controller" >&2
      return 1
    }
  fi

  echo "[reset] unpausing physics via ${unpause_service}"
  call_empty_service "${unpause_service}" || {
    echo "[reset] failed to unpause physics" >&2
    return 1
  }

  publish_zero_cmd_vel
  publish_zero_target

  wait_for_topic "/odom" "${deadline}" || {
    echo "[reset] /odom topic not available after in-process reset" >&2
    return 1
  }
  wait_for_topic "/imu/data" "${deadline}" || {
    echo "[reset] /imu/data topic not available after in-process reset" >&2
    return 1
  }
  wait_for_topic_sample "/odom" "${deadline}" || {
    echo "[reset] /odom did not publish after in-process reset" >&2
    return 1
  }
  wait_for_topic_sample "/imu/data" "${deadline}" || {
    echo "[reset] /imu/data did not publish after in-process reset" >&2
    return 1
  }

  if [[ "${RUN_LQR}" == "true" ]]; then
    wait_for_service "/lqr_controller/set_parameters" "${deadline}" || {
      echo "[reset] /lqr_controller/set_parameters not reachable after in-process reset" >&2
      return 1
    }
  fi

  if [[ "${PAUSE_AFTER_READY}" == "true" ]]; then
    echo "[reset] pausing physics after readiness"
    call_empty_service "${pause_service}" || true
  fi

  echo "[reset] in-process reset completed successfully"
  return 0
}

terminate_pidfile_group() {
  if [[ ! -f "${PID_FILE}" ]]; then
    return 0
  fi

  local pid
  pid="$(<"${PID_FILE}")"
  if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
    echo "[reset] stopping previous launch process group: ${pid}"
    kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
    local deadline=$((SECONDS + 20))
    while (( SECONDS < deadline )); do
      if ! kill -0 "${pid}" 2>/dev/null; then
        break
      fi
      sleep 1
    done
    if kill -0 "${pid}" 2>/dev/null; then
      echo "[reset] previous launch still alive, sending SIGKILL"
      kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
    fi
  fi

  rm -f "${PID_FILE}"
}

kill_known_stack_processes() {
  local patterns=(
    "ros2 launch wheelchair_gazebo_sim sim.launch.py"
    "gzserver"
    "gzclient"
    "robot_state_publisher"
    "controller_manager"
    "spawner joint_state_broadcaster"
    "spawner effort_controller"
    "wheelchair_gazebo_sim.torque_bridge"
    "wheelchair_gazebo_sim.target_sender"
    "wheelchair_lqr_control.lqr_controller"
    "wheelchair_cascade_control.cascade_controller"
  )

  for pattern in "${patterns[@]}"; do
    pkill -TERM -f "${pattern}" 2>/dev/null || true
  done
  sleep 2
  for pattern in "${patterns[@]}"; do
    pkill -KILL -f "${pattern}" 2>/dev/null || true
  done
}

stop_existing_stack() {
  terminate_pidfile_group
  kill_known_stack_processes
}

launch_stack() {
  local cmd=(
    ros2 launch wheelchair_gazebo_sim sim.launch.py
    "run_lqr:=${RUN_LQR}"
    "run_cascade:=${RUN_CASCADE}"
    "use_target_sender:=${TARGET_SENDER}"
    "target_pos:=${TARGET_POS}"
    "target_yaw:=${TARGET_YAW}"
    "gazebo_gui:=${GAZEBO_GUI}"
    "run_rviz:=${RUN_RVIZ}"
    "gazebo_verbose:=${GAZEBO_VERBOSE}"
    "gazebo_software_rendering:=${GAZEBO_SOFTWARE_RENDERING}"
  )

  for arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
    cmd+=("${arg}")
  done

  local cmd_str=""
  local token
  for token in "${cmd[@]}"; do
    printf -v cmd_str '%s%q ' "${cmd_str}" "${token}"
  done

  echo "[reset] launching fresh sim stack"
  : > "${LOG_FILE}"
  setsid bash -lc "source \"${ENV_SCRIPT}\" && set +u && if [[ -f \"${WORKSPACE_ROOT}/install/setup.bash\" ]]; then source \"${WORKSPACE_ROOT}/install/setup.bash\"; fi && set -u && exec ${cmd_str}" \
    >"${LOG_FILE}" 2>&1 &
  local pid=$!
  echo "${pid}" > "${PID_FILE}"
  echo "[reset] launch pid: ${pid}"
  echo "[reset] log: ${LOG_FILE}"
}

wait_for_readiness() {
  local deadline=$((SECONDS + WAIT_TIMEOUT))

  echo "[reset] waiting for Gazebo services"
  wait_for_node "/gazebo" "${deadline}" || {
    echo "[reset] /gazebo node not reachable" >&2
    return 1
  }
  local pause_service
  pause_service="$(wait_for_any_service "${deadline}" "/gazebo/pause_physics" "/pause_physics")" || {
    echo "[reset] Gazebo pause service not reachable" >&2
    return 1
  }
  echo "[reset] using pause service: ${pause_service}"

  if [[ "${RUN_LQR}" == "true" || "${RUN_CASCADE}" == "true" ]]; then
    echo "[reset] waiting for ros2_control"
    wait_for_service "/controller_manager/list_controllers" "${deadline}" || {
      echo "[reset] controller_manager not reachable" >&2
      return 1
    }
    wait_for_controller_state "joint_state_broadcaster" "${deadline}" || {
      echo "[reset] joint_state_broadcaster did not become active" >&2
      return 1
    }
    wait_for_controller_state "effort_controller" "${deadline}" || {
      echo "[reset] effort_controller did not become active" >&2
      return 1
    }
  fi

  echo "[reset] waiting for /odom and /imu/data"
  wait_for_topic "/odom" "${deadline}" || {
    echo "[reset] /odom topic not available" >&2
    return 1
  }
  wait_for_topic "/imu/data" "${deadline}" || {
    echo "[reset] /imu/data topic not available" >&2
    return 1
  }
  wait_for_topic_sample "/odom" "${deadline}" || {
    echo "[reset] /odom did not publish a sample" >&2
    return 1
  }
  wait_for_topic_sample "/imu/data" "${deadline}" || {
    echo "[reset] /imu/data did not publish a sample" >&2
    return 1
  }

  if [[ "${RUN_LQR}" == "true" ]]; then
    echo "[reset] waiting for LQR parameter service"
    wait_for_service "/lqr_controller/set_parameters" "${deadline}" || {
      echo "[reset] /lqr_controller/set_parameters not reachable" >&2
      return 1
    }
  fi

  if [[ "${PAUSE_AFTER_READY}" == "true" ]]; then
    echo "[reset] pausing physics after readiness"
    ros2 service call "${pause_service}" std_srvs/srv/Empty "{}" >/dev/null 2>&1 || true
  fi

  return 0
}

on_failure() {
  echo "[reset] restart failed; recent launch log tail:" >&2
  if [[ -f "${LOG_FILE}" ]]; then
    tail -n 120 "${LOG_FILE}" >&2 || true
  fi
}

main() {
  echo "[reset] workspace: ${WORKSPACE_ROOT}"
  echo "[reset] mode: ${RESET_MODE}"
  echo "[reset] options: run_lqr=${RUN_LQR} run_cascade=${RUN_CASCADE} target_sender=${TARGET_SENDER}"

  if [[ "${RESET_MODE}" == "in_process" ]]; then
    if in_process_reset; then
      return 0
    fi
    echo "[reset] in-process reset failed, falling back to full relaunch" >&2
  fi

  stop_existing_stack
  launch_stack

  if ! wait_for_readiness; then
    on_failure
    exit 1
  fi

  echo "[reset] full-stack restart completed successfully"
}

trap on_failure ERR
main
