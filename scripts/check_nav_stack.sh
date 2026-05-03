#!/usr/bin/env bash
# Quick health check for wheelchair_nav Nav2 stack.
# Run after nav_sim.launch.py is up.

set -euo pipefail

if ! command -v ros2 >/dev/null 2>&1; then
  echo "[check] ros2 not found. Source ROS first." >&2
  exit 1
fi

echo "[check] nodes:"
node_list="$(ros2 node list 2>/dev/null || true)"
printf '%s\n' "${node_list}" | sort || true
echo

echo "[check] key topics presence:"
topic_list="$(ros2 topic list 2>/dev/null || true)"
for t in /map /odom /scan /tf /tf_static /cmd_vel /cmd_wheel_vel /velocity_controller/commands; do
  if printf '%s\n' "${topic_list}" | grep -Fxq "${t}"; then
    echo "  OK   ${t}"
  else
    echo "  MISS ${t}"
  fi
done
echo

echo "[check] lifecycle states:"
has_lifecycle_cli="false"
if ros2 --help 2>&1 | rg -qw "lifecycle"; then
  has_lifecycle_cli="true"
fi

node_has_get_state_service() {
  local node_name="$1"
  local info
  info="$(timeout 3s ros2 node info "${node_name}" 2>/dev/null || true)"
  if [[ -z "${info}" ]]; then
    return 1
  fi
  printf '%s\n' "${info}" | rg -q '/get_state'
}

for n in /map_server /amcl /planner_server /controller_server /behavior_server /bt_navigator /waypoint_follower; do
  if printf '%s\n' "${node_list}" | grep -Fxq "${n}"; then
    if [[ "${has_lifecycle_cli}" == "true" ]]; then
      out="$(timeout 3s ros2 lifecycle get "${n}" 2>&1 || true)"
      if [[ -n "${out}" ]]; then
        state_line="$(printf '%s\n' "${out}" | rg -m1 "unconfigured|inactive|active|finalized|unknown|Node not found|Node not found by name|Exception" || true)"
        echo "  ${n}: ${state_line:-${out}}"
      else
        echo "  ${n}: lifecycle_service_unavailable"
      fi
    else
      srv="${n}/get_state"
      if node_has_get_state_service "${n}"; then
        out="$(timeout 3s ros2 service call "${srv}" lifecycle_msgs/srv/GetState "{}" 2>&1 || true)"
        label="$(printf '%s\n' "${out}" | rg -o "label[:=]\s*['\"][^'\"]+['\"]" | head -n1 | sed -E "s/.*['\"]([^'\"]+)['\"].*/\1/" || true)"
        if [[ -n "${label}" ]]; then
          echo "  ${n}: ${label}"
        else
          short="$(printf '%s\n' "${out}" | rg -m1 "waiting for service|Failed to|error|timed out|no such service|label|id=" || true)"
          echo "  ${n}: ${short:-${out:-get_state_failed}}"
        fi
      else
        echo "  ${n}: lifecycle_service_not_found (${srv})"
      fi
    fi
  else
    echo "  ${n}: node_not_found"
  fi
done
echo

echo "[check] topic rates (5s window):"
odom_hz_out="$(timeout 5s ros2 topic hz /odom 2>/dev/null || true)"
scan_hz_out="$(timeout 5s ros2 topic hz /scan 2>/dev/null || true)"
odom_line="$(printf '%s\n' "${odom_hz_out}" | rg -m1 'average rate|min:' || true)"
scan_line="$(printf '%s\n' "${scan_hz_out}" | rg -m1 'average rate|min:' || true)"
if [[ -n "${odom_line}" ]]; then
  echo "  /odom ${odom_line}"
else
  echo "  /odom hz unavailable"
fi
if [[ -n "${scan_line}" ]]; then
  echo "  /scan ${scan_line}"
else
  echo "  /scan hz unavailable"
fi
echo

echo "[check] tf sanity:"
timeout 3s ros2 run tf2_ros tf2_echo odom base_link >/tmp/tf_odom_base.txt 2>&1 || true
if rg -n "At time|Failure|Lookup would require extrapolation|Invalid frame ID" /tmp/tf_odom_base.txt >/dev/null 2>&1; then
  tail -n 6 /tmp/tf_odom_base.txt
else
  echo "  tf odom->base_link unavailable"
fi

timeout 3s ros2 run tf2_ros tf2_echo map odom >/tmp/tf_map_odom.txt 2>&1 || true
if rg -n "At time|Failure|Lookup would require extrapolation|Invalid frame ID" /tmp/tf_map_odom.txt >/dev/null 2>&1; then
  tail -n 6 /tmp/tf_map_odom.txt
else
  echo "  tf map->odom unavailable"
fi

echo
echo "[check] done."
