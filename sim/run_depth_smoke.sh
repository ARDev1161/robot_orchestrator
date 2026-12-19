#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p sim-logs
export PYTHONPATH="$PWD/cmcr/src:$PWD/robot_llm_orchestrator/cmcr_shadow:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${CMCR_SMOKE_DOMAIN:-77}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="cmcr_depth_$$" LIBGL_ALWAYS_SOFTWARE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
pids=()
finish() { if (( ${#pids[@]} )); then kill "${pids[@]}" 2>/dev/null || :; wait "${pids[@]}" 2>/dev/null || :; fi; }
trap finish EXIT
xvfb-run -a gz sim -s -r -v 3 sim/depth_smoke.sdf >sim-logs/gz.log 2>&1 & pids+=($!)
ros2 run ros_gz_bridge parameter_bridge '/cmcr_sim/depth@sensor_msgs/msg/Image[gz.msgs.Image' >sim-logs/bridge.log 2>&1 & pids+=($!)
python3 robot_llm_orchestrator/cmcr_shadow/cmcr_shadow_node >sim-logs/observer.log 2>&1 & pids+=($!)
python3 robot_llm_orchestrator/cmcr_shadow/depth_features.py >sim-logs/adapter.log 2>&1 & pids+=($!)
python3 robot_llm_orchestrator/cmcr_shadow/goal_preview_node >sim-logs/goal-node.log 2>&1 & pids+=($!)
python3 sim/assert_goal_preview.py | tee sim-logs/goal-result.json
python3 sim/assert_depth.py | tee sim-logs/result.json
