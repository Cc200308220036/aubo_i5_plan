#!/usr/bin/env bash
# ROS 2 Humble 的 setup.bash 会读取若干可选且可能未定义的环境变量，
# 因此这里不启用 nounset（set -u）；仍保留失败退出和管道错误传播。
set -eo pipefail

WORKSPACE="/home/cyw/aubo_ros2_ws"
RESULT_DIR="${1:-$WORKSPACE/src/plan/test_results/$(date +%F_%H%M%S)_vlm_run}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"

# ROS 2 Humble Python nodes must use Ubuntu's Python 3.10.  Put the system
# interpreter before a possibly auto-activated Conda environment so Gazebo
# spawn/spawner nodes cannot load incompatible rclpy bindings.
unset PYTHONHOME
export PATH="/opt/ros/humble/bin:/usr/bin:/bin:$PATH"

source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
cd "$WORKSPACE"
colcon build --packages-select aubo_gazebo aubo_palletizing --symlink-install
source "$WORKSPACE/install/setup.bash"

mkdir -p "$RESULT_DIR/ros_logs"
export ROS_DOMAIN_ID
export ROS_LOG_DIR="$RESULT_DIR/ros_logs"
# Gazebo classic 默认访问在线模型库；网络不稳定时会阻塞 /spawn_entity，
# 使机械臂在 30 秒窗口内无法加载。当前 world 所需模型均为本地资源。
export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"
echo "测试产物目录: $RESULT_DIR"
echo "VLM Key 来源: 环境变量优先；未设置时使用 vlm_client.py 默认值"
echo "ROS Python: $(command -v python3) ($(python3 --version 2>&1))"
echo "ROS_DOMAIN_ID: $ROS_DOMAIN_ID"
echo "Cartesian失败诊断: 默认开启（碰撞/jump对照 + 分段定位 + 替代路线）"

python3 src/plan/test_results/capture_vlm_test_artifacts.py \
  "$RESULT_DIR" --timeout 600 \
  >"$RESULT_DIR/artifact_collector.log" 2>&1 &
COLLECTOR_PID=$!
LAUNCH_PID=""

cleanup() {
  if [[ -n "$LAUNCH_PID" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
  if kill -0 "$COLLECTOR_PID" 2>/dev/null; then
    kill -INT "$COLLECTOR_PID" 2>/dev/null || true
    wait "$COLLECTOR_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

ros2 launch aubo_palletizing vision_palletizing.launch.py \
  seed:=42 num_boxes:=6 multi_sku:=true \
  planning_mode:=topk_vlm \
  vlm_use:=true vlm_model:=glm-4.6v-flash \
  > >(tee "$RESULT_DIR/terminal.log") 2>&1 &
LAUNCH_PID=$!

COLLECTOR_STATUS=0
wait "$COLLECTOR_PID" || COLLECTOR_STATUS=$?

sleep 2
if kill -0 "$LAUNCH_PID" 2>/dev/null; then
  kill -INT "$LAUNCH_PID"
fi
wait "$LAUNCH_PID" || true
LAUNCH_PID=""

rg -n \
  'Configured and activated|Motion-system gate passed|readiness timeout|动态抓取顺序|Top-K 单层几何候选|VLM TopK|VLM API|candidate_id|selected_pick_id|state_hash|place_rgbd=|单步规划完成|放置坐标来源|Cartesian path|start_joints|Cartesian诊断|Cartesian路线恢复|OMPL|Gazebo placement verify|Placed box_|HOME reached|All blocks palletized|ABORTED|ERROR|WARN' \
  "$RESULT_DIR/terminal.log" >"$RESULT_DIR/key_events.txt" || true

count_log_matches() {
  local count
  count="$(rg -c "$1" "$RESULT_DIR/terminal.log" 2>/dev/null || true)"
  echo "${count:-0}"
}

{
  echo "result_dir=$RESULT_DIR"
  echo "collector_status=$COLLECTOR_STATUS"
  echo "selected_actions=$(find "$RESULT_DIR" -maxdepth 1 -name 'selected_action_step_*.json' | wc -l)"
  echo "candidate_sets=$(find "$RESULT_DIR" -maxdepth 1 -name 'candidates_step_*.json' | wc -l)"
  echo "place_rgbd_frames=$(find "$RESULT_DIR" -maxdepth 1 -name 'place_rgbd_step_*.png' | wc -l)"
  echo "cartesian_diagnoses=$(count_log_matches 'Cartesian诊断结论')"
  echo "route_recoveries=$(count_log_matches 'Cartesian路线恢复.*选择 route=')"
  echo "vlm_successes=$(count_log_matches 'VLM Top-K 选择成功')"
  echo "api_fallback_occurrences=$(count_log_matches 'source=api_fallback')"
  echo "placed_count=$(count_log_matches 'Placed box_.*placed=')"
  echo "done_count=$(count_log_matches 'All blocks palletized')"
  echo "aborted_count=$(count_log_matches 'State: .* -> ABORTED')"
} >"$RESULT_DIR/run_summary.txt"

if [[ "$COLLECTOR_STATUS" -ne 0 ]]; then
  echo "测试异常结束；日志和已有图像已保留: $RESULT_DIR" >&2
  echo "请提交 terminal.log、key_events.txt、run_summary.txt 和 artifact_collector.log" >&2
  exit "$COLLECTOR_STATUS"
fi

echo "完整测试与自动采集完成: $RESULT_DIR"
echo "请提交该目录中的 terminal.log、key_events.txt、run_summary.txt、JSON和PNG产物"
