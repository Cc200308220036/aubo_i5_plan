#!/usr/bin/env bash
# ROS 2 Humble 的 setup.bash 会读取若干可选且可能未定义的环境变量，
# 因此这里不启用 nounset（set -u）；仍保留失败退出和管道错误传播。
set -eo pipefail

WORKSPACE="/home/cyw/aubo_ros2_ws"
RESULT_DIR="${1:-$WORKSPACE/src/plan/test_results/$(date +%F_%H%M%S)_vlm_run}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"

source /opt/ros/humble/setup.bash
cd "$WORKSPACE"
colcon build --packages-select aubo_palletizing --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID

mkdir -p "$RESULT_DIR"
echo "测试产物目录: $RESULT_DIR"
echo "VLM Key 来源: 环境变量优先；未设置时使用 vlm_client.py 默认值"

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
  vlm_use:=true vlm_model:=glm-4.6v-flash \
  > >(tee "$RESULT_DIR/terminal.log") 2>&1 &
LAUNCH_PID=$!

if ! wait "$COLLECTOR_PID"; then
  echo "图像采集未完成，请检查 $RESULT_DIR/artifact_collector.log" >&2
  exit 1
fi

sleep 2
if kill -0 "$LAUNCH_PID" 2>/dev/null; then
  kill -INT "$LAUNCH_PID"
fi
wait "$LAUNCH_PID" || true
LAUNCH_PID=""

rg -n \
  '\[VLM 输入\]|\[VLM 输出\]|place_rgbd=|VLM 单步规划|校验通过|校验失败|几何监督修正|单步规划完成|放置坐标来源|Cartesian path|OMPL|放置后核验|HOME reached|All blocks palletized|ERROR|WARN' \
  "$RESULT_DIR/terminal.log" >"$RESULT_DIR/key_events.txt" || true

echo "完整测试与自动采集完成: $RESULT_DIR"
