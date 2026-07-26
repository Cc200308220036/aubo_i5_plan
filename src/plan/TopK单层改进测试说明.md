# Top-K 单层动态码垛测试说明

## 1. 完整 VLM 测试命令

在一个终端执行：

```bash
cd /home/cyw/aubo_ros2_ws
src/plan/test_results/run_vlm_full_test.sh \
  /home/cyw/aubo_ros2_ws/src/plan/test_results/2026-07-26_vlm_topk_cartesian
```

脚本会自动完成构建、设置统一 `ROS_DOMAIN_ID=73`、关闭 Gazebo 在线模型查询、启动工件采集器、运行 `planning_mode=topk_vlm` 的 6 SKU 全流程，并在最终 Home 后 RGB-D 保存完成时停止任务。API Key 继续采用“环境变量优先，否则使用 `vlm_client.py` 当前默认配置”的规则。Cartesian 失败诊断默认开启，不需要增加 launch 参数。

## 2. 运行时应看到的关键日志

每块至少应出现：

```text
=== 动态抓取顺序规划完成 ===
selected_pick_id=...
predicted_order=[...]
final_bbox=... compactness=...

=== Top-K 单层几何候选 ===
request_id=... state_hash=...
candidates=... nodes=... truncated=...

VLM Top-K 选择成功: candidate_id=c..
=== 单步规划完成 (source=vlm_candidate) ===
```

默认 Cartesian 路径不足时还会看到：

```text
[Cartesian诊断] variant=collision_off ...
[Cartesian诊断] segment=w... ...
[Cartesian诊断结论] cause=...
[Cartesian路线恢复] route=... fraction=...
[Cartesian路线恢复] 选择 route=...
```

这些请求均为执行前 dry-run；只有碰撞开启、fraction 完整且关节跳变合格的替代路线才会执行。

如果 API过载或返回无效结果，允许出现 `source=api_fallback`，但执行坐标仍应来自几何 c01，任务不应停止。终端中不应再出现 84–94mm 的 `vlm_corrected` 推开修正。

## 3. 测试目录应包含

- `terminal.log`：完整终端输出。
- `key_events.txt`：动态顺序、Top-K、VLM选择和机械执行关键事件。
- `run_summary.txt`：动作数、VLM成功数、Cartesian诊断/恢复次数和最终状态计数。
- `ros_logs/`：本轮独立的 ROS 2 launch 日志。
- `place_rgbd_step_01..06.png`：每步无遮挡码放区域 RGB-D。
- `candidate_overlay_step_01..06.png`：世界坐标俯视候选图。
- `candidates_step_01..06.json`：每轮不可变 CandidateSet 和预测完整顺序。
- `selected_action_step_01..06.json`：最终 VLM选择/几何降级后执行动作。
- `final_place_rgbd.png`：机械臂回 Home 后最终码放区域。
- `final_entity_states.json`：最终 Gazebo 实体位姿和速度。
- `capture_complete.txt`：采集完整标记。

## 4. 主要验收项

1. 6/6 物料成功并到达 `RETURN_HOME → WAIT_FINAL_CAPTURE → DONE`。
2. 只有第一块 PRE_GRASP 使用 OMPL，后续保持 Cartesian 主链。
3. 抓取顺序来自每轮 `动态抓取顺序规划完成`，而不是固定 box ID 表。
4. `selected_action_step_N.json` 中的 `candidate_id/x/y/yaw` 必须与同轮 `candidates_step_N.json` 对应候选完全一致。
5. 首块左、下边界间隙均不超过 5mm。
6. 最终包围盒面积目标 `≤0.0470m²`，紧凑率目标 `≥90%`；当前几何参考为 `0.045632m² / 93.79%`。
7. 六次稳定后水平误差应 `≤2mm`，物料不应滑移、炸开或重叠。
8. API失败时应执行 c01，不得回到 VLM自由坐标或区域中心。
9. 若出现 `[Cartesian诊断结论]`，必须随后选择一条 100% 安全替代路线，或在所有路线都失败后明确安全恢复；不得执行部分轨迹。

## 5. 测试完成后的反馈

测试完成后只需告知结果目录：

```text
/home/cyw/aubo_ros2_ws/src/plan/test_results/2026-07-26_vlm_topk_cartesian
```

后续分析将重点比较每轮动态 pick、Top-K 指标、VLM选择、实际落点、最终包围盒、边界覆盖和 RGB-D 视觉效果。
