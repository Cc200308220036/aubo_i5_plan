# Aubo i5 Gazebo 码垛项目代码总结与多 SKU 多层演进建议

> 阅读基线：2026-07-15 当前工作区源码。本文以代码实际行为为准；README 和 `src/plan/` 中的历史设计若与源码冲突，不作为现状依据。

## 1. 一句话总览

本项目在 ROS 2 + Gazebo Classic + MoveIt 2 上控制 Aubo i5 与吸盘完成箱体抓放，已经从固定 4 箱单层码垛演进到“RGB-D 几何检测 + 多 SKU 尺寸估计 + VLM 单步决策 + 几何合法性修正 + MoveIt 状态机执行”，但当前规划、校验、感知和执行数据模型仍然是二维单层，尚不能可靠支持多层承重、稳定性、遮挡后重感知和真实闭环。

## 2. 工程边界和运行模式

### 2.1 目录分工

```text
aubo_ros2_ws/
├── src/aubo_palletizing/          码垛应用层：感知、VLM、几何监督、任务执行、吸盘控制
├── src/aubo_ros2_driver/
│   ├── aubo_description/          Aubo URDF/Xacro、吸盘模型、ros2_control 硬件描述
│   ├── aubo_gazebo/               Gazebo 世界、控制器配置和仿真启动
│   ├── aubo_moveit_config/        SRDF、KDL、OMPL、MoveIt 控制器和启动
│   ├── aubo_ros2_driver/          真机 RPC/RTDE ros2_control 驱动，本仿真主链路不使用
│   ├── aubo_msgs/                 真机驱动相关消息/服务
│   └── ros_joints_plan/           独立的关节往返运动示例
├── src/IFRA_LinkAttacher/         Gazebo 动态关节插件及 AttachLink/DetachLink 服务定义
└── src/plan/                      设计、调试和研究记录，不参与编译
```

### 2.2 两种运行模式

1. 固定基线模式：4 个 `0.06 × 0.06 × 0.06 m` 箱体，抓取位姿来自预定义表或视觉，放置位姿来自固定 2×2 表。
2. 视觉/VLM 模式：默认生成 6 个固定 SKU 尺寸的箱体，RGB-D 估计位置和长宽；执行器每放完一个箱体通过 `/palletizing/next_action_request` 请求一次 VLM/几何决策。

推荐的一键入口为：

```bash
ros2 launch aubo_palletizing vision_palletizing.launch.py
```

它按定时器启动 Gazebo（0 s）、MoveIt（25 s）、视觉（30 s）、spawn/吸盘/VLM（35 s）和任务节点（45 s）。这里是固定延时依赖，不是基于服务/生命周期状态的确定性编排。

## 3. 核心代码文件一句话职责

### 3.1 码垛应用层

| 文件 | 一句话功能 |
|---|---|
| `aubo_palletizing/palletizing_task_node.py` | 用 12 状态异步状态机编排 MoveIt 规划执行、Gazebo 抓放、Planning Scene 和逐箱 VLM 请求，是整个码垛任务的执行中枢。 |
| `aubo_palletizing/vision_node.py` | 将顶视 RGB-D 深度图反投影到世界坐标，生成 2 mm 高度图并分割箱体，同时发布抓取位置、SKU 场景、SoM 图和 Place RGB-D 裁剪图。 |
| `aubo_palletizing/vlm_planner_node.py` | 管理整盘/单步 VLM 调用，对输出做边界与重叠校验、最小坐标修正、贴边吸附和几何 fallback，再发布可执行计划。 |
| `aubo_palletizing/vlm_client.py` | 封装 OpenAI-compatible 多模态 HTTP 请求、图像编码、JSON 容错解析，以及整盘/单步码垛 prompt 构造。 |
| `aubo_palletizing/plan_validator.py` | 用二维旋转 AABB 校验单层整盘计划，并提供按面积降序的 shelf-packing 整盘兜底算法。 |
| `aubo_palletizing/size_estimator.py` | 对高度图连通域做最小外接矩形估计长宽，并按长宽误差匹配预定义 SKU。 |
| `aubo_palletizing/marked_image.py` | 把箱体 mask、轮廓、数字 ID 和尺寸信息画到 RGB 图，形成 Set-of-Mark 视觉提示。 |
| `aubo_palletizing/spawn_boxes_node.py` | 在可达区随机采样互相分离的中心点，动态生成不同尺寸/颜色箱体 SDF，并持续发布 spawn 真值和 SKU 真值。 |
| `aubo_palletizing/suction_controller_node.py` | 查找吸盘附近的箱体并调用 IFRA 服务在 `wrist3_Link` 与箱体之间创建/删除固定关节。 |
| `aubo_palletizing/pallet_positions.py` | 集中保存 TCP、固定抓放位姿、运动高度、SKU 目录、spawn 范围和单层 Place 区域常量。 |
| `aubo_palletizing/adjust_camera.py` | 提供 OpenCV 交互界面移动 Gazebo 相机并把选定外参同步写回 world、视觉节点和 launch 文件。 |
| `aubo_palletizing/test_vision.py` | 独立采集深度帧、复现高度图检测并与 spawn 真值比较，用于视觉定位误差诊断。 |
| `config/palletizing_params.yaml` | 声明箱体、SKU、区域和 VLM 参数，但当前顶层节点键与实际节点名不一致，且多数核心常量仍直接来自 Python 文件。 |
| `launch/vision_palletizing.launch.py` | 一键启动仿真、MoveIt、相机 TF、视觉、VLM、spawn、吸盘和任务节点。 |
| `launch/palletizing.launch.py` | 只启动固定模式任务节点与吸盘节点，要求 Gazebo 和 MoveIt 已在其他终端启动。 |
| `setup.py` / `package.xml` | 注册 Python 可执行入口、安装 launch/config，并声明 ROS 运行依赖。 |

### 3.2 Gazebo、机器人和 MoveIt 主链路

| 文件 | 一句话功能 |
|---|---|
| `aubo_gazebo/worlds/palletizing.world` | 定义 ODE 物理、地面、RGB-D 相机、Place 区域边框、Gazebo 状态服务插件和 LinkAttacher 插件。 |
| `aubo_gazebo/launch/palletizing.launch.py` | 生成带吸盘和 Gazebo ros2_control 的机器人描述，启动 Gazebo、生成 Aubo，并依次激活关节状态和轨迹控制器。 |
| `aubo_gazebo/config/aubo_controllers.yaml` | 配置 6 关节位置轨迹控制器、关节状态广播器和 forward position 控制器。 |
| `aubo_description/urdf/xacro/inc/aubo_ros2.xacro` | 汇总 Aubo 机械结构和 ros2_control 描述，并依据参数选择 Gazebo、fake 或真机硬件接口。 |
| `aubo_description/urdf/xacro/inc/aubo_ros2_macro.xacro` | 构造具体 Aubo 型号本体，条件加载吸盘，并加载 `gazebo_ros2_control` 插件。 |
| `aubo_description/urdf/xacro/inc/suction_cup.xacro` | 在 `ee_link` 后添加 75 mm 吸盘杆和偏移 80 mm 的 `suction_tip_link` 接触 TCP。 |
| `aubo_description/urdf/xacro/inc/aubo.ros2_control.xacro` | 声明 6 关节的位置/速度命令与状态接口，并选择 `GazeboSystem`、GenericSystem 或 Aubo 真机插件。 |
| `aubo_moveit_config/launch/aubo_moveit.launch.py` | 加载同一套带吸盘 URDF/SRDF、KDL/OMPL/控制器配置并启动 `move_group`、RViz 和 world→base TF。 |
| `aubo_moveit_config/config/aubo_robot.srdf.xacro` | 吸盘启用时把规划组定义为 `base_link → suction_tip_link`，同时配置末端组、自碰撞豁免和固定基座。 |
| `aubo_moveit_config/config/kinematics.yaml` | 为 `manipulator` 配置 KDL 数值逆解参数。 |
| `aubo_moveit_config/config/ompl_planning.yaml` | 注册多个 OMPL 规划器，默认使用 RRTConnect，并保留 RRTstar 等候选。 |
| `aubo_moveit_config/config/moveit_controllers.yaml` | 将 MoveIt 轨迹执行映射到 `joint_trajectory_controller/follow_joint_trajectory`。 |

### 3.3 吸附插件与非仿真辅助代码

| 文件 | 一句话功能 |
|---|---|
| `IFRA_LinkAttacher/ros2_LinkAttacher/src/gazebo_link_attacher.cpp` | 提供 `ATTACHLINK`/`DETACHLINK` 服务，用零限位 revolute joint 模拟 fixed joint，并限制全局一次只附着一个对象。 |
| `IFRA_LinkAttacher/linkattacher_msgs/srv/AttachLink.srv` | 定义两个模型/链接名称到成功标志和消息的附着服务。 |
| `IFRA_LinkAttacher/linkattacher_msgs/srv/DetachLink.srv` | 定义两个模型/链接名称到成功标志和消息的解绑服务。 |
| `aubo_ros2_driver/src/aubo_hardware_interface.cpp` | 真机模式通过 RPC/RTDE 登录 Aubo、读取关节状态并以 ServoJ 写入位置命令。 |
| `ros_joints_plan/src/joints_planning.cpp` | 用 MoveGroupInterface 在两组硬编码关节位姿间循环运动，仅用于独立演示。 |

`aubo_msgs`、`aubo_dashboard_msgs`、大量其他型号网格/URDF 和真机脚本属于上游驱动能力，不进入当前 Gazebo 码垛主数据流。

## 4. 当前系统的完整逻辑流程

### 4.1 启动与场景初始化

1. Gazebo 加载 `palletizing.world`，创建 RGB-D 相机、状态服务和 LinkAttacher 世界插件。
2. Xacro 生成 Aubo i5、吸盘以及 Gazebo ros2_control 描述；机器人被生成到 world 原点。
3. `joint_state_broadcaster` 和 `joint_trajectory_controller` 依次激活，关节状态进入 `/joint_states`。
4. MoveIt 加载相同的带吸盘模型，规划链终点为 `suction_tip_link`，轨迹输出到关节轨迹控制器。
5. `spawn_boxes_node` 按固定 SKU 映射生成箱体；multi-SKU 默认 6 个箱体，高度均为 0.06 m，只有长宽变化。
6. 吸盘、视觉和 VLM 节点启动；任务节点最后启动并阻塞等待 MoveIt、Planning Scene、Gazebo 和吸盘接口。

### 4.2 视觉感知流程

```text
Depth + CameraInfo + TF
        │
        ▼
深度单位统一、有效深度筛选
        │
        ▼
(u,v,d) 反投影为 optical 点云
        │
        ▼
optical → world，滤除 z≥0.15 m 的机械臂点
        │
        ▼
裁剪 Pick ROI，按 world z 去地面
        │
        ▼
投影到 2 mm world XY heightmap
        │
        ▼
开/闭形态学 + 8 邻域连通域 + 面积过滤
        │
        ├── 质心 → PoseArray `/palletizing/detected_blocks`
        ├── minAreaRect → 尺寸 → SKU 最近匹配
        ├── mask 回投 RGB → SoM `/palletizing/marked_image`
        ├── Place 像素裁剪 → RGB+世界高度图 `/palletizing/place_rgbd_image`
        └── 尺寸/抓取点/区域 → JSON `/palletizing/scene_info`
```

视觉节点只接受首次全体有效的 PoseArray 快照作为任务抓取输入，原因是机械臂运动后可能遮挡相机。若存在 `/palletizing/spawn_positions`，检测结果用贪心最近邻关联到 Gazebo 真值名称；没有该真值时按空间排序命名。

### 4.3 VLM 与几何监督流程

代码中同时存在两条规划路径：

#### 路径 A：整盘一次性规划

1. `vlm_planner_node` 等待第一张 SoM 图和 `scene_info`。
2. `PalletVLMClient.plan_palletizing()` 把图像、尺寸、抓取点和单层 Place 区域发给 VLM。
3. VLM 返回 `strategy + placement[] + pick_order`。
4. `PlanValidator` 检查 ID 完整性、yaw、二维边界、二维重叠和固定单层 z。
5. 失败时由 shelf-packing 重新生成整个单层方案。
6. 结果发布到 `/palletizing/pallet_plan`，并每 2 s 重发缓存。

#### 路径 B：当前 multi-SKU 实际执行的逐箱闭环

1. 任务节点进入 `ASK_VLM`，发布 `placed + remaining + place_area`。
2. `plan_next_action()` 首轮发送完整规则，后续只新增动态状态，并在每轮附带当前 Place 区域的 RGB+深度派生世界高度图，要求 VLM 返回 `pick_id/x/y/yaw`。
3. `_validate_single_step()` 检查待选 ID、0/90° yaw、二维边界和与已放箱体的二维 AABB 重叠。
4. 非法时 `_corrective_supervise()` 先 clamp 越界，再沿最小重叠方向迭代推开，并尝试吸附到最近的箱体边或区域边。
5. 修正仍失败时 `_single_step_fallback()` 按“贴已放箱体边→贴区域边→1 cm 网格扫描→中心兜底”的顺序找位置。
6. `/palletizing/next_action` 驱动任务节点执行该箱体；放置结束后更新 `placed/remaining`，再次请求。

因此，当前逐箱模式已经具备“文本状态 + Place RGB-D 视觉反馈”的多轮上下文，但 `placed` 数值仍来自计划结果而非视觉测量，VLM 也仍直接生成二维连续坐标；首次 SoM 整盘计划和单步执行路径依然并存且没有统一 plan/revision。

#### 4.3.1 VLM 的实际调用方式

VLM 调用链如下：

```text
vision_node / palletizing_task_node
        │ ROS topic
        ▼
vlm_planner_node
        │ 后台 Thread，避免阻塞 ROS 回调
        ▼
PalletVLMClient.plan_palletizing() / plan_next_action()
        │
        ▼
request_vlm()
        │ HTTP POST：OpenAI-compatible /chat/completions
        ▼
GLM-4.6V-compatible API
        │ choices[0].message.content
        ▼
parse_response_json()
        │
        ▼
PlanValidator / 单步几何监督 / fallback
        │ ROS topic
        ▼
palletizing_task_node
```

`request_vlm()`/`request_vlm_messages()` 使用 `requests.post()` 发送 OpenAI Chat Completions 风格 payload；首轮通常是 `system+user`，后续逐箱请求会携带首轮固定上下文、有限的近期文本决策以及本轮动态 user message：

```json
{
  "model": "glm-4.6v-flash",
  "messages": [
    {"role": "system", "content": "固定系统指令"},
    {
      "role": "user",
      "content": [
        {"type": "text", "text": "本次场景和约束"},
        {
          "type": "image_url",
          "image_url": {
            "url": "data:image/jpeg;base64,...",
            "detail": "high"
          }
        }
      ]
    }
  ],
  "temperature": 0.01,
  "max_tokens": 4096,
  "n": 1
}
```

一键 launch 默认将模型设为 `glm-4.6v-flash`、temperature 设为 `0.01`、最大输出设为 4096 tokens、HTTP timeout 设为 120 s；API base 最终补成 `/chat/completions`。配置优先级为 launch 显式参数、环境变量、代码默认值。代码能在 `message.content` 为空时读取 `reasoning_content`，随后按“带 `Plan:` 的 JSON code block→普通 JSON code block→无语言标签 code block→裸 JSON”的顺序解析，并容忍尾随逗号和部分单引号输出。

整盘调用没有显式关闭模型 thinking；逐箱调用则传入 `thinking={"type":"disabled"}`，目的是避免推理内容占满输出预算而没有生成最终 JSON。逐箱输出 token 下限由代码保证至少为 2048。

#### 4.3.2 整盘多模态规划的输入与输出

整盘入口是 `PalletVLMClient.plan_palletizing(marked_image, scene_info)`，只在首次同时获得 SoM 图与非空场景后触发一次。

输入由三部分组成：

1. system prompt：声明模型是“多 SKU 紧凑单层码垛规划器”，要求从数字 ID 图识别箱体并只输出 JSON。
2. user 文本：包含 Place 区域中心、长宽、x/y 边界和固定 z；每个箱体的 ID、长宽高、SKU、Pick 中心；0/90°旋转、不可重叠、不可越界、大件优先、中心偏移不超过 3 cm 等规则；以及完整 JSON 示例。
3. 图像：`/palletizing/marked_image` 的 JPEG base64，即带箱体彩色 mask、轮廓、数字 ID、尺寸文字和 Place 区域投影框的 RGB 图。

对应的场景文本可抽象为：

```json
{
  "scene_boxes": [
    {
      "id": "box_0",
      "pick_position": [0.31, -0.22, 0.03],
      "length": 0.10,
      "width": 0.06,
      "height": 0.06,
      "sku_id": "sku_1"
    }
  ],
  "place_area": {
    "center": [0.45, 0.21],
    "size": [0.28, 0.30],
    "z": 0.03
  },
  "num_boxes": 6
}
```

期望 VLM 输出：

```json
{
  "strategy": "大面积箱体先铺边界，小箱体填充剩余空隙",
  "placement": [
    {
      "id": "box_0",
      "x": 0.36,
      "y": 0.10,
      "z": 0.03,
      "yaw": 0.0,
      "length": 0.10,
      "width": 0.06,
      "reason": "沿下边界放置"
    }
  ],
  "pick_order": ["box_0", "box_4", "box_2"]
}
```

规划节点随后补充 `source`、`timestamp`、`place_area` 和 `center_deviation_m`。若 VLM 输出解析失败或二维校验失败，整份方案会被 shelf-packing 替换；所以 `/palletizing/pallet_plan` 可能来源于 VLM，也可能来源于 fallback。

需要注意：当前 multi-SKU 状态机在 `GO_HOME` 后直接进入 `ASK_VLM`，实际逐箱执行主要不消费这份整盘 placement；整盘路径目前更多承担首帧多模态规划实验、缓存和重规划兼容作用。

#### 4.3.3 当前实际逐箱规划的输入与输出

逐箱入口是 `PalletVLMClient.plan_next_action(placed, remaining, place_area, placed_rgbd_image)`。任务节点每完成一次 `RETREAT` 就更新列表并发起下一次请求。

逐箱输入包含动态文本状态和最新 Place RGB-D 组合图：

- `placed`：每个已放箱体的 ID、中心 x/y、yaw、原始长宽，以及代码计算的实际占据 x/y 范围；
- `remaining`：每个剩余箱体的 ID、length、width；当前不含实时 Pick pose、置信度、质量和高度变化；
- `place_area`：中心、尺寸、边界和固定单层 z；
- `_compute_fill_state()` 的派生结果：当前 A/B/C 填充阶段、下边界行 free intervals、左边界列 free intervals、下边界行顶部和布局紧凑度；
- Place RGB-D 图：视觉节点从现有顶视相机直接投影 Place 区域边界并裁剪；左半为 RGB，右半把同一区域深度反投影成 world z 高度图，固定以 0~0.30 m 色标显示“冷色低、暖色高、黑色无效”；
- 首轮额外包含大段固定决策规则和 JSON 示例，后续轮次只发送上述动态状态、图像解释和短输出要求。

期望输出：

```json
{
  "pick_id": "box_1",
  "x": 0.362,
  "y": 0.09,
  "yaw": 1.5708,
  "reason": "阶段A，选择下边界 free interval，旋转后长边沿填充方向"
}
```

规划节点校验或修正后再加入：

```json
{
  "source": "vlm | vlm_corrected | fallback",
  "timestamp": 1780000000.0
}
```

任务节点真正使用的是 `pick_id/x/y/yaw`；`reason` 只用于日志，不参与执行。x/y 会变成箱体目标中心，z 直接取固定 `PLACE_AREA['z']`。

#### 4.3.4 当前 VLM 上下文的特点与问题

1. 客户端多轮记忆：`PalletVLMClient` 保存首轮规则和最终执行动作，后续请求沿用该稳定前缀，并最多保留近期 4 轮文本状态/动作；历史图片不保存，当前图片每轮更新。
2. 不是真正的服务端会话：`/chat/completions` 要求客户端继续提交完整上下文；固定前缀虽不再出现在后续新 user 文本中，底层 messages 仍包含它，收益主要依赖服务商的[重复前缀上下文缓存](https://docs.bigmodel.cn/cn/guide/capabilities/cache)。
3. 动态状态仍会增长：每一步仍重新发送所有 `placed` 和 `remaining`；箱体数量继续扩大时需要占用图/候选摘要替代完整自然语言列表。
4. 视觉反馈是辅助判断：VLM 每轮能看到 Place RGB 与深度派生高度，但当前代码没有从 Place 深度中提取实际箱体 OBB 并回写 `placed`；数值上下文仍可能与图像事实不一致。
5. 单相机视场限制：Place crop 来自现有 Pick 相机，Place 区域处于画面一侧；更高垛层、机械臂遮挡和区域边缘裁切仍可能降低视觉质量。
6. 计划上下文割裂：整盘 VLM 输出与逐箱 VLM 输出没有共享 plan ID、策略摘要、候选序列或状态 revision。
7. 连续数值生成负担不合适：VLM 同时承担选箱、旋转、二维排样和毫米级坐标计算，容易出现算术、边界和重叠错误，后端才被迫纠偏。
8. 输出格式仍是软约束：prompt 虽要求 JSON，但 API payload 没有 schema/tool 约束；解析器需要多个正则 fallback。
9. 时效性不足：请求没有 scene revision，120 s 内场景若变化，迟到响应仍可能被任务节点接收。
10. 可观测性粗糙：当前会把完整 prompt 和完整响应写到 stderr，便于调试但日志冗长，且后续加入订单/客户信息后可能泄露业务上下文。

#### 4.3.5 针对上下文特点的优化建议

优化原则是：每次请求发送“最小但充分、结构化、可验证的当前状态”，不发送无价值的历史对话；让 VLM 做擅长的语义选择，让几何模块做精确数值计算。

##### A. 把逐箱 prompt 从“生成连续坐标”改成“选择候选”

本地几何模块先生成并过滤 top-K 候选，每个候选已经满足边界、碰撞、支撑和可达性；VLM 只需选择箱体和候选 ID：

```json
{
  "scene_revision": 7,
  "objective": ["maximize_utilization", "keep_center_stable"],
  "remaining": [
    {"id": "box_1", "size": [0.10, 0.06, 0.06], "attributes": ["heavy"]}
  ],
  "candidates": [
    {
      "candidate_id": "c17",
      "box_id": "box_1",
      "layer": 0,
      "pose": [0.362, 0.090, 0.030, 1.5708],
      "utilization_gain": 0.071,
      "support_ratio": 1.0,
      "future_fit_score": 0.84,
      "motion_cost": 0.31
    }
  ]
}
```

VLM 仅返回：

```json
{
  "scene_revision": 7,
  "pick_id": "box_1",
  "candidate_id": "c17",
  "strategy": "base_first",
  "reason_code": "HEAVY_BOX_TO_SUPPORTED_EDGE"
}
```

这样可显著缩短 prompt，并从架构上消除 VLM 生成重叠/越界坐标的问题。

##### B. 只传当前状态摘要，不传完整自然语言历史

- 每轮必须发送完整的当前占用状态或其可靠摘要，因为 API 没有持久记忆；不能只说“继续上一步”。
- 不需要发送前几轮原始问答和长 reason；历史只压缩为 `last_action/result/failure_code` 和累计指标。
- `placed` 可替换为局部高度图/EMS 摘要、当前包围盒和紧凑度；仅给 top-K 候选附近的邻接箱体细节。
- 固定公式、JSON 示例和解释性语句从每轮 user prompt 中删除，保留在短 system prompt 或直接交给本地代码。

##### C. 建立分层调用频率

建议把 VLM 从“每箱都算坐标”改成两种低频事件：

1. 策略调用：任务开始、库存显著变化、完成一层或连续失败时调用，输出本层策略、SKU 优先级和目标模式。
2. 候选仲裁调用：只有几何评分接近、存在语义属性冲突或需要选择交错/重心策略时才调用。

普通步骤直接执行几何最优候选。这样既减少 API 延迟和费用，也让 VLM 的上下文集中在真正需要语义推理的决策上。

##### D. 让视觉上下文按事件更新

- 初始调用发送 Pick SoM 图以建立 ID/SKU 对应。
- 每次放置后不必发送整张高清图；本地 Place 感知先提取实际 OBB、高度图和偏差，正常时只传结构化摘要。
- 出现掉箱、遮挡、ID 不确定、实际偏差超阈值时，再发送裁剪后的异常 ROI、Place SoM 图和失败摘要。
- 每完成一层发送一次 Place 总览图，让 VLM 判断交错缝、标签朝向或语义布局，而三维合法性仍由 geometry supervisor 决定。

##### E. 增加 schema、版本和超时保护

- 每个输入输出加入 `schema_version/task_id/scene_revision/request_id`。
- 收到响应时只有 revision 与当前状态一致才可执行，迟到响应直接丢弃。
- 若模型接口支持 JSON Schema、structured output 或 tool calling，应在 API 层约束枚举和必填字段；不支持时也应先做严格 schema 校验，再进入几何层。
- 对 `pick_id/candidate_id/strategy` 使用枚举，不再接受任意字符串和任意连续坐标。

##### F. 控制 token 与日志

- 保持低 temperature；结构化短决策继续关闭 thinking，复杂整层策略才按需开启。
- 输入数值统一舍入到几何分辨率，例如 1 mm 或 5 mm，避免发送无意义小数。
- 限制候选为 top 5~20，并提供归一化评分，不把整个搜索空间塞进上下文。
- 用 prompt 模板版本和内容 hash 做本地缓存；相同 scene revision 不重复请求。
- 记录 input/output token、首 token 延迟、总延迟、解析失败率、修正率和 fallback 率；生产日志默认只保存结构化摘要，完整 prompt 放到受控 debug 日志。

#### 4.3.6 推荐的优化后 VLM 流程

```text
最新 Pick/Place 感知
        │
        ▼
PalletState(revision=N)
        │
        ▼
3D 几何模块生成并过滤候选
        │
        ├── 只有一个明显最优候选 ──────────────► 直接执行
        │
        └── 多个近似候选/存在语义约束
                    │
                    ▼
       VLM 输入：状态摘要 + top-K 候选 + 必要图像
                    │
                    ▼
       VLM 输出：pick_id + candidate_id + strategy
                    │
                    ▼
       schema/revision/几何/MoveIt 再校验
                    │
                    ▼
                  执行
                    │
                    ▼
        Place 重感知更新 revision=N+1
```

这一设计既尊重 VLM“上下文有限、数值精度不稳定、擅长语义比较”的特点，又保留其对多 SKU 属性、整体策略和异常场景的推理价值。

### 4.4 机械臂状态机流程

```text
IDLE
  └─ GO_HOME
       └─ ASK_VLM（仅 multi-SKU）
            └─ PRE_GRASP
                 └─ GRASP
                      └─ ATTACH
                           └─ LIFT
                                └─ PRE_PLACE
                                     └─ PLACE
                                          └─ DETACH
                                               └─ RETREAT
                                                    ├─ ASK_VLM（下一箱）
                                                    └─ DONE
```

各状态实际行为如下：

| 状态 | 核心动作 | 成功后 |
|---|---|---|
| `GO_HOME` | MoveGroup 关节约束规划到全零关节角；若最大误差小于 0.05 rad 直接跳过。 | `ASK_VLM` 或 `PRE_GRASP` |
| `ASK_VLM` | 发布当前已放/待放列表并异步等待单步动作。 | 收到动作后进 `PRE_GRASP` |
| `PRE_GRASP` | 第一箱用 RRTConnect 位姿规划；后续优先升到 0.21 m、安全水平移动、再下降的多 waypoint Cartesian。 | `GRASP` |
| `GRASP` | 临时删除当前箱碰撞体，直线下降到箱顶上方 5 mm。 | `ATTACH` |
| `ATTACH` | 先安全 detach；再把目标箱体 teleport 到 TCP 正下方；调用 fixed-joint attach；向 Planning Scene 添加 attached object。 | 延时 1 s 后 `LIFT` |
| `LIFT` | 临时移除未抓箱碰撞体，Cartesian 抬升至 0.18 m。 | `PRE_PLACE` |
| `PRE_PLACE` | 临时移除未抓和已放箱碰撞体，经 0.21 m 安全高度水平转运，最后切换目标 yaw。 | `PLACE` |
| `PLACE` | 临时移除已放箱碰撞体，Cartesian 下降到固定 `PLACE_Z=0.065 m`。 | `DETACH` |
| `DETACH` | 解绑前、解绑后各 teleport 一次到目标中心位姿；查询 Gazebo 位置；更新 Planning Scene。 | `RETREAT` |
| `RETREAT` | 保持 yaw 垂直升到 0.21 m。 | 记录 placed/remaining，下一箱或结束 |

运动规划要点：

- TCP 始终为 `suction_tip_link`，代码不再手工补偿 80 mm 吸盘长度。
- GO_HOME/PRE_GRASP 主要走 MoveGroup/OMPL；接近、抬升、转运、放置和撤离主要走 GetCartesianPath + ExecuteTrajectory。
- Cartesian 插值步长 5 mm，jump threshold 2.0；当前各阶段最低 fraction 多为 90%，后续箱体 PRE_GRASP 为 95%。
- 当前仅 `GRASP` 和 `PLACE` 明确禁止 OMPL fallback；这与部分历史文档描述的“所有携物阶段禁止 fallback”不同。
- Planning Scene 在紧密放置期间会主动删除多个真实障碍物以提高规划成功率，物理安全主要靠固定安全高度假设，而不是完整碰撞模型保证。

### 4.5 抓取与放置的仿真实现

吸盘不是气动模型。`suction_controller_node` 从 `/model_states` 缓存箱体中心，用 TF 获取 TCP，筛选 XY 小于 60 mm且箱顶 Z 误差小于 20 mm的最近箱体，再调用 LinkAttacher。

为避免 fixed joint 瞬间拉扯，任务节点在 attach 前先用 `SetEntityState` 把箱体对齐到 TCP；放置时也使用 SetEntityState 将箱体精确写到目标位置。该机制适合验证上层软件链路，但会掩盖抓取偏差、摩擦、碰撞反弹、吸盘偏心、负载摆动和落箱稳定时间，不能直接作为真实机器人成功率证据。

## 5. 代码之间的数据传输

### 5.1 ROS 接口总表

| 生产者 | 接口与类型 | 消费者 | 数据含义 |
|---|---|---|---|
| Gazebo 相机 | `/pick_camera/depth/image_raw` `sensor_msgs/Image` | `vision_node` | 深度图，BEST_EFFORT。 |
| Gazebo 相机 | `/pick_camera/rgb/image_raw` `sensor_msgs/Image` | `vision_node` | SoM 和调试背景图。 |
| Gazebo 相机 | `/pick_camera/rgb/camera_info` `sensor_msgs/CameraInfo` | `vision_node` | 相机内参；代码同时创建 RELIABLE/BEST_EFFORT 两个订阅。 |
| `spawn_boxes_node` | `/palletizing/spawn_positions` `PoseArray` | `vision_node` | 仿真箱体名称和中心真值，用于匹配及误差评估。 |
| `spawn_boxes_node` | `/palletizing/spawn_skus` `String(JSON)` | 调试/验证 | box→SKU 和精确尺寸真值。 |
| `vision_node` | `/palletizing/detected_blocks` `PoseArray` | `palletizing_task_node` | 抓取中心；名称被编码在 `header.frame_id` 的逗号字符串中。 |
| `vision_node` | `/palletizing/scene_info` `String(JSON)` | `vlm_planner_node` | `scene_boxes[]`、尺寸、抓取点和 Place 区域。 |
| `vision_node` | `/palletizing/marked_image` `Image` | `vlm_planner_node` | 带 mask、ID、尺寸和 Place 框的 SoM 图。 |
| `vision_node` | `/palletizing/place_rgbd_image` `Image` | `vlm_planner_node` | 从当前相机裁剪的 Place RGB + 深度反投影世界高度组合图，供每轮单步规划观察实际垛面。 |
| `vlm_planner_node` | `/palletizing/pallet_plan` `String(JSON)` | `palletizing_task_node` | 一次性整盘计划或重规划结果。 |
| `palletizing_task_node` | `/palletizing/next_action_request` `String(JSON)` | `vlm_planner_node` | 当前 placed、remaining 和区域。 |
| `vlm_planner_node` | `/palletizing/next_action` `String(JSON)` | `palletizing_task_node` | 下一箱 ID、中心 x/y、yaw、来源和原因。 |
| `palletizing_task_node` | `/palletizing/replan_request` `String(JSON)` | `vlm_planner_node` | 失败箱体、已放箱体及失败原因。 |
| `palletizing_task_node` | `/palletizing/state` `String` | UI/日志 | 当前状态和当前索引箱名称。 |
| `palletizing_task_node` | `/move_action` `MoveGroup` Action | MoveIt | OMPL 关节/位姿规划并执行。 |
| `palletizing_task_node` | `/compute_cartesian_path` Service | MoveIt | 计算笛卡尔 waypoint 轨迹。 |
| `palletizing_task_node` | `/execute_trajectory` Action | MoveIt | 执行笛卡尔轨迹。 |
| `palletizing_task_node` | `/apply_planning_scene` Service | MoveIt | 添加/删除地面、world box 和 attached box。 |
| MoveIt | `FollowJointTrajectory` Action | ros2_control | 发送 6 关节轨迹。 |
| ros2_control | `/joint_states` | MoveIt、任务节点、RSP | 反馈仿真关节位置与速度。 |
| 任务节点 | `/suction/attach`, `/suction/detach` `Trigger` | 吸盘节点 | 请求抓取或释放最近箱体。 |
| 吸盘节点 | `ATTACHLINK`, `DETACHLINK` | IFRA Gazebo 插件 | 创建/删除机器人 link 与箱体 link 的约束。 |
| Gazebo | `/model_states` | 吸盘节点 | 箱体实时位姿缓存。 |
| 任务节点 | `/set_entity_state`, `/get_entity_state` | Gazebo 状态插件 | attach 前对齐、精确放置和位置验证。 |

### 5.2 TF 数据链

```text
world
├── base_link → ... → wrist3_Link → ee_link → suction_cup_link → suction_tip_link
└── pick_rgbd_camera_link → pick_rgbd_camera_optical_frame
```

视觉用 `optical → world` 把点云落到世界坐标；任务规划用 `base_link` 目标。当前 world 与 base_link 由固定零变换连接，所以两者数值相同。相机静态 TF 同时由 launch 和 `vision_node` 发布，存在重复 authority，应保留唯一来源。

### 5.3 当前数据一致性边界

- `pallet_positions.py`、YAML、world 注释/边框和 prompt 都保存区域或 SKU 参数，实际权威源不唯一。
- YAML 顶层键为 `palletizing`，任务节点实际名为 `palletizing_task`，常规 ROS 2 参数匹配下该组参数不会自动应用；同时代码仍大量直接 import Python 常量。
- 视觉场景的 `box_N` 在无 spawn 真值时来自空间排序；任务节点的 `box_N` 来自固定 SKU 映射，二者没有稳定感知 ID 协议。
- `PoseArray.header.frame_id` 被用来塞名称列表，`String` 被用来传复杂 JSON，缺少 schema、版本、时间戳、置信度和编译期约束。

## 6. 当前实现的优点

1. URDF、SRDF、MoveIt 和任务代码已统一到真实 TCP `suction_tip_link`，避免重复末端偏移。
2. RGB-D 路径完全使用世界几何，不依赖箱体颜色，且提供高度图/mask/RGB 多级调试输出。
3. VLM 输出不是直接执行，已有边界、重叠、yaw 校验，修正失败还能进入确定性 fallback。
4. 任务状态、运动规划、物理抓取和 Planning Scene 已形成完整软件闭环，适合继续模块化演进。
5. 固定关节吸附比高频 SetEntityState 跟随更稳定，并保留了清晰的 ROS 服务边界。
6. 多 SKU 尺寸已经贯穿 spawn、视觉、计划和 Planning Scene，为后续三维扩展提供了基础。

## 7. 关键问题与技术债

### 7.1 最高优先级：安全与正确性

1. `vlm_client.py` 中存在硬编码 API Key。应立即在服务端撤销/轮换该密钥，从 Git 历史清除，并只允许 secret/env/launch secret 注入；日志仅保留脱敏值。
2. Cartesian 执行失败时，`LIFT/PRE_PLACE/RETREAT` 的 `_execute_result_callback()` 当前没有调用 `_on_failure()`，可能让状态机永久停住。
3. multi-SKU 动态选择后，若失败或进入 fallback，多处仍用 `_block_names[block_index]` 而不是 `_next_pick_id`；失败归因、应急 detach、恢复和规划目标可能作用到错误箱体。
4. `_restore_placed_blocks()` 通过一次性 plan/固定表恢复碰撞体，而逐箱放置坐标保存在 `_placed_list`；对没有旧 plan 的 `box_4/box_5` 甚至可能恢复到同一个区域中心。
5. 为提高规划成功率而删除未抓/已放箱体，等价于让 MoveIt 看不见真实障碍物；多层场景下会直接导致机械臂、携带箱和垛体穿碰风险。
6. 放置验证在 teleport 后立即查询，误差超限只打印日志不阻止后续状态，且没有静置、姿态、接触和稳定性验证。

### 7.2 规划与几何限制

1. 所有规划器都是二维 AABB + 固定 z，只能表达单层。
2. `PlanValidator` 注释称中心偏移只是警告，但它被加入 `issues`，实际会让整盘计划校验失败。
3. 整盘 validator 允许 π/3π/2 yaw，但 `eff_length/eff_width` 只特殊处理正 π/2，旋转包围盒语义不一致。
4. 完整性检查使用集合，无法识别同一 ID 重复 placement；也没有检查 `pick_order` 的唯一性与 placement 一致性。
5. 当前目标“所有中心均值靠近区域中心”不等于空间利用率最大，也不等于重心稳定；不同尺寸箱体应使用面积/质量加权质心和占用包围体指标。
6. shelf、贴边和 1 cm 网格均为启发式，既不证明可行性，也不优化层数、空隙、支撑率、机械臂可达性或动作代价。

### 7.3 感知与闭环限制

1. 视觉只看 Pick ROI，Place 区域没有独立深度观测；系统认为的已放状态来自命令，不是实际测量。
2. 任务只采一次视觉快照，箱体被误抓、挪动或遮挡恢复后不会更新抓取位姿。
3. 单步 VLM 请求不带图像，VLM 看不到实际垛面、执行误差和新障碍。
4. SKU ID 借助 spawn 真值才能稳定对应；真实环境没有 `/spawn_positions`。
5. 顶面连通域只能处理分离且不遮挡的箱体；箱体相邻、堆叠或机械臂遮挡时容易合并/缺失。
6. 当前尺寸高度统一，吸盘接触判断和运动高度也硬编码 0.06 m，无法直接扩展不同高度 SKU。

### 7.4 工程化限制

1. 区域、SKU、阈值、相机外参分散在 Python、YAML、world 和 launch，存在漂移。
2. launch 依靠固定秒数，机器性能变化就可能产生竞态；节点也没有 lifecycle/readiness 协议。
3. 新增规划模块没有针对 validator、纠偏、fallback、状态机和消息 schema 的自动测试；现有 pytest 主要是模板 lint。
4. `requests`、Pillow、NumPy 等 Python 依赖没有完整落入 package/rosdep 声明。
5. C++ LinkAttacher 使用全局 `IsAttached`、`JointName` 和不断累积的 joint 记录，扩展多机械臂/多吸盘或异常恢复时风险较大。

## 8. 面向“VLM 规划 + 几何监督修正”的目标架构

核心原则：VLM 不再直接生成可执行连续坐标，而负责语义理解、策略偏好和候选排序；确定性三维几何模块负责生成候选、证明约束可满足并输出精确位姿；执行后由 Place 区域重感知更新真实状态。

```text
RGB-D Pick 感知 ──► Scene Tracker ──────────────┐
                                                │
RGB-D Place 感知 ─► 3D Occupancy/Heightmap ────┤
                                                ▼
订单/SKU/托盘约束 ─► VLM Strategy/Intent ─► 3D Candidate Generator
                                                │
                                                ▼
                                      Geometry Supervisor
                                  边界/碰撞/支撑/稳定/可达/顺序
                                                │
                                                ▼
                                      Optimizer / Candidate Ranker
                                                │
                                                ▼
                                       Motion Feasibility Check
                                                │
                                                ▼
                                      Pick-Place State Machine
                                                │
                                                ▼
                                     Place 重感知与状态校正
                                                └──失败/偏差──► 重规划
```

### 8.1 建议的数据模型

不要再用 `String(JSON)` 和 `PoseArray.frame_id` 传核心状态，新增 ROS 2 interfaces：

```text
DetectedBox.msg
  string track_id
  string sku_id
  geometry_msgs/PoseWithCovariance pose
  geometry_msgs/Vector3 size
  float32 confidence
  builtin_interfaces/Time observed_at

PlacedBox.msg
  string track_id
  string sku_id
  geometry_msgs/Pose pose
  geometry_msgs/Vector3 size
  float32 mass
  int32 layer
  float32 support_ratio
  bool stable

PalletState.msg
  std_msgs/Header header
  geometry_msgs/Pose pallet_pose
  geometry_msgs/Vector3 usable_size
  PlacedBox[] placed
  DetectedBox[] remaining
  uint32 revision

PlacementIntent.msg
  string pick_id
  string strategy       # base_first / fill_gap / interlock / balance_com
  string region         # corner/edge/interior/layer id
  float32 preferred_yaw
  string[] constraints

PlacementCandidate.msg
  string pick_id
  geometry_msgs/Pose pose
  int32 layer
  float32 support_ratio
  float32 stability_margin
  float32 utilization_gain
  float32 motion_cost
  bool feasible
  string[] rejected_by
```

所有状态带 `revision`：VLM 响应或运动规划完成时若 revision 已变化，必须丢弃旧结果，避免执行过期计划。

### 8.2 VLM 应负责什么

VLM 输入应包含：Pick/Place 最新 RGB-D 投影视图、SoM ID、SKU/质量/易碎/可堆叠属性、托盘边界、当前层高图、几何模块生成的候选摘要和历史失败原因。

VLM 只输出：

- 下一件选谁；
- 采用哪类策略，如“大底小顶、边界起铺、交错缝、重心优先、填洞”；
- 候选区域/候选编号排序；
- 语义约束，如易碎品不可承重、同 SKU 聚类、标签朝外。

VLM 不应输出未经约束求解的最终 x/y/z。连续坐标由候选生成器产生，VLM 最多选择 `candidate_id`。

### 8.3 三维候选生成

建议从二维 shelf 升级为 3D EMS（Empty Maximal Spaces）或离散高度图候选：

1. 托盘内部维护 5 mm 或 10 mm 分辨率占用栅格和顶面高度图。
2. 每放一箱，从空闲空间、已放箱顶面四角、边缘对齐线和缝隙交点生成候选。
3. 对每个 SKU 枚举允许姿态，至少 yaw 0/90°；若包装允许再扩展 6 个正交朝向。
4. z 由候选 footprint 下的最高支撑面确定，而不是 VLM 给定。
5. 对候选做精确 OBB/AABB 碰撞、托盘边界、层高和机器人可达性快速过滤。
6. 对剩余箱体保留若干 look-ahead 分支，避免贪心放置大箱后产生不可填死角。

若箱体均保持轴对齐，整数规划/CP-SAT 很适合离线整批最大化利用率；在线到货则使用 EMS + beam search/MCTS。VLM 可作为候选排序先验，但几何求解器拥有最终否决权。

### 8.4 多层几何监督必须新增的约束

对候选箱体 `B`，至少验证：

1. 三维边界：完整 OBB 位于指定 `(L,W,H)` 空间内。
2. 三维不相交：与所有已放箱体保持配置间隙，不能只看同层二维 AABB。
3. 支撑率：`support_area(B) / footprint_area(B) ≥ 0.8~0.95`，阈值按纸箱刚度配置。
4. 支撑连通性：支撑多边形不能是分离的小岛；箱体质心投影必须位于支撑多边形或其安全内缩区域。
5. 悬挑限制：任一边最大悬挑长度不超过 SKU 允许值。
6. 承重约束：下层每箱累计载荷不得超过 `max_top_load`，易碎品不得作为承重基座。
7. 层间缝约束：避免连续多层竖缝贯通；可奖励 brick/interlock 模式。
8. 整垛稳定：质量加权总质心投影位于托盘支撑多边形内，并留倾覆安全边距。
9. 高度/可抓取：总高受限，目标箱顶面可由吸盘垂直接近，且放置后不会封死未放箱路径。
10. 运动可行：对 pre-place/place/retreat 做 IK、碰撞和 Cartesian fraction 预检；不可达候选在排序前剔除。

### 8.5 优化目标

建议使用词典序或加权目标，先满足硬约束，再优化软指标：

```text
maximize:
  1) 已放总体积 / 指定空间体积
  2) 已放总体积 / 当前垛体最小包围体积（紧凑度）
  3) 未来剩余 SKU 可放置率
  4) 支撑率与稳定裕量

minimize:
  5) 空洞体积、不可填窄缝和层间贯通缝
  6) 质量加权重心偏移与垛高
  7) 机械臂路径长度、关节翻转、规划失败风险和节拍
  8) VLM 调用次数和重规划次数
```

空间利用率不要只用“所有中心点均值”衡量。至少同时报告：容器体积利用率、垛体包围体紧凑度、每层面积利用率、最大空洞、支撑率、重心安全边距和未放件数。

### 8.6 闭环执行与纠偏

每箱执行建议改为：

```text
感知并锁定 track_id
→ 生成/选择候选
→ 运动可行性预检
→ 抓取
→ 抓后确认（吸盘压力/箱体相对 TCP/视觉）
→ 放置
→ 等待静置
→ Place RGB-D 重建实际 OBB 和顶面
→ 与计划 pose 比较
   ├─ 小偏差：用实际 pose 更新 PalletState
   ├─ 可修正偏差：推/重抓/微调
   └─ 大偏差或不稳定：标记异常并基于新 revision 重规划
```

几何监督不应只修 VLM 坐标，还要监督执行后事实。计划状态和观测状态必须分开保存，`placed` 只能在视觉/传感器确认后提交。

## 9. 建议的代码重构

### 9.1 模块拆分

建议把当前超长节点拆成以下纯逻辑和 ROS 外壳：

```text
aubo_palletizing/
├── interfaces/                 自定义 msg/srv/action
├── perception/
│   ├── heightmap_detector.py
│   ├── object_tracker.py
│   └── pallet_state_estimator.py
├── planning/
│   ├── vlm_intent_planner.py
│   ├── ems3d.py
│   ├── candidate_generator.py
│   ├── geometry_supervisor.py
│   ├── stability.py
│   └── optimizer.py
├── execution/
│   ├── task_state_machine.py
│   ├── moveit_executor.py
│   ├── scene_manager.py
│   └── suction_adapter.py
└── config/
    ├── sku_catalog.yaml
    ├── pallet.yaml
    ├── perception.yaml
    └── execution.yaml
```

`geometry_supervisor`、`ems3d`、`stability` 和 optimizer 应为不依赖 ROS 的纯 Python/C++ 库，以便随机性质测试和离线 benchmark。

### 9.2 单一数据源

- SKU 尺寸、质量、承重、抓取面、允许姿态全部来自 `sku_catalog.yaml`。
- Place 区域只由 `pallet.yaml` 定义，world 边框由 launch/xacro 根据同一配置生成。
- 相机外参只由 URDF/TF 发布一次，视觉节点只消费 TF。
- 运动高度改为由 `box.height + current_layer_top + clearance` 动态计算。
- 给配置加入 schema/version，并在节点启动时进行范围和一致性校验。

### 9.3 状态机正确性改造

- 引入唯一 `active_task`，其中保存 `track_id/pick_pose/target_candidate/attached/attempt`，所有回调禁止再通过 `block_index` 推断当前箱体。
- 失败处理按状态执行补偿事务：取消轨迹→确认机器人停止→若已附着则安全放入 recovery zone→同步 Planning Scene→重感知→重规划。
- 用 Action Server 表达完整 PickPlace 动作，支持取消、超时、反馈和结果，而不是在多个 callback 中隐式递归 transition。
- Planning Scene 永远保留真实障碍；通过 Allowed Collision Matrix 只允许当前抓取接触对，不再整批删除箱体。
- 接触阶段 fraction 应恢复到接近 1.0，并对 x/y/z/姿态同时验收；携物阶段禁止不受控 OMPL fallback。

## 10. 分阶段实施路线

### P0：先修正确性与安全基线

1. 撤销并移除硬编码密钥。
2. 修复 Cartesian 失败不转移、动态 `pick_id` 与 `block_index` 混用、已放碰撞体恢复位置错误。
3. 统一配置源和节点参数键；删除重复相机 TF 发布。
4. 给单步 validator、纠偏、fallback 和任务状态转换补单元测试。
5. 记录每次动作的 scene revision、输入、输出、修正量、MoveIt 结果和 Gazebo 实际位姿。

验收：任意一步失败都能在限定时间内进入明确的 retry/recovery/failed 状态；Planning Scene 与 Gazebo 箱体 ID/位姿一致。

### P1：完成可靠单层多 SKU

1. 将 VLM 输出改为 `pick_id + strategy/region/candidate preference`。
2. 实现确定性的二维 EMS/候选生成与综合评分，替代 VLM 连续坐标。
3. 增加 Place 顶视相机，放置后更新真实占用图。
4. 改用自定义消息和稳定 track ID，脱离 spawn 真值。
5. 在随机 SKU、随机初始位姿、感知噪声下跑批量 benchmark。

验收：1000 个随机单层场景无越界/重叠；计划成功率、最终利用率和执行成功率可重复统计；关闭 VLM 时仍有确定性基线。

### P2：多层几何与稳定性

1. 引入不同高度、质量和承重 SKU。
2. 实现 3D EMS/高度图候选、支撑多边形、悬挑、载荷传播和总重心检查。
3. 动态计算抓放高度、安全高度和 attached collision pose。
4. 建立“底层优先大/重/强箱，层间交错缝，小箱填洞”的可配置策略。
5. 对每个候选加入 IK/碰撞预检。

验收：多层计划无三维碰撞，所有箱体支撑率/承重/重心满足阈值，并能在 Gazebo 中静置后保持稳定。

### P3：VLM + 几何监督闭环

1. VLM 读取 Pick/Place 双视图和候选摘要，选择策略与候选。
2. 几何 supervisor 对候选硬否决并给出结构化 rejection reason，反馈给 VLM 或直接选择次优候选。
3. 放后视觉偏差驱动局部重排或全局重规划。
4. 对比 `几何基线 / VLM 直接坐标 / VLM 意图+几何候选 / VLM+look-ahead` 四组消融。

验收：在相同随机测试集上，VLM 融合方案在不降低安全约束通过率的前提下，提高总体利用率或未来可放置率，并给出统计显著性。

### P4：仿真到真机

1. 移除 attach/放置 teleport，加入真空压力、吸附面积、负载和掉落检测。
2. 完成相机内外参、手眼/世界标定、TCP 和负载标定。
3. 加入速度分区、安全 PLC/急停、工作空间和碰撞监控。
4. 用域随机化覆盖摩擦、质量、尺寸、深度噪声和标定误差，再做小批量真机递进验证。

## 11. 测试与指标建议

### 11.1 单元/性质测试

- 任意合法候选通过边界、三维不相交、支撑、重心和承重检查。
- 对箱体顺序、整体平移、90° 旋转做不变量测试。
- 随机生成上万场景，确保 supervisor 永不接受越界/重叠计划。
- 对重复 ID、NaN/Inf、缺字段、过期 revision 和 VLM 非法输出做 fuzz 测试。
- 状态机每个状态注入 action reject、service timeout、TF 缺失和掉箱故障，验证补偿路径。

### 11.2 集成指标

| 类别 | 指标 |
|---|---|
| 感知 | 中心/尺寸/姿态误差、漏检率、ID switch、Place 高度图误差。 |
| 规划 | 可行计划率、规划时延、候选数、fallback 率、VLM 修正率。 |
| 空间 | 容器体积利用率、每层面积利用率、包围体紧凑度、最大空洞。 |
| 稳定 | 最小支撑率、最小倾覆边距、最大承重利用率、静置后位姿漂移。 |
| 执行 | 抓取成功率、放置误差、掉箱率、碰撞次数、平均节拍。 |
| 鲁棒 | 感知噪声、尺寸误差、服务延迟、规划失败下的任务完成率。 |

每次实验固定随机种子并保存 rosbag、规划输入输出、候选评分和最终场景，才能比较不同技术路线。

## 12. 快速理解时最应记住的结论

1. `palletizing_task_node.py` 是执行中枢，`vision_node.py` 是几何感知入口，`vlm_planner_node.py` 是 VLM 与几何规则之间的仲裁层。
2. 当前 multi-SKU 已能在线逐箱决策并在每轮查看 Place RGB-D 裁剪图，但规划/校验仍是二维单层，实际 OBB 尚未由 Place 深度闭环回写。
3. Gazebo 抓放大量依赖 fixed joint 和 teleport，验证的是软件流程，不是吸盘物理性能。
4. 当前“几何监督”主要解决二维越界和重叠，尚未覆盖多层最关键的支撑、承重、重心、可达与执行后事实校正。
5. 最合适的后续路线不是让 VLM 更精确地算坐标，而是“VLM 选语义策略/候选，3D 几何求解器给精确可行位姿，Place 重感知闭环修正”。

## 13. 本次静态验证记录

- `python3 -m py_compile src/aubo_palletizing/aubo_palletizing/*.py` 通过，当前 Python 文件无语法错误。
- `git diff --check -- src/plan/项目总结Code.md` 通过，本文无空白符错误。
- `python3 -m pytest -q src/aubo_palletizing/test` 的现有工程基线为 2 failed、1 skipped：失败项是 flake8/pep257，扫描整个工作区共报告大量既有格式和文档字符串问题；这些不是本文引入的代码回归，但说明当前测试套件尚不能作为功能正确性的验收依据。

## 14. API 过载、紧凑码放与最终干净图改进（2026-07-16）

### 14.1 API 过载处理

- `vlm_planner_node` 新增 `enable_legacy_full_plan=false`：逐块闭环运行时不再自动启动旧整场规划，避免场景只有 3/6 块时提前请求，并消除整场请求与 `/palletizing/next_action` 对 API 配额的竞争。
- `request_vlm_messages()` 对 HTTP 429/408/5xx、“访问量过大”和短暂网络异常最多尝试 3 次，采用 `1.5×2^n + jitter` 的指数退避，并尊重 `Retry-After`；鉴权、参数等不可恢复错误不重试。
- 有限重试仍失败时立即进入几何 fallback，机械臂任务不会因外部模型不可用而停止。
- 回归日志确认启动信息为 `legacy_full_plan=False`，未再出现旧整场规划；首次持续过载约 5.8 秒后转入 fallback，证明退避生效。

### 14.2 空间利用率改进

- 旧 fallback 固定按 `remaining` 顺序取第一块，仅按贴边数量排序，容易把第二块放到远端上边界。
- 新 fallback 同时枚举所有剩余 SKU、`yaw=0/π/2` 和现有矩形边线的组合候选，以“新增布局物料面积/新包围盒面积”为首要评分，并以包围盒空隙、左下角锚定、贴边数作次级排序。
- 除首块外，VLM 候选必须在 6mm 容差内接触现有垛体（对应 4mm 物理安全间隙及浮点误差）；只贴远端区域边界的孤岛方案会进入几何修正或 fallback。
- 同一组 6 SKU 的纯几何测试，包围盒紧凑度从约 50.9% 提高到 78.3%；完整 VLM+监督回归的最终坐标紧凑度约 79.5%。
- 注意：当物料集合和 PLACE_AREA 固定时，`物料总面积/PLACE_AREA面积=0.0428/0.084=50.95%` 是不变量，算法无法改变；应使用“物料面积/实际最小包围盒面积”、最大空洞和剩余可放矩形评价布局是否紧凑。

### 14.3 回 Home 后采集最终图

最终状态链改为：

`RETREAT(第6块) → RETURN_HOME → WAIT_FINAL_CAPTURE → DONE`

1. 第 6 块完成后机械臂先执行 `HOME_JOINTS`。
2. Home 到位后向 `/palletizing/final_capture_request` 发布请求。
3. `vision_node` 在下一帧对齐 RGB-D 中生成 PLACE_AREA 组合图，并以 transient-local QoS 发布到 `/palletizing/final_place_rgbd_image`。
4. 视觉节点通过 `/palletizing/final_capture_ready` 回传时间戳和图像尺寸；执行节点收到确认后才进入 `DONE`，5 秒未收到则超时结束并告警。
5. 已执行放置位姿同步保存到 `_executed_place_map`，MoveIt 恢复已放物料碰撞体时不再回退到 PLACE_AREA 中心。

完整回归日志已确认 `RETURN_HOME → HOME reached → Published clean final PLACE_AREA RGB-D frame → DONE`，最终锁存图保存于 `src/plan/test_results/2026-07-16_improved_run/final_place_rgbd_after_home.png`。

## 15. 物料滑移、炸开与最后一块重叠修复（2026-07-16）

### 15.1 根因

1. 当前多 SKU 测试并不加载 `aubo_gazebo/models/box/model.sdf`，而是由 `spawn_boxes_node.make_box_sdf()` 动态生成 SDF；动态 SDF 原先没有 `<surface>`，所以修改静态 box 模型中的 `mu=0.8` 对本测试不会生效。
2. ODE 的有效摩擦取决于物料和承载面双方，只提高物料而保留默认地面参数仍可能被低摩擦一侧限制。
3. 原流程在 detach 后把物料 teleport 到命令位姿并立刻读取位置，日志中的近零误差仅证明 teleport 成功，无法发现随后数百毫秒内由接触穿透、回弹产生的滑移。
4. 下一轮规划输入的 `placed` 使用命令坐标而不是 Gazebo 实际坐标。绿色物料已经偏移时，VLM/几何监督仍把旧位置当作占用区域，最后一块就可能按错误空位放置并重叠。

### 15.2 物理参数修复

动态多 SKU SDF、静态 box 模型以及 world 中自定义 ground plane 统一采用：

| 参数 | 新值 | 作用 |
|---|---:|---|
| `mu / mu2` | `2.5 / 2.5` | 同时提高两个切向方向及接触双方的库仑摩擦。 |
| `slip1 / slip2` | `0 / 0` | 禁止人为接触滑移。 |
| `restitution_coefficient` | `0` | 消除碰撞回弹。 |
| `kp / kd` | `1e6 / 100` | 提供刚性接触和阻尼，抑制接触振荡。 |
| `max_vel / min_depth` | `0.01 / 0.0005` | 限制穿透修正速度，避免数值冲量把紧邻物料炸开。 |
| `velocity_decay linear/angular` | `0.08 / 0.12` | 加快残余线速度和角速度衰减。 |
| `max_contacts` | `20` | 为长方体接触保留足够接触点。 |

这些参数是仿真稳定性参数，不代表真机纸箱/塑料箱的真实摩擦系数；进入真机前应通过斜面或推力实验标定，并在域随机化中覆盖摩擦、质量和刚度变化。

### 15.3 放置反馈闭环修复

- detach 后等待 `PLACEMENT_SETTLE_SEC=0.6s`，待 ODE 接触约束稳定再调用 `/get_entity_state` 验位。
- 稳定后的实测 `x/y/z` 立即写入 `_executed_place_map` 和 MoveIt world collision object，不再用 teleport 命令位姿代表事实状态。
- 每次请求下一步规划前再次读取所有已放物料；若水平漂移超过 `3mm`，输出 `Placed block drift detected` 并把实测坐标写回 VLM 请求中的 `placed`。
- `RETREAT` 记录已放物料时使用实测位置，因此 VLM、几何监督和 MoveIt 碰撞场景共享同一份实际占用状态。
- 几何修正及 fallback 的箱间安全间隙由 `2mm` 增至 `4mm`，接触/紧凑判定容差同步改为 `6mm`，避免追求零间隙造成 ODE 数值穿透。

数据链由原来的：

`规划坐标 → teleport → 立即验位 → 继续使用规划坐标`

改为：

`规划坐标 → detach/重新定位 → 物理稳定 0.6s → Gazebo 实测位姿 → MoveIt 碰撞场景 + placed → 下一轮 VLM/几何规划`

### 15.4 完整回归结果

使用 `seed=42、multi_sku=true、num_boxes=6、vlm_use=false` 完成一次纯几何完整码垛，以隔离外部 API 并专门验证物理稳定性：

- 6/6 物料全部完成，状态链正常到达 `RETURN_HOME → WAIT_FINAL_CAPTURE → DONE`。
- 六次释放后 0.6 秒验位的 `max_err` 均为 `0.0005m`；该误差来自箱体静置中心高度约 `z=0.029495m`，水平坐标保持目标值。
- 全程没有 `Placed block drift detected`，没有物料炸开、越界或最后一块重叠。
- 任务完成约 7.5 分钟后再次读取六个实体：线速度、角速度全部为 0，水平坐标相对目标的最大偏差小于 `0.1μm`；绿色 `box_1` 仍稳定在约 `(0.360000, 0.194000, 0.029495)`。
- 最终 462×210 RGB-D 组合图显示六块轮廓分离且全部位于红色 PLACE_AREA 内，机械臂已回 Home、画面无遮挡。

验证文件：

- 完整终端日志：`src/plan/test_results/2026-07-16_friction_run/terminal.log`
- 长期稳定后的六物料实体状态：`src/plan/test_results/2026-07-16_friction_run/final_entity_states.txt`
- Home 后最终 RGB-D：`src/plan/test_results/2026-07-16_friction_run/final_place_rgbd_after_home.png`

## 16. 严格 Cartesian、无遮挡中间采集与全局紧凑规划（2026-07-19）

### 16.1 轨迹状态机修正

- 旧逻辑在后续 `PRE_GRASP` Cartesian 失败时调用 `_go_home_then_pose()`，所以表现为每放一块都可能回 Home；现已禁止 PRE_GRASP、GRASP、LIFT、PRE_PLACE、PLACE、RETREAT 的 OMPL fallback。
- 只有第 1 块的 PRE_GRASP 主动使用 OMPL/RRTConnect，后续物料的跨区移动和所有垂直接触运动均使用 Cartesian waypoint。
- 新增 `CLEAR_PLACE_VIEW → WAIT_PLACE_CAPTURE`：每块 RETREAT 后，机械臂先用 Cartesian 移到取料区上方 `(0.45,-0.20,0.21)`，视觉节点发布下一帧无遮挡 PLACE_AREA RGB-D 并确认 ready，任务节点随后才进入 `ASK_VLM`。
- 最后一块完成后仍保留 `RETURN_HOME`，用于最终验收图；中间规划不再为了拍照回 Home。

### 16.2 全局前瞻紧凑规划

旧 fallback 是单步贪心，只优化“当前再加入一块”的包围盒，容易沿 PLACE_AREA 一边堆满 0.30m。新算法在每轮枚举全部剩余 SKU 的顺序、0/90°方向及左/下边界和矩形右/上边线候选，以最终最小包围盒面积为第一目标，并保留 4mm 物理间隙。

对当前 6 SKU：

- 旧布局包围盒约 `0.0714m²`，紧凑度约 60%。
- 新布局包围盒 `0.184×0.248=0.045632m²`，紧凑度 `0.0428/0.045632=93.79%`。
- 包围盒面积减少约 36.1%，且所有物料仍在 `0.28×0.30m` 指定区域内。
- 对 Gazebo 实测位姿采用 `0.01mm` 几何数值容差，避免纳米级静置偏差把合法 4mm 间隙误判为重叠。
- 等价最优解优先以大面积物料开局；`box_4` 首放已经验证整条 Cartesian 取放路径可达，避免纯几何最优选择远端 `box_0` 后 PRE_PLACE 只能完成 50.4%。

### 16.3 完整回归

`2026-07-19_compact_run/terminal_pass.log` 确认 6/6 成功：仅 1 次首块 OMPL，后续 5 次 PRE_GRASP 全部 Cartesian，5 次中间无遮挡 RGB-D ready，6 次放置误差均 0.5mm，最终回 Home 并进入 DONE。最终六物料线速度和角速度全部为 0。

### 16.4 真实 VLM 手动回归失败定位与单命令测试

`2026-07-19_vlm_manual_run/terminal.log` 中六轮决策全部为 fallback，并不是 RGB-D 或 API Key 缺失：节点已用脱敏日志确认默认 Key 加载成功，每轮也均为 `place_rgbd=ready`；真正原因是启动命令显式传入 API 根地址 `https://open.bigmodel.cn/api/paas/v4` 后，旧客户端没有为显式 `api_base` 补充 `/chat/completions`，服务端统一返回 `VLM API error: Not Found`。`vlm_client.py` 现已统一归一化环境变量、默认值和 launch 参数三种 URL 来源，根地址与完整端点均会请求 `/api/paas/v4/chat/completions`。

本轮最终 RGB-D 实际已由视觉节点发布（日志记录 `size=462x210`），但手工采集终端没有收到任何 ROS 消息：rosbag 元数据为 `message_count=0`，实体状态文件也显示 `/model_states` 未发布，说明采集终端与任务终端的 `ROS_DOMAIN_ID` 不一致或采集时任务已经退出。现增加 `capture_vlm_test_artifacts.py`，自动监听同一 ROS 域，在每次 `place_capture_ready` 时保存中间 PLACE RGB-D/标注图，并在 Home 后保存最终 RGB-D 与物料实体状态。

后续真实 VLM 测试只需执行：

```bash
cd /home/cyw/aubo_ros2_ws
src/plan/test_results/run_vlm_full_test.sh \
  /home/cyw/aubo_ros2_ws/src/plan/test_results/2026-07-19_vlm_retry
```

脚本自动完成构建、设置 `ROS_DOMAIN_ID=73`、启动采集器与全流程 launch、记录完整终端输出、保存中间/最终图像和实体状态，并在最终图像落盘后停止任务。API Key 仍遵循“环境变量优先、否则 `vlm_client.py` 默认值”的代码规则，不需要终端交互输入。

`2026-07-19_vlm_retry` 首次运行进一步暴露了辅助观察状态的错误恢复缺陷：首块 `box_4` 已在 `(0.360,0.110)` 正常释放，但 `CLEAR_PLACE_VIEW` 到 `(0.45,-0.20,0.21)` 的单段 Cartesian 轨迹只有 74.2%；三次失败后通用 `_on_failure()` 错误地递增 `block_index` 并转入静态查表 PRE_GRASP，最终重复搬运 `box_4` 到区域中心并直接 `DONE`，绕过了后续 VLM、Home 和最终采集。现将观察点调整为码放区外且 IK 更稳定的 `(0.45,-0.10,0.21)`，观察运动使用 70% 最低 fraction；即使连续失败也只在当前 RETREAT 安全位采图并继续 `ASK_VLM`，不会修改 `block_index/placed/remaining`。自动采集器也增加 DONE 无最终图像的 10 秒异常检测，避免再次无效等待 600 秒。

该次第一轮真实 VLM 请求已经访问正确的 `/chat/completions`，但三次网络请求均遭遇 `SSL: UNEXPECTED_EOF_WHILE_READING`，所以首块坐标仍来自 fallback；这属于 TLS/网络中断，不再是旧的 404 URL 错误，需在网络恢复后的下一次回归中验证真实 `source=vlm`。

`2026-07-19_vlm_retry_fixed` 中真实 VLM 首轮在 3.0 秒内成功输出 `box_1 → (0.400,0.090), yaw=0`，证明 API、JSON和 RGB-D 输入链路均已打通；但该动作从 `box_1` 抓取构型到 PRE_PLACE 的严格 Cartesian 路径只有 43.1%。旧通用失败分支把成功放置计数 `block_index` 当作尝试序号递增，同时仍保留 `_next_pick_id=box_1`，导致机械臂反复抓放绿色 `box_1`，失败记录却依次写成 `box_0…box_5`。旧 `_emergency_detach()` 又按错误的 `block_index` 选择实体并调用 `SetEntityState` 放到静态表/区域中心，因此未被机械臂抓取的物料发生瞬移，后两个无静态位置的物料同时被送到 `(0.45,0.21)` 后发生中心重合和物理叠层。

现已将多 SKU 执行失败恢复改为以下不变量：

- `block_index` 只在 RETREAT 成功、真实物料已经放置后递增；不可达动作不改变成功计数。
- 失败对象始终取真实 `_next_pick_id`，紧急解绑只解除该物料的吸盘/MoveIt attached object，失败路径不再对任何 Gazebo 实体执行 `SetEntityState`。
- 连续三次不可达后清除当前动作并发送 `force_fallback=true`；规划节点跳过一次 VLM，使用已完成全流程回归的几何前瞻动作恢复，同时清空未执行动作的 VLM 对话上下文。下一块成功后重新进入 VLM闭环。
- OMPL 权限由 `block_index==0` 改为独立的 `_ompl_pregrasp_used`：整场只有第一次 PRE_GRASP 尝试使用 OMPL，即使首个 VLM动作后续不可达也不会再次使用 OMPL。
- 发布规划请求前先设置 `_waiting_vlm=true`，消除快速几何恢复响应先到而被回调丢弃的竞态。
- 多 SKU 的 PRE_PLACE 路径 fraction 不足属于相同起点/waypoint 下的确定性不可达，现不再重复三次相同计算，而是第一次发现不足就安全解绑真实目标并切换到几何恢复动作；控制器执行类的暂态错误仍保留重试。
- PRE_PLACE 不再从随机取料点斜穿到码放点，而是在 `z=0.21m` 依次走“原地抬升 → 沿 X 到 `x=0.45` → 沿 Y 到 `y=-0.10` → 目标上方 → 垂直下降”的 Cartesian 走廊，绕开本次在 `x≈0.35、y≈-0.12` 出现的 IK 不连续区；该路径不增加 OMPL 调用。

针对 `PRE_PLACE(box_1)` 连续失败的回归测试已确认：恢复后 `block_index` 保持 0，只解绑 `box_1`，设置下一轮强制几何恢复，并转回 `ASK_VLM`；紧急解绑的可执行 AST 中不含任何 `SetEntityState`/Gazebo 重定位调用，也不复用会写入 placed 的普通 `_detach_block()`；Cartesian 走廊单元检查得到五个预期 waypoint。Python语法、ROS包构建和差异检查均通过。

### 16.5 恢复已验证机械状态主链，VLM仅规划放置坐标

`2026-07-19_vlm_safe_recovery` 暴露出“执行恢复反过来控制抓取顺序”的设计错误：首个 VLM动作消耗唯一一次 OMPL 后失败，几何恢复持续选择 `box_4`，但从失败位到 `box_4` 的斜线 PRE_GRASP 只有 58.1%，因此形成 `PRE_GRASP → ASK_VLM → fallback(box_4) → PRE_GRASP` 无限循环。现将机械状态和规划握手彻底解耦：

- 正常机械状态只保留 `GO_HOME（仅首次）→ PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT → PRE_GRASP（下一块）`，最后进入 `RETURN_HOME → WAIT_FINAL_CAPTURE → DONE`；源码中已不存在向 `ASK_VLM/CLEAR_PLACE_VIEW/WAIT_PLACE_CAPTURE` 的状态转移。
- 抓取顺序使用已完成严格轨迹回归的 `box_4→box_5→box_3→box_1→box_2→box_0`。VLM输入新增 `required_pick_id`，仍获得完整 `placed/remaining/place_area/fill_state/RGB-D`，但只负责为指定 SKU 输出 `x/y/yaw`；若模型擅自更换 pick_id，几何监督恢复指定 ID 并用真实尺寸重新校验/修正坐标。
- GO_HOME/RETREAT 后直接进入下一块 PRE_GRASP；PRE_GRASP 到达取料区后保持机械状态不变，请求一帧无遮挡 PLACE RGB-D，再调用 VLM；VLM动作到达后直接转 GRASP。因此拍图和网络等待不会改变机械状态主链，也不会让机械臂为了拍照回 Home 或额外经过码放区观察点。
- 首块 PRE_GRASP 使用唯一一次 OMPL，后续 PRE_GRASP 与 PRE_PLACE 都在 `z=0.21m` 走 `x=0.45、y=-0.10` Cartesian 安全走廊。PRE_GRASP 连续不可达时进入显式 `ABORTED`，不再无限调用 fallback 或偷偷更换物料。
- VLM坐标仍先经过边界、yaw、重叠、连通性校验；冲突时使用 corrective geometry supervision 得到 `source=vlm_corrected`，只有 API/解析失败或修正无解时才使用 `source=fallback`。

回归断言已确认 `GO_HOME→PRE_GRASP`、PRE_GRASP成功后只请求拍图、首轮/后续 prompt 均携带 `required_pick_id="box_4"`，且机械链中无辅助状态 transition；Python语法、ROS包构建及差异检查通过。

测试中发现回调内同步调用 `/get_entity_state` 会因单线程 executor 无法处理 response 而超时；完成后已改成订阅 `/model_states` 的非阻塞缓存。详细分析见 `src/plan/test_results/2026-07-19_compact_run/测试分析.md`。

## 17. VLM 主链测试与紧凑性诊断（2026-07-20）

`src/plan/test_results/2026-07-19_vlm_main_chain` 的完整回归证明机械主链、六轮 VLM API、无遮挡 RGB-D、稳定后验位和最终 Home 图像均已打通：六块全部完成，API 单轮约 3.5–9.9 秒，六次落点最大误差均为 0.5mm，最终进入 DONE。

但规划质量明显低于纯几何前瞻。最终布局包围盒为 `0.218×0.284=0.061912m²`，紧凑率 `69.13%`；fallback 参考为 `0.184×0.248=0.045632m²`、`93.79%`。本次包围盒面积扩大 `35.68%`、紧凑率下降 `24.66` 个百分点。6 次最终动作来源为：1 次 `vlm`、3 次 `vlm_corrected`、2 次 `fallback`；三次所谓修正中有 84–94mm 的大幅平移，实际不能视为 VLM 精确规划。

直接根因是首块 box_4 的 reason 声称贴左/下边界，但模型输出中心 `(0.455,0.180)`，而其正确左下角中心应约为 `(0.360,0.110)`。首块合法性校验没有贴角硬约束，所以中心坐标被接受。此后 `fill_state` 因下边界始终为空而持续报告 `A_bottom`，但非首块连通性校验又要求接触中心垛体，两个规则互相冲突；局部修正器只按最小重叠量向外推开，最终形成围绕首块扩散的布局。

后续架构应改为“几何生成 Top-K 合法候选，VLM 根据状态和 RGB-D 选择 `candidate_id`，几何层回填精确 `x/y/z/yaw`”。现有 `_lookahead_fallback_action()` 应成为每轮质量基准：候选必须满足不越界/不碰撞/可达，预测最终包围盒面积不得超过几何最优的 103%，然后依次优化左下角锚定、连续边界覆盖、共享边接触、最大空洞和剩余空间碎片。首块必须满足左/下边界间隙不超过 5mm；VLM 坐标吸附超过 10mm 时应记为 `geometry_override`，而不是 `vlm_corrected`。

RGB-D 应先由几何层转换为世界坐标高度栅格、占用轮廓、空洞和实际接触关系，再把带候选编号的叠加图交给 VLM判断偏移、遮挡和视觉异常。VLM不再承担毫米级算术。对于多层任务，候选增加 `z/layer`，并硬性检查支撑率（建议至少 95%）、重心投影、承重和层面高度。

详细的六步坐标来源、边界覆盖分析、根因、候选接口和下一轮验收门槛见 `src/plan/test_results/2026-07-19_vlm_main_chain/测试分析.md`。

## 18. 单层动态抓取顺序 + VLM Top-K 候选实现（2026-07-21）

已删除 `box_4→box_5→box_3→box_1→box_2→box_0` 固定顺序约束。新增 `geometry_candidate_planner.py`，每轮对所有 remaining SKU 联合搜索 `pick_id + yaw + 单层放置位置`，以最终包围盒面积、锚定、空洞和边界覆盖为主目标，几何近似时才使用抓取运动成本决定顺序；实际放置后根据 Gazebo 位姿重新规划。

VLM不再输出连续坐标，只能从几何层提供的全局近优 CandidateSet 中返回 `candidate_id`。规划节点校验 `request_id/state_hash/plan_revision` 后从本地候选表回填 `x/y/yaw`；API失败、非法 ID、坐标篡改或视觉异常均执行几何最优 c01，不再进行 84–94mm 的局部推开修正。

当前 6 SKU 离线逐轮闭环自动得到 `box_4→box_5→box_2→box_3→box_1→box_0`，最终包围盒 `0.184×0.248=0.045632m²`、紧凑率 `93.79%`。候选 JSON、候选俯视图和最终动作已加入自动采集。多层和数值高度栅格本轮未实施。完整测试说明见 `src/plan/TopK单层改进测试说明.md`。
## 2026-07-26 MoveIt Cartesian 约束诊断与路线恢复

针对 `2026-07-21_controller_fix` 中相同 Cartesian 请求稳定停在
76%～88%的问题，任务节点新增了失败约束对照诊断。默认路径 fraction
不足时保持机械臂和附着物不动，分别进行 `collision_off`、`jump_off`、
`collision_and_jump_off` 三组只规划不执行的 dry-run，并把多 waypoint
拆成单段连续计算，日志以 `[Cartesian诊断结论]` 输出约束类别和首个失败
segment。每次 Cartesian 请求同时记录六关节起始角，后续可以直接比较不同
IK 分支；参数 `cartesian_failure_diagnostics` 默认开启。

固定 `seed=42`、`geometry_best`、关闭外部 VLM 的完整对照实验保存在
`test_results/2026-07-26_cartesian_diagnosis/terminal.log`。机器人、控制器、
MoveIt、视觉和吸附服务正常，6/6 物料完成，六次 PRE_PLACE 均为 100%，
最终返回 HOME、采集最终 RGB-D 并进入 DONE。其中历史上同一
`box_5 → (0.370, 0.204, yaw=0)` 路径曾只有 77.9%，本次和第二次复验均为
100%；第二次该路径的起始关节为
`[-0.1985, 0.5287, 2.4252, -5.9575, 1.5708, -0.1985]`。因此目标点和
固定场景并非必然不可达，规划成败依赖首次 OMPL 后延续下来的关节/IK
分支；旧日志没有记录失败时关节角，所以尚不能严谨地区分历史失败点是
局部 IK 无解还是该分支上的自碰撞，新增三组对照会在下一次出现低 fraction
时完成这一细分。

针对已确认的“单一固定走廊不适配所有关节分支”，默认路线失败后不再立即
解绑物料，而是从同一实时 RobotState 离线测试五条 Cartesian 替代路线：
安全高度直达、Y→X 走廊、目标Y优先、LIFT高度直达和更高平面直达。所有
替代路线均保持 attached box、`avoid_collisions=true`、jump threshold 和
固定末端姿态，只有 `fraction>=99.9%` 且相邻轨迹点最大关节跳变不超过
0.5 rad 才执行；全部失败后才进入原安全恢复。这不引入后续 OMPL，也不
降低原有安全阈值。
