# Aubo i5 智能码垛与分拣装箱方案

## 一、方案概述

使用 **Qwen视觉语言模型 + ROS2 + MoveIt2 + GraspNet** 框架，结合 Aubo i5 机械臂，实现两类任务：

- **任务A：智能码垛** — Qwen监测目标区域，动态调整放置位置，异常时中断恢复
- **任务B：快递分拣装箱** — Qwen读取清单识别物品，GraspNet规划抓取，夹爪抓取装箱

### 仿真简化原则

仿真环境不需要完全还原物理现实，核心目标是**验证流程可行性**：

- **码垛任务**：吸盘抓取时，机械臂到达目标点后将物料与末端绑定（视为无重量转运），放置时解除绑定。不需要模拟真空吸附物理效果
- **分拣装箱任务**：使用夹爪完成抓取和放置，Gazebo中夹爪闭合即视为抓取成功
- **关注点**：码垛样式、流程完整性、异常恢复能力，而非物理精度

---

## 二、系统架构

```
┌─────────────────────────────────────────────────────┐
│                    任务调度层                         │
│            (状态机 / BehaviorTree)                    │
├──────────┬──────────┬──────────┬────────────────────┤
│  Qwen-VL │ GraspNet │ MoveIt2  │  ROS2 Control      │
│  视觉理解 │ 抓取规划  │ 运动规划  │  关节控制           │
├──────────┴──────────┴──────────┴────────────────────┤
│              Gazebo 仿真 / 真实硬件                    │
│         码垛：Aubo i5 + 吸盘（逻辑绑定）               │
│         分拣：Aubo i5 + 夹爪（闭合抓取）               │
└─────────────────────────────────────────────────────┘
```

### 各模块职责

| 模块 | 职责 | 通信方式 |
|------|------|----------|
| Qwen-VL | 场景理解、物品识别、异常检测、清单解析 | ROS2 Service/Topic |
| GraspNet | 根据点云生成候选抓取姿态（仅分拣任务） | ROS2 Service |
| MoveIt2 | 关节空间/笛卡尔空间运动规划 | Action (MoveGroup) |
| ROS2 Control | 关节轨迹执行 | Action (FollowJointTrajectory) |
| 状态机 | 任务调度、中断恢复、流程控制 | 内部状态转移 |

---

## 三、任务A：智能码垛

### 3.1 流程图

```
开始
  │
  ▼
Qwen-VL扫描场景 ──→ 识别物料位置与数量
  │
  ▼
规划码垛顺序与位置（3×1层垛 / 2×2层垛）
  │
  ▼
┌──────────────────────────┐
│  循环：逐个码放物料        │
│  ┌────────────────────┐  │
│  │ MoveIt2移动到抓取点  │  │
│  │ 逻辑绑定：物料→末端  │  │
│  │ MoveIt2移动到放置点  │  │
│  │ 逻辑解绑：物料→世界  │  │
│  │ Qwen-VL检查垛堆状态 │──│──→ 检测到异常？
│  └────────────────────┘  │       │
└──────────────────────────┘    是 │
  │                                ▼
  ▼                          暂停当前任务
码垛完成                         │
  │                             ▼
  ▼                          修复掉落物料
结束                              │
                                  ▼
                               恢复码垛任务
```

### 3.2 仿真中的吸盘逻辑绑定方案

Gazebo中不模拟真空物理，采用逻辑绑定/解绑方式：

```python
# 抓取：到达目标点后，将物料link绑定到末端link
def attach_box(box_name):
    # 方式1：通过Gazebo服务设置物料位置跟随末端
    # 方式2：通过spawn_entity在末端位置重新生成物料
    # 方式3：使用joint固定连接
    pass

# 放置：到达放置点后，解除绑定，物料留在当前位置
def detach_box(box_name, target_pose):
    # 解除绑定，将物料放置在目标位置
    pass
```

**具体实现选择**：使用Gazebo的 `set_entity_state` 服务，在抓取阶段每帧更新物料位置跟随末端，在放置阶段停止更新并将物料固定在目标位置。

### 3.3 Qwen-VL 在码垛中的具体作用

1. **初始场景分析**：扫描场景，识别物料数量、位置
2. **放置位置计算**：根据已有垛堆状态，计算下一个物料的精确放置坐标
3. **实时异常检测**：每次放置后检查垛堆稳定性
   - 箱子是否倾斜/掉落
   - 垛堆是否对齐
   - 是否需要重新码放
4. **中断恢复决策**：检测到异常时，决定是修复还是重新码垛

### 3.4 码垛样式示例

```
2×2层垛（4个物料）：

  层2: [箱3] [箱4]
  层1: [箱1] [箱2]

3×1层垛（3个物料）：

  [箱1] [箱2] [箱3]
```

---

## 四、任务B：快递分拣装箱

### 4.1 流程图

```
开始
  │
  ▼
输入快递清单（文本）
  │
  ▼
Qwen-VL解析清单 ──→ 提取物品名称、数量、目标箱子
  │
  ▼
Qwen-VL扫描桌面 ──→ 识别桌面上各物品位置与类别
  │
  ▼
┌──────────────────────────┐
│  循环：按清单逐项分拣      │
│  ┌────────────────────┐  │
│  │ 匹配清单项与桌面物品 │  │
│  │ GraspNet生成抓取姿态 │  │
│  │ MoveIt2执行抓取     │  │
│  │ 夹爪闭合抓取物品    │  │
│  │ MoveIt2放入目标箱子  │  │
│  │ 夹爪张开释放物品    │  │
│  │ Qwen-VL确认放入成功 │  │
│  └────────────────────┘  │
└──────────────────────────┘
  │
  ▼
清单全部完成 → 结束
```

### 4.2 夹爪方案

分拣任务使用夹爪（Gripper）替代吸盘：

- **URDF建模**：在 `ee_link` 上添加夹爪模型，包含左右两个指头
- **Gazebo仿真**：夹爪闭合/张开通过 `position` 控制器驱动
- **抓取逻辑**：夹爪闭合时若检测到物体接触，视为抓取成功
- **放置逻辑**：夹爪张开后物体自由落入目标箱子

### 4.3 GraspNet 集成方案

```
深度相机 → 点云数据
              │
              ▼
        GraspNet推理
              │
              ▼
     候选抓取姿态列表（Top-K）
              │
              ▼
   MoveIt2验证可达性 → 选择最优抓取
              │
              ▼
         执行抓取动作
```

---

## 五、分阶段实施计划

### 阶段1：基础仿真环境 ✅ 已完成

**目标**：Aubo i5 在 Gazebo 中可见、可控、可运动

**技术路线**：
- [x] Aubo i5 URDF模型 + Gazebo仿真
- [x] MoveIt2运动规划 + 控制器配置
- [x] 吸盘末端执行器URDF模型
- [x] ros2_control + gazebo_ros2_control集成
- [x] 关节轨迹控制器（joint_trajectory_controller）

**遇到的问题与解决**：

| 问题 | 原因 | 解决方案 |
|------|------|----------|
| Gazebo中看不到机械臂 | conda base环境覆盖了PYTHONPATH，导致Gazebo的resource_retriever无法解析`package://`路径找到mesh文件 | 关闭conda自动激活：`conda config --set auto_activate_base false`；修改VSCode的`python.defaultInterpreterPath`为`/usr/bin/python3` |
| Gazebo中看不到机械臂 | `.bashrc`中source的是`~/ros2_ws/install/setup.bash`而非`~/aubo_ros2_ws/install/setup.bash` | 修正`.bashrc`中的source路径 |
| 控制器加载时序错误 | 控制器在gazebo_ros2_control插件初始化之前加载 | 使用`RegisterEventHandler` + `OnProcessExit`实现spawn→broadcaster→controller的加载链 |
| MoveIt2与Gazebo时钟不同步 | move_group未设置`use_sim_time:=true` | 在move_group和rviz2节点参数中添加`use_sim_time` |
| IK求解失败 | KDL求解器超时时间太短(0.005s) | 增大`kinematics_solver_timeout`到0.5s，`kinematics_solver_attempts`到5 |
| 机械臂在Gazebo中掉落/抽搐 | 控制器激活延迟，关节初始角度为0 | 控制器加载后立即发送home位置轨迹稳定机械臂 |

**关键代码修改**：

1. `aubo_gazebo/launch/aubo_gazebo.launch.py`：
   - 添加`GAZEBO_MODEL_PATH`环境变量
   - xacro调用添加`use_gazebo:=true`和`use_suction_cup:=true`
   - 控制器加载事件链（spawn→broadcaster→controller）

2. `aubo_moveit/launch/aubo_moveit.launch.py`：
   - xacro调用添加`use_gazebo:=true`和`use_suction_cup:=true`
   - move_group和rviz2添加`use_sim_time`参数

3. `aubo_description/urdf/xacro/inc/aubo.ros2_control.xacro`：
   - 添加`use_gazebo`参数，支持GazeboSystem插件

4. `aubo_description/urdf/xacro/inc/aubo_ros2.xacro`：
   - 添加`use_gazebo`和`use_suction_cup`参数

5. `aubo_description/urdf/xacro/inc/aubo_ros2_macro.xacro`：
   - 添加吸盘条件加载和Gazebo material标签

6. `aubo_moveit/config/kinematics.yaml`：
   - `kinematics_solver_timeout`: 0.005 → 0.5
   - `kinematics_solver_attempts`: 3 → 5

---

### 阶段2：Qwen-VL 视觉集成

**目标**：Qwen-VL能通过ROS2节点接收图像、返回结构化分析结果

**技术路线**：

1. **Qwen-VL部署**（已有Ollama + Docker）
   ```bash
   # 已有部署，确认可用
   docker run -d --gpus all -p 11434:11434 ollama/ollama
   ollama pull qwen2.5vl:7b
   ```

2. **ROS2视觉节点开发**
   - 订阅Gazebo相机话题 `/camera/image_raw`
   - 调用Qwen-VL API进行推理
   - 发布结构化结果到ROS2话题/服务

3. **ROS2服务接口设计**
   ```python
   # 场景分析服务
   /scene_analysis (srv/SceneAnalysis)
     Request: sensor_msgs/Image
     Response: ItemInfo[] items, bool stable, string[] warnings

   # 垛堆检查服务
   /pallet_check (srv/PalletCheck)
     Request: sensor_msgs/Image
     Response: bool stable, Pose3D next_position, string[] issues

   # 清单解析服务
   /list_parse (srv/ListParse)
     Request: string list_text
     Response: ListItem[] items
   ```

4. **Gazebo中配置相机传感器**
   - 在world文件中添加RGB相机插件
   - 相机朝向码垛/分拣区域
   - 发布`sensor_msgs/Image`话题

**预期问题与对策**：

| 问题 | 对策 |
|------|------|
| Qwen-VL推理延迟1-3秒 | 码垛场景可接受；非关键路径异步调用 |
| 7B模型准确率不足 | 增加重试机制；必要时升级72B |
| Gazebo相机图像质量 | 使用高分辨率插件；调整光照 |
| Qwen环境与ROS2冲突 | Qwen运行在Docker容器，通过HTTP API通信 |

---

### 阶段3：智能码垛实现

**目标**：完成Qwen-VL引导的动态码垛，含异常检测与恢复

**技术路线**：

1. **逻辑绑定式吸盘控制**
   - 抓取：机械臂到达物料位置 → 调用`attach`服务将物料绑定到末端
   - 转运：MoveIt2规划轨迹，物料跟随末端移动（每帧更新位置）
   - 放置：机械臂到达放置位置 → 调用`detach`服务解除绑定，物料留在目标位置
   - 不需要模拟真空物理，只需要看到码垛样式

2. **码垛位置规划**
   - 预定义码垛模板（2×2、3×1等）
   - Qwen-VL确认当前垛堆状态后，返回下一个放置位置
   - 放置位置相对于基座坐标系计算

3. **状态机设计**
   ```
   States:
     IDLE          → 等待开始
     ANALYZE       → Qwen-VL分析场景
     PICK_APPROACH → 移动到抓取接近点
     PICK          → 下降到抓取点，绑定物料
     PICK_RETREAT  → 撤回到安全高度
     TRANSIT       → 移动到放置接近点
     PLACE_APPROACH→ 下降到放置接近点
     PLACE         → 下降到放置点，解绑物料
     PLACE_RETREAT → 撤回到安全高度
     CHECK         → Qwen-VL检查垛堆
     RECOVER       → 异常恢复（修复掉落物料）
     DONE          → 码垛完成
   ```

4. **异常恢复逻辑**
   - Qwen-VL检测到箱子掉落/倾斜 → 状态机进入RECOVER
   - RECOVER状态：移动到掉落位置 → 重新抓取 → 放回正确位置
   - 恢复完成后回到CHECK状态继续

**预期问题与对策**：

| 问题 | 对策 |
|------|------|
| 物料绑定后位置偏移 | 使用`set_entity_state`精确设置物料位置跟随末端 |
| MoveIt2规划失败 | 关节空间备选方案；增加waypoint中间点 |
| Qwen-VL误判异常 | 设置置信度阈值；连续2次检测到异常才触发恢复 |
| 物料放置后位置不精确 | 放置后通过`set_entity_state`微调位置 |

---

### 阶段4：夹爪模型与GraspNet集成

**目标**：完成夹爪URDF建模、Gazebo仿真、GraspNet抓取规划

**技术路线**：

1. **夹爪URDF建模**
   - 设计两指平行夹爪模型
   - 添加`gripper_joint`（revolute/prismatic类型）
   - 配置ros2_control夹爪控制器
   - 条件加载：`use_gripper:=true`时替换吸盘

2. **Gazebo深度相机配置**
   - 在world文件中添加深度相机插件（Kinect/RealSense模拟）
   - 发布`sensor_msgs/Image` + `sensor_msgs/PointCloud2`
   - 相机安装在机械臂上方固定位置，俯视桌面

3. **GraspNet部署**
   - Docker容器独立运行GraspNet推理服务
   - 输入：点云数据（PointCloud2）
   - 输出：候选抓取姿态列表（Top-K）
   - 通过ROS2 Service通信

4. **抓取姿态验证**
   - GraspNet输出候选姿态 → MoveIt2验证可达性
   - 过滤不可达姿态 → 选择最优可行抓取
   - 执行抓取：MoveIt2规划 → 夹爪闭合 → 抬起

**预期问题与对策**：

| 问题 | 对策 |
|------|------|
| Gazebo深度相机噪声大 | 使用`libgazebo_ros_openni_kinect.so`插件，调低噪声参数 |
| GraspNet推理慢 | GPU加速；缓存常见物品的抓取姿态 |
| 仿真物体纹理单一 | 使用多样化物体模型 |
| 夹爪抓取不稳定 | 夹爪闭合后逻辑绑定物体（与吸盘方案一致） |

---

### 阶段5：快递分拣装箱实现

**目标**：Qwen-VL读取清单 + GraspNet抓取 + 夹爪装箱完整流程

**技术路线**：

1. **清单解析**
   - 输入自然语言清单文本
   - Qwen-VL提取结构化信息：物品名称、数量、目标箱子
   - 输出：`[{item: "红色包裹", count: 3, bin: "A"}, ...]`

2. **桌面物品识别**
   - Qwen-VL扫描桌面图像
   - 识别各物品类别、位置、颜色
   - 与清单项匹配

3. **多箱子管理**
   - 场景中放置2-3个目标箱子
   - 每个箱子有标识（颜色/标签）
   - Qwen-VL确认物品放入正确箱子

4. **完整流程**
   ```
   解析清单 → 扫描桌面 → 匹配物品 → 循环分拣：
     GraspNet生成抓取姿态 → MoveIt2抓取 → 夹爪闭合
     → MoveIt2移到目标箱 → 夹爪张开 → Qwen-VL确认
   → 清单完成
   ```

**预期问题与对策**：

| 问题 | 对策 |
|------|------|
| 物品识别错误 | 抓取后二次确认；置信度阈值 |
| 多物品遮挡 | 调整相机角度；先抓取上层物品 |
| 箱子空间不足 | Qwen-VL判断箱子是否已满 |
| 流程过长 | 增加并行抓取优化（远期） |

---

## 六、环境配置

### 6.1 ROS2 环境（主机）

```bash
# .bashrc 配置
source /opt/ros/humble/setup.bash
source ~/aubo_ros2_ws/install/setup.bash

# conda 不自动激活（避免与ROS2冲突）
conda config --set auto_activate_base false
```

### 6.2 Qwen-VL 环境（Docker容器）

```bash
# 独立Docker容器运行Qwen，通过HTTP API通信
docker run -d --gpus all -p 11434:11434 ollama/ollama
ollama pull qwen2.5vl:7b

# ROS2节点通过HTTP调用
# http://localhost:11434/api/generate
```

### 6.3 GraspNet 环境（独立Docker容器）

```bash
# GraspNet在独立容器中运行
# 通过ROS2 DDS通信或HTTP API
# 不与ROS2主环境共享Python
```

---

## 七、启动命令参考

### 基础环境启动

```bash
# 终端1：Gazebo
pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f robot_state_publisher
source /opt/ros/humble/setup.bash
source ~/aubo_ros2_ws/install/setup.bash
ros2 launch aubo_gazebo aubo_gazebo.launch.py robot_type:=aubo_i5 launch_rviz:=false

# 终端2：MoveIt2
source /opt/ros/humble/setup.bash
source ~/aubo_ros2_ws/install/setup.bash
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 use_sim_time:=true

# 终端3：码垛任务节点（阶段3后）
source /opt/ros/humble/setup.bash
source ~/aubo_ros2_ws/install/setup.bash
ros2 launch aubo_palletizing palletizing.launch.py
```

### 注意事项

1. **必须先杀掉旧Gazebo进程**再启动新的
2. **必须source正确的workspace**（`aubo_ros2_ws`，不是`ros2_ws`）
3. **不能在conda base环境下运行**，否则Gazebo找不到mesh文件
4. **修改代码后需要重新编译**：`colcon build --packages-select <包名>`

---

## 八、总体可行性评价

### 码垛任务：⭐⭐⭐⭐ 高度可行

- MoveIt2码垛基础已在阶段1验证
- 逻辑绑定方案规避了Gazebo物理仿真难点
- Qwen-VL异常检测是增量功能，不影响核心流程
- 即使Qwen-VL暂时不可用，仍可回退到固定位置码垛
- **建议优先完成**

### 分拣装箱任务：⭐⭐⭐ 中等可行

- 夹爪建模相对简单
- GraspNet在仿真中适配需要额外工作
- 多模型串联增加系统复杂度
- 深度相机仿真精度有限
- **建议码垛任务稳定后再推进**

### 推荐推进顺序

```
阶段1 ✅ → 阶段2（Qwen-VL集成）→ 阶段3（智能码垛）→ 阶段4（夹爪+GraspNet）→ 阶段5（分拣装箱）
                                    ↑ 优先完成                    ↑ 可并行开发
```
