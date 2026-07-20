# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build & Development

```bash
# Build all packages (with symlink install for Python development)
cd /home/cyw/aubo_ros2_ws
colcon build --symlink-install
source install/setup.bash

# Build only specific packages
colcon build --packages-select aubo_palletizing --symlink-install
colcon build --packages-select aubo_gazebo aubo_description aubo_moveit_config --symlink-install

# Install dependencies
rosdep update && rosdep install --from-paths src --ignore-src -r -y
```

## Running the System

There are two deployment modes:

### Phase 2 — Fixed 4-box palletizing (no vision)
```bash
# Terminal 1: Gazebo + robot
ros2 launch aubo_gazebo palletizing.launch.py
# Terminal 2: MoveIt2
ros2 launch aubo_moveit_config aubo_moveit.launch.py
# Terminal 3: Task + suction
ros2 launch aubo_palletizing palletizing.launch.py
```

### Phase 3 — Vision + VLM multi-SKU palletizing (6 variable-size boxes)
```bash
# Single launch file starts everything with timed delays:
ros2 launch aubo_palletizing vision_palletizing.launch.py
# With options:
ros2 launch aubo_palletizing vision_palletizing.launch.py \
  num_boxes:=6 multi_sku:=true vlm_use:=true \
  vlm_model:=glm-4.6v-flash vlm_api_key:=YOUR_KEY
```

## Architecture

### Workspace layout
```
src/
├── aubo_ros2_driver/          # Upstream robot driver (vendored)
│   ├── aubo_description/      # URDF/XACRO — robot + suction_cup models
│   ├── aubo_gazebo/           # Gazebo worlds + launch files
│   ├── aubo_moveit_config/    # MoveIt2 config (SRDF, OMPL, kinematics, controllers)
│   ├── aubo_ros2_driver/      # Real-robot ROS2 control driver
│   ├── aubo_msgs/             # Custom service definitions
│   └── ros_joints_plan/       # Joint trajectory demo
├── aubo_palletizing/          # Application layer — the code you develop here
│   ├── aubo_palletizing/      # Python package
│   ├── config/                # YAML parameters
│   └── launch/                # Launch files
├── IFRA_LinkAttacher/         # Gazebo plugin for fixed-joint object attachment
└── plan/                      # Design docs and research notes (not compiled)
```

### Node graph (Phase 3 full pipeline)
```
spawn_boxes_node ──(Gazebo SpawnEntity)──► Gazebo boxes
        │
        └──(PoseArray)──► vision_node ──(Image)──► vlm_planner_node
                              │                          │
                    /palletizing/             /palletizing/pallet_plan
                    detected_blocks           (String/JSON)
                              │                          │
                              └──────────┬───────────────┘
                                         ▼
                              palletizing_task_node
                                   │          │
                          /suction/attach    MoveIt2 / Gazebo
                          /suction/detach    services
                                   │
                          suction_controller_node
                                   │
                    IFRA_LinkAttacher (fixed joint)
```

### Key nodes and their responsibilities

- **`palletizing_task_node.py`** — Central state machine orchestrating pick-and-place. States: `GO_HOME → PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT`. In multi-SKU mode, also has `ASK_VLM` state for closed-loop VLM planning. Communicates with MoveIt2 via Action (`/move_action`, `/execute_trajectory`) and Service (`/compute_cartesian_path`, `/apply_planning_scene`) interfaces.

- **`suction_controller_node.py`** — Uses **IFRA_LinkAttacher** (Gazebo plugin) to create/destroy fixed joints between `wrist3_Link` and box links. This replaces the old 50Hz SetEntityState approach — the physics engine handles following natively, eliminating oscillation. Service interfaces: `/suction/attach` and `/suction/detach` (both `std_srvs/Trigger`).

- **`vision_node.py`** — RGB-D heightmap-based detection. Subscribes to `pick_rgbd_camera` (depth + camera_info), back-projects to world-frame point cloud, crops to Pick ROI, projects to 2mm-resolution heightmap, segments connected components to find boxes. Outputs `PoseArray` on `/palletizing/detected_blocks`. In multi-SKU mode, also estimates box dimensions via `size_estimator.py` and publishes scene info JSON.

- **`vlm_planner_node.py`** — Subscribes to SoM marked image and scene info, calls VLM API (GLM-4.6V by default) to generate a palletizing plan (which box goes where, with what rotation). Validates the plan with `plan_validator.py`; falls back to a geometric shelf-packing algorithm if VLM fails or is disabled.

- **`spawn_boxes_node.py`** — Randomly spawns boxes in the Pick area via Gazebo `SpawnEntity`, avoiding overlaps. Supports both 4 uniform boxes and 6 variable-SKU boxes.

### Critical architectural details

- **TCP link** is `suction_tip_link` (not `ee_link`). The SRDF's manipulator chain is `base_link → suction_tip_link`. All IK targets, Cartesian paths, and Planning Scene attached objects use `suction_tip_link` as the reference frame. `EE_TO_TIP_OFFSET = 0.0` — no manual z offset needed.

- **Suction attachment** uses IFRA_LinkAttacher's fixed joint, not the old 50Hz SetEntityState polling. The `robot_link_name` parameter defaults to `wrist3_Link` (must be a Gazebo-physics-active link; `suction_cup_link` and `suction_tip_link` are fixed joints and are merged into the parent by the physics engine).

- **Cartesian paths** are used for GRASP, LIFT, PRE_PLACE, PLACE, RETREAT. These states are in `NO_OMPL_FALLBACK_STATES` — if the Cartesian path fraction is insufficient, the task fails rather than falling back to OMPL (which could cause end-effector flip or collision with carried objects). PRE_GRASP and GO_HOME use OMPL (RRTConnect for PRE_GRASP, default RRTstar for GO_HOME).

- **GRASP/PLACE heights** are `BOX_TOP_Z + 0.005` (5mm above box top), NOT exactly at the box top surface. This prevents the suction cup from pressing too close and causing box oscillation in Gazebo.

- **Multi-SKU mode** (`multi_sku=True`) enables 6 variable-size boxes with SKU_CATALOG defined in `pallet_positions.py`. The VLM planner runs once to produce a full plan, then the task node follows it sequentially. There's also a closed-loop `ASK_VLM` mode where VLM is queried per-box.

- **VLM API**: Uses OpenAI-compatible API against Zhipu GLM-4.6V. API key priority: launch argument `vlm_api_key` > env `OPENAI_API_KEY` > hardcoded `DEFAULT_API_KEY` in `vlm_client.py`.

### Launch file timing

`vision_palletizing.launch.py` uses `TimerAction` with staggered delays because components have dependencies:
- Gazebo starts immediately
- MoveIt2 at +25s (needs Gazebo running)
- Spawn + suction at +35s
- Vision at +30s, VLM planner at +35s
- Palletizing task at +45s (needs all upstream services ready)
