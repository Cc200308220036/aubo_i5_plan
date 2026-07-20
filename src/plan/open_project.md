# 开源 VLA/VLM 机械臂码垛相关项目与论文汇总

> **文档目的**：整理当前（截至 2025 年中）GitHub 上与 VLA/VLM 机械臂操作（特别是码垛/抓取/放置）相关的优质开源项目、推荐阅读项目、以及发表了高质量论文的工作。为本项目（Aubo i5 + VLM 多 SKU 码垛）提供技术参考和后续演进方向。
>
> **关联文档**：[VLM_test.md](VLM_test.md)（当前项目调试与方案）、[VLM_AUBO.md](VLM_AUBO.md)（总体方案设计）

---

## 目录

1. [VLA/VLM 基础模型（Foundation Models）](#一vlavlm-基础模型)
2. [VLM 驱动的机械臂操作项目](#二vlm-驱动的机械臂操作项目)
3. [码垛/装箱专项项目](#三码垛装箱专项项目)
4. [仿真与评测平台](#四仿真与评测平台)
5. [高质量论文推荐阅读](#五高质量论文推荐阅读)
6. [综述论文](#六综述论文)
7. [与当前 Aubo 码垛项目的关联分析](#七与当前-aubo-码垛项目的关联分析)

---

## 一、VLA/VLM 基础模型

> 这些是通用机器人基础模型，可以作为码垛任务的 backbone 进行微调。

### 1.1 OpenVLA — 开源 VLA SOTA ⭐⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "OpenVLA: An Open-Source Vision-Language-Action Model" (CoRL 2024) |
| **GitHub** | https://github.com/openvla/openvla |
| **模型权重** | https://huggingface.co/openvla/openvla-7b |
| **参数量** | 7B（Llama 2 + Prismatic VLM + DINOv2 + SigLIP） |
| **训练数据** | 970K 真实机器人轨迹（Open X-Embodiment） |
| **核心结果** | 比 RT-2-X (55B) 高 16.5% 成功率，参数量仅 1/7 |
| **微调** | 支持 LoRA，消费级 GPU 可微调；微调后比 Diffusion Policy 高 20.4% |
| **许可证** | MIT |
| **对本项目的价值** | 可作为码垛任务的基础模型，微调后直接输出 Action，替代当前 VLM→坐标→规划的多步管线 |

### 1.2 Octo — 开源通用机器人策略 ⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "Octo: An Open-Source Generalist Robot Policy" (arXiv 2405.12213, 2024) |
| **GitHub** | https://github.com/octo-models/octo |
| **参数量** | Octo-Small (27M) / Octo-Base (93M) |
| **架构** | Transformer-based Diffusion Policy + ViT |
| **训练数据** | 800K 轨迹（Open X-Embodiment 25 数据集） |
| **核心结果** | Zero-shot 比 RT-1-X 高 29%，93M 参数追平 RT-2-X (55B) |
| **许可证** | 开源（checkpoint + 训练代码） |
| **对本项目的价值** | 轻量级，适合边缘部署；Diffusion Action Head 天然适合连续坐标输出 |

### 1.3 π0 (pi-zero) — Physical Intelligence ⭐⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "π0: A Vision-Language-Action Flow Model for General Robot Control" (RSS 2025) |
| **GitHub** | https://github.com/Physical-Intelligence/openpi |
| **参数量** | ~3.3B（PaliGemma 3B VLM + 300M Action Expert） |
| **架构** | Flow Matching（扩散模型）动作生成，50Hz |
| **训练数据** | 10,000+ 小时机器人演示，7 种机器人平台，68 个任务 |
| **版本演进** | π0 → π0-FAST (5x 训练加速) → π0.5 (开放世界泛化, CoRL 2025) → π0.6 (Gemma3-4B) |
| **硬件需求** | 推理 ~8GB GPU，LoRA 微调 ~22.5GB |
| **许可证** | Apache 2.0（Gemma 条款） |
| **对本项目的价值** | 最强的开源 VLA 之一，Flow Matching 动作生成精度高，适合精细放置 |

### 1.4 NVIDIA GR00T — 通用人形机器人基础模型 ⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | GR00T N1/N1.5/N1.6 系列 (2025) |
| **GitHub** | https://github.com/NVIDIA/Isaac-GR00T |
| **参数量** | 2B-3B 系列 |
| **架构** | 双系统：System 2 (VLM 推理) + System 1 (DiT 流匹配动作生成) |
| **速度** | 120Hz 动作输出 |
| **训练数据** | 真实遥操作 + DexMimicGen 合成数据 + 互联网视频（数据金字塔） |
| **许可证** | Apache 2.0 |
| **对本项目的价值** | 双系统架构与本项目"VLM 语义 + 精准引擎"思路一致；Isaac Sim 集成好 |

### 1.5 RT-2 / RT-1-X — Google DeepMind（闭源但有参考实现）⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **RT-1 论文** | "Robotics Transformer for Real-World Control at Scale" (2022) |
| **RT-2 论文** | "Vision-Language-Action Models: Transfer Web Knowledge to Robotic Control" (2023) |
| **RT-X 论文** | "Open X-Embodiment: Robotic Learning Datasets and RT-X Models" (ICRA 2024 Best Paper) |
| **官方代码** | https://github.com/google-research/robotics_transformer（RT-1，TensorFlow） |
| **社区 PyTorch** | https://github.com/kyegomez/rt-x |
| **核心思想** | VLA 范式开创者：将 VLM 微调为输出 Action Token |
| **对本项目的价值** | VLA 范式定义者，RT-2 思想被当前所有开源 VLA 继承 |

---

## 二、VLM 驱动的机械臂操作项目

> 这些项目直接使用 VLM/LLM 做机器人操作决策，与本项目架构最接近。

### 2.1 OWG — 开放世界抓取（本项目直接参考）⭐⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "Towards Open-World Grasping with Large Vision-Language Models" (CoRL 2024) |
| **GitHub** | https://github.com/gtziafas/OWG |
| **项目页** | https://gtziafas.github.io/OWG_project/ |
| **核心架构** | 三阶段零样本流水线：<br>Stage 1: SoM 标注 + VLM 语义分割 → 目标物体 ID<br>Stage 2: VLM 抓取规划（是否先移除障碍物）<br>Stage 3: VLM 接触推理 → 抓取姿态排序 |
| **核心结果** | 80.8% 平均语义定位准确率，显著优于 SoM+GPT-4V 基线 |
| **优势** | SoM 视觉提示、三级 JSON 解析 fallback、YAML 配置驱动、thinking 模型兼容 |
| **本项目的借鉴** | 已移植 SoM 标注、JSON 通信、VLM 客户端；三阶段流水线思路可继续参考 |

### 2.2 VoxPoser — LLM 生成 3D 价值地图 ⭐⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "VoxPoser: Composable 3D Value Maps for Robotic Manipulation with Language Models" (CoRL 2023) |
| **GitHub** | https://github.com/huangwl18/VoxPoser（现为 ReKep 作者维护） |
| **核心架构** | LLM 写 Python 代码 → 在 3D 体素空间生成价值地图 → 运动规划器用价值地图做轨迹优化 |
| **核心优势** | 零样本（无需训练数据）；LLM 只写代码不输出坐标；天然闭环（重规划只需重跑 LLM） |
| **对本项目的价值** | **"LLM 写代码 + 传统规划器执行"** 模式——本项目可借鉴为：VLM 写放置约束代码 → 优化求解器在约束下搜索最优位置 |

### 2.3 ReKep — 关系关键点约束 ⭐⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "ReKep: Spatio-Temporal Reasoning of Relational Keypoint Constraints for Robotic Manipulation" (2024) |
| **GitHub** | https://github.com/huangwl18/ReKep（⭐961） |
| **项目页** | https://rekep-robot.github.io |
| **核心架构** | GPT-4o 生成关键点约束（Python 函数）→ 层次化优化器求解子目标和路径 |
| **核心优势** | 约束用 Python 函数表达（可解释/可调试）；闭环（10-20Hz 重规划）；支持双臂 |
| **作者** | Wenlong Huang（VoxPoser 同一作者），Stanford 李飞飞组 |
| **对本项目的价值** | **约束即代码**——VLM 不输出坐标而是输出几何约束函数，由优化器解算精确位置 |

### 2.4 Code-as-Policies (CaP) — LLM 写机器人策略代码 ⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "Code as Policies: Language Model Programs for Embodied Control" (ICRA 2023) |
| **GitHub** | https://code-as-policies.github.io |
| **核心架构** | LLM 生成 Python 代码（含 while/if 控制流 + 感知 API 调用）直接控制机器人 |
| **核心优势** | 层次化代码生成（递归定义未定义函数）；使用 NumPy/Shapely 做空间推理 |
| **作者** | Google Robotics（Jacky Liang, Andy Zeng 等） |
| **对本项目的价值** | VLM 生成"放置策略代码"而非"放置坐标"——如 `place_box_next_to(box_1, side="right", gap=0.002)` |

### 2.5 SayCan — LLM + 可供性 grounding ⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "Do As I Can, Not As I Say: Grounding Language in Robotic Affordances" (2022) |
| **项目页** | https://say-can.github.io |
| **改进版** | PaLM-SayCan: 规划成功率 84%，执行成功率 74% |
| **核心架构** | LLM 建议技能 × 可供性函数评估可行性 → 选择最优技能 |
| **社区开源** | https://github.com/carpit680/say-can-open（替换为开源 LLM） |
| **对本项目的价值** | "说什么"×"能做什么"双重评估——VLM 建议放置策略 × 几何可行性评估 |

### 2.6 ThinkGrasp — 杂乱场景策略抓取 ⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "ThinkGrasp: A Vision-Language System for Strategic Part Grasping in Clutter" (CoRL 2024) |
| **GitHub** | https://github.com/H-Freax/ThinkGrasp |
| **核心架构** | VLM 理解杂乱场景 → 识别目标物体及其遮挡关系 → 规划抓取顺序和方式 |
| **对本项目的价值** | 类似本项目的"逐块决策"——VLM 理解当前场景状态后选择最优下一步 |

### 2.7 KALM — 关键点抽象模仿学习（CoRL 2024 LangRob Best Paper）⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "KALM: Keypoint Abstraction using Large Models for Object-Relative Imitation Learning" (ICRA 2025) |
| **GitHub** | https://github.com/FANG-Xiaolin/KALM |
| **项目页** | https://kalm-il.github.io |
| **核心架构** | VLM 生成关键点提议 → 验证 → 关键点条件策略 |
| **核心优势** | 仅需 10 个演示即可泛化到新物体/新视角 |
| **作者** | MIT CSAIL |
| **对本项目的价值** | 关键点作为 VLM 和策略之间的中间表示——VLM 只需标注"放在这里"的关键点 |

### 2.8 Maestro — VLM 编排机器人工具模块 ⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "Maestro: Orchestrating Robotics Modules with Vision-Language Models for Zero-Shot Generalist Robots" (2024) |
| **项目页** | https://maestro-robot.github.io |
| **核心架构** | VLM 作为"编码代理"，组合同用的机器人工具模块（感知/规划/控制）生成程序化策略 |
| **对本项目的价值** | VLM 不直接控制，而是编排已有的可靠模块——与本项目"VLM→策略路由器→精准引擎"思路一致 |

---

## 三、码垛/装箱专项项目

> 直接面向 bin packing / palletizing 的开源项目。

### 3.1 GOPT — 基于 Transformer 的在线 3D 装箱 ⭐⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "GOPT: Generalizable Online 3D Bin Packing via Transformer-based Deep Reinforcement Learning" (IEEE RA-L 2024) |
| **GitHub** | https://github.com/Xiong5Heng/GOPT |
| **核心架构** | Placement Generator（候选位置生成） + Packing Transformer（项目-容器特征融合） + DRL 策略 |
| **核心优势** | 对新尺寸容器泛化（不像之前方法绑定固定容器尺寸）；真实机械臂部署验证 |
| **技术栈** | PyTorch 2.1.0, CUDA 12.1, Python 3.9 |
| **对本项目的价值** | **直接相关！** Placement Generator + Transformer 架构可借鉴；真实机械臂部署经验 |

### 3.2 DeepPack3D — 在线 3D 装箱 Python 包 ⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "DeepPack3D: A Python package for online 3D bin packing optimization" (Software Impacts, Elsevier, 2025) |
| **GitHub** | https://github.com/SoftwareImpacts/SIMPAC-2024-311 |
| **核心架构** | DQN + 四种构造启发式（Bottom Left, Best Area Fit, Best Short Side Fit, Best Long Side Fit） |
| **核心优势** | 开箱即用 Python 包；预训练模型；可视化；MIT 许可证 |
| **技术栈** | TensorFlow 2.10.0 |
| **对本项目的价值** | 可直接作为本项目的"精准放置引擎"候选——替换当前的 shelf-packing fallback |

### 3.3 easy_manipulation_deployment — ROS2 工业 Pick & Place ⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **GitHub** | https://github.com/ros-industrial/easy_manipulation_deployment |
| **描述** | ROS-Industrial 的模块化端到端 Pick & Place 流水线 |
| **功能** | 可配置抓取规划器（平行夹爪+吸盘阵列）、抓取执行、工作单元构建器 |
| **ROS2 Distro** | Foxy |
| **对本项目的价值** | ROS2 工业级参考实现；抓取规划器可复用；工作单元标定工具 |

### 3.4 SemReBot2 — 语义托盘 Pick & Place（含 LLM）⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **来源** | NTNU 硕士论文（2024.6），含源码 |
| **描述** | ROS2 + PlanSys2 + Nav2 + LLM 语义推理 + Gazebo 仿真 |
| **场景** | 仓库 AGV 叉车托盘搬运 |
| **对本项目的价值** | ROS2 + LLM + Gazebo 全链路参考，与本项目技术栈最接近的学术工作 |

### 3.5 warehouse-detection — 托盘检测 ⭐⭐

| 项目 | 详情 |
|------|------|
| **GitHub** | https://github.com/samuelwang23/warehouse-detection |
| **描述** | FasterRCNN + DeepLabv3 托盘检测 + ROS2 推理节点 |
| **对本项目的价值** | 码放区域视觉检测参考；ROS2 视觉推理节点实现参考 |

---

## 四、仿真与评测平台

### 4.1 ManiSkill 3 — GPU 并行机器人仿真 ⭐⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "ManiSkill3: GPU Parallelized Robotics Simulation and Rendering for Generalizable Embodied AI" (RSS 2025) |
| **GitHub** | https://github.com/haosulab/ManiSkill |
| **核心特性** | 单 RTX 4090 30,000+ FPS RGBD+分割数据采集；异构仿真（每个并行环境不同场景） |
| **支持机器人** | 人形、移动操作、单臂、灵巧手 |
| **内置基线** | PPO/SAC/TD-MPC2 (RL) + BC/Diffusion Policy (IL) + Octo/RDT-1B/RT-x (VLA) |
| **文档** | https://maniskill.readthedocs.io/ |
| **对本项目的价值** | 可用于大规模码垛策略训练和评测 |

### 4.2 SimplerEnv — Real-to-Sim 策略评测 ⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "SimplerEnv: Evaluating Real-World Robot Manipulation Policies in Simulation" (CoRL 2024) |
| **GitHub** | https://github.com/simpler-env/SimplerEnv |
| **核心功能** | 在仿真中复现 RT-1/RT-1-X/Octo 等策略的真实性能 |
| **对本项目的价值** | 策略评测方法论——先在仿真中验证码垛策略再上真机 |

### 4.3 VLABench — VLA 大规模评测基准 ⭐⭐⭐⭐

| 项目 | 详情 |
|------|------|
| **论文** | "VLABench: A Large-Scale Benchmark for Language-Conditioned Robotics Manipulation" (ICCV 2025) |
| **GitHub** | https://github.com/OpenMOSS/VLABench |
| **核心特性** | 6 个评测赛道（分布内、跨类别、常识、语义指令、跨任务、未见纹理） |
| **支持模型** | OpenVLA, pi0 等主流 VLA |
| **对本项目的价值** | 标准化评测——码垛任务可抽象为其中某赛道进行对比 |

---

## 五、高质量论文推荐阅读

> 以下论文按"对本项目的参考价值"排序推荐。

### 5.1 必读（与当前架构直接相关）

| 序号 | 论文 | 发表 | 核心贡献 | 对本项目的启示 |
|------|------|------|---------|--------------|
| 1 | **OWG: Towards Open-World Grasping with Large Vision-Language Models** | CoRL 2024 | SoM 标注 + 三阶段 VLM 规划 + JSON 通信 | 本项目直接参考，已验证可用 |
| 2 | **VoxPoser: Composable 3D Value Maps for Robotic Manipulation with Language Models** | CoRL 2023 | LLM 写代码生成 3D 价值地图 → 传统规划器执行 | "VLM 写约束代码 + 优化器解算"模式 |
| 3 | **ReKep: Spatio-Temporal Reasoning of Relational Keypoint Constraints** | 2024 | VLM 生成关键点约束函数 → 优化器求解精确动作 | 约束即代码——VLM 不输出坐标 |
| 4 | **GOPT: Generalizable Online 3D Bin Packing via Transformer-based DRL** | RA-L 2024 | Placement Generator + Packing Transformer | 直接可用的 3D 装箱方案 |
| 5 | **Code-as-Policies: Language Model Programs for Embodied Control** | ICRA 2023 | LLM 生成 Python 控制代码（含循环/条件/感知） | VLM 生成放置逻辑代码 |

### 5.2 推荐（VLA 基础模型方向）

| 序号 | 论文 | 发表 | 核心贡献 |
|------|------|------|---------|
| 6 | **OpenVLA: An Open-Source Vision-Language-Action Model** | CoRL 2024 | 开源 7B VLA，超越 RT-2-X，支持 LoRA 微调 |
| 7 | **Octo: An Open-Source Generalist Robot Policy** | 2024 | 93M Transformer Diffusion Policy，Zero-shot 强 |
| 8 | **π0: A Vision-Language-Action Flow Model for General Robot Control** | RSS 2025 | Flow Matching 动作生成，10K+ 小时训练 |
| 9 | **RT-2: Vision-Language-Action Models** | 2023 | VLA 范式开创，Web 知识迁移至机器人控制 |
| 10 | **Open X-Embodiment & RT-X** | ICRA 2024 Best Paper | 跨具身数据集 + 跨具身模型 |
| 11 | **GR00T N1: An Open Foundation Model for Generalist Robots** | 2025 | 双系统 VLA：VLM 推理 + DiT 动作 |

### 5.3 参考（LLM 规划与闭环方向）

| 序号 | 论文 | 发表 | 核心贡献 |
|------|------|------|---------|
| 12 | **SayCan / PaLM-SayCan** | 2022 | LLM 技能建议 × 可供性函数评估 |
| 13 | **AutoRT** | 2024 | VLM+LLM 大规模自主数据采集（77K 集） |
| 14 | **RT-Trajectory** | 2024 | 2D 轨迹条件策略——泛化能力翻倍 |
| 15 | **ThinkGrasp** | CoRL 2024 | VLM 杂乱场景策略抓取 |
| 16 | **KALM** | ICRA 2025 | VLM 关键点抽象，10 个演示泛化 |
| 17 | **Maestro** | 2024 | VLM 编排机器人工具模块，零样本泛化 |

### 5.4 关注（评测与基准方向）

| 序号 | 论文 | 发表 | 核心贡献 |
|------|------|------|---------|
| 18 | **ManipBench** | CoRL 2025 | 33 个 VLM 的低层操作推理评测 |
| 19 | **Butter-Bench** | 2025 | LLM 控制机器人实用智能评测（最佳 40% vs 人类 95%） |
| 20 | **ManiSkill3** | RSS 2025 | GPU 并行仿真 + VLA 基线 |

---

## 六、综述论文

> 2025 年 VLA 领域出现 4 篇高质量综述，覆盖不同视角。

| 序号 | 论文 | arXiv | 日期 | 特色 |
|------|------|-------|------|------|
| 1 | **Vision Language Action Models in Robotic Manipulation: A Systematic Review** | 2507.10672 | 2025.07 | 102 个 VLA 模型、26 个数据集、12 个仿真平台，最全面 |
| 2 | **Large VLM-based VLA for Robotic Manipulation: A Survey** | 2508.13073 | 2025.08 | 单体/双系统/层次化三种范式分类 + [项目页](https://github.com/JiuTian-VL/Large-VLM-based-VLA-for-Robotic-Manipulation) |
| 3 | **Survey of VLA Models for Embodied Manipulation** | 2508.15201 | 2025.08 | 5 维度演化史（结构/数据/预训练/后训练/评测） |
| 4 | **Pure VLA Models: A Comprehensive Survey** | 2509.19012 | 2025.09 | 自回归/扩散/强化/混合/专用 5 类方法，300+ 研究 |

### 6.1 相关 Awesome List

| 列表 | 链接 | 特色 |
|------|------|------|
| **SURVEY_VLA_MODELS** | https://github.com/BrutalCaeser/SURVEY_VLA_MODELS | 首个系统化 VLA 综述列表 |
| **Awesome-VLA-Robotics** | https://github.com/Jiaaqiliu/Awesome-VLA-Robotics | VLA 论文、代码、数据集汇总 |
| **Awesome-Vision-Language-Action** | https://github.com/yyf17/Awesome-Vision-Language-Action | VLA 论文与代码持续更新 |
| **awesome-vision-language-action-model** | https://github.com/DelinQu/awesome-vision-language-action-model | 最新 VLA 进展追踪 |
| **every-embodied (Datawhale)** | https://github.com/datawhalechina/every-embodied | 具身智能中文教程（含 RT 系列/VLA 解读） |

---

## 七、与当前 Aubo 码垛项目的关联分析

### 7.1 本项目当前架构定位

```
当前:  VLM (GLM-4.6V) → JSON 意图/坐标 → 校验 → fallback shelf-packing → 执行
                                      ↑                              ↑
                                  精确度不足                      几何算法单一
```

### 7.2 各参考项目可借鉴的具体方向

| 参考项目 | 可借鉴的具体方向 | 对应本项目的改动点 |
|---------|----------------|------------------|
| **OWG** | SoM 标注视觉提示、三级 JSON fallback 解析、YAML 配置驱动 | 已移植 ✅ |
| **VoxPoser** | "VLM 写约束代码 + 传统规划器执行"模式 | VLM 输出改为 Python 约束函数，由优化器解算（方案 A） |
| **ReKep** | "约束即代码"——VLM 输出关键点关系约束函数 | 取代当前的 region/strategy 文本意图（更精确） |
| **GOPT** | Placement Generator + Packing Transformer 架构 | 可替换当前的 shelf-packing fallback |
| **DeepPack3D** | DQN + 四种启发式混合策略 | 直接作为精准放置引擎候选 |
| **Code-as-Policies** | VLM 生成 Python 策略代码而非 JSON | VLM prompt 改为生成可执行放置代码 |
| **OpenVLA/π0** | 端到端 VLA（图像→动作），跳过 VLM→规划→执行的多步管线 | 中长期方案：微调 VLA 直出码垛动作 |
| **SayCan** | LLM 建议 × 可供性评估的双重决策 | VLM 建议放置方案 × 几何引擎可行性评分 |

### 7.3 推荐技术演进路线

```
阶段 A（短期，1-2 周）: VLM 语义意图 + 网格搜索打分（VLM_test.md 方案 A）
  └─ 参考: VoxPoser/ReKep 的"VLM 写意图 + 传统算法执行"模式

阶段 B（中期，2-4 周）: 引入 GOPT/DeepPack3D 替换简单贪心 fallback
  └─ 参考: GOPT Placement Generator + Transformer 架构

阶段 C（长期，1-3 月）: 微调 OpenVLA/π0 做端到端码垛
  └─ 参考: OpenVLA LoRA 微调 / π0 Action Chunk 直出放置轨迹

持续迭代:
  └─ 参考: AutoRT 机制做大规模自主数据采集
  └─ 参考: VLABench/ManiSkill3 做标准化评测
```

### 7.4 关键洞察

1. **VLA 是终极方向但非银弹**：OpenVLA/π0/GR00T 等端到端 VLA 虽强，但需要大量领域数据微调，且可解释性差。当前项目的分层架构（VLM 语义 + 精准引擎）在可解释性、调试便利性、渐进式改进方面有显著优势。

2. **"约束即代码"是最优中间表示**：ReKep 和 VoxPoser 的成功表明，VLM 最擅长的是生成"约束描述"（函数/代码），而非精确数值。本项目从"VLM → JSON 意图"演进到"VLM → Python 约束函数"是最自然的方向。

3. **3D 装箱算法可直接迁移**：GOPT 和 DeepPack3D 的算法可直接适配到码垛场景（二者本质上都是矩形装箱问题），无需从零研发。

4. **OWG 仍是本项目最直接的技术参考**：其在 SoM 视觉提示、JSON 结构化通信、多阶段 VLM 调用方面的设计已在项目中验证有效，后续演进方向（VLA 微调）也在其 roadmap 中。

---

## 附录：快速链接索引

### GitHub 仓库

| 项目 | 链接 |
|------|------|
| OpenVLA | https://github.com/openvla/openvla |
| Octo | https://github.com/octo-models/octo |
| π0 (openpi) | https://github.com/Physical-Intelligence/openpi |
| NVIDIA GR00T | https://github.com/NVIDIA/Isaac-GR00T |
| OWG | https://github.com/gtziafas/OWG |
| VoxPoser | https://github.com/huangwl18/VoxPoser |
| ReKep | https://github.com/huangwl18/ReKep |
| Code-as-Policies | https://code-as-policies.github.io |
| ThinkGrasp | https://github.com/H-Freax/ThinkGrasp |
| KALM | https://github.com/FANG-Xiaolin/KALM |
| GOPT | https://github.com/Xiong5Heng/GOPT |
| DeepPack3D | https://github.com/SoftwareImpacts/SIMPAC-2024-311 |
| easy_manipulation_deployment | https://github.com/ros-industrial/easy_manipulation_deployment |
| ManiSkill 3 | https://github.com/haosulab/ManiSkill |
| SimplerEnv | https://github.com/simpler-env/SimplerEnv |
| VLABench | https://github.com/OpenMOSS/VLABench |
| SURVEY_VLA_MODELS | https://github.com/BrutalCaeser/SURVEY_VLA_MODELS |
| Large-VLM-based-VLA | https://github.com/JiuTian-VL/Large-VLM-based-VLA-for-Robotic-Manipulation |

### 论文项目页

| 论文 | 项目页 |
|------|--------|
| OWG | https://gtziafas.github.io/OWG_project/ |
| VoxPoser | https://voxposer.github.io |
| ReKep | https://rekep-robot.github.io |
| RT-2 | https://robotics-transformer2.github.io |
| Open X-Embodiment | https://robotics-transformer-x.github.io |
| SayCan | https://say-can.github.io |
| AutoRT | https://auto-rt.github.io |
| KALM | https://kalm-il.github.io |
| Maestro | https://maestro-robot.github.io |

---

**文档版本**：v1.0
**整理日期**：2026-07-02
**适用分支**：master
