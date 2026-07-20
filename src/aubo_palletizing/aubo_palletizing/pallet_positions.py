"""
码垛位置定义模块
定义4个物料块的初始位姿和码放目标位姿

场景布局：机械臂base在地面(z=0)
  物料块尺寸：0.06 x 0.06 x 0.06 m
  Pick区域：4个物料块并排放在前方偏右
  Place区域：2x2码放在前方偏左
"""
from dataclasses import dataclass
from geometry_msgs.msg import Pose


@dataclass
class Pose3D:
    """笛卡尔位姿"""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    def to_pose(self):
        """转换为geometry_msgs/Pose"""
        pose = Pose()
        pose.position.x = self.x
        pose.position.y = self.y
        pose.position.z = self.z
        pose.orientation.x = self.qx
        pose.orientation.y = self.qy
        pose.orientation.z = self.qz
        pose.orientation.w = self.qw
        return pose


# 物料块尺寸
BOX_SIZE = 0.06  # 6cm立方体
BOX_HALF = BOX_SIZE / 2  # 3cm

# 物料块顶部z坐标（放在地面上，中心z=0.03，顶部z=0.06）
BOX_TOP_Z = BOX_SIZE  # 0.06

# 末端执行器朝向（吸盘/suction_tip_link朝下）
# 吸盘沿ee_link z轴延伸，要使吸盘朝下，ee_link z轴需指向base -z方向
# 四元数(1, 0, 0, 0) = RPY(180°, 0°, 0°)，使z轴从[0,0,1]翻转到[0,0,-1]
EE_ORIENTATION_DOWN = (1.0, 0.0, 0.0, 0.0)

# MoveIt IK目标link = suction_tip_link（统一TCP）
# SRDF中manipulator chain: base_link -> suction_tip_link
IK_TARGET_LINK = 'suction_tip_link'

# 末端执行器link名称（用于Planning Scene attach）
EE_LINK = 'suction_tip_link'

# suction_tip_link原点 = 真实吸盘接触面，无需偏移
EE_TO_TIP_OFFSET = 0.0

# ===== 物料块初始位姿（写死，作为视觉 fallback）=====
# 格式: [x, y, z, qx, qy, qz, qw]
# 注意：box 命名从 box_0 开始，与 ArUco marker ID 对应
BLOCK_INITIAL_POSES = {
    'box_0': [0.35, -0.20, BOX_HALF, 0, 0, 0, 1],
    'box_1': [0.35, -0.10, BOX_HALF, 0, 0, 0, 1],
    'box_2': [0.45, -0.20, BOX_HALF, 0, 0, 0, 1],
    'box_3': [0.45, -0.10, BOX_HALF, 0, 0, 0, 1],
}

BLOCK_NAMES = ['box_0', 'box_1', 'box_2', 'box_3']

# ===== 码放目标位姿（2x2排列）=====
# 间距 = 箱子尺寸 = 0.06m（紧密排列，空间利用率优先）
PLACE_POSITIONS = {
    'box_0': [0.35, 0.15, BOX_HALF, 0, 0, 0, 1],
    'box_1': [0.35, 0.21, BOX_HALF, 0, 0, 0, 1],
    'box_2': [0.41, 0.15, BOX_HALF, 0, 0, 0, 1],
    'box_3': [0.41, 0.21, BOX_HALF, 0, 0, 0, 1],
}

# ===== 各阶段高度 =====
# 所有高度直接代表 suction_tip_link 的目标 z 坐标
# suction_tip_link 原点 = 真实吸盘接触面
# pre-grasp: 物料块顶部上方8cm
PRE_GRASP_Z = BOX_TOP_Z + 0.08  # 0.14
# grasp: 吸盘在物料块上方5mm处attach（避免贴合太近导致box抽搐）
GRASP_Z = BOX_TOP_Z + 0.005  # 0.065
# lift: 物料块顶部上方12cm
LIFT_Z = BOX_TOP_Z + 0.12  # 0.18
# pre-place: 目标位置上方8cm
PRE_PLACE_Z = BOX_TOP_Z + 0.08  # 0.14
# place: 吸盘在目标位置上方5mm处detach（与GRASP一致）
PLACE_Z = BOX_TOP_Z + 0.005  # 0.065

# Home位置（关节空间）- 全0度，Gazebo spawn默认位置
HOME_JOINTS = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]


# ====================================================================
# 阶段三：VLM 多 SKU 码垛参数
# ====================================================================

# 统一物料块高度（所有 SKU 高度一致）
BOX_HEIGHT = 0.06

# SKU 目录：6 种变长宽组合（大跨度，高度统一 0.06m）
# 面积跨度 0.0036 → 0.01 m²，用于测试 VLM 码放优化能力
SKU_CATALOG = {
    'sku_0': {'length': 0.06, 'width': 0.06, 'height': BOX_HEIGHT},
    'sku_1': {'length': 0.10, 'width': 0.06, 'height': BOX_HEIGHT},
    'sku_2': {'length': 0.12, 'width': 0.06, 'height': BOX_HEIGHT},
    'sku_3': {'length': 0.08, 'width': 0.08, 'height': BOX_HEIGHT},
    'sku_4': {'length': 0.10, 'width': 0.10, 'height': BOX_HEIGHT},
    'sku_5': {'length': 0.12, 'width': 0.08, 'height': BOX_HEIGHT},
}

# 6 个物料块名称（阶段三）
BLOCK_NAMES_VLM = ['box_0', 'box_1', 'box_2', 'box_3', 'box_4', 'box_5']

# box 与 SKU 的固定映射（spawn 时按此分配尺寸）
BOX_TO_SKU = {
    'box_0': 'sku_0',
    'box_1': 'sku_1',
    'box_2': 'sku_2',
    'box_3': 'sku_3',
    'box_4': 'sku_4',
    'box_5': 'sku_5',
}

# 码放区域（world 坐标系）
# 中心 (0.45, 0.21)，尺寸 0.28×0.30m
# 选择 x=0.45 保证四角 (x∈[0.31,0.59], y∈[0.06,0.36]) 全部在 Aubo i5
# 舒适可达空间内（最远点 (0.59,0.36) 距 base 0.69m < 工作半径 0.88m）。
# 尺寸 0.28×0.30 = 0.084 m²，6 个 SKU 总面积 0.0428 m²，利用率 ~51%；
# 之所以比 0.24×0.24 大，是因为 shelf-packing fallback 受行高约束，
# 6 个 SKU 最小行高和 = 0.10+0.08+0.06 = 0.24m（已无间隙），
# 需区域 y≥0.24m + 安全裕度，故取 0.30m。
PLACE_AREA = {
    'center': (0.45, 0.21),
    'size': (0.28, 0.30),
    'z': BOX_HALF,  # 码放高度（box 中心 z=0.03m，单层）
}

# Spawn 区域（world 坐标系，6 个大 box 需更大区域）
SPAWN_X_RANGE = (0.20, 0.60)
SPAWN_Y_RANGE = (-0.38, -0.02)
SPAWN_MIN_DISTANCE = 0.15  # box 中心最小间距（最大 box 0.12m + 间隙）

# 尺寸估计容差（米）：与 SKU_CATALOG 匹配时允许的误差
SIZE_MATCH_TOLERANCE = 0.015  # 15mm（Gazebo 仿真高度图分辨率 2mm，留余量）


# ====================================================================
# 阶段三 Step 5：多 SKU 执行层数据
# ====================================================================

# 6 个 box 的初始位姿 fallback（视觉失败时使用）
# 布局：3 列 × 2 行，x 间距 0.10m，y 间距 0.10m
# 注意：multi_sku 模式下 spawn_boxes_node 会随机放置，这里仅作 fallback
BLOCK_INITIAL_POSES_VLM = {
    'box_0': [0.35, -0.30, BOX_HALF, 0, 0, 0, 1],
    'box_1': [0.35, -0.18, BOX_HALF, 0, 0, 0, 1],
    'box_2': [0.45, -0.30, BOX_HALF, 0, 0, 0, 1],
    'box_3': [0.45, -0.18, BOX_HALF, 0, 0, 0, 1],
    'box_4': [0.55, -0.30, BOX_HALF, 0, 0, 0, 1],
    'box_5': [0.55, -0.18, BOX_HALF, 0, 0, 0, 1],
}


def get_box_dimensions(block_name: str) -> list:
    """获取物料块尺寸 [length, width, height]（米）

    Args:
        block_name: 物料块名（如 'box_0'）

    Returns:
        [length, width, height] 列表，未知 block 返回默认 0.06³
    """
    if block_name in BOX_TO_SKU:
        sku = SKU_CATALOG[BOX_TO_SKU[block_name]]
        return [sku['length'], sku['width'], sku['height']]
    # 阶段二单 SKU fallback
    return [BOX_SIZE, BOX_SIZE, BOX_SIZE]
