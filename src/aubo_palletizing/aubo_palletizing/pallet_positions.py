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
