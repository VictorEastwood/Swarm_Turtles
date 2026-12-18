import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np
import math

# ==============================
# 你的机器人轨迹数据（5个关键点）
# ==============================
frames = [
    {
        "id": 3,
        "system_time": 1769691918.696492821,
        "position": (-0.0355128, -0.0206782, -0.0189148),
        "orientation": (0.00238668, -0.000111935, 0.00134041, 0.999996),
        "distances": [{"id": 1, "dis": 0.0}]
    },
    {
        "id": 3,
        "system_time": 1769691953.888623513,
        "position": (-4.05782, 0.046544, 0.0127364),
        "orientation": (-0.00265448, -0.00098647, -0.0128208, 0.999914),
        "distances": [{"id": 1, "dis": 0.0}]
    },
    {
        "id": 3,
        "system_time": 1769691974.885983659,
        "position": (-4.0282, 2.05753, 0.00386587),
        "orientation": (0.00451162, -0.00250966, -0.0139083, 0.99989),
        "distances": [{"id": 1, "dis": 0.0}]
    },
    {
        "id": 3,
        "system_time": 1769692015.683533614,
        "position": (-0.0370531, 1.95574, -0.0318374),
        "orientation": (0.00739946, -0.00433365, -0.00583361, 0.999946),
        "distances": [{"id": 1, "dis": 0.0}]
    },
    {
        "id": 3,
        "system_time": 1769692040.683115139,
        "position": (-0.0612366, -0.0589937, -0.0186022),
        "orientation": (0.00541366, -0.00122651, 0.000338309, 0.999985),
        "distances": [{"id": 1, "dis": 0.0}]
    }
]

# ==============================
# 工具函数
# ==============================

def quat_to_yaw(qx, qy, qz, qw):
    """从四元数计算偏航角（yaw，绕Z轴），单位：弧度"""
    siny_cosp = 2 * (qw * qz + qx * qy)
    cosy_cosp = 1 - 2 * (qy**2 + qz**2)
    return math.atan2(siny_cosp, cosy_cosp)

def quat_to_rot_matrix(qx, qy, qz, qw):
    """将四元数转换为3x3旋转矩阵"""
    norm = np.sqrt(qw**2 + qx**2 + qy**2 + qz**2)
    if norm == 0:
        return np.eye(3)
    qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm
    R = np.array([
        [1 - 2*(qy**2 + qz**2),     2*(qx*qy - qw*qz),     2*(qx*qz + qw*qy)],
        [2*(qx*qy + qw*qz),         1 - 2*(qx**2 + qz**2), 2*(qy*qz - qw*qx)],
        [2*(qx*qz - qw*qy),         2*(qy*qz + qw*qx),     1 - 2*(qx**2 + qy**2)]
    ])
    return R

# ==============================
# 提取数据
# ==============================
positions = np.array([f["position"] for f in frames])  # shape: (5, 3)
orientations = [f["orientation"] for f in frames]

# 计算 yaw（用于2D）
yaws = [quat_to_yaw(*ori) for ori in orientations]

# 计算旋转矩阵（用于3D）
rotations = [quat_to_rot_matrix(*ori) for ori in orientations]

# ==============================
# 2D Plot: XY 平面 + 朝向箭头
# ==============================
fig_2d, ax_2d = plt.subplots(figsize=(9, 7))
ax_2d.plot(positions[:, 0], positions[:, 1], 'o-', color='blue', markersize=8, linewidth=2, label='Trajectory (XY)')

# 绘制朝向箭头
arrow_len = 0.4
for i in range(len(frames)):
    dx = arrow_len * math.cos(yaws[i])
    dy = arrow_len * math.sin(yaws[i])
    ax_2d.arrow(
        positions[i, 0], positions[i, 1],
        dx, dy,
        head_width=0.15, head_length=0.2, fc='red', ec='red'
    )
    ax_2d.text(positions[i, 0] + 0.2, positions[i, 1] + 0.2, f'P{i}', fontsize=10)

ax_2d.set_title('2D Robot Trajectory (XY Plane) with Yaw Orientation')
ax_2d.set_xlabel('X')
ax_2d.set_ylabel('Y')
ax_2d.grid(True, linestyle='--', alpha=0.6)
ax_2d.axis('equal')
ax_2d.legend()

# ==============================
# 3D Plot: 轨迹 + 局部坐标系
# ==============================
fig_3d = plt.figure(figsize=(10, 8))
ax_3d = fig_3d.add_subplot(111, projection='3d')

# 轨迹连线
ax_3d.plot(positions[:, 0], positions[:, 1], positions[:, 2], 'o-', color='purple', markersize=8, linewidth=2, label='3D Trajectory')

# 局部坐标系（RGB: X,Y,Z）
axis_len = 0.4
colors = ['red', 'green', 'blue']
for i in range(len(frames)):
    origin = positions[i]
    R = rotations[i]
    for j in range(3):  # x, y, z axes
        vec = R[:, j] * axis_len
        ax_3d.quiver(
            origin[0], origin[1], origin[2],
            vec[0], vec[1], vec[2],
            color=colors[j], linewidth=2, arrow_length_ratio=0.15
        )
    ax_3d.text(origin[0], origin[1], origin[2], f' P{i}', fontsize=10)

ax_3d.set_title('3D Robot Trajectory with Full Pose (Local Frame)')
ax_3d.set_xlabel('X')
ax_3d.set_ylabel('Y')
ax_3d.set_zlabel('Z')
ax_3d.legend()

# ==============================
# 显示两个窗口
# ==============================
plt.show()