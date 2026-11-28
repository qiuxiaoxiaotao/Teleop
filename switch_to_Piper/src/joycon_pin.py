"""Switch Joy-Con 遥操 PiPER 机械臂（位姿模式，pinocchio 解耦逆解）。

控制映射：
    摇杆 前推/后拉 → 末端 向前/向后（基座 X 轴）
    摇杆 左/右     → 左右摆臂（基座 Y 轴）
    X / B         → 末端 向上/向下（基座 Z 轴）
    Y 长按        → 夹爪慢慢合上
    A 长按        → 夹爪慢慢张开
    R             → 复位（回到程序启动时的初始位姿）
    手柄姿态 roll/pitch → 夹爪滚转/俯仰（相对手臂中性位形，yaw 跟随摆臂）

输入侧复用 XLeRobot 里已写好的 ``FixedAxesJoyconRobotics``（joycon_teleop.py），
运动学用本目录的 ``kinematic_dls.Arm_IK``（位置数值 IK + 腕部直接映射，规避腕部奇异），
可视化用 mujoco_viewer 独立进程。
"""
import os
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation as R

from .gamepad_base import GamepadBase
from .kinematic_dls import Arm_IK

# joycon_teleop 与 joyconrobotics 都放在本工程根目录（switch_to_arm/），
# 把根目录加入 sys.path 即可直接导入，无需再依赖 XLeRobot 仓库路径。
_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from joycon_teleop import FixedAxesJoyconRobotics  # noqa: E402


class OneEuroFilter:
    """1€ 自适应低通滤波（Casiez et al. 2012）。

    截止频率随信号速度自适应：静止/慢速时截止低、强过滤（压 8~12Hz 生理性手抖），
    快速时截止高、几乎不过滤（避免滞后）。用于手柄 roll/pitch 的平滑。
    """

    def __init__(self, fc_min=1.5, beta=0.05, fc_d=1.0):
        self.fc_min = float(fc_min)
        self.beta = float(beta)
        self.fc_d = float(fc_d)
        self.reset()

    def reset(self, value=0.0):
        self.x_prev = float(value)
        self.dx_hat = 0.0

    def __call__(self, x, dt):
        dt = max(float(dt), 1e-3)
        x = float(x)
        dx = (x - self.x_prev) / dt
        alpha_d = 1.0 / (1.0 + 1.0 / (2.0 * np.pi * self.fc_d * dt))
        self.dx_hat += alpha_d * (dx - self.dx_hat)
        fc = self.fc_min + self.beta * abs(self.dx_hat)
        alpha = 1.0 / (1.0 + 1.0 / (2.0 * np.pi * fc * dt))
        self.x_prev += alpha * (x - self.x_prev)
        return self.x_prev


class JoyconPiperController(GamepadBase):
    """用 Switch Joy-Con 替代 pygame 手柄，遥控 PiPER 机械臂末端位姿。"""

    # —— 可调参数（联调时改这里）——
    REACH_SCALE = 1.0     # 摇杆前/后 累计位移(m) → 基座 X 位移 增益
    PAN_SCALE = 0.5       # 摇杆左/右 累计位移(m) → 基座 Y 位移 增益（1.0 太灵敏）
    HEIGHT_SCALE = 1.0    # X/B 累计位移(m)     → 基座 Z 位移 增益
    ROLL_GAIN = 0.6       # 手柄 roll  → 夹爪滚转
    PITCH_GAIN = 0.8      # 手柄 pitch → 夹爪俯仰（0.6 时俯仰范围只有约 40°，调大）

    # —— 手抖处理：死区 + 1€ 自适应滤波（联调时改这里）——
    ORIENT_DEADZONE = 0.03    # roll/pitch 死区阈值（posture 单位 rad，已含 common_rad 的 π/1.5 放大）
    ORIENT_HYSTERESIS = 0.01  # 迟滞带宽（rad），防死区边界来回跳
    ORIENT_FC_MIN = 1.5       # 1€ 最小截止频率（Hz）
    ORIENT_BETA = 0.05        # 1€ 速度灵敏度系数
    ORIENT_FC_D = 1.0         # 1€ 速度估计低通截止（Hz）
    # 目标末端位置钳制（基座系，m），防止把目标推到不可达区域或基座轴奇异点。
    # 注意 PiPER 平放时末端 z≈0.21，z 下限 0.05 根本够不到，设成实际可达的 0.15。
    XYZ_MIN = np.array([0.03, -0.30, 0.15])
    XYZ_MAX = np.array([0.34, 0.30, 0.45])

    def __init__(self, urdf_path=None, mesh_path=None, root_name=None,
                 target_link_name=None, joycon=None, visualization_backend="mujoco",
                 real_arm=None):
        super().__init__(urdf_path, mesh_path, root_name,
                         visualization_backend=visualization_backend)

        self.kinematic = Arm_IK(urdf_path)
        self.joint_limits = self.kinematic.joint_limits
        self.joycon = joycon
        # 可选：实体臂驱动（src/piper_real.py 的 PiperRealArm）。为 None 时纯仿真。
        self.real_arm = real_arm

        # 用 home 位姿初始化目标（手柄静止时机械臂停在 home 位姿）
        self._joint_to_pose()
        self.home_xyz = np.array(self.xyz_rpy[:3], dtype=float)

        # 手抖处理状态：roll/pitch 各自一个 1€ 滤波器 + 死区迟滞位。
        self._roll_f = OneEuroFilter(self.ORIENT_FC_MIN, self.ORIENT_BETA, self.ORIENT_FC_D)
        self._pitch_f = OneEuroFilter(self.ORIENT_FC_MIN, self.ORIENT_BETA, self.ORIENT_FC_D)
        self._roll_armed = True
        self._pitch_armed = True
        self._last_orient_t = time.monotonic()

    # ------------------------------------------------------------------ #
    # 与 gamepad_pin.py 相同的正解胶水
    # ------------------------------------------------------------------ #
    def _joint_to_pose(self):
        joints = np.zeros(self.kinematic.model.nq)
        joints[:6] = self.joint_angles
        self.xyz_rpy = self.kinematic.get_fk(joints)
        self.xyz_wxyz = np.concatenate(
            (self.xyz_rpy[:3],
             self._xyzw_to_wxyz(R.from_euler("xyz", self.xyz_rpy[3:]).as_quat()))
        )

    # ------------------------------------------------------------------ #
    # 手抖处理：死区 + 1€ 自适应滤波
    # ------------------------------------------------------------------ #
    def _deadzone(self, x, armed):
        """死区 + 迟滞：armed=True 表示当前处于死区（输出 0）。

        进入死区需 |x| < DEADZONE；退出死区需 |x| >= DEADZONE + HYSTERESIS，
        避免在阈值边界反复跳变。返回 (输出, 新的 armed 状态)。
        """
        x = float(x)
        if armed:
            if abs(x) >= self.ORIENT_DEADZONE + self.ORIENT_HYSTERESIS:
                return x, False
            return 0.0, True
        if abs(x) < self.ORIENT_DEADZONE:
            return 0.0, True
        return x, False

    def _filter_orientation(self, roll, pitch):
        """对 roll/pitch 做死区 + 1€ 自适应滤波，抑制生理性手抖带来的控制信号抖动。"""
        now = time.monotonic()
        dt = min(max(now - self._last_orient_t, 0.005), 0.05)
        self._last_orient_t = now

        roll, self._roll_armed = self._deadzone(roll, self._roll_armed)
        pitch, self._pitch_armed = self._deadzone(pitch, self._pitch_armed)

        roll = self._roll_f(roll, dt)
        pitch = self._pitch_f(pitch, dt)
        return roll, pitch

    # ------------------------------------------------------------------ #
    # 覆盖 update()：读 Joy-Con 替代 pygame
    # ------------------------------------------------------------------ #
    def update(self):
        if self.joycon is None:
            return

        posture, gripper_state, _ = self.joycon.get_control()
        x, y, z, roll, pitch, yaw = posture

        # 手抖处理：死区 + 1€ 自适应滤波（见 _filter_orientation）。
        roll, pitch = self._filter_orientation(roll, pitch)

        # 位置：累计位移（前/左/上）加到 home 位置，再钳制到工作空间。
        # 摇杆左右与末端左右实测方向相反，这里对 y 取负对齐。
        target_xyz = np.clip(
            self.home_xyz + np.array([
                x * self.REACH_SCALE,
                -y * self.PAN_SCALE,
                z * self.HEIGHT_SCALE,
            ]),
            self.XYZ_MIN, self.XYZ_MAX,
        )

        # 夹爪：Joy-Con gripper_state ∈ [0,1]（1=开 0=合）→ PiPER 百分比 [0,100]
        self.gripper_state = float(np.clip(gripper_state, 0.0, 1.0)) * 100.0

        # 位置数值 IK + 腕部直接映射。手柄 roll/pitch 与夹爪滚转/俯仰实测方向
        # 相反，这里取负对齐（左右倾斜、俯仰都与手柄同向）。
        q = self.kinematic.get_ik_solution(
            target_xyz[0], target_xyz[1], target_xyz[2],
            -roll * self.ROLL_GAIN, -pitch * self.PITCH_GAIN, 0.0,
        )
        q6 = np.asarray(q[:6], dtype=float)

        # 数字孪生：同一条关节命令同时发给实体臂与 MuJoCo 仿真，保持两者同步。
        # send_joints 做每拍速度上限并返回限幅后的 q，仿真也采用这份 q，避免漂移。
        if self.real_arm is not None:
            q6 = self.real_arm.send_joints(q6)
            self.real_arm.send_gripper(self.gripper_state / 100.0)

        self.joint_angles = q6
        self._joint_to_pose()
        self._update_vis()
