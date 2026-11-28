#!/usr/bin/env python3
"""Joy-Con 手柄 → mujoco 机械臂 的独立映射模块（不依赖 lerobot）。

控制方案（右手柄 → 右臂）：
    摇杆 前推/后拉 → 末端夹爪 向前/向后（伸缩 reach）
    摇杆 左/右     → 肩旋转（左右摆臂）
    X 键          → 末端向上（高度 +）
    B 键          → 末端向下（高度 -）
    Y 长按        → 夹爪慢慢合上
    A 长按        → 夹爪慢慢张开
    手柄姿态 roll  → 腕滚转
    手柄姿态 pitch → 腕俯仰（含水平补偿，夹爪保持朝下）
    手柄姿态 yaw   → 忽略（该臂无腕部 yaw）
"""
import math
import os
import sys

# joyconrobotics 包与本文件同目录（switch_to_arm/），把本目录加入 sys.path 即可导入。
_HERE = os.path.abspath(os.path.dirname(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from joyconrobotics import JoyconRobotics  # noqa: E402


def ik_raw(x, y, l1=0.1159, l2=0.1350):
    """2 连杆逆解，返回 mujoco 原始关节角（弧度）：(肩抬 Pitch_R, 肘 Elbow_R)。

    x: 伸缩距离（末端在竖直平面内的水平分量），y: 高度（竖直分量）。
    与 xlerobot.xml 的臂几何（l1≈0.1159, l2≈0.1350）严格一致，
    输出直接就是 mujoco 的 Pitch_R / Elbow_R 关节角，无需再做度/弧度或 90° 偏移换算。
    """
    theta1_offset = math.atan2(0.028, 0.11257)
    theta2_offset = math.atan2(0.0052, 0.1349) + theta1_offset

    r = math.hypot(x, y)
    r_max = l1 + l2
    if r > r_max:  # 超出最大可达距离，缩到边界
        s = r_max / r
        x *= s
        y *= s
        r = r_max
    r_min = abs(l1 - l2)
    if 0 < r < r_min:  # 小于最小可达距离，推到边界
        s = r_min / r
        x *= s
        y *= s
        r = r_min

    cos_theta2 = -(r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    cos_theta2 = max(-1.0, min(1.0, cos_theta2))
    theta2 = math.pi - math.acos(cos_theta2)

    beta = math.atan2(y, x)
    gamma = math.atan2(l2 * math.sin(theta2), l1 + l2 * math.cos(theta2))
    theta1 = beta + gamma

    shoulder_lift = theta1 + theta1_offset
    elbow_flex = theta2 + theta2_offset

    # 对齐 mujoco 关节限位
    shoulder_lift = max(-0.1, min(3.45, shoulder_lift))
    elbow_flex = max(-0.2, min(math.pi, elbow_flex))
    return shoulder_lift, elbow_flex


class FixedAxesJoyconRobotics(JoyconRobotics):
    """中心校准 + 按键重映射的 Joy-Con 封装。

    重写 common_update：摇杆按中心值±阈值读取，映射到 position[0/1/2]，
    X/B 控制高度，Y/A 长按控制夹爪开合。
    """

    def __init__(self, device, **kwargs):
        # 先按 device 设好摇杆中心/死区，再调 super().__init__()。基类会在构造
        # 结束前启动 solve_loop 线程并立刻读 stick_v_0，若此时还没赋值会抛
        # AttributeError 并让线程 sleep 1s（表现为启动后约 1 秒手柄无响应）。
        if device == "right":
            self.stick_v_0 = 1900
            self.stick_h_0 = 2100
        else:
            self.stick_v_0 = 2300
            self.stick_h_0 = 2000
        self.stick_threshold = 150   # 死区（中心±阈值内不动作）；300 太大会漏掉小幅推杆
        self.stick_range = 1000      # 归一化量程
        self.gripper_speed = 0.006   # 每帧(约100Hz)夹爪开合速度
        super().__init__(device, **kwargs)

    def common_update(self):
        speed_scale = 0.0005  # 位置增量比例，可调（摇杆拉动太快，步长减半）

        # 摇杆垂直 → x（前后伸缩 reach）
        stick_v = (
            self.joycon.get_stick_right_vertical()
            if self.joycon.is_right()
            else self.joycon.get_stick_left_vertical()
        )
        if stick_v > self.stick_v_0 + self.stick_threshold or stick_v < self.stick_v_0 - self.stick_threshold:
            self.position[0] += (
                speed_scale
                * (stick_v - self.stick_v_0)
                / self.stick_range
                * self.dof_speed[0]
                * self.direction_reverse[0]
            )

        # 摇杆水平 → y（左右摆臂）
        stick_h = (
            self.joycon.get_stick_right_horizontal()
            if self.joycon.is_right()
            else self.joycon.get_stick_left_horizontal()
        )
        if stick_h > self.stick_h_0 + self.stick_threshold or stick_h < self.stick_h_0 - self.stick_threshold:
            self.position[1] += (
                speed_scale
                * (stick_h - self.stick_h_0)
                / self.stick_range
                * self.dof_speed[1]
                * self.direction_reverse[1]
            )

        # X → 高度上升，B → 高度下降
        if self.joycon.get_button_x():
            self.position[2] += speed_scale * self.dof_speed[2] * self.direction_reverse[2]
        if self.joycon.get_button_b():
            self.position[2] -= speed_scale * self.dof_speed[2] * self.direction_reverse[2]

        # Y 长按 → 夹爪慢慢合上，A 长按 → 夹爪慢慢张开
        if self.joycon.get_button_y():
            self.gripper_state -= self.gripper_speed
        if self.joycon.get_button_a():
            self.gripper_state += self.gripper_speed
        self.gripper_state = max(0.0, min(1.0, self.gripper_state))

        # R → 复位：回到程序启动时的初始状态（home 位姿 + 夹爪张开）。
        # 程序启动时不自动复位，只有按下 R 才复位；不复位也可直接遥操。
        if self.joycon.get_button_r():
            self.position = [0.0, 0.0, 0.0]
            self.gripper_state = 1.0

        return self.position, self.gripper_state, self.button_control


# —— 末端位姿 → 6 关节目标（弧度）。可调参数集中在这里，联调时改这里即可 ——
REACH0 = 0.1629    # 初始伸缩距离 (m)
HEIGHT0 = 0.1131   # 初始高度 (m)
PAN_SCALE = 2.0    # 摇杆水平 → 肩旋转 增益 (rad / 累计位置单位)
PITCH_GAIN = 0.6   # 手柄 pitch → 腕俯仰 增益
ROLL_GAIN = 0.6    # 手柄 roll  → 腕滚转 增益
JAW_OPEN = 0.0     # 夹爪张开时 Jaw_R 角度 (rad)，需联调目测标定
JAW_CLOSE = -0.8   # 夹爪闭合时 Jaw_R 角度 (rad)，需联调目测标定


def compute_arm_targets(pose, gripper_state):
    """把 JoyconRobotics.get_control() 的 pose 映射为右臂 6 个关节目标（弧度）。

    pose = [x, y, z, roll, pitch, yaw]，其中 x/y/z 是累计位置，roll/pitch/yaw 是姿态(rad)。
    gripper_state ∈ [0, 1]，0=闭合，1=张开。
    返回 [肩旋转, 肩抬, 肘, 腕俯仰, 腕滚转, 夹爪]，顺序与 ctrl[3:9] 一致。
    """
    x, y, z, roll, pitch, yaw = pose

    # 1) 肩旋转（左右摆臂），对应 Rotation_R
    shoulder_pan = y * PAN_SCALE
    shoulder_pan = max(-2.1, min(2.1, shoulder_pan))

    # 2) 伸缩 + 高度 → IK → 肩抬 + 肘，对应 Pitch_R / Elbow_R
    reach = max(0.05, min(0.25, REACH0 + x))
    height = max(0.0, min(0.25, HEIGHT0 + z))
    shoulder_lift, elbow_flex = ik_raw(reach, height)

    # 3) 腕俯仰：水平补偿（夹爪保持朝下）+ 手柄 pitch 倾斜，对应 Wrist_Pitch_R
    wrist_pitch = (shoulder_lift - elbow_flex) + (-pitch * PITCH_GAIN)
    wrist_pitch = max(-1.8, min(1.8, wrist_pitch))

    # 4) 腕滚转：手柄 roll，对应 Wrist_Roll_R
    wrist_roll = roll * ROLL_GAIN
    wrist_roll = max(-3.14, min(3.14, wrist_roll))

    # 5) 夹爪：0=闭合, 1=张开，对应 Jaw_R
    jaw = JAW_CLOSE + gripper_state * (JAW_OPEN - JAW_CLOSE)
    jaw = max(-3.14, min(3.14, jaw))

    return [shoulder_pan, shoulder_lift, elbow_flex, wrist_pitch, wrist_roll, jaw]
