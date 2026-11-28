"""PiPER 实体臂驱动（piper_sdk 薄封装 + 关节速度上限 + AGX 夹爪）。

复用 ``piper_umi_teleop_deploy`` 里已验证的 ``PiperArm`` 封装（piper_sdk 0.6.2），
去掉 Ruckig 插补线程，只保留最基础的「关节角下发 + 每拍速度上限」安全阀，
并增加 AGX 夹爪（CAN 0x159 / ``GripperCtrl``）控制。

单位约定（与 piper_sdk 0.6.2 一致）：
  * ``JointCtrl`` 输入 6 关节角，单位 **0.001 deg**；
  * ``GripperCtrl`` 的 ``gripper_angle`` 单位 **0.001 mm**（=µm），``gripper_effort``
    单位 0.001 N·m（与裸 CAN 帧 0x159 的 ``uint16_be(force_mN)`` 一致）。

关节角约定：本工程 URDF 关节角与实体臂关节角 **1:1**（已数值验证），无需偏移/翻号。
"""
import math
import time

import numpy as np


class PiperRealArm:
    """连接 / 使能 / 下发 6 关节角 + 夹爪 / 读回 / 急停 / 关闭。"""

    def __init__(self, can_name="can0", max_joint_speed_deg_s=30.0,
                 gripper_max_width_m=0.1, gripper_force_n=1.0,
                 gripper_invert=False, enable_gripper=False):
        from piper_sdk import C_PiperInterface_V2  # 局部导入：需要 python-can

        self.iface = C_PiperInterface_V2(can_name=can_name)
        try:
            self.iface.ConnectPort()
            # 先恢复急停：上次退出时 emergency_stop(0x01) 会把臂留在 EMERGENCY_STOP 状态，
            # 若不恢复，即使电机已使能，ModeCtrl 也切不进 CAN 控制、JointCtrl 不生效。
            self.iface.EmergencyStop(0x02)  # 0x02 = 恢复（清除急停/错误标志）
            self.enable_arm()  # 使能 6 电机 + 校验
            self.iface.ModeCtrl(ctrl_mode=0x01, move_mode=0x01)  # CAN 控制 + MOVE J
        except Exception:
            self.close()
            raise

        # 每拍单关节最大增量（rad/s）；作为「一次性确认后跟随」的安全阀。
        self.max_joint_speed = math.radians(float(max_joint_speed_deg_s))
        self.gripper_max_width_m = float(gripper_max_width_m)
        self.gripper_force_n = float(gripper_force_n)
        self.gripper_invert = bool(gripper_invert)
        self.enable_gripper = bool(enable_gripper)

        # 以下发/读回的实体臂实际关节角为速度限幅起点，避免第一次下发时从 0 跳变。
        # 刚连接后 CAN 反馈可能还没到，read_joints 会返回全 0；轮询直到读到非零反馈。
        self._last_q = self._read_joints_with_retry()
        self._last_t = time.monotonic()

        if self.enable_gripper:
            # 使能并清除夹爪错误（0x03 = enable + clear error）。
            self.iface.GripperCtrl(0, int(self.gripper_force_n * 1000), 0x03, 0x00)

    # ------------------------------------------------------------------ #
    # 使能
    # ------------------------------------------------------------------ #
    def enable_arm(self, timeout=3.0, interval=0.05):
        """使能全部 6 电机并校验 driver_enable_status。

        ``EnableArm(7)`` 只是一条 CAN 使能指令，可能被漏收；官方 demo 用
        ``while not EnablePiper()`` 重试，即读回 ``driver_enable_status`` 确认
        6 个电机都置位。这里做同样的事。
        """
        deadline = time.monotonic() + timeout
        status = []
        while time.monotonic() < deadline:
            self.iface.EnableArm(7)
            try:
                status = self.iface.GetArmEnableStatus()
            except Exception:
                status = []
            if len(status) == 6 and all(status):
                print(f"[arm] 6 电机已使能 enable_status={status}")
                return True
            time.sleep(interval)
        print(f"[arm] WARN: 使能校验超时（{timeout:.0f}s）enable_status={status}（继续，下发可能无效）")
        return False

    # ------------------------------------------------------------------ #
    # 下发
    # ------------------------------------------------------------------ #
    def send_joints(self, q):
        """下发 6 关节角（rad），做每拍速度上限后返回实际下发的 q（rad）。

        速度上限让 R 复位、首次跟随、目标跳变时臂平滑过渡，而不是瞬间甩到目标。
        返回值用于让仿真显示与真机一致的（限幅后）关节角，保证两者同步。
        """
        q = np.asarray(q, dtype=float).copy()
        dt = max(time.monotonic() - self._last_t, 1e-3)
        max_delta = self.max_joint_speed * dt
        q_limited = self._last_q + np.clip(q - self._last_q, -max_delta, max_delta)

        self.iface.ModeCtrl(ctrl_mode=0x01, move_mode=0x01)
        mdeg = [int(round(float(r) * 180.0 / math.pi * 1000.0)) for r in q_limited]
        self.iface.JointCtrl(*mdeg)

        self._last_q = q_limited
        self._last_t = time.monotonic()
        return q_limited

    def send_gripper(self, open_frac):
        """下发夹爪开度 ``open_frac ∈ [0,1]``（1=开，0=合）。"""
        if not self.enable_gripper:
            return
        frac = float(np.clip(open_frac, 0.0, 1.0))
        if self.gripper_invert:
            frac = 1.0 - frac
        angle_um = int(round(frac * self.gripper_max_width_m * 1e6))
        self.iface.GripperCtrl(angle_um, int(self.gripper_force_n * 1000), 0x01, 0x00)

    # ------------------------------------------------------------------ #
    # 读回
    # ------------------------------------------------------------------ #
    def read_joints(self):
        """读实体臂 6 关节角（rad）。0.001deg -> rad。"""
        try:
            m = self.iface.GetArmJointMsgs()
            js = m.joint_state
            deg = np.array([js.joint_1, js.joint_2, js.joint_3,
                            js.joint_4, js.joint_5, js.joint_6], dtype=float) * 1e-3
            return np.deg2rad(deg)
        except Exception:
            return np.zeros(6)

    def _read_joints_with_retry(self, timeout=2.0, interval=0.05):
        """连接后读一次有效关节角，作为速度限幅起点。

        ConnectPort/EnableArm 之后首帧 CAN 反馈可能还没到，``read_joints`` 会返回全 0；
        全 0 不是真实位形（j2=0、j3=0 都是关节限位），因此轮询直到读到非零反馈。
        """
        deadline = time.monotonic() + timeout
        last = np.zeros(6)
        while time.monotonic() < deadline:
            q = self.read_joints()
            if np.any(q):
                print(f"[arm] 初始关节角(°) = {[f'{a * 57.2958:+.1f}' for a in q]}")
                return q
            last = q
            time.sleep(interval)
        print("[arm] WARN: 未读到非零关节反馈，速度限幅起点按 0 处理（首次下发可能跳变）")
        return last

    # ------------------------------------------------------------------ #
    # 回零 / 锁定
    # ------------------------------------------------------------------ #
    def go_home_and_lock(self, home=None, timeout=8.0, tol_rad=0.02):
        """回零并锁定：以速度限幅平滑回到 home（默认全 0），到位后保持使能不下电。

        常规 close() 会 DisableArm 导致机械臂失能「软掉」；本方法在下发 home 后
        保持电机使能并持续以 home 目标「锁」住位形，退出程序后机械臂仍维持刚性、
        不会坠落。刻意不调用 DisableArm / EmergencyStop / DisconnectPort，仅由进程
        退出时回收 CAN 连接，机械臂保持使能 + 位置保持状态。
        """
        if home is None:
            home = np.zeros(6)
        home = np.asarray(home, dtype=float)

        print("[arm] 回零中（Ctrl+C 退出序列）...")
        deadline = time.monotonic() + timeout
        reached = False
        while time.monotonic() < deadline:
            self.send_joints(home)
            q = self.read_joints()
            if np.any(q) and float(np.max(np.abs(q - home))) < tol_rad:
                reached = True
                break
            time.sleep(0.05)

        # 到位后持续下发 home 数次，确保锁定，再保持使能（不 DisableArm / 不 EmergencyStop）。
        for _ in range(10):
            self.send_joints(home)
            time.sleep(0.02)

        if reached:
            print("[arm] 已回零并锁定（保持使能，机械臂不会软掉）。")
        else:
            print(f"[arm] WARN: 回零超时（{timeout:.0f}s），已在当前位置锁定（保持使能）。")

    # ------------------------------------------------------------------ #
    # 急停 / 关闭
    # ------------------------------------------------------------------ #
    def emergency_stop(self):
        try:
            self.iface.EmergencyStop(0x01)
        except Exception:
            pass

    def close(self):
        for fn in ("DisableArm", "DisconnectPort"):
            try:
                getattr(self.iface, fn)(7) if fn == "DisableArm" else getattr(self.iface, fn)()
            except Exception:
                pass
