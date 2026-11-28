#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Piper 真机薄封装（键盘遥操用）：下发关节角 + 读回末端位姿/关节角 + 夹爪开合 + 急停。

无 imufusion，保留 ``piper_umi_core.PiperArm`` 真机那部分，另加夹爪 ``GripperCtrl``。
单位约定与 piper_sdk v0.6.2 一致：

  * 末端位姿 ``GetArmEndPoseMsgs()``：X/Y/Z = 0.001mm，RX/RY/RZ = 0.001deg。
  * 关节角 ``GetArmJointMsgs()``：joint_1..6 = 0.001deg。
  * 下发 ``JointCtrl``：关节角单位 0.001deg（这里由 rad 换算）。
  * 夹爪 ``GripperCtrl``：夹爪行程单位 0.001mm（这里由 m 换算）。
"""

from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path

import numpy as np

from piper_pinocchio import clamp_to_limits  # noqa: E402  (同目录)

# 持久化 home 关节角（真机 --can 时锚定并写回，无真机时读取）。
HOME_FILE = Path(__file__).resolve().parent / "home_q.json"
HOME_Q = np.array([0.0, 0.7, -0.62, 0.0, 0.0, 0.0])   # 与 piper_h.xml 的 home keyframe 一致


def load_home_q() -> np.ndarray:
    """返回已保存的 home 关节角（存在则用，否则内置默认）。"""
    try:
        arr = json.loads(HOME_FILE.read_text())
    except (OSError, ValueError, json.JSONDecodeError):
        return HOME_Q.copy()
    q = np.asarray(arr, dtype=float)
    if q.shape != (6,):
        return HOME_Q.copy()
    return clamp_to_limits(q)


def save_home_q(q: np.ndarray) -> None:
    """把 home 关节角写回 home_q.json。"""
    HOME_FILE.write_text(
        json.dumps([round(float(v), 6) for v in np.asarray(q, dtype=float).reshape(6)]) + "\n",
        encoding="utf-8",
    )


def anchor_home_from_arm(arm, kine):
    """真机为主：以真机当前关节角（绝对编码器读数）为 home。

    读真机关节角 → clamp 到限位 → FK 求 home 位姿。返回 (home_q, T_home)。
    """
    home_q = clamp_to_limits(arm.read_joints())
    T_home = kine.fk(home_q)
    return home_q, T_home


def read_end_pose(iface) -> tuple[np.ndarray, np.ndarray]:
    """读真机末端位姿 -> (p_xyz_m (3,), rpy_deg (3,))。"""
    m = iface.GetArmEndPoseMsgs()
    ep = m.end_pose
    p = np.array([ep.X_axis, ep.Y_axis, ep.Z_axis], dtype=float) * 1e-6       # 0.001mm -> m
    rpy = np.array([ep.RX_axis, ep.RY_axis, ep.RZ_axis], dtype=float) * 1e-3  # 0.001deg -> deg
    return p, rpy


def read_joints(iface) -> np.ndarray:
    """读真机关节角 -> q (6,) 单位 rad（0.001deg -> rad）。"""
    m = iface.GetArmJointMsgs()
    js = m.joint_state
    deg = np.array([js.joint_1, js.joint_2, js.joint_3,
                    js.joint_4, js.joint_5, js.joint_6], dtype=float) * 1e-3
    return np.deg2rad(deg)


class PiperArm:
    """piper_sdk 薄封装：下发关节角 + 读回末端位姿/关节角 + 急停。"""

    def __init__(self, can_name: str) -> None:
        from piper_sdk import C_PiperInterface_V2  # local import: 需要 python-can
        self.iface = C_PiperInterface_V2(can_name=can_name)
        self.iface.ConnectPort()
        self._tx_lock = threading.Lock()                     # 串行化所有 CAN 下发（关节/夹爪/急停）
        self.enable_arm()                                    # 使能 6 关节 + 校验（重试直到 enable）
        self.iface.ModeCtrl(ctrl_mode=0x01, move_mode=0x01)  # CAN 控制 + MOVE J
        self.enable_gripper()                                # 使能夹爪（清错误 + 使能）

    def enable_arm(self, timeout: float = 3.0, interval: float = 0.05) -> bool:
        """使能全部 6 电机并校验 driver_enable_status（重试直到全部置位）。"""
        deadline = time.monotonic() + timeout
        status: list = []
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

    def send(self, q: np.ndarray) -> None:
        """下发 6 关节角 (rad) —— piper_sdk 单位 0.001deg。"""
        mdeg = [int(round(float(r) * 180.0 / math.pi * 1000.0)) for r in q]
        with self._tx_lock:
            self.iface.ModeCtrl(ctrl_mode=0x01, move_mode=0x01)
            self.iface.JointCtrl(*mdeg)

    def read_end_pose(self) -> tuple[np.ndarray, np.ndarray]:
        return read_end_pose(self.iface)

    def read_joints(self) -> np.ndarray:
        return read_joints(self.iface)

    def enable_gripper(self) -> None:
        """使能夹爪：先失能清错误再使能（piper_sdk 状态码 0x02 → 0x01）。"""
        with self._tx_lock:
            self.iface.GripperCtrl(0, 1000, 0x02, 0)   # 失能清除错误
            self.iface.GripperCtrl(0, 1000, 0x01, 0)   # 使能

    def gripper_ctrl(self, gripper_w: float, effort: float = 1000.0) -> None:
        """下发夹爪开度 ``gripper_w`` (m)：0=合死，两指间开度。单位 1m = 1e6 * 0.001mm。"""
        stroke = int(round(float(gripper_w) * 1e6))    # 夹爪行程 -> 0.001mm
        with self._tx_lock:
            self.iface.GripperCtrl(stroke, int(effort), 0x01, 0)

    def emergency_stop(self) -> None:
        with self._tx_lock:
            self.iface.EmergencyStop(0x01)

    def lock_and_disconnect(self) -> None:
        """锁定并断开：保持电机使能，仅断开 CAN，让真机停在当前位置锁定（不失能）。"""
        try:
            self.iface.DisconnectPort()
        except Exception:
            pass

    def close(self) -> None:
        for fn in ("DisableArm", "DisconnectPort"):
            try:
                getattr(self.iface, fn)(7) if fn == "DisableArm" else getattr(self.iface, fn)()
            except Exception:
                pass
