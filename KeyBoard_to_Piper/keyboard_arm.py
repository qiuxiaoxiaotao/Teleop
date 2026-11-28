#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""键盘 → Piper 机械臂：**位移 + 姿态**遥操（真机 + MuJoCo 数字孪生）。

从 ``arm/mujoco_sim/piper_umi_attitude.py`` 里把「键盘控制位移/姿态 + MuJoCo 可视化」
单独抽出来的独立工程：去掉 IMU/UMI Fusion 与手持夹爪，只保留键盘 + Pinocchio IK +
MuJoCo 孪生（可选真机 ``--can``）。

**控制的末端参考点是法兰/link6（末端），不是夹爪 TCP**；home 位姿、键盘位移、键盘
姿态、IK 求解都作用在法兰系。

**键位**：

  * 位移（base 系）：``w/s``=±X、``a/d``=±Y、``r/f``=±Z，``[ / ]`` 调步长。
  * 姿态（base 轴）：``j/l``=绕 X(roll)、``i/k``=绕 Y(pitch)、``u/o``=绕 Z(yaw)，
    ``[ / ]`` 同步调步长。
  * 夹爪：``e``=开、``q``=合（真机 + MuJoCo 孪生，``[ / ]`` 同步调步长）。
  * ``空格`` = 离合切换（默认状态1「仅仿真」）：状态1 只跑 MuJoCo 预览、真机冻结；
    按空格 → 动力学库做缓慢轨迹规划（真机当前 → 仿真当前）→ 状态2「真机跟随」；
    再按空格回到状态1（真机停止跟随）。
  * ``1``/``2`` = 锁定 位置/姿态（按一下锁、再按一下解锁）；``h``=复位；``esc``=急停。

运行（直接执行即可，脚本自动切 piper_pinocchio env 并清空 PYTHONPATH）：
    ./keyboard_arm.py                     # 键盘 + MuJoCo（纯仿真）
    ./keyboard_arm.py --can can0          # + 真机同步
    ./keyboard_arm.py --no-viewer --steps 600   # headless 冒烟
"""

from __future__ import annotations

import os
import sys

# ---- 环境自举：MuJoCo/Pinocchio 在 piper_pinocchio conda env，且需清空 PYTHONPATH
# （否则 ROS-humble 的 pinocchio 会盖住 conda 的）。直接执行或 python3 都行。----
_ENV_NAME = "piper_pinocchio"
_ENV_PYTHON = os.environ.get(
    "PIPER_ENV_PYTHON",
    os.path.expanduser(f"~/miniconda3/envs/{_ENV_NAME}/bin/python"),
)


def _ensure_piper_env() -> None:
    """若不在 piper_pinocchio env（或 PYTHONPATH 未清空），用该 env 的 python 重新执行自身。"""
    already = os.path.realpath(sys.executable) == os.path.realpath(_ENV_PYTHON)
    if already and "PYTHONPATH" not in os.environ:
        return
    if not os.path.isfile(_ENV_PYTHON):
        sys.stderr.write(
            f"error: conda env '{_ENV_NAME}' 不存在：{_ENV_PYTHON}\n"
            "请先创建/安装该 env（含 mujoco、pinocchio、numpy；真机另需 piper_sdk、python-can）。\n"
        )
        sys.exit(1)
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    os.execve(_ENV_PYTHON, [_ENV_PYTHON, os.path.abspath(__file__), *sys.argv[1:]], env)


_ensure_piper_env()

import argparse
import importlib
import math
import time
from pathlib import Path

import numpy as np
import pinocchio as pin

import mujoco  # noqa: E402
from piper_pinocchio import ARM_JOINT_NAMES, PiperPinocchio, clamp_to_limits, so3_log  # noqa: E402
from piper_arm import (  # noqa: E402
    PiperArm,
    anchor_home_from_arm,
    load_home_q,
    save_home_q,
    HOME_FILE,
)
from keyboard_input import KeyboardReader  # noqa: E402
from arm_interp_loop import ArmInterpLoop  # noqa: E402

AXES = {
    "x": np.array([1.0, 0.0, 0.0]),
    "y": np.array([0.0, 1.0, 0.0]),
    "z": np.array([0.0, 0.0, 1.0]),
}

# 键盘 -> base 系平移（Z 上，REP-103）。
KEYMAP = {
    "w": ("x", +1), "s": ("x", -1),
    "a": ("y", +1), "d": ("y", -1),
    "r": ("z", +1), "f": ("z", -1),
}
# 键盘旋转：绕 base 轴转一小步（j/l=roll 绕X、i/k=pitch 绕Y、u/o=yaw 绕Z）。
# 每对第一个键为负方向、第二个为正方向（右手定则）。
ROTKEYMAP = {
    "j": ("x", -1), "l": ("x", +1),
    "i": ("y", -1), "k": ("y", +1),
    "u": ("z", -1), "o": ("z", +1),
}

# 空格按下的"松开判定"宽限 (s)：终端无 key-up、按住会自动重复，短暂缺拍不算松开。
CLUTCH_HOLDOFF = 0.15


def _exp_so3(rv: np.ndarray) -> np.ndarray:
    """旋转向量 -> 旋转矩阵（SO3 指数映射，Rodrigues）。"""
    ang = float(np.linalg.norm(rv))
    if ang < 1e-12:
        return np.eye(3)
    k = np.asarray(rv, dtype=float) / ang
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)


def _mat_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
    """3x3 旋转 -> (w,x,y,z) 四元数（MuJoCo 顺序）。"""
    c = pin.Quaternion(R).coeffs()   # pinocchio: (x,y,z,w)
    return np.array([c[3], c[0], c[1], c[2]])


def _rot_angle(R1: np.ndarray, R2: np.ndarray) -> float:
    """两旋转矩阵间旋转角 (rad)。"""
    return float(np.linalg.norm(so3_log(R1 @ R2.T)))


def _print_banner() -> None:
    print("=" * 72)
    print("键盘 → Piper 机械臂 位移 + 姿态遥操（真机 + MuJoCo 同步）")
    print("  位移  <- 键盘 w/s=±X a/d=±Y r/f=±Z（[ / ] 调步长）")
    print("  姿态  <- 键盘 j/l=±X i/k=±Y u/o=±Z（[ / ] 调步长）")
    print("  夹爪  <- 键盘 e=开 q=合（真机 + MuJoCo 孪生，[ / ] 调步长）")
    print("  空格  <- 离合切换：OFF（仅仿真，真机冻结）→ 过渡 → ON（真机跟随）")
    print("  1/2   <- 数字键切换 位置/姿态 锁定（按一下锁、再按一下解锁）")
    print("  坐标系 基座 N：+X 前/+Y 左/+Z 上；roll/pitch/yaw 右手定则")
    print("  参考点 末端=法兰/link6（非 TCP），位移/姿态/IK 均作用于法兰系")
    print("  h=复位   esc=急停   ctrl-c=退出")
    print("=" * 72)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="键盘位移+姿态 → Piper 机械臂（真机 + MuJoCo）")
    p.add_argument("--model-file", default=str(Path(__file__).resolve().parent / "piper_h.xml"))
    p.add_argument("--can", default="", help="真机 CAN 端口，如 can0（空 = 仅 MuJoCo）")
    p.add_argument("--no-viewer", action="store_true", help="无窗口（headless）")
    p.add_argument("--steps", type=int, default=0, help="headless：跑 N tick 后退出（0=直到退出）")

    # ---- 键盘步长 / 平滑 / IK / 下发 ----
    p.add_argument("--key-linear", type=float, default=0.002, help="键盘位移每次按键增量 (m)")
    p.add_argument("--key-angular", type=float, default=1.0, help="键盘旋转每次按键增量 (deg)")
    p.add_argument("--max-linear", type=float, default=0.005, help="最大平滑平动步长 (m/tick)")
    p.add_argument("--max-angular", type=float, default=0.05, help="最大平滑转动步长 (rad/tick)")
    p.add_argument("--ik-damping", type=float, default=1e-3)
    p.add_argument("--gripper-step", type=float, default=0.005, help="夹爪 Q/E 每次按键开合增量 (m)")
    p.add_argument("--gripper-max", type=float, default=0.05, help="夹爪最大开度 (m)；真机行程上限")
    p.add_argument("--lock-joints", type=str, default="",
                   help="冻结关节（逗号分隔 0-indexed）；空串 = 不冻结（默认）。3=joint4（电机4）")
    p.add_argument("--cmd-hz", type=float, default=120.0, help="独立插补/下发线程频率 (Hz)")
    p.add_argument("--trans-linear", type=float, default=0.03, help="过渡轨迹末端最大平动速度 (m/s)")
    p.add_argument("--trans-angular", type=float, default=0.25, help="过渡轨迹末端最大转动速度 (rad/s)")
    p.add_argument("--trans-min-dur", type=float, default=1.0, help="过渡最短时长 (s)")
    p.add_argument("--trans-max-dur", type=float, default=10.0, help="过渡最长时长 (s)")

    # ---- 执行轨迹平滑（关节空间低通 + 限速，抑制末端抖动）----
    p.add_argument("--smooth-tau", type=float, default=0.08, help="下发关节指令一阶低通时间常数 (s)；0=不低通")
    p.add_argument("--smooth-dq", type=float, default=1.0, help="下发关节指令单关节最大速率 (rad/s)")
    p.add_argument("--no-smooth", action="store_true", help="禁用执行轨迹平滑（关节指令直通）")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    _print_banner()

    # ---- MuJoCo + Pinocchio ----
    model = mujoco.MjModel.from_xml_path(args.model_file)
    data = mujoco.MjData(model)
    qmin = model.jnt_range[:6, 0].copy()
    qmax = model.jnt_range[:6, 1].copy()
    # 夹爪 slide 关节限位（nq>6 时才有；每指行程单独取值，与臂的 [:6] 分开）。
    gmax = float(model.jnt_range[6, 1]) if model.nq > 6 else 0.0
    mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home"))

    kine = PiperPinocchio()

    # ---- 真机（可选）：真机为主，识别绝对 home 点 ----
    arm = None
    if args.can:
        arm = PiperArm(args.can)
        home_q, _ = anchor_home_from_arm(arm, kine)
        data.qpos[:6] = np.clip(home_q, qmin, qmax)
        mujoco.mj_forward(model, data)
        p_real, rpy_real = arm.read_end_pose()
        print(f"[real arm] 末端位姿(真机) = pos({p_real[0]:+.3f},{p_real[1]:+.3f},{p_real[2]:+.3f}) m "
              f"rpy({rpy_real[0]:+.1f},{rpy_real[1]:+.1f},{rpy_real[2]:+.1f})°")
        try:
            save_home_q(home_q)
            print(f"[home] 真机绝对 home 已写入 {HOME_FILE}")
        except OSError as exc:
            print(f"[warn] 写 home 失败: {exc}")
    else:
        home_q = load_home_q()
        if HOME_FILE.exists():
            print(f"[home] loaded saved home from {HOME_FILE}")

    # home 位姿取法兰/link6（末端），后续位移/姿态/IK 全部在法兰系。
    T_home = kine.fk(home_q)
    p_home = T_home.translation.copy()
    R_home = T_home.rotation.copy()
    p_target = p_home.copy()
    R_target = R_home.copy()
    p_cur = p_home.copy()
    R_cur = R_home.copy()
    q_prev = home_q.copy()
    key_lin = args.key_linear
    key_rot = math.radians(args.key_angular)   # 键盘旋转每键增量 (rad)

    # ---- 独立插补/下发线程（默认 120 Hz）：SIM 锁定 / TRANSITION smoothstep / FOLLOW 平滑 ----
    interp = None
    if arm is not None:
        interp = ArmInterpLoop(arm, home_q, qmin, qmax, hz=args.cmd_hz,
                               tau=args.smooth_tau, dq_max=args.smooth_dq,
                               no_smooth=args.no_smooth)
        interp.start()
        if args.no_smooth:
            print(f"[interp] 独立插补线程 {args.cmd_hz:g} Hz（--no-smooth 平滑直通）")
        else:
            print(f"[interp] 独立插补线程 {args.cmd_hz:g} Hz，关节指令平滑 "
                  f"τ={args.smooth_tau:g}s、单关节限速 {args.smooth_dq:g} rad/s")

    locked_joints = (() if args.lock_joints.strip() == ""
                     else tuple(sorted({int(x) for x in args.lock_joints.replace(",", " ").split()})))
    if locked_joints:
        names = [ARM_JOINT_NAMES[i] for i in locked_joints if 0 <= i < 6]
        print(f"[lock] 冻结关节: {', '.join(names)} (0-indexed {list(locked_joints)})")

    # ---- viewer ----
    viewer = None
    if not args.no_viewer:
        try:
            importlib.import_module("mujoco.viewer")
        except ImportError as exc:
            if arm is not None:
                arm.close()
            raise SystemExit(
                f"cannot open viewer: {exc}\n"
                "hint: pip install glfw, 或加 --no-viewer") from exc
        viewer = mujoco.viewer.launch_passive(model, data)

    kb = None
    if not args.no_viewer or args.steps == 0:
        try:
            kb = KeyboardReader()
            kb.start()
        except Exception:
            kb = None

    last_status = 0.0
    estop = False
    graceful_shutdown = False  # Ctrl-C 回零锁定成功后置位，finally 里跳过失能
    mode = "SIM"           # 状态机：SIM=仅仿真(真机冻结) / TRANSITION=缓慢轨迹规划 / FOLLOW=真机跟随
    trans_t0 = 0.0
    trans_dur = 0.0
    trans_q_start = None
    trans_q_goal = None
    space_pressed = False
    space_seen = 0.0
    lock_pos = False       # 数字键 1：位置锁定（锁定后键盘位移被忽略）
    lock_att = False       # 数字键 2：姿态锁定（锁定后键盘旋转被忽略）
    gripper_w = 0.0        # 夹爪开度 (m)，q/e 驱动真机 + MuJoCo 孪生 slide 关节
    gripper_step = args.gripper_step
    gripper_max = min(args.gripper_max, gmax * 2.0)  # 最大开度 (m)，受真机/模型两指行程限制
    gripper_sent = -1.0    # 已下发真机的夹爪开度（-1 强制首次同步）
    ok, res = True, 0.0
    tick = 0

    def step_toward() -> None:
        """有界 SE3 平滑逼近 (p_target, R_target)。"""
        nonlocal p_cur, R_cur
        dp = p_target - p_cur
        step_p = dp * 0.15
        sp = float(np.linalg.norm(step_p))
        if sp > args.max_linear:
            step_p = step_p / sp * args.max_linear
        p_cur = p_cur + step_p

        rv = so3_log(R_target @ R_cur.T)
        step_r = rv * 0.15
        sr = float(np.linalg.norm(step_r))
        if sr > args.max_angular:
            step_r = step_r / sr * args.max_angular
        R_cur = _exp_so3(step_r) @ R_cur

    def begin_transition() -> None:
        """状态1→2：规划「真机当前 → 仿真当前」的缓慢轨迹（法兰系）。

        用 ``kine.fk`` 求起点/终点法兰位姿、``so3_log`` 求旋转角，按
        ``--trans-linear/--trans-angular`` 定时长；实际下发走**关节空间 smoothstep**。
        插补由独立 120 Hz 线程执行，这里只注入过渡参数。
        """
        nonlocal mode, trans_t0, trans_dur, trans_q_start, trans_q_goal
        q_start = arm.read_joints()
        q_goal = clamp_to_limits(q_prev.copy())
        T_s = kine.fk(q_start)
        T_g = kine.fk(q_goal)
        d_lin = float(np.linalg.norm(T_g.translation - T_s.translation))
        d_rot = float(np.linalg.norm(so3_log(T_g.rotation @ T_s.rotation.T)))
        dur = max(d_lin / args.trans_linear, d_rot / args.trans_angular)
        dur = float(min(max(dur, args.trans_min_dur), args.trans_max_dur))
        trans_q_start, trans_q_goal = q_start, q_goal
        trans_dur, trans_t0 = dur, time.monotonic()
        mode = "TRANSITION"
        if interp is not None:
            interp.begin_transition(q_start, q_goal, dur)
        print("[clutch] 状态1→2：轨迹规划（法兰 fk/so3_log 限速 + 关节空间 smoothstep）")
        print(f"[clutch]   真机 q_start=[{', '.join(f'{v:+.3f}' for v in q_start)}]")
        print(f"[clutch]   仿真 q_goal =[{', '.join(f'{v:+.3f}' for v in q_goal)}]")
        print(f"[clutch]   末端位移 {d_lin:.3f} m / 旋转 {math.degrees(d_rot):.1f}° → 时长 {dur:.1f} s（缓慢）")

    try:
        while (viewer is None) or viewer.is_running():
            # 插补线程异常（CAN 写入失败等）→ 停止整个遥操，走 finally 清理。
            if interp is not None and interp.error is not None:
                raise RuntimeError(f"插补线程异常：{interp.error}")

            # --- 键盘：状态切换离合 / 锁定 / 复位 / 急停 / 位移 / 姿态 ---
            if kb is not None:
                t_now = time.monotonic()
                keys = kb.read_keys()
                # 空格 = 状态切换（上升沿触发，去抖）：状态1「仅仿真」↔ 状态2「真机跟随」。
                if " " in keys:
                    if not space_pressed:
                        space_pressed = True
                        space_seen = t_now
                        if mode == "SIM":
                            if arm is not None and not estop:
                                begin_transition()
                            elif not estop:
                                mode = "FOLLOW"
                                print("[clutch] 状态1→2：离合开启（纯仿真，无真机直接跟随）")
                            else:
                                print("[clutch] 急停中，无法开启离合")
                        elif mode == "FOLLOW":
                            mode = "SIM"
                            print("[clutch] 状态2→1：真机停止跟随（仅仿真跑，真机冻结）")
                        elif mode == "TRANSITION":
                            mode = "SIM"
                            print("[clutch] 取消过渡：回到状态1（仅仿真跑，真机冻结）")
                    else:
                        space_seen = t_now
                elif space_pressed and (t_now - space_seen) > CLUTCH_HOLDOFF:
                    space_pressed = False
                for key in keys:
                    if key == " ":
                        continue
                    elif key == "esc":
                        estop = True
                        mode = "SIM"
                        if interp is not None:
                            interp.estop()
                        if arm is not None:
                            arm.emergency_stop()
                        print("[estop] 急停（回到状态1，真机停止）")
                    elif mode == "TRANSITION":
                        continue            # 过渡期间冻结位置/姿态/锁定/复位输入
                    elif key == "1":
                        lock_pos = not lock_pos
                        print(f"[lock] 位置{'锁定' if lock_pos else '解锁'}")
                    elif key == "2":
                        lock_att = not lock_att
                        print(f"[lock] 姿态{'锁定' if lock_att else '解锁'}")
                    elif key in KEYMAP:
                        if not lock_pos:
                            axis_name, sign = KEYMAP[key]
                            p_target = p_target + AXES[axis_name] * (sign * key_lin)
                    elif key in ROTKEYMAP:
                        # 键盘旋转：绕 base 轴左乘小增量（无 IMU 接管的纯键盘版本，两状态都生效）。
                        if not lock_att:
                            axis_name, sign = ROTKEYMAP[key]
                            R_target = _exp_so3(AXES[axis_name] * (sign * key_rot)) @ R_target
                    elif key == "e":
                        gripper_w = min(gripper_w + gripper_step, gripper_max)
                    elif key == "q":
                        gripper_w = max(gripper_w - gripper_step, 0.0)
                    elif key == "[":
                        key_lin *= 0.5
                        key_rot *= 0.5
                        gripper_step *= 0.5
                    elif key == "]":
                        key_lin *= 2.0
                        key_rot *= 2.0
                        gripper_step *= 2.0
                    elif key == "h":
                        p_target = p_home.copy()
                        R_target = R_home.copy()
                        p_cur = p_home.copy()
                        R_cur = R_home.copy()
                        q_prev = home_q.copy()
                        estop = False
                        print("[reset] 位移 + 姿态回到 home")

                # 夹爪真机下发：开度变化时下发一次（与 120 Hz 关节线程共用 CAN 写锁）。
                if arm is not None and not estop and gripper_w != gripper_sent:
                    arm.gripper_ctrl(gripper_w)
                    gripper_sent = gripper_w

            # --- 平滑轨迹（过渡期间冻结仿真）---
            if not estop and mode != "TRANSITION":
                step_toward()

            # --- Pinocchio IK（法兰系；尽力跟随；过渡期间冻结）---
            if mode != "TRANSITION":
                T_cur = pin.SE3(R_cur, p_cur)
                q, ok, res = kine.ik(q_prev, T_cur, damping=args.ik_damping, locked_joints=locked_joints)
                q_prev = clamp_to_limits(q)

            # --- MuJoCo（数字孪生）---
            data.qpos[:6] = np.clip(q_prev, qmin, qmax)
            if model.nq > 6:
                data.qpos[6] = +gripper_w * 0.5   # finger1: axis +Z
                data.qpos[7] = -gripper_w * 0.5   # finger2: axis -Z，对称开合
            if model.nmocap > 0:
                data.mocap_pos[0] = p_target
                data.mocap_quat[0] = _mat_to_quat_wxyz(R_target)
            mujoco.mj_forward(model, data)

            # --- 真机下发：交给独立 120 Hz 插补线程（SIM 锁定 / TRANSITION smoothstep / FOLLOW 平滑）---
            now = time.monotonic()
            if interp is not None:
                if mode == "TRANSITION" and now - trans_t0 >= trans_dur:
                    interp.reset_smoother(trans_q_goal)
                    mode = "FOLLOW"
                    print("[clutch] 运行完成 → 状态2（真机跟随仿真，已使能）")
                interp.update(q_prev, mode, estop)

            if viewer is not None:
                viewer.sync()

            if now - last_status >= 1.0:
                last_status = now
                dev = math.degrees(_rot_angle(R_cur, R_home))
                line = (f"mode={mode:<11} "
                        f"pos_lock={'ON' if lock_pos else 'OFF'} att_lock={'ON' if lock_att else 'OFF'} "
                        f"pos=({p_cur[0]:+.3f},{p_cur[1]:+.3f},{p_cur[2]:+.3f}) "
                        f"gripper={gripper_w * 1000:4.0f}mm "
                        f"dev={dev:+6.1f}° ik={'ok' if ok else 'LIMIT'} res={res:.4f}")
                if mode == "TRANSITION":
                    line += f" | 过渡进度 {min(1.0, (now - trans_t0) / trans_dur) * 100:3.0f}%"
                if arm is not None:
                    pr, rpr = arm.read_end_pose()
                    line += (f" | real pos=({pr[0]:+.3f},{pr[1]:+.3f},{pr[2]:+.3f}) "
                             f"rpy=({rpr[0]:+6.1f},{rpr[1]:+6.1f},{rpr[2]:+6.1f})°")
                print(line)

            tick += 1
            if args.steps and tick >= args.steps:
                break
    except KeyboardInterrupt:
        # Ctrl-C：真机平滑回 home → 锁定（保持使能）→ 退出程序。
        print("\n[ctrl-c] 收到中断，机械臂自动回零…")
        if kb is not None:
            kb.stop()
        if arm is not None and interp is not None and not estop:
            try:
                q_start = arm.read_joints()
                q_goal = clamp_to_limits(home_q.copy())
                T_s = kine.fk(q_start)
                T_g = kine.fk(q_goal)
                d_lin = float(np.linalg.norm(T_g.translation - T_s.translation))
                d_rot = float(np.linalg.norm(so3_log(T_g.rotation @ T_s.rotation.T)))
                dur = max(d_lin / args.trans_linear, d_rot / args.trans_angular)
                dur = float(min(max(dur, args.trans_min_dur), args.trans_max_dur))
                print(f"[ctrl-c] 回零过渡：末端位移 {d_lin:.3f} m / 旋转 "
                      f"{math.degrees(d_rot):.1f}° → 时长 {dur:.1f} s")
                interp.begin_transition(q_start, q_goal, dur)
                t0 = time.monotonic()
                # 等 smoothstep 走完（+0.2s 余量确保终点帧已下发、锁定到位）。
                while time.monotonic() - t0 < dur + 0.2:
                    time.sleep(0.05)
                interp.close()                 # 先停下发线程，再断 CAN，避免写已断开端口
                arm.lock_and_disconnect()      # 只断 CAN，不失能 → 真机锁定在 home
                graceful_shutdown = True
                print("[ctrl-c] 已回到 home，锁定真机（保持使能），断开 CAN，程序退出")
            except Exception as exc:
                print(f"[ctrl-c] 回零失败（{type(exc).__name__}: {exc}），按默认失能退出")
        elif arm is not None and estop:
            print("[ctrl-c] 当前为急停状态，跳过回零，按默认失能退出")
    except (RuntimeError, ValueError) as exc:
        print(f"[error] {exc}")
        return 1
    finally:
        if interp is not None:
            interp.close()
        if kb is not None:
            kb.stop()
        if arm is not None:
            if graceful_shutdown:
                pass  # Ctrl-C 回零锁定已断开（保持使能），不再失能
            else:
                arm.close()
                print("[real arm] motors disabled")
        if viewer is not None:
            viewer.close()

    q_final = np.asarray(data.qpos[:6])
    print(f"\n[tick {tick}] final q=[{', '.join(f'{v:+.3f}' for v in q_final)}] "
          f"{'IN-LIMITS' if np.all(q_final >= qmin - 1e-6) and np.all(q_final <= qmax + 1e-6) else 'OUT-OF-LIMITS'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
