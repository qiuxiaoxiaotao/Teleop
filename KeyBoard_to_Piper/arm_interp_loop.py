#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立关节插补 + 下发线程（默认 120 Hz）。

主循环（IMU/画面帧率，约 60~200 Hz）只负责算 IK 目标、推进状态机；关节插补
（FOLLOW 一阶低通+限速 / TRANSITION smoothstep / SIM 保持）与真机下发全部在这个
线程里按固定 120 Hz 完成，与主循环节拍解耦。这样真机收到的关节轨迹节拍稳定、
插补点更密，末端更顺滑（原来 ``--cmd-hz=30`` 在主循环里下发，实际只有 ~30 Hz）。

只有本线程调用 ``arm.send``，不会与主循环并发写 CAN。``send`` 与 ``estop``/目标
更新用同一把锁串行化：``estop()`` 返回后不会再有任何位置帧下发。线程异常时停止
下发并置 ``error``，由主循环检查后走清理流程。
"""

from __future__ import annotations

import threading
import time

import numpy as np

from piper_pinocchio import clamp_to_limits  # noqa: E402  (同目录)


class JointCmdSmoother:
    """关节空间执行轨迹平滑：一阶低通 + 单关节速率限幅（抑制末端抖动）。

    上游 IMU/AHRS 噪声或 IK 每拍重解会让 ``q_target`` 高频突跳；直接在关节空间对
    **下发真机的指令**做 (1) 时间常数 ``tau`` 的一阶低通、(2) 单关节速率 ``dq_max``
    限幅，保证真机收到的目标轨迹连续、有界。由插补线程按固定节拍调用，时间戳用
    ``time.monotonic()``。
    """

    def __init__(self, q0, tau: float = 0.08, dq_max: float = 1.0) -> None:
        self.tau = float(tau)
        self.dq_max = float(dq_max)          # rad/s, 单关节指令最大速率
        self.q_cmd = np.asarray(q0, dtype=float).copy()
        self._last_t = None

    def reset(self, q) -> None:
        """把当前指令快照到 ``q``（进入 FOLLOW / 过渡完成时对齐真机当前位置）。"""
        self.q_cmd = np.asarray(q, dtype=float).copy()
        self._last_t = None

    def update(self, q_target, t: float) -> np.ndarray:
        q_target = np.asarray(q_target, dtype=float)
        if self._last_t is None:
            self.q_cmd = q_target.copy()
            self._last_t = float(t)
            return self.q_cmd.copy()
        dt = max(float(t) - self._last_t, 1e-4)
        self._last_t = float(t)
        # 1) 一阶低通（连续时间常数 tau；tau=0 -> alpha=1，退化为不低通）
        alpha = dt / (self.tau + dt)
        q_lp = self.q_cmd + alpha * (q_target - self.q_cmd)
        # 2) 单关节速率限幅
        lim = self.dq_max * dt
        dq = np.clip(q_lp - self.q_cmd, -lim, lim)
        self.q_cmd = self.q_cmd + dq
        return self.q_cmd.copy()


class ArmInterpLoop:
    """固定频率（默认 120 Hz）的关节插补与真机下发线程。

    主循环通过 ``update()`` 每拍推送最新 IK 目标 + 状态机；``begin_transition()``
    注入过渡轨迹参数；``reset_smoother()`` 在过渡完成时对齐平滑器起点。
    """

    def __init__(self, arm, q0, qmin, qmax, hz: float = 120.0,
                 tau: float = 0.08, dq_max: float = 1.0, no_smooth: bool = False) -> None:
        self.arm = arm
        self.qmin = np.asarray(qmin, dtype=float).copy()
        self.qmax = np.asarray(qmax, dtype=float).copy()
        self.hz = float(hz)
        self.period = 1.0 / self.hz
        self.no_smooth = bool(no_smooth)
        self._lock = threading.RLock()
        self._mode = "SIM"
        self._q_target = clamp_to_limits(np.asarray(q0, dtype=float))
        self._estop = False
        self._trans_q_start = None
        self._trans_q_goal = None
        self._trans_t0 = 0.0
        self._trans_dur = 0.0
        self._last_q = clamp_to_limits(np.asarray(q0, dtype=float))  # 最后下发（SIM 保持用）
        self._smoother = JointCmdSmoother(q0, tau=tau, dq_max=dq_max)
        self._error = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="piper-interp-120hz", daemon=True)
        self._sent = 0
        self._missed = 0
        self._first_send = None
        self._last_send = None

    # ---- 主循环侧接口（线程安全）----
    def start(self) -> None:
        self._thread.start()

    def update(self, q_target, mode: str, estop: bool = False) -> None:
        """主循环每拍推送最新 IK 目标、状态机与急停标志。"""
        with self._lock:
            self._q_target = clamp_to_limits(np.asarray(q_target, dtype=float))
            self._mode = mode
            self._estop = self._estop or bool(estop)

    def begin_transition(self, q_start, q_goal, dur: float) -> None:
        """注入「真机当前 → 仿真当前」的 smoothstep 过渡轨迹参数。"""
        with self._lock:
            self._trans_q_start = clamp_to_limits(np.asarray(q_start, dtype=float))
            self._trans_q_goal = clamp_to_limits(np.asarray(q_goal, dtype=float))
            self._trans_t0 = time.monotonic()
            self._trans_dur = float(dur)
            self._mode = "TRANSITION"

    def reset_smoother(self, q) -> None:
        """过渡完成时把平滑器起点对齐到终点（真机此刻在该位置）。"""
        with self._lock:
            self._smoother.reset(clamp_to_limits(np.asarray(q, dtype=float)))

    def estop(self) -> None:
        """立即停止下发：与 ``send`` 串行化，返回后不再有任何位置帧发出。"""
        with self._lock:
            self._estop = True

    @property
    def last_q(self) -> np.ndarray:
        with self._lock:
            return self._last_q.copy()

    @property
    def error(self) -> str | None:
        with self._lock:
            return self._error

    @property
    def stats(self) -> tuple[int, float, int]:
        """(sent 帧数, 平均 Hz, 错过周期数)。"""
        with self._lock:
            elapsed = (self._last_send - self._first_send
                       if (self._sent > 1 and self._first_send is not None) else 0.0)
            hz = (self._sent - 1) / elapsed if elapsed > 0 else 0.0
            return self._sent, hz, self._missed

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

    # ---- 线程内部 ----
    def _compute(self, now: float):
        """按当前状态机算出本拍要下发的关节角（调用方须持锁）。"""
        if self._estop:
            return None
        if self._mode == "SIM":
            # 状态1「真机不动」：主动伺服锁定到最后下发位置（真机不跟随仿真 q_prev）。
            # 用 last_q 而非 read_joints()，避免 120 Hz 下每拍阻塞读关节反馈。
            return self._last_q.copy()
        if self._mode == "TRANSITION" and self._trans_q_start is not None \
                and self._trans_q_goal is not None and self._trans_dur > 0:
            s = (now - self._trans_t0) / self._trans_dur
            if s >= 1.0:
                return self._trans_q_goal.copy()   # 持续发终点，等主循环翻 FOLLOW 并对齐平滑器
            ss = s * s * (3.0 - 2.0 * s)           # smoothstep 缓起缓停
            return clamp_to_limits(self._trans_q_start
                                   + (self._trans_q_goal - self._trans_q_start) * ss)
        if self._mode == "FOLLOW":
            if self.no_smooth:
                return self._q_target.copy()
            return self._smoother.update(self._q_target, now).copy()
        return None

    def _run(self) -> None:
        try:
            deadline = time.monotonic()
            while not self._stop.is_set():
                now = time.monotonic()
                with self._lock:
                    q_cmd = self._compute(now)
                    if q_cmd is not None:
                        self.arm.send(q_cmd)
                        self._last_q = np.asarray(q_cmd, dtype=float).copy()
                        self._sent += 1
                        if self._first_send is None:
                            self._first_send = now
                        self._last_send = now
                deadline += self.period
                # 错过节拍不补发（避免命令堆积）；晚到也不压缩补拍。
                finished = time.monotonic()
                if deadline <= finished:
                    missed = int((finished - deadline) / self.period) + 1
                    deadline += missed * self.period
                    with self._lock:
                        self._missed += missed
                deadline = max(deadline, now + self.period)
                wait = deadline - time.monotonic()
                if wait > 0:
                    self._stop.wait(wait)
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self._error = f"{type(exc).__name__}: {exc}"
                self._estop = True
            try:
                self.arm.emergency_stop()
            except Exception:  # noqa: BLE001
                pass
