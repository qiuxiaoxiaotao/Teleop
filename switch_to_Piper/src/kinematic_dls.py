"""
PiPER 机械臂逆解（解耦：位置数值 IK + 腕部直接映射，基于 pinocchio 核心，不依赖 casadi）。

原项目 ``kinematic_pin.py`` 用 casadi + ipopt 解 6 维全位姿逆解，但 PyPI 的 pinocchio
wheel 没有 ``pinocchio.casadi`` 绑定；且 PiPER 的 home 位形（夹爪朝前略上，rpy 俯仰约
85°，接近 gimbal lock）下关节 4 与关节 6 轴近似共线，是一个腕部奇异点，全 6 维位姿 IK
会在此翻腕/翻肘。

这里改成解耦方案，天然规避奇异：
    - joint1 / joint2 / joint3 用 pinocchio 的 3×3 位置雅可比做 Gauss-Newton，解末端
      位置（reach/pan/height），良态、无翻转。
    - joint4 / joint6 共线 = 夹爪滚转(roll)，joint5 = 夹爪俯仰(pitch)，按手柄姿态直接
      映射，不再做姿态逆解。

接口与原 ``Arm_IK`` 保持一致：
    - get_fk(q) -> xyz_rpy(6)
    - get_ik_solution(x, y, z, roll, pitch, yaw) -> 6 关节角(rad)
    - joint_limits

注意：pinocchio 3.9 (cmeel) 的 ``ReferenceFrame.WORLD`` 对 joint1 的线速度分量返回 0
（bug），这里统一使用 ``ReferenceFrame.LOCAL``。
"""
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation as R


class Arm_IK:
    """基于 pinocchio 的 PiPER 解耦逆解（锁定夹爪 joint7/joint8，只解 6 个臂关节）。"""

    def __init__(self, urdf_path=None, damping=1e-3, max_iter=60, tol=1e-8,
                 max_step=0.3, wrist_pitch_limit=1.2, reach_tol=0.01):
        self.robot = pin.RobotWrapper.BuildFromURDF(urdf_path)

        # 锁定夹爪两个棱柱关节，得到 6 自由度 reduced 模型
        self.reduced_robot = self.robot.buildReducedRobot(
            list_of_joints_to_lock=["joint7", "joint8"],
            reference_configuration=np.zeros(self.robot.model.nq),
        )
        self.model = self.reduced_robot.model

        # 在 joint6 末端挂一个 ee 坐标系（与原项目一致）
        self.model.addFrame(
            pin.Frame(
                "ee",
                self.model.getJointId("joint6"),
                pin.SE3(pin.Quaternion(1, 0, 0, 0), np.array([0.0, 0.0, 0.0])),
                pin.FrameType.OP_FRAME,
            )
        )
        self.data = self.model.createData()
        self.ee_frame_id = self.model.getFrameId("ee")

        self.joint_limits = list(zip(
            self.model.lowerPositionLimit.tolist(),
            self.model.upperPositionLimit.tolist(),
        ))

        self.damping = damping
        self.max_iter = max_iter
        self.tol = tol
        self.max_step = max_step
        self.wrist_pitch_limit = wrist_pitch_limit  # joint5 俯仰限位(rad)，取物理限位附近 1.2≈69°
        self.reach_tol = reach_tol                  # 位置不可达判定阈值(m)
        self._q_warm = np.zeros(self.model.nq)  # 逆解热启动初值

    def get_fk(self, q):
        """关节角 -> 末端位姿 xyz_rpy(6)。q 可为长度 nq 的数组。"""
        pin.framesForwardKinematics(self.model, self.data, q)
        frame = self.data.oMf[self.ee_frame_id]
        return np.concatenate([frame.translation, pin.rpy.matrixToRpy(frame.rotation)])

    def get_ik_solution(self, x, y, z, roll, pitch, yaw):
        """目标末端位姿 -> 6 关节角(rad)。

        位置由 joint1/2/3 的数值 IK 解出（LOCAL 帧，3×3 良态）；姿态由腕关节
        joint5(俯仰) / joint6(滚转) 直接映射，yaw 保持中性（跟随手臂摆臂）。
        """
        lo = self.model.lowerPositionLimit
        hi = self.model.upperPositionLimit

        q = self._q_warm.astype(float).copy()
        q_pos_prev = q[:3].copy()  # 上次位置链（目标不可达时保持，避免跳变）

        # ---- 腕部直接映射（先定腕，位置 IK 再据此把末端放到目标点）----
        # 这里 roll/pitch 是"夹爪期望滚转/俯仰角"（相对手臂中性位形，已由上层缩放）。
        # joint4 / joint6 共线 = 滚转，joint5 = 俯仰；滚转放 joint6，joint4 保持中性。
        # 注意：本臂腕部非球形，joint5 俯仰会带动末端位置（约 ±0.04~0.07m），但位置
        # IK（joint1/2/3）会据此补偿；仅个别工作空间边角目标可能不可达，由下方
        # 不可达保护（保持上次位置链）兜底。俯仰上限取物理限位附近，允许完整俯仰。
        q[3] = 0.0
        q[4] = np.clip(pitch, -self.wrist_pitch_limit, self.wrist_pitch_limit)
        q[5] = np.clip(roll, lo[5], hi[5])

        # ---- 位置 IK：只解 joint1/2/3，使 ee 位置到 (x, y, z) ----
        p_target = np.array([x, y, z])
        mu = self.damping
        err_norm = float("inf")
        for _ in range(self.max_iter):
            pin.framesForwardKinematics(self.model, self.data, q)
            oMf = self.data.oMf[self.ee_frame_id]

            # 位置误差转到 LOCAL 帧（WORLD 帧雅可比在此版本有 bug）
            err = oMf.rotation.T @ (p_target - oMf.translation)
            err_norm = float(np.linalg.norm(err))
            if err_norm < self.tol:
                break

            J = np.asarray(
                pin.computeFrameJacobian(
                    self.model, self.data, q, self.ee_frame_id,
                    pin.ReferenceFrame.LOCAL,
                )[:3, :3],
                dtype=float,
            )
            H = J.T @ J + mu * np.eye(3)
            dq = np.linalg.solve(H, J.T @ err)
            dq = np.clip(dq, -self.max_step, self.max_step)
            q[:3] = np.clip(q[:3] + dq, lo[:3], hi[:3])

        # 不可达保护：目标超出可达区时（过低/过近/腕部俯仰过大），保持上次位置
        # 链而不是跳到关节限位，避免机械臂"嗖"一下甩到顶。
        if err_norm > self.reach_tol:
            q[:3] = q_pos_prev

        self._q_warm = q
        return q
