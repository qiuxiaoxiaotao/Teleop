#!/usr/bin/env python3
"""Switch Joy-Con 右手柄遥操 PiPER 机械臂（MuJoCo 仿真 + 可选实体臂数字孪生）。

运行（先确认右手柄已通过蓝牙连上电脑）：
    # 纯仿真
    env -u LD_LIBRARY_PATH -u PYTHONPATH .venv-piper/bin/python joycon_mujoco.py

    # 仿真 + 实体臂 + AGX 夹爪（同步）
    env -u LD_LIBRARY_PATH -u PYTHONPATH .venv-piper/bin/python joycon_mujoco.py \
        --can can0 --gripper

控制方案：
    摇杆 前推/后拉 → 末端 向前/向后
    摇杆 左/右     → 左右摆臂
    X / B         → 末端 向上/向下
    Y 长按        → 夹爪慢慢合上
    A 长按        → 夹爪慢慢张开
    晃动手柄      → 夹爪姿态 roll/pitch
    R             → 复位（回到程序启动时的初始位姿）

实体臂模式（--can）：连接→使能后需在终端回车确认才开始跟随；一次 Ctrl+C 会先
回零并锁定实体臂（保持使能、不会软掉）再退出，异常则急停+失能。
"""
import argparse
import os
import time

# 构造控制器前设置 ROS_PACKAGE_PATH，让 pinocchio / yourdfpy 能解析
# package://piper_description/meshes/*.STL（符号链接已指向 piper/meshes）。
_HERE = os.path.dirname(os.path.realpath(__file__))
os.environ["ROS_PACKAGE_PATH"] = os.path.join(_HERE, "ros_packages")

from src.joycon_pin import JoyconPiperController, FixedAxesJoyconRobotics  # noqa: E402


def get_current_path():
    return os.path.dirname(os.path.realpath(__file__))


def parse_args():
    p = argparse.ArgumentParser(description="Joy-Con 遥操 PiPER 臂（仿真 + 可选实体臂）")
    p.add_argument("--can", default=None, metavar="IFACE",
                   help="实体臂 CAN 接口名（如 can0）。缺省 = 纯仿真，不连实体臂。")
    p.add_argument("--gripper", action="store_true",
                   help="同时驱动实体 AGX 夹爪（Y/A 开合 → CAN 0x159）。")
    p.add_argument("--gripper-max-width", type=float, default=0.1, metavar="M",
                   help="AGX 夹爪最大开度（m），默认 0.1。")
    p.add_argument("--gripper-force", type=float, default=1.0, metavar="N",
                   help="AGX 夹持力（N），默认 1.0。")
    p.add_argument("--gripper-invert", action="store_true",
                   help="夹爪方向反了时翻转开度映射。")
    p.add_argument("--max-joint-speed", type=float, default=30.0, metavar="DEG_S",
                   help="实体臂单关节速度上限（°/s），默认 30。")
    return p.parse_args()


def main():
    args = parse_args()
    urdf_path = os.path.join(get_current_path(), "piper/piper.urdf")
    mesh_path = os.path.join(get_current_path(), "piper/meshes/")

    joycon = None
    real_arm = None
    locked = False
    try:
        print("连接右手柄 (Joy-Con R)...")
        joycon = FixedAxesJoyconRobotics("right", dof_speed=[2, 2, 2, 1, 1, 1])

        print("启动 PiPER MuJoCo 仿真...")
        controller = JoyconPiperController(
            urdf_path, mesh_path, "/base_link", "link6",
            joycon=joycon, visualization_backend="mujoco", real_arm=None,
        )

        if args.can:
            from src.piper_real import PiperRealArm
            print(f"连接实体 PiPER 臂（can={args.can}）并使能...")
            real_arm = PiperRealArm(
                can_name=args.can,
                max_joint_speed_deg_s=args.max_joint_speed,
                gripper_max_width_m=args.gripper_max_width,
                gripper_force_n=args.gripper_force,
                gripper_invert=args.gripper_invert,
                enable_gripper=args.gripper,
            )
            print("\n实体臂已使能。仿真窗口应已打开，当前停在 home 位姿。")
            print("按回车开始跟随 —— 之后 Joy-Con 一动，实体臂与仿真同步运动。")
            print("（随时 Ctrl+C 退出：一次 Ctrl+C 先回零并锁定实体臂、不会软掉，再退出。）")
            input()
            controller.real_arm = real_arm
            print("开始跟随。")

        print(
            "控制：摇杆 前/后=伸缩 左/右=摆臂，X/B=上下，"
            "Y/A=夹爪 合/开，晃动=夹爪姿态，R=复位回初始位姿"
        )

        t_last = time.time()
        while True:
            controller.update()
            if time.time() - t_last >= 0.5:
                xyz = controller.xyz_rpy[:3]
                j = [f"{a * 57.2958:+.0f}" for a in controller.joint_angles]
                print(
                    f"末端 xyz=[{xyz[0]:.3f} {xyz[1]:.3f} {xyz[2]:.3f}] "
                    f"关节°=[{' '.join(j)}] "
                    f"夹爪 {controller.gripper_state:5.1f}%"
                )
                if real_arm is not None:
                    jr = [f"{a * 57.2958:+.0f}" for a in real_arm.read_joints()]
                    print(f"  真机关节°=[{' '.join(jr)}]")
                t_last = time.time()
            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n收到 Ctrl+C。")
        if real_arm is not None:
            try:
                real_arm.go_home_and_lock()
                locked = True
            except KeyboardInterrupt:
                print("回零被再次中断，转为急停并失能。")
        else:
            print("（纯仿真，直接退出。）")
    except Exception as e:
        print(f"\n运行出错: {e}")
    finally:
        if real_arm is not None and not locked:
            try:
                real_arm.emergency_stop()
            except Exception:
                pass
            try:
                real_arm.close()
            except Exception:
                pass
            print("实体臂已急停并失能。")
        if joycon is not None:
            try:
                joycon.disconnect()
            except Exception:
                pass
        print("已结束。")


if __name__ == "__main__":
    main()
