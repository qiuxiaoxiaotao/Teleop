#!/usr/bin/env python3
"""PiPER 实体臂诊断（纯 CAN，不依赖手柄）。

顺序：连端口 → 读初始使能状态 → 读关节反馈 → 发 EnableArm → 读使能状态
      → 切 CAN+MOVEJ 模式 → 试动 j4 +3° 并逐拍读回 → 急停+失能+断开。

用法：
    env -u LD_LIBRARY_PATH -u PYTHONPATH .venv-piper/bin/python diag_piper.py can0

安全：只试动 j4（腕滚转，量程 ±100°，当前≈0°）+3°，幅度很小。若臂意外动起来，
直接 Ctrl+C（脚本 finally 里急停+失能）。
"""
import sys
import time


def _joint_list(js):
    return [js.joint_1, js.joint_2, js.joint_3, js.joint_4, js.joint_5, js.joint_6]


def main():
    can = sys.argv[1] if len(sys.argv) > 1 else "can0"
    from piper_sdk import C_PiperInterface_V2

    iface = C_PiperInterface_V2(can_name=can)
    iface.ConnectPort()
    print(f"[ok] 已连接 {can}")

    # 先恢复急停：上次退出/急停会用 EmergencyStop(0x01) 把臂留在急停态，
    # 若不恢复，ModeCtrl 切不进 CAN 控制、JointCtrl 不生效。
    iface.EmergencyStop(0x02)
    print("[0] 已发送 EmergencyStop(0x02) 恢复急停")

    print("[1] 连接后立即读使能状态（driver_enable_status）:")
    print("    ", iface.GetArmEnableStatus())

    print("[2] 当前关节反馈 (0.001deg):")
    cur = _joint_list(iface.GetArmJointMsgs().joint_state)
    print("    ", cur)

    print("[3] 发 EnableArm(7)，连发 2s 后读使能状态:")
    for _ in range(13):
        iface.EnableArm(7)
        time.sleep(0.15)
    print("    ", iface.GetArmEnableStatus())

    print("[4] 切 CAN 控制 + MOVE J:")
    iface.ModeCtrl(ctrl_mode=0x01, move_mode=0x01)
    time.sleep(0.3)

    cur = _joint_list(iface.GetArmJointMsgs().joint_state)
    tgt = cur.copy()
    tgt[3] += 3000  # j4 +3° (单位 0.001deg)
    print(f"[5] 试动 j4 +3°：{cur}  ->  {tgt}")
    for i in range(6):
        iface.JointCtrl(*[int(v) for v in tgt])
        time.sleep(0.5)
        now = _joint_list(iface.GetArmJointMsgs().joint_state)
        print(f"    t={0.5 * (i + 1):.1f}s -> {now}")

    print("[6] 急停 + 失能 + 断开")
    iface.EmergencyStop(0x01)
    time.sleep(0.2)
    iface.DisableArm(7)
    iface.DisconnectPort()
    print("done")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[interrupt] 已中断")
    except Exception as e:
        print(f"\n[error] {type(e).__name__}: {e}")
