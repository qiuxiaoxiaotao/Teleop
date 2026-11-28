# KeyBoard_to_Arm —— 键盘遥操 Piper 机械臂（位移 + 姿态 + 夹爪，MuJoCo 数字孪生）

## 摘要

本项目是从 `CyperstereoSDK/arm/mujoco_sim/piper_umi_attitude.py` 抽出的**独立键盘遥操工程**，只保留「键盘控制机械臂位移/姿态/夹爪 + MuJoCo 可视化」，去掉了 IMU/UMI Fusion 与手持夹爪。通过键盘控制松灵 Piper 六轴机械臂的末端位移、姿态与夹爪开合，并用 MuJoCo 数字孪生实时同步显示。目的是提供一个不依赖 IMU/UMI 融合与手持夹爪的轻量遥操入口，让使用者在纯仿真里先验证动作、再一键切到真机跟随。意义在于把「键盘指令 → SE3 目标 → 平滑 → 逆解 → 真机/仿真」的完整闭环收敛到一套代码里，显著降低真机联调与标定风险、提升日常操作效率。

## 硬件准备

- **机械臂本体**：松灵（AgileX）Piper 六轴机械臂 + 电源（纯仿真模式可不接）。
- **控制电脑**：带键盘；MuJoCo 原生窗口需要图形环境（X11 / Wayland，或 EGL 离屏），无显示器时可加 `--no-viewer` 跑 headless。
- **CAN 通信链路（真机模式必需）**：CANable / USB-CAN 适配器，接口名 `can0`，波特率 **1 Mbps**（`piper_sdk` + `python-can` 直驱）。
- **末端夹爪（可选）**：电动夹爪，行程上限约 0.05 m（`--gripper-max`）。
- **参考位姿文件**：`home_q.json` 保存真机锚定的 home 关节角，无真机时使用内置默认值 `[0, 0.7, -0.62, 0, 0, 0]`。

> 说明：控制的末端参考点是**法兰 / link6（末端）**，不是夹爪 TCP；home / 位移 / 姿态 / IK 均在法兰系。默认不冻结任何关节，如需冻结用 `--lock-joints 3`（3 = joint4 / 电机4）。

## 环境配置

依赖 conda 环境 **`piper_pinocchio`**，脚本会自动切换到该环境并清空 `PYTHONPATH`（避免 ROS-humble 的 pinocchio 冲突），无需手动激活。

- Python 包：`mujoco`、`pinocchio`、`numpy`
- 真机模式另需：`piper_sdk`（pip 版）、`python-can`
- 可视化 viewer 需 `glfw`（`pip install glfw`，或加 `--no-viewer` 跑 headless）

关键文件：

| 文件 | 作用 |
|---|---|
| `keyboard_arm.py` | 主程序：键盘 → SE3 目标 → 平滑 → Pinocchio IK → MuJoCo（+ 可选真机 + 夹爪开合） |
| `piper_pinocchio.py` | modified-DH → Pinocchio 模型，FK/IK（法兰系） |
| `piper_arm.py` | 真机薄封装（piper_sdk：使能 / 下发关节角 / 夹爪开合 / 读回 / 急停），无 imufusion |
| `arm_interp_loop.py` | 120 Hz 关节插补 + 下发线程（SIM 锁定 / TRANSITION smoothstep / FOLLOW 平滑） |
| `keyboard_input.py` | 非阻塞原始终端读键 |
| `piper_h.xml` / `meshes/` | MuJoCo 模型（Piper 6 轴 + 夹爪孪生 + 目标 ghost 标记）及 STL 网格 |

## 启动流程

```bash
cd ~/Teleop/KeyBoard_to_Arm

./keyboard_arm.py                       # 键盘 + MuJoCo（纯仿真，预览）
./keyboard_arm.py --can can0            # + 真机同步（真机为主锚定 home）
./keyboard_arm.py --no-viewer --steps 600   # headless 冒烟测试
```

真机模式需先配置 CAN 接口：

```bash
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0   # 应为 ERROR-ACTIVE
```

启动流程：切到 `piper_pinocchio` 环境 → 清空 `PYTHONPATH` → 加载 MuJoCo 模型与 Pinocchio 模型 →（真机模式）连接 CAN 并使能 6 电机 → 打开 MuJoCo 窗口 → 进入控制循环。终端每秒刷新一行状态（模式 / IK 状态 / 末端位姿等）。

## 控制说明

### 键位映射

| 按键 | 功能 |
|---|---|
| `w` / `s` | base 系 ±X 位移 |
| `a` / `d` | base 系 ±Y 位移 |
| `r` / `f` | base 系 ±Z 位移 |
| `j` / `l` | 绕 X 轴旋转（roll） |
| `i` / `k` | 绕 Y 轴旋转（pitch） |
| `u` / `o` | 绕 Z 轴旋转（yaw） |
| `e` / `q` | 夹爪 开 / 合（真机 + MuJoCo 孪生） |
| `空格` | 离合切换（SIM 仅仿真预览 / FOLLOW 真机跟随） |
| `1` / `2` | 锁定 位置 / 姿态 |
| `h` | 复位到 home |
| `esc` | 急停 |
| `[` / `]` | 调小 / 调大 步长 |

### 状态机

```
SIM（默认）── 空格 ──▶ TRANSITION（真机缓慢 smoothstep 到仿真当前）── 到达 ──▶ FOLLOW
   ▲                                                                          │
   └──────────────────────── 空格（或 esc 急停）───────────────────────────────┘
```

- **SIM**：只跑 MuJoCo 预览，键盘位移/姿态都生效，真机冻结在当前位姿。
- **FOLLOW**：真机跟随仿真（键盘位移 + 键盘姿态）。
- **TRANSITION**：真机按规划轨迹缓动（smoothstep 缓起缓停），期间键盘输入冻结。
- 纯仿真（无 `--can`）时，空格直接在 SIM / FOLLOW 之间切换，无过渡。

### 关键可调参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `--key-linear` | `0.002` | 键盘位移每键增量 (m) |
| `--key-angular` | `1.0` | 键盘旋转每键增量 (deg) |
| `--gripper-step` | `0.005` | 夹爪 `q`/`e` 每次按键开合增量 (m) |
| `--gripper-max` | `0.05` | 夹爪最大开度 (m)，真机行程上限 |
| `--lock-joints` | `""`（不冻结） | 冻结关节（0-indexed，逗号分隔）；`3` = joint4（电机4） |
| `--can` | `""`（仅仿真） | 真机 CAN 端口，如 `can0` |
| `--cmd-hz` | `120` | 真机插补/下发线程频率 (Hz) |
| `--ik-damping` | `1e-3` | Pinocchio IK 阻尼（避奇异） |
| `--max-linear` / `--max-angular` | `0.005` / `0.05` | 平滑平动/转动每 tick 步长上限 (m / rad) |
| `--smooth-tau` / `--smooth-dq` | `0.08` / `1.0` | 真机关节指令低通时间常数 (s) / 单关节限速 (rad/s) |
| `--no-smooth` | 关闭 | 禁用执行轨迹平滑（关节指令直通） |
| `--trans-linear` / `--trans-angular` | `0.03` / `0.25` | 过渡轨迹末端最大平动速度 (m/s) / 转动速度 (rad/s) |
| `--trans-min-dur` / `--trans-max-dur` | `1.0` / `10.0` | 过渡轨迹最短 / 最长时长 (s) |

## 常见问题

### 仿真在动，真机不动
- **原因**：默认状态是 `SIM`（仅仿真预览），真机被有意伺服锁定在 home，不跟随仿真。
- **排查**：看终端每秒刷新的状态行，`mode=SIM` 即属此情况。
- **解决**：按 `空格` 切到 `FOLLOW`（先经 TRANSITION 缓动过渡），状态行变为 `mode=FOLLOW` 后真机才跟随。

### 启动报 `error: conda env 'piper_pinocchio' 不存在`
- **原因**：缺少该 conda 环境。
- **解决**：创建环境并装齐依赖（mujoco、pinocchio、numpy；真机另需 piper_sdk、python-can）后再运行。

### import 时出现 ROS pinocchio 冲突
- **现象**：`ModuleNotFoundError: pinocchio.pinocchio_pywrap_default`，或加载到 `/opt/ros/humble/...` 的 pinocchio。
- **原因**：`PYTHONPATH` 里 ROS-humble 的 pinocchio 盖住了 conda 的。
- **解决**：脚本会自动切到 `piper_pinocchio` 并清空 `PYTHONPATH`，直接 `./keyboard_arm.py` 即可；若手动 import 遇到，先 `unset PYTHONPATH` 再运行。

### 真机不动，且启动打印 `[arm] WARN: 使能校验超时（3s）`
- **原因**：6 个电机没使能上。
- **排查/解决**：确认 CAN 接口已 up 且波特率正确（见下一条）；确认机械臂已上电；重新运行。

### 真机读不到位姿（没有 `[real arm] 末端位姿` 行）
- **原因**：CAN 收不到反馈（接口未配、波特率错或未上电）。
- **解决**：先配好 CAN（波特率以实际硬件为准，Piper 常见 1Mbps）：
  ```bash
  sudo ip link set can0 up type can bitrate 1000000
  ip -details link show can0   # 应为 ERROR-ACTIVE
  ```

### MuJoCo 窗口打开了，但按键盘没反应
- **原因**：键盘读取走的是**启动它的那个终端**的原始输入，MuJoCo 窗口会抢焦点。
- **解决**：把焦点切回启动命令的终端窗口再按键。

### viewer 打不开，报 `cannot open viewer`
- **原因**：缺 `glfw`。
- **解决**：`pip install glfw`，或加 `--no-viewer` 跑 headless。

### 真机末端抖
- **原因**：IK 每拍重解 / 噪声导致 `q_target` 突跳。
- **解决**：调大 `--smooth-tau`（低通更重）或调小 `--smooth-dq`（限速更严）；若状态行显示 `ik=LIMIT`，见下一条。

### 状态行显示 `ik=LIMIT`（关节到限位/奇异）
- **原因**：目标位姿接近奇异或超出工作空间，IK 解被 clamp 到关节限位。
- **解决**：按 `h` 复位回 home；减小步长 `--key-linear/--key-angular`；调整姿态避开奇异。

### 按 `Ctrl+C` 回零后真机软掉（没锁定）
- **原因**：回零后程序以「保持使能 + 断 CAN」退出；若断开后软掉，是驱动器固件对通信丢失做了自动失能。
- **排查**：回零结束后用手轻掰末端——掰不动 = 锁定成功；软塌 = 固件会失能。
- **解决**：属固件行为，代码层无法强制锁定；如确认固件会自动失能，可改用「退出前持续低频伺服 hold」方案。
