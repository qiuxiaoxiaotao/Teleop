# switch_to_arm —— Switch Joy-Con 蓝牙遥操 Piper 机械臂（MuJoCo 仿真）

## 摘要

本项目是从 XLeRobot 仓库抽出的独立工程，用 Switch 右手柄（Joy-Con R）通过蓝牙遥操松灵 Piper 六轴机械臂，并在 MuJoCo 原生窗口中进行运动学仿真。目的是借助 Joy-Con 内置的摇杆、按键与 6 轴 IMU，实现「末端位置数值逆解 + 腕部姿态直接映射」的解耦遥操，并用「死区 + 1€ 自适应滤波」抑制手抖。意义在于提供一套自包含（代码、URDF/网格、依赖虚拟环境齐备）、免 lerobot / ROS 运行时、解压即用的手持遥操验证方案。

## 硬件准备

- **Switch Joy-Con 右手柄（Joy-Con R）**：通过蓝牙连接电脑（HID 设备 vendor=0x057E、product=0x2007）。
- **控制电脑**：带蓝牙；MuJoCo 原生窗口需要图形环境（X11 / Wayland，或 EGL 离屏），无显示器时改用 viser 网页后端。
- **实体臂（可选）**：松灵 Piper 机械臂 + CAN 接口（`can0`）；加 `--gripper` 时另需 AGX 夹爪。
- **CAN 通信链路（真机模式）**：CANable / USB-CAN 适配器，接口 `can0`。

蓝牙配对步骤：

1. 按下手柄侧边 SR 与 SL 之间的黑色同步键（SYNC），待 4 个黄色指示灯交替闪烁（进入配对模式）。
2. 在电脑蓝牙设备列表中找到「Joy-Con」并连接，连接成功后指示灯停止交替闪烁、固定点亮其中若干颗，即配对完成。

HID 访问权限：`hid` 包通过 `/dev/hidraw*` 读写手柄，普通用户通常需要 udev 规则，在 `/etc/udev/rules.d/50-joycon.rules` 写入：

```
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="057e", MODE="0666"
```

然后执行 `sudo udevadm control --reload && sudo udevadm trigger` 并重连手柄；也可用 `sudo` 运行验证是否为权限问题。

## 环境配置

依赖虚拟环境 **`.venv-piper`** 已随代码整体复制，直接调用 `.venv-piper/bin/python` 即可，**无需重新 `pip install`**。

| 依赖 | 版本 | 用途 |
| --- | --- | --- |
| Python | 3.10.12 | 运行时 |
| pinocchio | 3.9.0（cmeel 构建） | 正/逆运动学 |
| mujoco | 3.13.0 | 原生窗口可视化 |
| scipy | 1.15.3 | 旋转矩阵 / 姿态转换 |
| numpy | 2.2.6 | 数值计算 |
| hid | 1.0.9 | Joy-Con HID 通信（`hid.Device` 接口） |
| glm | 2.8.3 | 姿态解算四元数/向量 |
| viser | 1.1.1 | 可选 Web 可视化后端 |
| yourdfpy | 0.0.60 | URDF 解析 |
| pygame | 2.6.1 | 基类窗口/手柄抽象（本项目实际输入走 hid） |
| trimesh | 5.1.0 | yourdfpy 的网格加载 |

> HID 后端用的是 `hid` 包（`import hid` → `hid.Device`），**不是** `hidapi`。系统侧需要 libusb / udev 能访问 `/dev/hidraw*`。
> 若需在新机器重建，可执行 `.venv-piper/bin/pip freeze > requirements.txt` 生成依赖清单。

## 启动流程

在工程根目录下执行。**必须**先用 `env -u LD_LIBRARY_PATH -u PYTHONPATH` 清掉 ROS 环境变量——本机装了 ROS humble，不清理的话 pinocchio 会加载 `/opt/ros/humble` 下的 NumPy 1.x，与本 venv 的 NumPy 2.x 冲突直接段错误。

```bash
cd ~/Teleop/switch_to_arm

# 纯仿真（MuJoCo 原生窗口，只驱动数字孪生，不动实体臂）
env -u LD_LIBRARY_PATH -u PYTHONPATH .venv-piper/bin/python joycon_mujoco.py

# 仿真 + 实体臂 + AGX 夹爪（CAN 同步；连接使能后按回车才开始跟随实体臂）
env -u LD_LIBRARY_PATH -u PYTHONPATH .venv-piper/bin/python joycon_mujoco.py \
    --can can0 --gripper
```

启动流程：连接右手柄 → 2 秒姿态校准（手柄平放桌面）→ 加载 URDF/IK → 打开 MuJoCo 窗口 → 进入控制循环。终端每 0.5 秒打印末端 xyz、关节角（度）、夹爪开度（%）。

**退出（实体臂模式）**：跟随过程中按一次 `Ctrl+C`，程序会先把实体臂**平滑回零并锁定**（保持电机使能、机械臂不软掉）再退出；回零过程中再按一次 `Ctrl+C` 则立即转为急停并失能。程序异常退出时同样急停并失能。

若手柄未识别会抛出 `IOError: There is no joycon for robotics` 或 `joycon connect failed`，请先检查蓝牙连接与 `/dev/hidraw*` 权限。

## 控制说明

| 输入 | 动作 |
| --- | --- |
| 摇杆 前推 / 后拉 | 末端 向前 / 向后（基座 X 轴，伸缩） |
| 摇杆 左 / 右 | 左右摆臂（基座 Y 轴，肩旋转） |
| X / B | 末端 向上 / 向下（基座 Z 轴） |
| Y 长按 | 夹爪慢慢合上 |
| A 长按 | 夹爪慢慢张开 |
| R | 复位（回到程序启动时的初始位姿 + 夹爪张开） |
| 晃动手柄（roll / pitch） | 夹爪 滚转 / 俯仰（yaw 忽略） |

> 摇杆中心值、死区、增益见 `joycon_teleop.py` 的 `FixedAxesJoyconRobotics`；位姿缩放与工作空间钳制见 `src/joycon_pin.py`。

### 可调参数（联调时改这些位置）

- **输入灵敏度 / 死区**：`joycon_teleop.py`
  - `stick_v_0` / `stick_h_0`：摇杆中心值（右柄 1900/2100）；`stick_threshold`：死区（默认 150）；`stick_range`：归一化量程（默认 1000）
  - `gripper_speed`：夹爪每帧开合速度（默认 0.006）；`speed_scale`：位置增量比例（默认 0.0005）
- **位姿增益 / 工作空间**：`src/joycon_pin.py`
  - `REACH_SCALE` / `PAN_SCALE` / `HEIGHT_SCALE`：摇杆位移 → 末端位移增益
  - `ROLL_GAIN` / `PITCH_GAIN`：手柄姿态 → 夹爪姿态增益；`XYZ_MIN` / `XYZ_MAX`：末端目标位置钳制（基座系，m）
- **手抖处理（死区 + 1€ 自适应滤波）**：`src/joycon_pin.py`
  - `ORIENT_DEADZONE`（0.03 rad）：roll/pitch 死区阈值，低于即归零，静止还抖就调大
  - `ORIENT_HYSTERESIS`（0.01 rad）：迟滞带宽，防死区边界来回跳
  - `ORIENT_FC_MIN`（1.5 Hz）：1€ 最小截止频率，调小更强去抖（更肉）、调大更跟手
  - `ORIENT_BETA`（0.05）：1€ 速度灵敏度，调大快速转动更跟手；`ORIENT_FC_D`（1.0 Hz）：速度估计低通截止
  - 注意：死区阈值是 posture 单位（已含 `common_rad` 的 π/1.5 放大），别按真实弧度设
- **逆解**：`src/kinematic_dls.py`
  - `damping`（1e-3）、`max_iter`（60）、`tol`（1e-8）、`max_step`（0.3）、`wrist_pitch_limit`（关节 5 俯仰限位，1.2 rad）、`reach_tol`（位置不可达判定阈值，0.01 m）

## 常见问题

### 报错 `There is no joycon for robotics` / `joycon connect failed`
- **原因**：手柄未连上，或 `/dev/hidraw*` 无权限。
- **排查**：检查蓝牙是否已连接（vendor=0x057E）；`ls /dev/hidraw*` 查看设备是否出现。
- **解决**：见「硬件准备」第 1、2 条——重新配对，并配置 udev 规则后重连；必要时用 `sudo` 运行验证权限。

### 手柄序列号不是 `9c:54:` 开头
- **说明**：本工程已适配 MAC 地址格式序列号（`device.py` / `joycon.py` 均已修改），两种格式都能识别。

### `package://piper_description` 解析失败
- **原因**：从别的目录直接运行 `python src/xxx.py`，`ROS_PACKAGE_PATH` 未指向 `ros_packages/`。
- **解决**：入口脚本会自动把 `ROS_PACKAGE_PATH` 指向 `ros_packages/`（网格经符号链接指向 `piper/meshes/`），请从工程根目录运行入口脚本。

### 无显示器 / 无窗口
- **原因**：MuJoCo 原生窗口需要图形环境。
- **解决**：把入口脚本里 `visualization_backend` 改为 `"viser"`，用浏览器打开 viser 打印的地址（需 viser 已安装）。

### 启动后约 1 秒手柄无响应
- **说明**：属正常——`JoyconRobotics` 构造阶段完成校准并启动后台读取线程，1 秒内无输入是预期行为。

### 启动直接段错误（Segmentation fault）
- **原因**：未清 ROS 环境变量，pinocchio 加载了 `/opt/ros/humble` 下的 NumPy 1.x，与本 venv 的 NumPy 2.x 冲突。
- **解决**：务必用 `env -u LD_LIBRARY_PATH -u PYTHONPATH` 启动（见「启动流程」）。
