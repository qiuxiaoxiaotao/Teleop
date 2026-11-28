# switch_to_arm — Switch Joy-Con Bluetooth Teleoperation of the Piper Arm (MuJoCo Simulation)

## Summary

This project is a standalone package extracted from the XLeRobot repository. It teleoperates an AgileX Piper 6-axis arm with a Switch right Joy-Con (Joy-Con R) over Bluetooth, running a kinematic simulation in a native MuJoCo window. Its purpose is to leverage the Joy-Con's stick, buttons, and 6-axis IMU to provide decoupled teleoperation — numerical IK for end-effector position and direct mapping for wrist attitude — with a deadzone + 1€ adaptive filter to suppress hand tremor. Its value is a self-contained (code, URDF/meshes, and dependency venv included), lerobot/ROS-runtime-free, unzip-and-run handheld teleoperation harness.

## Hardware preparation

- **Switch Joy-Con right controller (Joy-Con R)**: connected to the PC over Bluetooth (HID device vendor=0x057E, product=0x2007).
- **Control PC**: with Bluetooth; the native MuJoCo window needs a graphics environment (X11 / Wayland, or headless EGL). Without a display, switch to the viser web backend.
- **Real arm (optional)**: an AgileX Piper arm + CAN interface (`can0`); with `--gripper`, an AGX gripper is also required.
- **CAN link (real-arm mode)**: a CANable / USB-CAN adapter, interface `can0`.

Bluetooth pairing steps:

1. Press the black sync (SYNC) button between the SR and SL shoulder buttons; the four yellow LEDs start flashing alternately (pairing mode).
2. Find "Joy-Con" in the PC's Bluetooth list and connect. Once connected, the LEDs stop alternating and stay lit on a fixed subset — pairing complete.

HID access permission: the `hid` package reads/writes the controller via `/dev/hidraw*`, so a normal user usually needs a udev rule. Write to `/etc/udev/rules.d/50-joycon.rules`:

```
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="057e", MODE="0666"
```

Then run `sudo udevadm control --reload && sudo udevadm trigger` and re-pair the controller; you can also run with `sudo` to verify it is a permission issue.

## Environment setup

The dependency venv **`.venv-piper`** is copied together with the code — just call `.venv-piper/bin/python`; **no `pip install` needed**.

| Dependency | Version | Purpose |
| --- | --- | --- |
| Python | 3.10.12 | runtime |
| pinocchio | 3.9.0 (cmeel build) | forward/inverse kinematics |
| mujoco | 3.13.0 | native window visualization |
| scipy | 1.15.3 | rotation matrices / attitude conversion |
| numpy | 2.2.6 | numerical computation |
| hid | 1.0.9 | Joy-Con HID communication (`hid.Device` interface) |
| glm | 2.8.3 | attitude quaternion/vector math |
| viser | 1.1.1 | optional web visualization backend |
| yourdfpy | 0.0.60 | URDF parsing |
| pygame | 2.6.1 | window/gamepad abstraction in the base class (input goes through hid here) |
| trimesh | 5.1.0 | mesh loading for yourdfpy |

> The HID backend uses the `hid` package (`import hid` → `hid.Device`), **not** `hidapi`. The system must allow libusb / udev access to `/dev/hidraw*`.
> To rebuild on a new machine, generate a dependency list with `.venv-piper/bin/pip freeze > requirements.txt`.

## Startup

Run from the project root. You **must** clear the ROS environment variables with `env -u LD_LIBRARY_PATH -u PYTHONPATH` — ROS humble is installed on this machine, and without clearing them pinocchio loads a NumPy 1.x build under `/opt/ros/humble` that conflicts with this venv's NumPy 2.x and segfaults.

```bash
cd ~/Teleop/switch_to_arm

# Simulation only (native MuJoCo window; drives only the digital twin, not the real arm)
env -u LD_LIBRARY_PATH -u PYTHONPATH .venv-piper/bin/python joycon_mujoco.py

# Simulation + real arm + AGX gripper (CAN synchronized; press Enter after enable to start following)
env -u LD_LIBRARY_PATH -u PYTHONPATH .venv-piper/bin/python joycon_mujoco.py \
    --can can0 --gripper
```

Startup flow: connect the right Joy-Con → 2-second calibration (keep it flat on the desk) → load URDF/IK → open the MuJoCo window → enter the control loop. The terminal prints end-effector xyz, joint angles (deg), and gripper opening (%) every 0.5 s.

**Exit (real-arm mode)**: during following, press `Ctrl+C` once and the program first **smoothly returns the arm to zero and locks it** (motors stay enabled, the arm does not go soft) before exiting; pressing `Ctrl+C` again while homing switches to an immediate emergency stop and disable. An abnormal exit also performs an emergency stop and disable.

If the controller is not recognized, an `IOError: There is no joycon for robotics` or `joycon connect failed` is raised — first check the Bluetooth connection and `/dev/hidraw*` permissions.

## Control instructions

| Input | Action |
| --- | --- |
| Stick forward / backward | end-effector forward / backward (base X axis, reach) |
| Stick left / right | swing arm left / right (base Y axis, shoulder rotation) |
| X / B | end-effector up / down (base Z axis) |
| Y (hold) | close gripper slowly |
| A (hold) | open gripper slowly |
| R | reset (return to the initial pose at startup + open gripper) |
| Tilt controller (roll / pitch) | gripper roll / pitch (yaw ignored) |

> Stick center values, deadzone, and gains are in `FixedAxesJoyconRobotics` in `joycon_teleop.py`; pose scaling and workspace clamping are in `src/joycon_pin.py`.

### Tunable parameters (edit during bring-up)

- **Input sensitivity / deadzone**: `joycon_teleop.py`
  - `stick_v_0` / `stick_h_0`: stick center values (right Joy-Con 1900/2100); `stick_threshold`: deadzone (150); `stick_range`: normalization range (1000)
  - `gripper_speed`: gripper open/close speed per frame (0.006); `speed_scale`: position increment scale (0.0005)
- **Pose gains / workspace**: `src/joycon_pin.py`
  - `REACH_SCALE` / `PAN_SCALE` / `HEIGHT_SCALE`: stick displacement → end-effector displacement gains
  - `ROLL_GAIN` / `PITCH_GAIN`: controller attitude → gripper attitude gains; `XYZ_MIN` / `XYZ_MAX`: end-effector target clamping (base frame, m)
- **Hand-tremor handling (deadzone + 1€ adaptive filter)**: `src/joycon_pin.py`
  - `ORIENT_DEADZONE` (0.03 rad): roll/pitch deadzone threshold; values below it are zeroed — increase if it still jitters at rest
  - `ORIENT_HYSTERESIS` (0.01 rad): hysteresis band to avoid flapping at the deadzone edge
  - `ORIENT_FC_MIN` (1.5 Hz): 1€ minimum cutoff; lower = stronger smoothing, higher = more responsive
  - `ORIENT_BETA` (0.05): 1€ speed coefficient; higher = more responsive on fast motion; `ORIENT_FC_D` (1.0 Hz): velocity-estimation low-pass cutoff
  - Note: the deadzone threshold is in posture units (already includes the `common_rad` π/1.5 scaling) — do not set it as a real-world radian value.
- **IK**: `src/kinematic_dls.py`
  - `damping` (1e-3), `max_iter` (60), `tol` (1e-8), `max_step` (0.3), `wrist_pitch_limit` (joint 5 pitch limit, 1.2 rad), `reach_tol` (unreachable-position threshold, 0.01 m)

## FAQ

### `There is no joycon for robotics` / `joycon connect failed` error
- **Why**: the controller is not connected, or `/dev/hidraw*` has no permission.
- **Check**: confirm Bluetooth is connected (vendor=0x057E); run `ls /dev/hidraw*` to see whether the device appears.
- **Fix**: see items 1 and 2 of "Hardware preparation" — re-pair and add the udev rule, then reconnect; run with `sudo` to verify it is a permission issue.

### Controller serial does not start with `9c:54:`
- **Note**: this project already supports the MAC-address-format serial (`device.py` / `joycon.py` are patched); both formats are recognized.

### `package://piper_description` resolution fails
- **Why**: you ran `python src/xxx.py` from another directory, so `ROS_PACKAGE_PATH` does not point to `ros_packages/`.
- **Fix**: the entry script points `ROS_PACKAGE_PATH` at `ros_packages/` (meshes reachable via a symlink to `piper/meshes/`); run the entry script from the project root.

### No display / no window
- **Why**: the native MuJoCo window needs a graphics environment.
- **Fix**: change `visualization_backend` to `"viser"` in the entry script and open the URL printed by viser in a browser (requires viser).

### No controller response for about 1 second after startup
- **Note**: expected — `JoyconRobotics` finishes calibration and starts the background reader thread during construction, so no input within the first second is normal.

### Startup segfaults immediately
- **Why**: ROS env vars were not cleared, so pinocchio loaded a NumPy 1.x build under `/opt/ros/humble` that conflicts with this venv's NumPy 2.x.
- **Fix**: always launch with `env -u LD_LIBRARY_PATH -u PYTHONPATH` (see "Startup").
