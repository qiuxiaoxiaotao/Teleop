# KeyBoard_to_Arm — Keyboard teleoperation of the Piper arm (position + attitude + gripper, MuJoCo digital twin)

## Summary

This project is a **standalone keyboard-teleoperation package** extracted from `CyperstereoSDK/arm/mujoco_sim/piper_umi_attitude.py`: it keeps only "keyboard control of arm position/attitude/gripper + MuJoCo visualization" and drops the IMU/UMI fusion and the handheld gripper. It drives the end-effector position, attitude, and gripper of an AgileX Piper 6-axis arm from the keyboard, synchronized with a real-time MuJoCo digital twin. Its purpose is to provide a lightweight teleoperation entry point that does not depend on IMU/UMI fusion or a handheld gripper, letting you validate motions in pure simulation before switching the real arm to follow. Its value lies in consolidating the full "keyboard → SE3 target → smoothing → IK → real/sim arm" loop into a single codebase, which greatly reduces the risk of real-arm bring-up and calibration.

## Hardware preparation

- **Robot arm**: an AgileX Piper 6-axis arm + power supply (not needed in pure-simulation mode).
- **Control PC**: with a keyboard; the native MuJoCo window needs a graphics environment (X11 / Wayland, or headless EGL). Without a display, run headless with `--no-viewer`.
- **CAN link (required for real-arm mode)**: a CANable / USB-CAN adapter, interface `can0`, bitrate **1 Mbps** (driven directly via `piper_sdk` + `python-can`).
- **End gripper (optional)**: an electric gripper, stroke upper limit ≈ 0.05 m (`--gripper-max`).
- **Reference pose file**: `home_q.json` stores the home joint angles anchored by the real arm; without a real arm the built-in default `[0, 0.7, -0.62, 0, 0, 0]` is used.

> Note: the controlled end-effector reference point is the **flange / link6 (end)**, not the gripper TCP; home / position / attitude / IK all act in the flange frame. No joints are frozen by default; to freeze one, use `--lock-joints 3` (3 = joint4 / motor 4).

## Environment setup

Depends on the conda env **`piper_pinocchio`**; the script switches to it automatically and clears `PYTHONPATH` (to avoid a pinocchio conflict with ROS-humble), so no manual activation is needed.

- Python packages: `mujoco`, `pinocchio`, `numpy`
- Real-arm mode additionally needs: `piper_sdk` (pip), `python-can`
- The viewer needs `glfw` (`pip install glfw`, or run headless with `--no-viewer`)

Key files:

| File | Role |
|---|---|
| `keyboard_arm.py` | Main program: keyboard → SE3 target → smoothing → Pinocchio IK → MuJoCo (+ optional real arm + gripper open/close) |
| `piper_pinocchio.py` | modified-DH → Pinocchio model, FK/IK (flange frame) |
| `piper_arm.py` | Thin real-arm wrapper (piper_sdk: enable / send joint angles / gripper open-close / read-back / emergency stop), no imufusion |
| `arm_interp_loop.py` | 120 Hz joint interpolation + dispatch thread (SIM hold / TRANSITION smoothstep / FOLLOW smoothing) |
| `keyboard_input.py` | Non-blocking raw terminal key reading |
| `piper_h.xml` / `meshes/` | MuJoCo model (Piper 6-axis + gripper twin + target ghost marker) and STL meshes |

## Startup

```bash
cd ~/Teleop/KeyBoard_to_Arm

./keyboard_arm.py                       # keyboard + MuJoCo (pure simulation, preview)
./keyboard_arm.py --can can0            # + real-arm sync (real arm anchors home)
./keyboard_arm.py --no-viewer --steps 600   # headless smoke test
```

For real-arm mode, configure CAN first:

```bash
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0   # should be ERROR-ACTIVE
```

Startup flow: switch to `piper_pinocchio` → clear `PYTHONPATH` → load the MuJoCo model and the Pinocchio model → (real-arm mode) connect CAN and enable the 6 motors → open the MuJoCo window → enter the control loop. The terminal prints a status line (mode / IK state / end pose, etc.) once per second.

## Control instructions

### Key mapping

| Key | Action |
|---|---|
| `w` / `s` | base-frame ±X translation |
| `a` / `d` | base-frame ±Y translation |
| `r` / `f` | base-frame ±Z translation |
| `j` / `l` | rotation about X (roll) |
| `i` / `k` | rotation about Y (pitch) |
| `u` / `o` | rotation about Z (yaw) |
| `e` / `q` | gripper open / close (real arm + MuJoCo twin) |
| `space` | clutch toggle (SIM simulation-preview only / FOLLOW real-arm following) |
| `1` / `2` | lock position / attitude |
| `h` | reset to home |
| `esc` | emergency stop |
| `[` / `]` | decrease / increase step size |

### State machine

```
SIM (default) ── space ──▶ TRANSITION (real arm slowly smoothsteps to the current sim pose) ── arrived ──▶ FOLLOW
   ▲                                                                                            │
   └──────────────────────── space (or esc emergency stop) ─────────────────────────────────────┘
```

- **SIM**: only the MuJoCo preview runs, keyboard position/attitude both take effect, the real arm is frozen at its current pose.
- **FOLLOW**: the real arm follows the simulation (keyboard position + keyboard attitude).
- **TRANSITION**: the real arm eases along the planned trajectory (smoothstep ease-in/out); keyboard input is frozen during this phase.
- Pure simulation (no `--can`): space toggles directly between SIM / FOLLOW, no transition.

### Key tunable parameters

| Parameter | Default | Description |
|---|---|---|
| `--key-linear` | `0.002` | Per-key linear increment (m) |
| `--key-angular` | `1.0` | Per-key rotation increment (deg) |
| `--gripper-step` | `0.005` | Gripper `q`/`e` open/close increment per key press (m) |
| `--gripper-max` | `0.05` | Max gripper opening (m), real-arm stroke upper limit |
| `--lock-joints` | `""` (none frozen) | Frozen joints (0-indexed, comma-separated); `3` = joint4 (motor 4) |
| `--can` | `""` (simulation only) | Real-arm CAN port, e.g. `can0` |
| `--cmd-hz` | `120` | Real-arm interpolation/dispatch thread frequency (Hz) |
| `--ik-damping` | `1e-3` | Pinocchio IK damping (singularity avoidance) |
| `--max-linear` / `--max-angular` | `0.005` / `0.05` | Max per-tick smoothing translation/rotation step (m / rad) |
| `--smooth-tau` / `--smooth-dq` | `0.08` / `1.0` | Real-arm joint-command low-pass time constant (s) / per-joint rate limit (rad/s) |
| `--no-smooth` | off | Disable execution-trajectory smoothing (joint commands pass through) |
| `--trans-linear` / `--trans-angular` | `0.03` / `0.25` | Transition-trajectory max end translation speed (m/s) / rotation speed (rad/s) |
| `--trans-min-dur` / `--trans-max-dur` | `1.0` / `10.0` | Transition shortest / longest duration (s) |

## FAQ

### The simulation moves but the real arm does not
- **Why**: the default state is `SIM` (simulation preview only); the real arm is intentionally servo-locked at home and does not follow the sim.
- **Check**: the status line printed every second shows `mode=SIM`.
- **Fix**: press `space` to switch to `FOLLOW` (through a TRANSITION ease first); once the status line shows `mode=FOLLOW`, the real arm follows.

### Startup fails with `error: conda env 'piper_pinocchio' 不存在`
- **Why**: the conda env is missing.
- **Fix**: create the env and install the dependencies (mujoco, pinocchio, numpy; the real arm additionally needs piper_sdk, python-can), then run again.

### ROS pinocchio conflict on import
- **Symptom**: `ModuleNotFoundError: pinocchio.pinocchio_pywrap_default`, or a pinocchio loaded from `/opt/ros/humble/...`.
- **Why**: ROS-humble's pinocchio on `PYTHONPATH` shadows the conda one.
- **Fix**: the script auto-switches to `piper_pinocchio` and clears `PYTHONPATH`, so just run `./keyboard_arm.py`. If importing manually, run `unset PYTHONPATH` first.

### Real arm does not move and startup prints `[arm] WARN: 使能校验超时（3s）`
- **Why**: the 6 motors did not enable.
- **Check/fix**: confirm the CAN interface is up at the correct bitrate (see below); confirm the arm is powered; run again.

### No `[real arm] 末端位姿` line (no pose read back)
- **Why**: no CAN feedback (interface not configured, wrong bitrate, or unpowered).
- **Fix**: configure CAN first (bitrate depends on the hardware; Piper commonly 1 Mbps):
  ```bash
  sudo ip link set can0 up type can bitrate 1000000
  ip -details link show can0   # should be ERROR-ACTIVE
  ```

### The MuJoCo window opens but keystrokes do nothing
- **Why**: key reading uses the raw input of the terminal that launched it, and the MuJoCo window steals focus.
- **Fix**: switch focus back to the launching terminal, then press keys.

### `cannot open viewer`
- **Why**: `glfw` is missing.
- **Fix**: `pip install glfw`, or run headless with `--no-viewer`.

### The real-arm end jitters
- **Why**: per-tick IK re-solves / noise make `q_target` jump.
- **Fix**: increase `--smooth-tau` (heavier low-pass) or decrease `--smooth-dq` (stricter rate limit); if the status line shows `ik=LIMIT`, see next.

### Status line shows `ik=LIMIT` (joint limits / singularity)
- **Why**: the target pose is near a singularity or outside the workspace, so the IK solution is clamped to joint limits.
- **Fix**: press `h` to reset to home; reduce `--key-linear/--key-angular`; adjust the attitude to avoid the singularity.

### After Ctrl+C the arm returns home but then goes limp (not locked)
- **Why**: on exit the program keeps the motors enabled and disconnects CAN; if the arm goes limp, the driver firmware auto-disables on communication loss.
- **Check**: after returning home, gently push the end — rigid = locked; limp = firmware auto-disables.
- **Fix**: this is firmware behavior and cannot be forced from code; if the firmware auto-disables, use a "keep low-rate servo hold before exit" scheme instead.
