# 4-DOF Robotic Arm — ESP32-S3 + ROS 2

*[Versión en español](README_es.md)*

<p align="center">
  <img src="docs/img/arm.jpg" height="300" alt="The assembled arm">
  &nbsp;
  <img src="docs/img/rviz.jpg" height="300" alt="The URDF model in RViz">
</p>

A 4-degree-of-freedom serial robotic arm with a gripper: 3D-printed mechanics with planetary gear reductions,
stepper actuation with absolute magnetic encoders, joint-level control on an
**ESP32-S3**, and a **ROS 2** layer on a Raspberry Pi that solves the kinematics and plays Cartesian
pick-and-place trajectories. Developed for the *Fundamentos de Robótica* course at UTEC (Lima, Peru).

**What I did:** mechanical design of the arm in Fusion 360 (the planetary gearboxes are adapted from an existing
design, see [Credits](#credits)), 3D printing and assembly, electronics, the ESP32-S3 firmware, the ROS 2 bridge,
the kinematics and the trajectory node.

<p align="center"><img src="docs/img/fair_2025.jpg" width="85%" alt="The arm at the UTEC project fair, with its URDF model in RViz"></p>
<p align="center"><sub>At the UTEC project fair (December 2025), where it won third place. Right: the URDF model in RViz.</sub></p>

## Highlights

- **Mechanics:** 4 revolute joints (base yaw, shoulder, elbow, wrist roll) plus a servo-driven gripper; a printed
  planetary gearbox between each stepper and its joint. Link lengths 223 / 305 / 244 mm, reach ≈ 0.55 m.
- **Actuation and sensing:** 4 NEMA 17 steppers on STEP/DIR drivers, 4 12-bit absolute magnetic encoders read by a
  PSoC and streamed to the ESP32-S3 over UART.
- **Firmware (ESP32-S3):** per-joint position loop, multi-turn encoder counting in software, step pulses from the
  LEDC peripheral, state saved to NVS, and a plain-text serial protocol with the host.
- **ROS 2 (Raspberry Pi):**
  - a bridge node that maps `sensor_msgs/JointState` to the serial protocol and back;
  - Denavit–Hartenberg forward kinematics;
  - inverse kinematics (an analytic solver, plus Newton and gradient solvers on a numerical Jacobian);
  - a node that turns Cartesian waypoints into a 50 Hz joint trajectory with gripper events (pick and place).
- **URDF / xacro** exported from the CAD, for RViz (and a Gazebo Classic launch file).

## System architecture

<p align="center"><img src="docs/img/block_diagram.jpg" width="85%" alt="Block diagram"></p>

```
 Raspberry Pi · ROS 2                                   ESP32-S3                         Arm
 ┌──────────────────────────────┐   USB serial     ┌────────────────────────┐ STEP/DIR ┌─────────────┐
 │ trajectory node (waypoints,  │  CMD: (rad) ───► │ per-joint position loop│ ───────► │ 4 steppers  │
 │  IK, 50 Hz) ──/joint_commands│                  │ LEDC step generation   │          │ + gearboxes │
 │ esp32_bridge_node            │ ◄─── FB: (rad)   │ multi-turn encoders    │ ◄─UART── │ PSoC ◄ 4 enc│
 │  ──/joint_states──► RViz     │  GRIP:% ───────► │ gripper servo (PWM)    │ ───────► │ gripper     │
 └──────────────────────────────┘                  └────────────────────────┘          └─────────────┘
```

| Link | Direction | Message |
|---|---|---|
| ROS 2 → ESP32 | joint targets | `CMD:base_limb01=<rad>;limb01_limb02=<rad>;limb02_limb03=<rad>;limb03_limb04=<rad>` |
| ROS 2 → ESP32 | gripper | `GRIP:<0..100>` |
| ESP32 → ROS 2 | joint feedback (≤ 50 Hz) | `FB:base_limb01=<rad>;...` |
| PSoC → ESP32 | raw encoders | `<r0,r1,r2,r3>` (0–4095 each) |

The joint names are the same in the URDF, the firmware and the ROS 2 messages, so feedback goes straight to
`robot_state_publisher` and RViz.

<p align="center">
  <img src="docs/img/electronics.jpg" width="60%" alt="Electronics">
  &nbsp;
  <img src="docs/img/dh_frames.jpg" width="25%" alt="DH frames on the CAD model">
</p>
<p align="center"><sub>Electronics (sensors, controllers, power and actuators) and the DH frames on the CAD model.</sub></p>

## Repository layout

```
firmware/
  esp32_demo/          final firmware (gripper + NVS state), the one used at the demo
  esp32_bridge/        minimal serial bridge + control loop, without gripper
  bringup/             single-subsystem test sketches (encoder, PSoC frames, one stepper, protocol stub)
  legacy/              earlier iterations, kept to show how the gains evolved
ros2_ws/src/
  esp32_bridge/        bridge node + fkine/ (kinematics, trajectory and test scripts)
  final_urdf_description/   URDF/xacro, meshes, RViz and Gazebo launch files
cad/
  step/  fusion/  stl/ editable STEP and Fusion 360 sources, printable STL of the gripper and base
docs/img/              photos and diagrams
```

## Getting started

**Firmware** (Arduino-ESP32 core 3.x; the `ESP32Servo` library for `esp32_demo`):

```bash
arduino-cli core install esp32:esp32
arduino-cli lib install ESP32Servo
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/esp32_demo
arduino-cli upload  --fqbn esp32:esp32:esp32s3 -p /dev/ttyACM0 firmware/esp32_demo
```

Any serial monitor at 115200 baud can drive it without ROS, e.g. `CMD:base_limb01=0.5;limb01_limb02=-0.2` or
`GRIP:30`.

**ROS 2** (developed on Ubuntu 24.04 + ROS 2 Jazzy on a Raspberry Pi):

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install && source install/setup.bash

ros2 launch final_urdf_description display.launch.py          # the model in RViz, with joint sliders
ros2 run esp32_bridge esp32_bridge_node --ros-args -p port:=/dev/ttyACM0
cd src/esp32_bridge/fkine && python3 trayectory.py              # pick-and-place trajectory
```

`fkine/command.py` sends a single joint pose and shows the resulting end-effector frame in RViz;
`fkine/test_fkine.py` checks the forward kinematics.

## Kinematics

- **Forward kinematics:** standard DH convention (`fkine_brazo` in `fkine/lab4functions.py`).
- **Inverse kinematics** (`ikine3`): the base angle comes from `atan2(y, x)`, and the shoulder and elbow from the
  planar 2-link problem with the law of cosines, taking the shoulder offset into account. `ikine` (Newton) and
  `ik_gradient` solve the same problem numerically with a finite-difference Jacobian.
- **Trajectories** (`trayectory.py`): straight-line Cartesian segments between waypoints, solved point by point
  with IK warm-started from the previous solution, published at 50 Hz with hold times and gripper open/close events.

## Status and known limitations

The arm reaches commanded positions through the inverse kinematics, and the pick-and-place trajectory node is
included. It is a course prototype, so:

- the joint loop is proportional with a dead band and fixed min/max step rates, so in practice it moves at
  constant speed rather than with a smooth profile;
- there is no homing: the zero is the pose at power-up (the demo firmware keeps the position across resets in NVS);
- there is no communication watchdog, no software joint limits and no driver-enable control in the firmware;
- the RViz config was copied from another project, and the inertias exported from the CAD are not tuned for Gazebo;
  `gazebo.launch.py` comes from the CAD exporter and targets Gazebo Classic (ROS 2 Humble or older).

## Credits

The 3D-printed planetary gearboxes are based on a design published on YouTube, which I modified to fit this arm.
That design belongs to its original author and is not covered by this repository's license.

## License

[MIT](LICENSE) © 2026 Manuel Salazar, except for the original gearbox design (see [Credits](#credits)).
