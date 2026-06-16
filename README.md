# 🎯 ros2_aruco_hand_eye_calibration

> A **robot-agnostic ROS 2 package** for static hand-eye camera calibration using a single ArUco marker. Works with any 6-DoF arm and any factory-calibrated RGB camera. One-shot procedure, ~3 minutes per run.

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue)](https://docs.ros.org/en/humble/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green)](LICENSE)
[![Robot agnostic](https://img.shields.io/badge/Robot-Agnostic-brightgreen)]()
[![Camera agnostic](https://img.shields.io/badge/Camera-Agnostic-brightgreen)]()

---

## ✨ What it does

Given a static camera looking at your robot's workspace and a printed ArUco marker on the work surface, this node computes the rigid transform `T_base_camera` you need to add to your robot's URDF — so the robot can locate anything detected in the camera image in its own `base_link` frame.

It works with **any 6-DoF robot** (UR, Franka, Fairino, KUKA, ABB, …) and **any RGB camera** that publishes a standard ROS 2 `CameraInfo` (RealSense, Orbbec, ZED, Azure Kinect, USB webcam, …). The procedure is identical across hardware — only the robot driver and camera driver change.

> 📖 The full theory, hardware list, network topology, and verification steps are in [docs/HAND_EYE_CALIBRATION_GUIDE.md](docs/HAND_EYE_CALIBRATION_GUIDE.md). **Read it first** — this README only covers the runtime commands.

---

## 📦 Prerequisites

- **Ubuntu 22.04** + **ROS 2 Humble** ([install guide](https://docs.ros.org/en/humble/Installation.html))
- A **6-DoF robot** with a ROS 2 driver publishing `/joint_states` + a complete `tf` tree from `base_link` to the tool flange link
- A **factory-calibrated camera** publishing `/camera/color/image_raw` + `/camera/color/camera_info`
- The robot must support a **drag-teach / freedrive / hand-guiding** mode
- A **printed ArUco marker** (use the `generate_marker` helper below)

---

## 🚀 Install

### 1. Clone into your ROS 2 workspace

```bash
cd ~/ros2_ws/src
git clone https://github.com/LearnRoboticsWROS/ros2_aruco_hand_eye_calibration.git
```

### 2. System dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-humble-tf2-ros \
  ros-humble-tf-transformations \
  ros-humble-cv-bridge \
  python3-pip

# python3-transforms3d backs tf_transformations
pip3 install --user transforms3d opencv-contrib-python==4.8.0.76 numpy
```

> ⚠️ Use **`opencv-contrib-python`** (not plain `opencv-python`) — the ArUco module lives in the contrib bundle.

### 3. Build

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select ros2_aruco_hand_eye_calibration --symlink-install
source install/setup.bash
```

---

## 🖨️ Generate a marker

```bash
python3 src/ros2_aruco_hand_eye_calibration/tools/generate_marker.py \
  --id 0 --dict DICT_4X4_50 --output aruco_4x4_id0.png
```

Print the PNG **at scale** on A4 paper, glue it to a rigid flat board, and measure the side length with a caliper (typical: 90 mm).

---

## 🎬 Run the calibration

### Step 1 — Bring up your camera

Pick the launch that matches your camera. Examples:

**RealSense (native on PC)**

```bash
sudo apt install ros-humble-realsense2-camera
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=camera enable_color:=true enable_depth:=true \
  align_depth.enable:=true enable_sync:=true \
  rgb_camera.profile:=640x480x15
```

**RealSense on Jetson (Docker)** — useful if you also plan to run inference on the Jetson later. See the [guide](docs/HAND_EYE_CALIBRATION_GUIDE.md#-software-prerequisites--jetson-optional).

### Step 2 — Bring up your robot driver

Whichever ROS 2 driver matches your brand — it must publish `/joint_states` and the full `tf` tree.

```bash
# Example for UR
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=192.168.1.10

# Example for Franka
ros2 launch franka_bringup franka.launch.py robot_ip:=172.16.0.2

# (Your driver here)
```

### Step 3 — Put the robot in drag-teach / freedrive mode

Different per brand:

| Robot | How |
|---|---|
| UR | Press the **Freedrive** button on the teach pendant |
| Franka | Pull the white **guiding button** on the wrist |
| Fairino | `ros2 service call /fairino_remote_command_service fairino_msgs/srv/RemoteCmdInterface "{cmd_str: 'Mode(1)'}"` |
| KUKA | Activate **Hand-Guiding** mode |
| ABB | Activate **Lead-Through** mode |

### Step 4 — Run the calibration node

```bash
ros2 run ros2_aruco_hand_eye_calibration aruco_calibration_node --ros-args \
  -p marker_size:=0.090 \
  -p marker_id:=0 \
  -p tool_z_offset:=0.190 \
  -p num_samples:=50 \
  -p flange_link:=tool0 \
  -p base_link:=base_link \
  -p camera_info_topic:=/camera/color/camera_info \
  -p camera_image_topic:=/camera/color/image_raw \
  -p camera_optical_frame:=camera_color_optical_frame \
  -p camera_link:=camera_link
```

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `marker_size` | `0.090` | ArUco side length in **meters** (measured with caliper) |
| `marker_id` | `0` | ArUco ID printed on your marker |
| `aruco_dict` | `DICT_4X4_50` | ArUco dictionary (must match the printed marker) |
| `tool_z_offset` | `0.190` | Distance from the **flange link** to the **tool tip** along the tool z-axis, in meters |
| `num_samples` | `50` | Camera frames averaged for the marker pose (more = more stable, slower) |
| `flange_link` | `tool0` | Name of the **tool flange link** in your URDF |
| `base_link` | `base_link` | Name of the robot's **base link** |
| `camera_info_topic` | `/camera/color/camera_info` | Camera intrinsics topic |
| `camera_image_topic` | `/camera/color/image_raw` | Camera image topic |
| `camera_optical_frame` | `camera_color_optical_frame` | Optical frame name from the camera driver |
| `camera_link` | `camera_link` | Camera mounting frame name |

### What you'll see

```
=== HAND-EYE CALIBRATION ===

Step 1/2 — touch three corners of the marker.

>>> Move the tool tip to the TOP-LEFT corner of the marker. Press ENTER ...
>>> Move the tool tip to the TOP-RIGHT corner of the marker. Press ENTER ...
>>> Move the tool tip to the BOTTOM-LEFT corner of the marker. Press ENTER ...

Step 2/2 — sampling marker pose from the camera...

=== RESULT — paste into your URDF.xacro ===

<joint name="camera_joint" type="fixed">
  <parent link="base_link"/>
  <child link="camera_link"/>
  <origin xyz="0.123456 0.456789 0.789012" rpy="0.123 0.456 0.789"/>
</joint>
```

### Step 5 — Apply the result

Paste the `<joint name="camera_joint">` snippet into your robot's URDF.xacro (typically as a child of `base_link`), rebuild your workspace, restart `robot_state_publisher`. The static `tf` is now active.

### Step 6 — Verify

```bash
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
```

Then open RViz, add a `TF` display and a `PointCloud2` display on `/camera/depth/color/points` (frame `base_link`) and confirm the point cloud overlays the real workspace.

---

## 📁 Repository layout

```
ros2_aruco_hand_eye_calibration/
├── README.md                          ← you are here
├── LICENSE                            ← Apache 2.0
├── package.xml                        ← ROS 2 package manifest
├── setup.py                           ← Python build
├── setup.cfg
├── resource/
│   └── ros2_aruco_hand_eye_calibration  (ament index marker)
├── ros2_aruco_handeye/                ← Python module
│   ├── __init__.py
│   └── aruco_calibration_node.py      ← the main node
├── launch/
│   └── calibration_example.launch.py  ← UR5 example launch
├── tools/
│   └── generate_marker.py             ← ArUco PNG generator
└── docs/
    └── HAND_EYE_CALIBRATION_GUIDE.md  ← full theory + procedure
```

---

## ❓ Troubleshooting

| Symptom | Fix |
|---|---|
| Calibration off by 5 – 10 cm | Re-measure `tool_z_offset` with a caliper |
| Calibration off by a constant rotation | Verify your `camera_optical_frame` parameter matches the actual tf published by your camera driver |
| ArUco detection unstable | Improve lighting; print marker larger; move camera closer |
| `lookup transform timeout` | Confirm `robot_state_publisher` is running and `/joint_states` is being published |
| ROS nodes don't see each other across machines | `unset RMW_IMPLEMENTATION` on **every** machine; verify same `ROS_DOMAIN_ID` |

See the [full guide](docs/HAND_EYE_CALIBRATION_GUIDE.md#-common-failure-modes) for more.

---

## 🎓 Want to learn how to build a complete vision-driven pick-and-place on top of this calibration?

This package gives you a **calibrated camera** — the foundation of every vision-driven robotics application. But going from "I have a tf" to **a production-grade pipeline** is a whole other journey:

- 🧠 A **robot-agnostic Behavior Tree framework** for industrial cycles
- 🌀 The **single-solver principle** — why mixing MoveIt IK with vendor IK causes j6-spin, and how to avoid it
- ⚡ A **vendor `MoveL` pluginlib backend** for linear Cartesian motions
- 👁️ The complete **YOLO + 6D pose estimation** pipeline on Jetson + PC
- 🎯 **Empirical bias correction** for residual vision/grasp offsets
- 🐳 **Docker images** ready to pull for the Jetson side
- 📚 The full **three-tier architecture** — driver / framework / application

👉 **[Take the full course: Industrial Robotics with Behavior Trees](https://learnroboticswithros.com)**

---

## 📬 Get in touch

- 🎥 YouTube: [Learn Robotics with ROS](https://youtube.com/@learnroboticswithros)
- 📧 Email: **ros.master.ai@gmail.com**

---

## 📄 License

Apache 2.0. See [LICENSE](LICENSE).

---

Built with ❤️ for the global ROS 2 community.
