# 🎯 Hand-Eye Camera Calibration — Complete Guide

> A **robot-agnostic, application-agnostic** guide to calibrating a static depth camera against any 6-DoF industrial robot using ArUco markers. Replicate it with your hardware, your camera, your robot.

**Author:** Learn Robotics with ROS
**Version:** 1.1
**Companion package:** [`ros2_aruco_hand_eye_calibration`](https://github.com/LearnRoboticsWROS/ros2_aruco_hand_eye_calibration)
**Tested on:** Ubuntu 22.04 · ROS 2 Humble · Intel RealSense D455 · NVIDIA Jetson Orin · Fairino FR3WML

---

## 📋 Table of contents

1. [What you'll achieve](#-what-youll-achieve)
2. [Required hardware](#-required-hardware)
3. [System architecture](#-system-architecture)
4. [Network topology](#-network-topology)
5. [Software prerequisites — PC](#-software-prerequisites--pc)
6. [Software prerequisites — Jetson (optional)](#-software-prerequisites--jetson-optional)
7. [Bring up the RealSense camera](#-bring-up-the-realsense-camera)
8. [Print and prepare the ArUco marker](#-print-and-prepare-the-aruco-marker)
9. [The calibration math](#-the-calibration-math)
10. [Step-by-step calibration procedure](#-step-by-step-calibration-procedure)
11. [Running the calibration node](#-running-the-calibration-node)
12. [Verifying the calibration](#-verifying-the-calibration)
13. [Common failure modes](#-common-failure-modes)
14. [Eye-in-hand variant](#-eye-in-hand-variant)
15. [Next steps — going from calibration to production](#-next-steps--going-from-calibration-to-production)

---

## 🎬 What you'll achieve

By the end of this guide you'll have:

- A **rigid 6-DoF transform** `T_base_camera` published as a static tf in your robot's `base_link` frame.
- The ability to **detect any object in the camera frame and place the robot's tool on it** — the cornerstone of every vision-driven pick-and-place application.
- A reusable calibration procedure you can re-run any time the camera physically moves.

**Accuracy target:** < 3 mm linear, < 1° angular at typical workspace distances (40 – 70 cm).

---

## 🛠️ Required hardware

The following table separates **strictly required** items from **interchangeable** ones. Every commodity item can be swapped for an equivalent without changing the procedure.

| Item | What you need | Hardware-specific? |
|---|---|---|
| **6-DoF robot arm** | Any cobot or industrial arm with: position feedback, drag-teach or jog mode, ability to publish `tf` between `base_link` and the tool flange | ⚠️ Each vendor needs a ROS 2 driver — but the **procedure is identical** |
| **Depth camera (or RGB only)** | Any factory-calibrated camera that publishes a ROS 2 `CameraInfo` (intrinsics) and a rectified color image. RealSense D435/D455, Orbbec Femto, ZED, Azure Kinect, even a USB webcam | ✅ Robot-agnostic — driver swappable |
| **ArUco marker** | A printed 4×4 or 5×5 ArUco marker, side length **80 – 120 mm**, glued on rigid flat board | ✅ Universal |
| **Camera mount** | Any **rigid, immobile** mount looking at the robot workspace. Tripod, structural beam, custom fixture | ✅ Universal |
| **Marker fixture** | A way to lay the marker flat on a known robot pose — typically the work surface | ✅ Universal |
| **PC** | Ubuntu 22.04 + ROS 2 Humble, x86_64, 8 GB RAM. GPU not required for calibration | ✅ Universal |
| **Jetson (optional)** | Only needed if you plan to run GPU-accelerated vision inference downstream. For calibration alone the PC is sufficient | ✅ Optional |
| **Ethernet switch** | 1 Gb minimum, to connect PC + robot + (optional) Jetson on the same LAN | ✅ Universal |

> 💡 **Camera mounting style.** This guide covers **eye-to-hand** (camera fixed in the scene, watching the robot). The same math applies to **eye-in-hand** (camera mounted on the wrist) with a small modification — see [the closing section](#-eye-in-hand-variant).

---

## 🏗️ System architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                      Workspace                                   │
│                                                                  │
│         📷 RealSense              ╔═══════╗                      │
│         (static, on tripod)       ║ Robot ║                      │
│         looking down at           ║  +    ║                      │
│         the table                 ║ Tool  ║                      │
│                ║                  ╚═══╤═══╝                      │
│                ║                      │                           │
│            🟦 ArUco marker (on table, flat)                       │
└─────────────────────────────────────────────────────────────────┘
          │                                  │
          │ USB-C / Ethernet                  │ Ethernet
          ▼                                   ▼
   ┌────────────┐                      ┌─────────────┐
   │  Jetson    │  ─── Ethernet ───►   │  PC         │
   │  (camera   │                      │  (ROS 2 +   │
   │   driver,  │                      │   robot     │
   │   optional)│                      │   driver +  │
   └────────────┘                      │   calib)    │
                                       └─────────────┘
```

### Two equivalent network layouts

You have a choice depending on where you run the RealSense driver:

| Layout | Camera driver runs on | Pros | Cons |
|---|---|---|---|
| **A. Camera on PC** | PC (native ROS 2) | Simplest — one machine | USB cable length limits camera placement |
| **B. Camera on Jetson** | Jetson (Docker) | Camera can be far from the PC; offloads CUDA-based perception; **ready for downstream inference** | Need DDS discovery across the LAN |

**For calibration alone, Layout A is sufficient.** Layout B becomes essential when you later add Jetson-side YOLO inference and 6D pose estimation — and if that's your end-goal it's worth setting it up now, even just for calibration, so the architecture is already in place.

---

## 🌐 Network topology

### Layout A — Single PC (simplest)

```
RealSense ──USB-C──► PC ──Ethernet──► Robot controller
                    │
                    └─ ROS 2 Humble + everything
```

No special network config needed beyond making the PC reach the robot's IP. Default DDS multicast on `localhost` works.

### Layout B — PC + Jetson on the same LAN (recommended if you'll add inference)

```
RealSense ──USB-C──► Jetson ──┐
                              ├──Ethernet switch ──► Robot controller
                       PC ────┘
```

All three machines must be on the **same subnet** (e.g. `192.168.1.0/24`).

**Critical step — set `ROS_DOMAIN_ID` on every node:**

```bash
export ROS_DOMAIN_ID=10   # any integer 0–101, same on every machine
```

**Critical step — verify DDS interop.** The most common silent failure is an RMW mismatch:

```bash
echo $RMW_IMPLEMENTATION   # run on every machine
```

If one machine has `rmw_cyclonedds_cpp` and another has FastDDS (the ROS 2 Humble default), they will **not see each other**. Fix:

```bash
unset RMW_IMPLEMENTATION   # let both fall back to FastDDS default
```

Test discovery — on the PC:

```bash
ros2 topic list   # should see /camera/color/image_raw published from the Jetson
```

---

## 💻 Software prerequisites — PC

### 1. ROS 2 Humble

Follow the [official install guide](https://docs.ros.org/en/humble/Installation.html) — pick `ros-humble-desktop`.

### 2. Robot vendor driver

You need **whichever ROS 2 driver matches your robot brand** running and publishing:

- A `JointState` topic with the robot's live joint angles
- A `tf` tree from `base_link` to the tool flange

Examples by brand:

| Brand | Driver |
|---|---|
| Fairino FR-series | [`frcobot_ros2`](https://github.com/FAIR-INNOVATION/frcobot_ros2) + a bridge package |
| Universal Robots | [`ur_robot_driver`](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver) |
| KUKA | [`kuka_eki_bridge`](https://github.com/kroshu/kuka_drivers) or `kuka_iiqka` |
| Franka | [`franka_ros2`](https://github.com/frankaemika/franka_ros2) |
| ABB | [`abb_ros2`](https://github.com/PickNikRobotics/abb_ros2) |

**What this guide needs from the driver:**
- A way to put the robot in **drag-teach / hand-guiding / freedrive** mode
- A way to read the **live joint state** (for `tf`)
- The `robot_state_publisher` running with your robot's URDF

### 3. The calibration package

```bash
cd ~/ros2_ws/src
git clone https://github.com/LearnRoboticsWROS/ros2_aruco_hand_eye_calibration.git
```

### 4. Python + OpenCV with ArUco + tf2 bindings

```bash
sudo apt update
sudo apt install -y \
  ros-humble-tf2-ros \
  ros-humble-tf-transformations \
  ros-humble-cv-bridge \
  python3-pip
pip3 install --user transforms3d opencv-contrib-python==4.8.0.76 numpy
```

> Note: `opencv-contrib-python` (not plain `opencv-python`) — the ArUco module lives in contrib.

### 5. Build

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select ros2_aruco_hand_eye_calibration --symlink-install
source install/setup.bash
```

---

## 🐳 Software prerequisites — Jetson (optional)

Only if you chose **Layout B** above. This section is also a head-start for downstream inference work — once the Jetson runs the camera driver, adding YOLO + 6D pose nodes later is straightforward.

### 1. NVIDIA JetPack 5.1+

Flashed via SDK Manager. Includes CUDA, cuDNN, TensorRT.

### 2. Docker with NVIDIA runtime

```bash
docker info | grep -i runtime
# Should show: Default Runtime: nvidia (or list nvidia)
```

### 3. Run the RealSense driver inside an Isaac ROS container

NVIDIA's official Isaac ROS dev container has the RealSense driver preinstalled.

```bash
# On the Jetson, from the Isaac ROS workspace:
cd ${ISAAC_ROS_WS}/src/isaac_ros_common
./scripts/run_dev.sh -d ${ISAAC_ROS_WS}
```

Inside the container:

```bash
source install/setup.bash
export ROS_DOMAIN_ID=10
unset RMW_IMPLEMENTATION

ros2 launch realsense2_camera rs_launch.py \
  camera_name:=camera \
  enable_color:=true enable_depth:=true \
  align_depth.enable:=true enable_sync:=true \
  rgb_camera.profile:=640x480x15 \
  depth_module.profile:=640x480x30 \
  clip_distance:=1.0 decimation_filter.enable:=true \
  pointcloud.enable:=false
```

**Verify from the PC:**

```bash
ros2 topic hz /camera/color/image_raw   # expect ~15 Hz
ros2 topic echo /camera/color/camera_info -n 1   # confirms intrinsics
```

If you don't see the topics, re-check `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` on **both** machines.

---

## 📷 Bring up the RealSense camera

For **Layout A** (camera on PC):

```bash
sudo apt install ros-humble-realsense2-camera
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=camera \
  enable_color:=true enable_depth:=true \
  align_depth.enable:=true enable_sync:=true \
  rgb_camera.profile:=640x480x15 \
  depth_module.profile:=640x480x30
```

You should now have:
- `/camera/color/image_raw` — RGB stream
- `/camera/color/camera_info` — intrinsics + distortion coefficients
- `/camera/aligned_depth_to_color/image_raw` — depth aligned to color

**Confirm the intrinsics are reasonable** — the `K` matrix in `/camera/color/camera_info` should look like:

```
[ fx,   0, cx,
   0,  fy, cy,
   0,   0,  1 ]
```

with `fx ≈ fy ≈ 600` and `(cx, cy) ≈ (320, 240)` for a 640×480 stream on a D455.

---

## 🟦 Print and prepare the ArUco marker

### 1. Generate the marker image

The package ships with a helper script:

```bash
python3 src/ros2_aruco_hand_eye_calibration/tools/generate_marker.py \
  --id 0 --dict DICT_4X4_50 --output aruco_4x4_id0.png
```

### 2. Print at a known physical size

Print the PNG on a normal A4 sheet **at scale**, measure with a caliper. Common sizes: **90 mm × 90 mm**. Write the measured side length down — you'll need it.

### 3. Mount it on a rigid flat board

Glue the printed marker to a flat board (foam-core, MDF, aluminum plate). **Flatness is critical** — a warped marker introduces depth-dependent pose error.

---

## 📐 The calibration math

The goal is to compute:

```
T_base_camera   ← the rigid transform from the robot's base_link
                  to the camera's optical frame
```

We compute it from three known transforms:

```
T_base_camera = T_base_marker  ·  inv(T_camera_marker)  ·  inv(T_link_optical)
```

Where:

| Transform | What it is | How we get it |
|---|---|---|
| `T_base_marker` | Marker pose in robot base_link | **Touch procedure** — we drive the tool tip to 3 known corners of the marker and record the joint state. The robot's forward kinematics gives us the corner positions. |
| `T_camera_marker` | Marker pose in camera optical frame | **ArUco detection** with `cv2.aruco` + `SOLVEPNP_IPPE_SQUARE`. Averaged over N frames for stability. |
| `T_link_optical` | The camera's color optical frame relative to the camera_link | **Known a priori** from the RealSense ROS driver — published as a static tf. |

### Why ArUco + touch (and not pure visual hand-eye)?

Classical Tsai/OpenCV hand-eye calibration (`cv::calibrateHandEye`) needs **N ≥ 10 paired** robot poses + camera observations. It's accurate but tedious. The touch + ArUco approach trades a one-time physical setup (printing + mounting the marker) for a **single calibration shot** that takes ~3 minutes. For static eye-to-hand setups, the accuracy is comparable.

### Why three corners (not four)?

Three non-collinear points fully define a frame in 3D. The fourth corner is redundant — using it would make the procedure longer without gaining accuracy. We pick **TL, TR, BL** to span an L-shape.

### The frame convention

```
   TL ●─────── TR    Standard cv2 IPPE_SQUARE convention:
      │         │       TL = (-s, +s, 0)
      │  ArUco  │       TR = (+s, +s, 0)
      │         │       BR = (+s, -s, 0)
   BL ●─────── BR       BL = (-s, -s, 0)

                     ⇒ x-axis = TL → TR
                     ⇒ y-axis = BL → TL
                     ⇒ z-axis = out of the page (right-hand rule)
```

We use `SOLVEPNP_IPPE_SQUARE` with **this exact corner order** so that the marker's frame axes match a right-hand convention with z pointing up out of the marker surface.

---

## 🎯 Step-by-step calibration procedure

### Step 0 — Prepare

- Camera bringup running and publishing `/camera/color/image_raw` + `/camera/color/camera_info`.
- Robot driver running and publishing `/joint_states` + the `tf` tree.
- ArUco marker placed flat on the work surface, fully visible in the camera image.
- Tool-tip Z offset measured: **the distance from the robot's flange link to the tip of whatever you're using to touch the marker corners**. For a stylus or pointed tool, this is typically 0.15 – 0.20 m. Write it down (e.g. `tool_z_offset = 0.190`).

### Step 1 — Put the robot in drag-teach mode

Each brand has a different command:

| Brand | Command |
|---|---|
| Fairino | `ros2 service call /fairino_remote_command_service fairino_msgs/srv/RemoteCmdInterface "{cmd_str: 'Mode(1)'}"` |
| UR | Press the "Freedrive" button on the teach pendant |
| Franka | Pull the white button on the wrist |
| KUKA | Activate Hand-Guiding mode |

You want to be able to **physically move the robot by hand** with all joints compliant.

### Step 2 — Touch the three corners

The calibration node will guide you with on-screen prompts:

1. **"Move the tool tip to the TOP-LEFT corner of the marker. Press [ENTER] when in position."**
2. The node reads `tf` once: the flange position + orientation in `base_link`.
3. Repeat for **TOP-RIGHT** and **BOTTOM-LEFT**.

**Tips for accuracy:**
- Use a sharp pointed tool — a 3D-printed stylus works great.
- Approach each corner straight down vertically — keeps the tool z-axis stable.
- Don't trust your eyes alone — use a magnifying glass if you can.
- The tool tip must touch the **exact corner of the printed black square** — not the corner of the paper.

### Step 3 — Sample the marker from the camera

The node then:

1. Subscribes to `/camera/color/image_raw`.
2. Collects **N frames** (default 50) over ~3 seconds.
3. For each frame, runs `cv2.aruco.detectMarkers` + `cv2.solvePnP` with `SOLVEPNP_IPPE_SQUARE`.
4. **Averages** translations and re-orthonormalizes the rotation to get a stable `T_camera_marker`.

### Step 4 — Compose the result

Plug everything into the formula. The node prints the result as an XML snippet:

```xml
<joint name="camera_joint" type="fixed">
  <parent link="base_link"/>
  <child link="camera_link"/>
  <origin xyz="0.123  0.456  0.789" rpy="0.123  0.456  0.789"/>
</joint>
```

Paste this snippet into your robot's URDF.xacro (typically as a child of `base_link`) and rebuild. Done.

---

## ▶️ Running the calibration node

After installing the package (see [the README](../README.md)) and putting the robot in drag-teach mode:

```bash
ros2 run ros2_aruco_hand_eye_calibration aruco_calibration_node --ros-args \
  -p marker_size:=0.090 \
  -p marker_id:=0 \
  -p aruco_dict:=DICT_4X4_50 \
  -p tool_z_offset:=0.190 \
  -p num_samples:=50 \
  -p flange_link:=tool0 \
  -p base_link:=base_link \
  -p camera_info_topic:=/camera/color/camera_info \
  -p camera_image_topic:=/camera/color/image_raw \
  -p camera_optical_frame:=camera_color_optical_frame \
  -p camera_link:=camera_link
```

Or use the example launch (and override what you need):

```bash
ros2 launch ros2_aruco_hand_eye_calibration calibration_example.launch.py \
  marker_size:=0.090 tool_z_offset:=0.190 flange_link:=tool0
```

Follow the on-screen prompts. The result prints at the end as an XML snippet — paste it into your URDF and rebuild.

---

## ✅ Verifying the calibration

Quick sanity check — no industrial pipeline needed:

```bash
# 1. Republish your updated URDF
ros2 launch robot_state_publisher robot_state_publisher

# 2. Confirm the static tf is alive
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
```

**Visual check in RViz:**

1. Open RViz.
2. Add a `TF` display — confirm `camera_color_optical_frame` appears at the physical location of the camera.
3. Add a `PointCloud2` display on `/camera/depth/color/points` with frame `base_link`.
4. The point cloud should overlay the real workspace in the correct position — your marker (or whatever is on the table) should be at `z ≈ table_height` in `base_link`.

**Quantitative check:**

Place a known object at a known position in `base_link` (e.g. the marker corner you already touched). With the calibration applied, the detected pose of the same object in the camera frame, transformed into `base_link`, should match within **2 – 3 mm**.

---

## ⚠️ Common failure modes

| Symptom | Likely cause | Fix |
|---|---|---|
| Calibration off by 5 – 10 cm | Wrong `tool_z_offset` | Re-measure with a caliper. Common mistake: measuring from the wrong reference frame. |
| Calibration off by a constant rotation | URDF includes the wrong convention for `camera_color_optical_frame` | Check `tf2_echo camera_link camera_color_optical_frame` — for RealSense, the optical frame is rotated by `(-π/2, 0, -π/2)` relative to `camera_link`. The vendor driver publishes this automatically — don't override it. |
| Calibration drifts every time you re-run | The robot's drag-teach mode has backlash | Touch each corner from the same approach direction. Use a sharp stylus. |
| ArUco detection unstable | Lighting too dim or marker too small in the image | Move camera closer, improve lighting, use a larger marker. |
| Depth values 6× too high or too low | Wrong `objPoints` order with `SOLVEPNP_IPPE_SQUARE` | Already handled inside the node — but if you re-implement, use TL, TR, BR, BL with `(-s, +s)`, `(+s, +s)`, `(+s, -s)`, `(-s, -s)`. |
| ROS 2 nodes don't see each other across machines | `RMW_IMPLEMENTATION` mismatch | `unset RMW_IMPLEMENTATION` on both, restart everything. |

---

## 🔄 Eye-in-hand variant

If the camera is **mounted on the wrist** instead of on a tripod, the procedure is almost identical, with one substitution:

- `T_base_camera` is no longer static — it's `T_base_flange · T_flange_camera`.
- You calibrate `T_flange_camera` (the rigid offset between the flange and the camera).
- The touch procedure stays the same, but the math composes the flange tf as well.

---

## 🚀 Next steps — going from calibration to production

Now you have a calibrated camera. The calibration is the **foundation** of every vision-driven application — but it's just the foundation. The next layers are:

| Layer | What it does | Where to learn it |
|---|---|---|
| **Object detection** | YOLO + TensorRT inference on the Jetson, publishing 2D detections | Tutorials on ultralytics + ROS 2 |
| **6D pose estimation** | Lifting 2D detections to 3D using the depth image + RANSAC plane fit | 6D pose estimation libraries |
| **Production pipeline** | Tying detection + calibration + IK + motion planning + scene management into a robust, swappable, reactive pick-and-place cycle | 👉 **[Learn Robotics with ROS — Industrial Robotics with Behavior Trees](https://learnroboticswithros.com)** |

### What the full course gives you (that this guide doesn't)

This free guide gets you to a **calibrated camera + a tf in your URDF**. Excellent for prototyping. But running a **production-grade pick-and-place application** on top of that calibration is a different game:

- 🎯 A **robot-agnostic Behavior Tree framework** with 16 reusable bricks (motion, perception, scene, tools)
- 🌀 The **single-solver principle** — why mixing MoveIt IK with vendor IK causes "j6 spin" and how to avoid it
- ⚡ A **vendor `MoveL` pluginlib backend** for linear motions on the vendor's IK branch
- 🧠 **Empirical bias correction** for residual vision/grasp offsets
- 🎬 The complete **YOLO + 6D pose + BT** pipeline running on Jetson + PC
- 🐳 **Docker images** ready to pull for the Jetson stack
- 📚 **Architecture lessons** — driver / framework / application three-tier design
- 🛠️ Hours of **video walk-throughs** and **GitHub repositories** with the full source

👉 **Take the full course at: [learnroboticswithros.com](https://learnroboticswithros.com)**

---

## 📬 Get in touch

Found a bug? Have a question? Want to share your calibration success story?

- 🎥 YouTube: [Learn Robotics with ROS](https://youtube.com/@learnroboticswithros)
- 📧 Email: **ros.master.ai@gmail.com**
- 🌐 Web: [learnroboticswithros.com](https://learnroboticswithros.com)

---

## 📄 License

This guide is released under **Creative Commons Attribution 4.0** — use it freely, share it, adapt it. Just credit the source.

Built with ❤️ for the global ROS 2 community.
