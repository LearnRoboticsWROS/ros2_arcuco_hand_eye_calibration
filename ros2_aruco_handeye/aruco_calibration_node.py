#!/usr/bin/env python3
# Copyright 2026 Learn Robotics with ROS
# Licensed under the Apache License, Version 2.0
"""
Robot-agnostic ArUco hand-eye camera calibration node.

Computes T_base_camera from:
    * A touch procedure on three known marker corners (TL, TR, BL) read via tf2
    * The marker pose averaged over N frames from cv2.aruco + SOLVEPNP_IPPE_SQUARE
    * The camera_link → optical_frame static transform from the camera driver

Composition:
    T_base_camera = T_base_marker · inv(T_camera_marker) · inv(T_link_optical)

Prints the final <joint name="camera_joint"> URDF snippet on completion.

Works with any 6-DoF robot driver and any RGB camera publishing standard
ROS 2 CameraInfo. See the README for usage and the docs/ folder for the
complete theory and procedure.
"""

import sys

import cv2
import cv2.aruco as aruco
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros
from tf_transformations import euler_from_matrix, quaternion_matrix


ARUCO_DICTS = {
    "DICT_4X4_50":   aruco.DICT_4X4_50,
    "DICT_4X4_100":  aruco.DICT_4X4_100,
    "DICT_4X4_250":  aruco.DICT_4X4_250,
    "DICT_4X4_1000": aruco.DICT_4X4_1000,
    "DICT_5X5_50":   aruco.DICT_5X5_50,
    "DICT_5X5_100":  aruco.DICT_5X5_100,
    "DICT_5X5_250":  aruco.DICT_5X5_250,
    "DICT_5X5_1000": aruco.DICT_5X5_1000,
    "DICT_6X6_50":   aruco.DICT_6X6_50,
    "DICT_6X6_100":  aruco.DICT_6X6_100,
    "DICT_6X6_250":  aruco.DICT_6X6_250,
    "DICT_6X6_1000": aruco.DICT_6X6_1000,
}


class ArucoCalibrator(Node):
    """ArUco hand-eye calibration node."""

    def __init__(self):
        super().__init__("aruco_calibration_node")

        self.declare_parameter("marker_size", 0.090)
        self.declare_parameter("marker_id", 0)
        self.declare_parameter("aruco_dict", "DICT_4X4_50")
        self.declare_parameter("tool_z_offset", 0.190)
        self.declare_parameter("num_samples", 50)
        self.declare_parameter("flange_link", "tool0")
        self.declare_parameter("base_link", "base_link")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("camera_image_topic", "/camera/color/image_raw")
        self.declare_parameter("camera_optical_frame", "camera_color_optical_frame")
        self.declare_parameter("camera_link", "camera_link")

        self.s        = float(self.get_parameter("marker_size").value) / 2.0
        self.id       = int(self.get_parameter("marker_id").value)
        self.dict_str = str(self.get_parameter("aruco_dict").value)
        self.tool_z   = float(self.get_parameter("tool_z_offset").value)
        self.N        = int(self.get_parameter("num_samples").value)
        self.flange   = str(self.get_parameter("flange_link").value)
        self.base     = str(self.get_parameter("base_link").value)
        self.opt_frame= str(self.get_parameter("camera_optical_frame").value)
        self.cam_link = str(self.get_parameter("camera_link").value)

        if self.dict_str not in ARUCO_DICTS:
            raise ValueError(
                f"Unknown aruco_dict '{self.dict_str}'. "
                f"Pick one of: {list(ARUCO_DICTS.keys())}")
        self.aruco_dict = aruco.getPredefinedDictionary(ARUCO_DICTS[self.dict_str])
        self.detector_params = aruco.DetectorParameters()

        # Canonical IPPE_SQUARE corner order (s = marker_size / 2).
        # Frame: x→right, y→up, z→out of marker plane (right-hand).
        self.obj_points = np.array([
            [-self.s,  self.s, 0.0],   # TL
            [ self.s,  self.s, 0.0],   # TR
            [ self.s, -self.s, 0.0],   # BR
            [-self.s, -self.s, 0.0],   # BL
        ], dtype=np.float32)

        self.tf_buf = tf2_ros.Buffer()
        self.tf_lst = tf2_ros.TransformListener(self.tf_buf, self)

        self.K = None
        self.dist = None
        self.cinfo_sub = self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self._cinfo_cb, 1)

        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            self.get_parameter("camera_image_topic").value,
            self._image_cb, 10)

        self._samples = []
        self._collecting = False

    def _cinfo_cb(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist = np.array(msg.d, dtype=np.float64)
            self.get_logger().info(
                f"Got camera intrinsics: fx={self.K[0,0]:.1f} cx={self.K[0,2]:.1f}")

    def _image_cb(self, msg: Image):
        if not self._collecting or self.K is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as exc:
            self.get_logger().warn(f"cv_bridge failed: {exc}")
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(
            gray, self.aruco_dict, parameters=self.detector_params)
        if ids is None:
            return
        ids_flat = ids.flatten().tolist()
        if self.id not in ids_flat:
            return
        idx = ids_flat.index(self.id)
        ok, rvec, tvec = cv2.solvePnP(
            self.obj_points, corners[idx].reshape(-1, 2),
            self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return
        R, _ = cv2.Rodrigues(rvec)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = tvec.flatten()
        self._samples.append(T)
        if len(self._samples) % 10 == 0:
            self.get_logger().info(
                f"  collected {len(self._samples)}/{self.N} samples")
        if len(self._samples) >= self.N:
            self._collecting = False

    # ------------------------------------------------------------------ touch

    def touch_corner(self, label: str) -> np.ndarray:
        """Prompt the operator, then read the corner position via tf2."""
        input(f"\n>>> Move the tool tip to the {label} corner of the marker. "
              "Press ENTER when in position...")
        # Drain any pending callbacks so tf is fresh.
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.1)
        tr = self.tf_buf.lookup_transform(
            self.base, self.flange, rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=2.0))
        t_flange = np.array([tr.transform.translation.x,
                             tr.transform.translation.y,
                             tr.transform.translation.z])
        q = tr.transform.rotation
        R_flange = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
        z_tool = R_flange[:, 2]
        corner = t_flange + self.tool_z * z_tool
        self.get_logger().info(
            f"  {label}: x={corner[0]:.4f} y={corner[1]:.4f} z={corner[2]:.4f}")
        return corner

    # -------------------------------------------------------------------- math

    @staticmethod
    def build_T_base_marker(TL, TR, BL) -> np.ndarray:
        """Build T_base_marker from three corners using a right-hand frame.

        Convention (matches the IPPE_SQUARE objPoints order in __init__):
            x-axis along TL → TR
            y-axis along BL → TL  (re-orthogonalized)
            z-axis = x × y        (out of the marker plane)
            origin = center of the TL-TR-BR-BL rectangle (BR inferred)
        """
        x_axis = TR - TL
        x_axis /= np.linalg.norm(x_axis)
        y_axis = TL - BL
        y_axis -= np.dot(y_axis, x_axis) * x_axis
        y_axis /= np.linalg.norm(y_axis)
        z_axis = np.cross(x_axis, y_axis)
        BR = TR + (BL - TL)
        center = (TL + TR + BL + BR) / 4.0
        T = np.eye(4)
        T[:3, 0] = x_axis
        T[:3, 1] = y_axis
        T[:3, 2] = z_axis
        T[:3, 3] = center
        return T

    @staticmethod
    def reorthonormalize(R: np.ndarray) -> np.ndarray:
        """Project a 3×3 matrix onto SO(3) via SVD."""
        U, _, Vt = np.linalg.svd(R)
        Rn = U @ Vt
        if np.linalg.det(Rn) < 0:
            U[:, -1] *= -1
            Rn = U @ Vt
        return Rn

    # ----------------------------------------------------------------- runner

    def run(self):
        self.get_logger().info("Waiting for CameraInfo...")
        while self.K is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=1.0)
        if not rclpy.ok():
            return

        print("\n=== HAND-EYE CALIBRATION ===\n")
        print("Step 1/2 — touch three corners of the marker.\n")
        TL = self.touch_corner("TOP-LEFT (TL)")
        TR = self.touch_corner("TOP-RIGHT (TR)")
        BL = self.touch_corner("BOTTOM-LEFT (BL)")

        T_bm = self.build_T_base_marker(TL, TR, BL)
        print(f"\nT_base_marker translation: {T_bm[:3, 3]}")

        print("\nStep 2/2 — sampling marker pose from the camera...\n")
        self._samples = []
        self._collecting = True
        while self._collecting and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        if len(self._samples) == 0:
            self.get_logger().error(
                "No ArUco detections collected. "
                "Check the marker visibility, ID, and dictionary.")
            return

        T_cm = np.mean(np.stack(self._samples), axis=0)
        T_cm[:3, :3] = self.reorthonormalize(T_cm[:3, :3])
        print(f"\nAveraged T_camera_marker translation: {T_cm[:3, 3]}")

        # T_link_optical from the camera driver's static tf.
        tr = self.tf_buf.lookup_transform(
            self.cam_link, self.opt_frame, rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=2.0))
        T_lo = np.eye(4)
        T_lo[:3, 3] = [tr.transform.translation.x,
                       tr.transform.translation.y,
                       tr.transform.translation.z]
        q = tr.transform.rotation
        T_lo[:3, :3] = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]

        # T_base_camera = T_base_marker · inv(T_camera_marker) · inv(T_link_optical)
        T_bc = T_bm @ np.linalg.inv(T_cm) @ np.linalg.inv(T_lo)

        x, y, z = T_bc[:3, 3]
        rpy = euler_from_matrix(T_bc)

        print("\n" + "=" * 60)
        print("RESULT — paste into your URDF.xacro")
        print("=" * 60 + "\n")
        print(f'<joint name="camera_joint" type="fixed">')
        print(f'  <parent link="{self.base}"/>')
        print(f'  <child link="{self.cam_link}"/>')
        print(f'  <origin xyz="{x:.6f} {y:.6f} {z:.6f}" '
              f'rpy="{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"/>')
        print(f'</joint>\n')


def main(args=None):
    rclpy.init(args=args)
    try:
        node = ArucoCalibrator()
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"\n[ERROR] {exc}", file=sys.stderr)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
