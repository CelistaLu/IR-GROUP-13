import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from g13_interfaces.msg import SignDetection
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from pnp_probe import BOARD, MAX_RMS_PX, OPTICAL_FRAME
from sign_detector import SignDetector


MAX_IPPE_TRANSLATION_DELTA_M = 0.02


def unique_pose(detection, info, *, allow_ambiguous_orientation=True):
    """Return a pose when IPPE resolves the sign centre within tolerance."""
    pixels = np.asarray(detection["corners_tl_tr_br_bl"], dtype=np.float64)
    camera_matrix = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
    distortion = np.asarray(info.d, dtype=np.float64) if len(info.d) else None
    focal_lengths = camera_matrix[0, 0], camera_matrix[1, 1]
    if not np.isfinite(camera_matrix).all() or min(focal_lengths) <= 0:
        raise ValueError("Invalid camera intrinsics")

    _, rotations, translations, _ = cv2.solvePnPGeneric(
        BOARD, pixels, camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE
    )
    qualifying = []
    for rvec, tvec in zip(rotations, translations):
        rotation, _ = cv2.Rodrigues(rvec)
        projected, _ = cv2.projectPoints(
            BOARD, rvec, tvec, camera_matrix, distortion
        )
        residual = projected.reshape(4, 2) - pixels
        rms = float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
        min_depth = float((BOARD @ rotation.T + tvec.ravel())[:, 2].min())
        if math.isfinite(min_depth) and min_depth > 0 and rms <= MAX_RMS_PX:
            qualifying.append((rvec, tvec, rms))
    if len(qualifying) == 1:
        return qualifying[0]
    if len(qualifying) != 2 or not allow_ambiguous_orientation:
        return None

    first, second = qualifying
    centre_delta = np.linalg.norm(first[1].ravel() - second[1].ravel())
    if centre_delta <= MAX_IPPE_TRANSLATION_DELTA_M:
        # A consistent centre can support mapping even when orientation is ambiguous.
        return min(qualifying, key=lambda candidate: candidate[2])
    return None


class SignDetectionNode(Node):
    def __init__(self):
        super().__init__("sign_detection")
        self.target_id = self.declare_parameter("target_id", "").value
        self.expected_class = self.declare_parameter("expected_class", "").value
        evidence_dir = self.declare_parameter("evidence_dir", "").value
        slop = self.declare_parameter("sync_slop_sec", 0.02).value
        if not evidence_dir:
            raise ValueError("Set evidence_dir")

        if bool(self.target_id) != bool(self.expected_class):
            raise ValueError("Set both target_id and expected_class, or omit both")
        if not math.isfinite(slop) or slop <= 0:
            raise ValueError("sync_slop_sec must be positive and finite")

        self.evidence_dir = Path(evidence_dir).expanduser()
        self.evidence_dir.mkdir(parents=True, exist_ok=True)
        self.detector = SignDetector()
        self.bridge = CvBridge()
        self.last_publish = -math.inf
        self.publisher = self.create_publisher(
            SignDetection, "/inspection/detections", 10
        )
        self.image_sub = Subscriber(
            self, Image, "/inspection_camera/image",
            qos_profile=qos_profile_sensor_data,
        )
        self.info_sub = Subscriber(
            self, CameraInfo, "/inspection_camera/camera_info",
            qos_profile=qos_profile_sensor_data,
        )
        self.sync = ApproximateTimeSynchronizer(
            [self.image_sub, self.info_sub], queue_size=10, slop=slop
        )
        self.sync.registerCallback(self.on_frame)
        self.get_logger().info("Waiting for synchronized Image and CameraInfo")

    def on_frame(self, image_msg, info):
        frames = image_msg.header.frame_id, info.header.frame_id
        if frames != (OPTICAL_FRAME, OPTICAL_FRAME):
            self.get_logger().warning(
                f"Unexpected camera frames: {frames}", throttle_duration_sec=5.0
            )
            return
        if (image_msg.height, image_msg.width) != (info.height, info.width):
            self.get_logger().warning(
                "Image and CameraInfo sizes differ", throttle_duration_sec=5.0
            )
            return
        if self.expected_class and time.monotonic() - self.last_publish < 1.0:
            return

        self.get_logger().info("Received synchronized camera input", once=True)
        try:
            image = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding="bgr8")
            accepted = [d for d in self.detector.detect(image) if d["valid"]]

            if self.expected_class and (
                len(accepted) != 1
                or accepted[0]["class_label"] != self.expected_class
            ):
                self.get_logger().debug(
                    "Expected exactly one accepted detection of the configured class"
                )
                return

            detections = []
            for candidate in accepted:
                try:
                    pose = unique_pose(
                    candidate, info, allow_ambiguous_orientation=not self.expected_class
                )
                except (cv2.error, ValueError) as error:
                    self.get_logger().warning(
                        f"PnP failed: {error}", throttle_duration_sec=5.0
                    )
                    continue

                if pose is None:
                    self.get_logger().debug(
                        "PnP did not resolve a qualifying pose"
                    )
                    continue

                rvec, tvec, rms = pose
                detection = SignDetection()
                detection.header = image_msg.header
                detection.target_id = self.target_id
                detection.class_label = candidate["class_label"]
                detection.reprojection_error_px = rms
                detection.valid = True

                position = detection.camera_pose.position
                position.x, position.y, position.z = map(float, tvec.ravel())

                angle = float(np.linalg.norm(rvec))
                scale = math.sin(angle / 2) / angle if angle else 0.5
                orientation = detection.camera_pose.orientation
                orientation.x, orientation.y, orientation.z = map(
                    float, rvec.ravel() * scale
                )
                orientation.w = math.cos(angle / 2)
                detections.append(detection)

            if not detections:
                return

            stamp = image_msg.header.stamp
            path = self.evidence_dir / f"{stamp.sec}_{stamp.nanosec:09d}.png"
            if not cv2.imwrite(str(path), image):
                raise OSError(f"Could not save {path}")

        except (CvBridgeError, cv2.error, OSError, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return

        for detection in detections:
            detection.image_ref = path.name
            self.publisher.publish(detection)
            self.get_logger().info(f"Published {detection.class_label}: {path}")

        self.last_publish = time.monotonic()


def main():
    rclpy.init()
    try:
        node = SignDetectionNode()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
