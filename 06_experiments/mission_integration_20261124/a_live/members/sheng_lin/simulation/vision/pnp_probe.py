"""Estimate a visible sign's board-face pose from one recorded RGB frame."""

import argparse
import csv
from pathlib import Path

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import CameraInfo, Image

from sign_detector import SignDetector


ROOT = Path(__file__).resolve().parent.parent
LABELS = {"exit00": "EXIT", "exit01": "EXIT", "valve03": "VALVE",
          "electric04": "ELECTRIC", "electric05": "ELECTRIC"}
INFO_TOPIC = "/inspection_camera/camera_info"
OPTICAL_FRAME = "inspection_camera_optical_frame"
MAX_RMS_PX = 2.0
# Top left, top right, bottom right, bottom left. Face x right, y down.
BOARD = np.array([[-0.24, -0.16, 0.0], [0.24, -0.16, 0.0],
                  [0.24, 0.16, 0.0], [-0.24, 0.16, 0.0]])


def camera_info_at(bag, stamp_ns):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"),
                ConverterOptions("", ""))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != INFO_TOPIC:
            continue
        info = deserialize_message(data, CameraInfo)
        stamp = info.header.stamp
        if stamp.sec * 10**9 + stamp.nanosec == stamp_ns:
            if info.header.frame_id != OPTICAL_FRAME:
                raise SystemExit(f"Unexpected camera frame: {info.header.frame_id}")
            return info
    raise SystemExit(f"No matching CameraInfo for timestamp {stamp_ns} in {bag.name}")

def read_bag_frame(bag, frame):
    from cv_bridge import CvBridge

    image_topic = "/inspection_camera/image"
    info_topic = "/inspection_camera/camera_info"
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="mcap"),
        ConverterOptions("", ""),
    )

    images = {}
    infos = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == image_topic:
            msg = deserialize_message(data, Image)
            records = images
        elif topic == info_topic:
            msg = deserialize_message(data, CameraInfo)
            records = infos
        else:
            continue

        stamp = msg.header.stamp
        records[stamp.sec * 1_000_000_000 + stamp.nanosec] = msg

    paired = sorted(images.keys() & infos.keys())
    print(f"bag={bag} paired_frames={len(paired)}")
    if not 1 <= frame <= len(paired):
        raise SystemExit(f"Frame {frame} is outside the paired range 1–{len(paired)}")

    stamp_ns = paired[frame - 1]
    image_msg = images[stamp_ns]
    info = infos[stamp_ns]
    if image_msg.header.frame_id != info.header.frame_id:
        raise SystemExit("Image and CameraInfo frame_id differ")

    image = CvBridge().imgmsg_to_cv2(image_msg, desired_encoding="bgr8")
    return image, info, stamp_ns

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("group", choices=LABELS)
    parser.add_argument("frame", type=int, help="One-based index in the exported group")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--bag", type=Path, help="Read image and CameraInfo from this MCAP bag")
    source.add_argument("--run-dir", type=Path,
                        help="Export directory containing results.csv and the group's raw PNGs")
    parser.add_argument("--holdout-dir", type=Path,
                        help="Directory containing <group>_take01 calibration bags for exported frames")
    args = parser.parse_args()
    if args.bag is not None and args.holdout_dir is not None:
        parser.error("--holdout-dir is used with --run-dir")

    if args.bag is not None:
        image, info, stamp_ns = read_bag_frame(args.bag, args.frame)
        image_source = args.bag
    else:
        holdout_dir = args.holdout_dir or ROOT / "validation/vision/holdout"
        bag = holdout_dir / f"{args.group}_take01"
        if not bag.exists():
            parser.error(f"Missing calibration bag {bag}. Supply its parent with --holdout-dir.")
        index = args.run_dir / "results.csv"
        if not index.is_file():
            parser.error(f"Missing exported capture index: {index}")
        with index.open() as stream:
            captures = [
                row for row in csv.DictReader(stream) if row["group"] == args.group
            ]
        if not 1 <= args.frame <= len(captures):
            parser.error(f"{args.group} has {len(captures)} exported frames; use a 1-based index")
        stamp_ns = int(captures[args.frame - 1]["stamp_ns"])
        info = camera_info_at(bag, stamp_ns)
        image_source = args.run_dir / args.group / f"{args.frame:02d}_raw.png"
        image = cv2.imread(str(image_source))

    if info.header.frame_id != OPTICAL_FRAME:
        raise SystemExit(f"Unexpected camera frame: {info.header.frame_id}")
    if image is None or image.shape[:2] != (info.height, info.width):
        raise SystemExit(f"Missing image or size differs from CameraInfo: {image_source}")

    accepted = [d for d in SignDetector().detect(image) if d["valid"]]
    expected = LABELS[args.group]
    if len(accepted) != 1 or accepted[0]["class_label"] != expected:
        raise SystemExit(f"Expected exactly one accepted {expected} detection")
    pixels = np.asarray(accepted[0]["corners_tl_tr_br_bl"], dtype=np.float64)
    K = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
    D = np.asarray(info.d, dtype=np.float64) if len(info.d) else None
    if not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0:
        raise SystemExit("Invalid camera intrinsics")
    count, rotations, translations, _ = cv2.solvePnPGeneric(
        BOARD, pixels, K, D, flags=cv2.SOLVEPNP_IPPE)
    print(f"group={args.group} frame={args.frame} optical_frame={info.header.frame_id} "
          f"stamp_ns={stamp_ns} candidates={count}")

    qualifying = []
    for index, (rvec, tvec) in enumerate(zip(rotations, translations), 1):
        rotation, _ = cv2.Rodrigues(rvec)
        projected, _ = cv2.projectPoints(BOARD, rvec, tvec, K, D)
        residual = projected.reshape(4, 2) - pixels
        rms = np.sqrt(np.mean(np.sum(residual**2, axis=1)))
        min_depth = (BOARD @ rotation.T + tvec.ravel())[:, 2].min()
        meets_gate = bool(np.isfinite(rms) and np.isfinite(min_depth)
                          and min_depth > 0 and rms <= MAX_RMS_PX)
        if meets_gate:
            qualifying.append(index)
        print(f"candidate {index}: xyz_m={tvec.ravel().round(4)} "
              f"front_normal={(-rotation[:, 2]).round(4)} "
              f"min_depth_m={min_depth:.4f} rms_px={rms:.3f} meets_gate={meets_gate}")
    status = {0: "NO_VALID_CANDIDATE", 1: "UNIQUE"}.get(len(qualifying), "AMBIGUOUS")
    print(f"RESULT group={args.group} frame={args.frame} status={status} "
          f"qualifying={qualifying}")


if __name__ == "__main__":
    main()
