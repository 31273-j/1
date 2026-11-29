#!/usr/bin/env python3
"""Save live depth and projection diagnostics for the obstacle viewer."""

import json
import os
from pathlib import Path

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


def depth_array(message):
    encodings = {"16UC1": "u2", "32FC1": "f4"}
    if message.encoding not in encodings:
        raise ValueError("Unsupported depth encoding " + message.encoding)
    dtype = np.dtype((">" if message.is_bigendian else "<") + encodings[message.encoding])
    image = np.ndarray((message.height, message.width), dtype=dtype,
                       buffer=message.data, strides=(message.step, dtype.itemsize))
    return image.astype(np.float32) * (0.001 if message.encoding == "16UC1" else 1.0)


def depth_statistics(image):
    valid = np.isfinite(image) & (image > 0)
    visible = valid & (image >= 0.35) & (image <= 4.5)
    display_range = valid & (image >= 0.35) & (image <= 12.0)
    sections = np.array_split(np.arange(image.shape[1]), 4)
    return {
        "valid_fraction_left_to_right_quarters": [float(valid[:, columns].mean()) for columns in sections],
        "within_0_35_to_4_5_m_fraction_quarters": [float(visible[:, columns].mean()) for columns in sections],
        "within_0_35_to_12_m_fraction_quarters": [float(display_range[:, columns].mean()) for columns in sections],
        "valid_depth_percentiles_m": np.percentile(image[valid], [1, 10, 50, 90, 99]).tolist() if valid.any() else [],
    }


def main():
    project = Path(__file__).resolve().parent.parent
    destination = project / "output/avoidance/depth-inspection"
    destination.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("ROS_LOG_DIR", str(destination / "ros-log"))
    rospy.init_node("inspect_obstacle_depth", anonymous=True)
    depth = rospy.wait_for_message("/oak/stereo/image_raw", Image, timeout=10)
    info = rospy.wait_for_message("/oak/stereo/camera_info", CameraInfo, timeout=10)
    cloud = rospy.wait_for_message("/obstacles/points", PointCloud2, timeout=10)
    image = depth_array(depth)
    report = {
        "depth": {"width": depth.width, "height": depth.height, "step": depth.step,
                  "encoding": depth.encoding, "frame": depth.header.frame_id,
                  **depth_statistics(image)},
        "camera_info": {"width": info.width, "height": info.height,
                        "frame": info.header.frame_id, "K": list(info.K), "P": list(info.P),
                        "binning_x": info.binning_x, "binning_y": info.binning_y,
                        "roi": {"x": info.roi.x_offset, "y": info.roi.y_offset,
                                "width": info.roi.width, "height": info.roi.height}},
        "cloud": {"width": cloud.width, "height": cloud.height, "frame": cloud.header.frame_id},
    }
    report["projection_checks"] = {
        "depth_and_camera_info_dimensions_match": (depth.width, depth.height) == (info.width, info.height),
        "depth_and_camera_info_frames_match": depth.header.frame_id == info.header.frame_id,
        "principal_point_inside_depth_image": 0 <= info.P[2] < depth.width and 0 <= info.P[6] < depth.height,
        "positive_focal_lengths": info.P[0] > 0 and info.P[5] > 0,
    }
    fields = {field.name: field for field in cloud.fields}
    dtype = np.dtype({"names": ["x", "y", "z"],
                      "formats": [(">" if cloud.is_bigendian else "<") + "f4"] * 3,
                      "offsets": [fields[name].offset for name in ("x", "y", "z")],
                      "itemsize": cloud.point_step})
    if any(fields[name].datatype != 7 for name in ("x", "y", "z")):
        raise ValueError("Expected FLOAT32 XYZ cloud fields")
    points = np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
                        strides=(cloud.row_step, cloud.point_step))
    xyz = np.stack([points[name] for name in ("x", "y", "z")], axis=-1)
    finite = np.isfinite(xyz).all(axis=-1)
    if finite.any():
        report["cloud"]["xyz_percentiles_1_50_99_m"] = np.percentile(xyz[finite], [1, 50, 99], axis=0).tolist()
    np.savez_compressed(destination / "depth.npz", depth_m=image)
    valid = np.isfinite(image) & (image > 0)
    normalized = np.zeros_like(image)
    normalized[valid] = np.clip((image[valid] - 0.35) / (12.0 - 0.35), 0, 1)
    preview = cv2.applyColorMap((normalized * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    preview[~valid] = 0
    if not cv2.imwrite(str(destination / "depth-preview.png"), preview):
        raise OSError("Failed to save depth preview")
    report_path = destination / "report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    print("Saved " + str(report_path))
    if not all(report["projection_checks"].values()):
        raise SystemExit("FAIL depth image and camera projection metadata are incompatible")
    print("PASS depth image dimensions, frame and projection checks")


if __name__ == "__main__":
    main()
