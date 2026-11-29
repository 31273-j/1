#!/usr/bin/env python3
"""Render current, spatially supported depth with matching image/cloud colors."""

import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header, String


def decode_depth(message):
    formats = {"16UC1": "u2", "32FC1": "f4"}
    if message.encoding not in formats:
        raise ValueError("Unsupported depth encoding " + message.encoding)
    dtype = np.dtype((">" if message.is_bigendian else "<") + formats[message.encoding])
    if message.step < message.width * dtype.itemsize or len(message.data) < message.step * message.height:
        raise ValueError("Incomplete depth image")
    image = np.ndarray((message.height, message.width), dtype=dtype,
                       buffer=message.data, strides=(message.step, dtype.itemsize))
    return image.astype(np.float32) * (0.001 if message.encoding == "16UC1" else 1.0)


def calibration_error(message, info):
    if info is None:
        return "Waiting for camera calibration"
    if (message.width, message.height) != (info.width, info.height):
        return "Depth and calibration sizes differ"
    if message.header.frame_id != info.header.frame_id:
        return "Depth and calibration frames differ"
    if not np.isfinite(info.P).all() or min(info.P[0], info.P[5]) <= 0:
        return "Invalid camera focal lengths"
    if not (0 <= info.P[2] < message.width and 0 <= info.P[6] < message.height):
        return "Camera principal point is outside image"
    if info.binning_x > 1 or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset:
        return "Expected full-resolution depth calibration"
    return ""


def supported_depth(image, minimum, maximum, planning_maximum=None):
    valid = np.isfinite(image) & (image >= minimum) & (image <= maximum)
    depth = np.where(valid, image, 0).astype(np.float32)
    padded = np.pad(depth, 1)
    support = np.zeros(depth.shape, dtype=np.uint8)
    tolerance = 0.03 + 0.02 * depth
    beyond_planning = depth > planning_maximum if planning_maximum is not None else None
    height, width = depth.shape
    for row, column in ((0, 0), (0, 1), (0, 2), (1, 0), (1, 2), (2, 0), (2, 1), (2, 2)):
        neighbor = padded[row:row + height, column:column + width]
        agrees = (neighbor > 0) & (np.abs(neighbor - depth) <= tolerance)
        if beyond_planning is not None:
            # A display-only sample must not make a previously rejected planning
            # pixel pass the neighborhood test at the old range boundary.
            agrees &= beyond_planning | (neighbor <= planning_maximum)
        support += agrees
    return np.where(valid & (support >= 2), depth, 0).astype(np.float32)


def depth_colors(depth, minimum, maximum):
    normalized = np.clip((depth - minimum) / (maximum - minimum), 0, 1)
    # Avoid the very dark endpoints of TURBO. Near is red and far is blue.
    indices = np.round(224 - normalized * 192).astype(np.uint8)
    colors = cv2.applyColorMap(indices, cv2.COLORMAP_TURBO)
    colors[depth <= 0] = (45, 45, 45)
    return colors


def depth_preview(depth, colors, minimum, maximum, status="", age_ms=None):
    height, width = depth.shape
    preview = np.full((height + 76, width, 3), 25, dtype=np.uint8)
    preview[:height] = colors
    valid = depth > 0
    description = status
    if not description:
        description = "No usable depth"
        if valid.any():
            description = "Usable {:.0f}% | Closest {:.2f} m".format(
                100 * valid.mean(), float(depth[valid].min()))
    if age_ms is not None:
        description += " | Age {:.0f} ms".format(age_ms)
    cv2.putText(preview, description, (10, height + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1)
    ramp = np.linspace(minimum, maximum, width - 20, dtype=np.float32)[None, :]
    bar = depth_colors(ramp, minimum, maximum)
    preview[height + 28:height + 38, 10:width - 10] = bar
    label = "{:.2f} m   near -> far   {:.1f} m | Gray = no usable depth".format(minimum, maximum)
    cv2.putText(preview, label, (10, height + 60), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
    return preview


def point_cloud(depth, colors, info, header, stride, planning_maximum=None):
    sampled = depth[::stride, ::stride]
    if planning_maximum is not None:
        # Keep the original near samples and limit the extra display bandwidth.
        outside = sampled > planning_maximum
        outside[::2, ::2] = False
        sampled = np.where(outside, 0, sampled)
    rows, columns = np.nonzero(sampled > 0)
    z = sampled[rows, columns]
    points = np.empty(len(z), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
    points["x"] = (columns * stride - info.P[2]) * z / info.P[0]
    points["y"] = (rows * stride - info.P[6]) * z / info.P[5]
    points["z"] = z
    bgr = colors[rows * stride, columns * stride].astype(np.uint32)
    points["rgb"] = (bgr[:, 2] << 16) | (bgr[:, 1] << 8) | bgr[:, 0]
    fields = [PointField(name, offset, PointField.FLOAT32, 1)
              for name, offset in (("x", 0), ("y", 4), ("z", 8))]
    fields.append(PointField("rgb", 12, PointField.UINT32, 1))
    return PointCloud2(header=header, height=1, width=len(points), fields=fields,
                       is_bigendian=False, point_step=16, row_step=16 * len(points),
                       data=points.tobytes(), is_dense=True)


class DepthView:
    def __init__(self):
        self.minimum = float(rospy.get_param("~min_depth", 0.22))
        self.maximum = float(rospy.get_param("~max_depth", 4.0))
        requested_view_maximum = float(rospy.get_param("~view_max_depth", self.maximum))
        self.view_maximum = max(self.maximum, requested_view_maximum)
        self.stride = int(rospy.get_param("~cloud_stride", 2))
        self.display_expiry = float(rospy.get_param("~display_expiry_s", 2.0))
        if (not 0 < self.minimum < self.maximum or not np.isfinite(requested_view_maximum) or self.stride < 1
                or not np.isfinite(self.display_expiry) or self.display_expiry <= 0.5):
            raise ValueError("Invalid depth range or cloud stride")
        self.output_dir = Path(rospy.get_param("~output_dir"))
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.camera_info = None
        self.lock = threading.Lock()
        self.pending_condition = threading.Condition()
        self.pending_depth = None
        self.superseded_frames = 0
        self.snapshot_busy = False
        self.last_frame = None
        self.last_header = None
        self.last_snapshot = 0.0
        self.last_clear = 0.0
        self.last_health_write = 0.0
        self.frame = "oak_right_camera_optical_frame"
        self.shape = (400, 640)
        self.cloud_pub = rospy.Publisher("/obstacles/points", PointCloud2, queue_size=1)
        self.image_pub = rospy.Publisher("/obstacles/depth_color", Image, queue_size=1)
        self.status_pub = rospy.Publisher("/obstacles/status", String, queue_size=1)
        self.info_sub = rospy.Subscriber("/oak/stereo/camera_info", CameraInfo, self.on_info, queue_size=1)
        self.depth_sub = rospy.Subscriber("/oak/stereo/image_raw", Image, self.on_depth,
                                          queue_size=1, buff_size=2 * 1024 * 1024, tcp_nodelay=True)
        self.worker = threading.Thread(target=self.process_latest, daemon=True)
        self.worker.start()
        self.watchdog = rospy.Timer(rospy.Duration(0.2), self.check_freshness)

    def on_info(self, message):
        self.camera_info = message

    def publish_image(self, preview, header):
        message = Image(header=header, height=preview.shape[0], width=preview.shape[1],
                        encoding="bgr8", is_bigendian=False, step=preview.shape[1] * 3,
                        data=preview.tobytes())
        self.image_pub.publish(message)

    def publish_status(self, header, age, error="", point_count=0, **details):
        age_ms = None
        if age is not None:
            age_ms = round(age * 1000, 1)
        report = {"stamp": header.stamp.to_sec(), "frame_age_ms": age_ms,
                  "state": error or "valid", "displayed_points": point_count,
                  "measurement_fresh": age is not None and 0 <= age <= 0.5 and not error,
                  "display_range_m": [self.minimum, self.view_maximum]}
        report.update(details)
        payload = json.dumps(report)
        self.status_pub.publish(String(data=payload))
        if time.monotonic() - self.last_health_write >= 1:
            self.last_health_write = time.monotonic()
            try:
                temporary = self.output_dir / "live-frame-health.tmp"
                temporary.write_text(payload + "\n")
                temporary.replace(self.output_dir / "live-frame-health.json")
            except OSError as error:
                rospy.logwarn_throttle(10, "Unable to save frame health: %s", error)

    def clear_display(self, status, header):
        depth = np.zeros(self.shape, dtype=np.float32)
        colors = depth_colors(depth, self.minimum, self.view_maximum)
        preview = depth_preview(depth, colors, self.minimum, self.view_maximum, status)
        self.publish_image(preview, header)
        self.cloud_pub.publish(PointCloud2(header=header, height=1, width=0,
                                          fields=[PointField("x", 0, PointField.FLOAT32, 1),
                                                  PointField("y", 4, PointField.FLOAT32, 1),
                                                  PointField("z", 8, PointField.FLOAT32, 1),
                                                  PointField("rgb", 12, PointField.UINT32, 1)],
                                          point_step=16, row_step=0, data=b"", is_dense=True))

    def on_depth(self, message):
        with self.pending_condition:
            if self.pending_depth is not None:
                self.superseded_frames += 1
            self.pending_depth = (message, rospy.Time.now().to_nsec())
            self.pending_condition.notify()

    def process_latest(self):
        while not rospy.is_shutdown():
            with self.pending_condition:
                self.pending_condition.wait_for(lambda: self.pending_depth is not None, timeout=0.5)
                message, self.pending_depth = self.pending_depth, None
            if message is not None:
                self.process_depth(*message)

    def process_depth(self, message, received_ns=None):
        with self.lock:
            info = self.camera_info
            self.shape = (message.height, message.width)
            self.frame = message.header.frame_id
            self.last_header = message.header
            age = (rospy.Time.now() - message.header.stamp).to_sec()
            error = calibration_error(message, info)
            # Display delayed measurements with their real timestamps and an explicit
            # warning. This viewer is independent of the planner's freshness gate.
            # Clearing at 500 ms made normal latency jitter flash the entire cloud.
            if not 0 <= age <= self.display_expiry:
                error = "Depth timestamp age {:.0f} ms".format(age * 1000)
            if error:
                rospy.logwarn_throttle(3, error)
                self.clear_display(error, message.header)
                self.publish_status(message.header, age, error)
                return
            try:
                raw = decode_depth(message)
            except ValueError as error:
                rospy.logerr_throttle(3, str(error))
                self.clear_display(str(error), message.header)
                self.publish_status(message.header, age, str(error))
                return
            self.last_frame = time.monotonic()
            delayed = age > 0.5
            planning_limit = self.maximum if self.view_maximum > self.maximum else None
            depth = supported_depth(raw, self.minimum, self.view_maximum, planning_limit)
            colors = depth_colors(depth, self.minimum, self.view_maximum)
            cloud = point_cloud(depth, colors, info, message.header, self.stride, planning_limit)
            cloud_published_ns = rospy.Time.now().to_nsec()
            self.cloud_pub.publish(cloud)
            warning = "DELAYED measurement" if delayed else ""
            preview = depth_preview(depth, colors, self.minimum, self.view_maximum, warning, age_ms=age * 1000)
            self.publish_image(preview, message.header)
            valid = np.isfinite(raw) & (raw > 0)
            in_range = valid & (raw >= self.minimum) & (raw <= self.view_maximum)
            self.publish_status(message.header, age, "delayed" if delayed else "",
                                point_count=cloud.width, raw_valid_fraction=float(valid.mean()),
                                in_range_fraction=float(in_range.mean()),
                                filtered_fraction=float((depth > 0).mean()),
                                depth_stamp_ns=message.header.stamp.to_nsec(),
                                depth_received_ns=received_ns, cloud_published_ns=cloud_published_ns,
                                superseded_before_processing=self.superseded_frames)
            if time.monotonic() - self.last_snapshot >= 5 and not self.snapshot_busy:
                self.last_snapshot = time.monotonic()
                self.snapshot_busy = True
                threading.Thread(target=self.snapshot_worker,
                                 args=(message, info, raw, depth, preview, cloud.width, age),
                                 daemon=True).start()

    def snapshot_worker(self, *args):
        try:
            self.save_snapshot(*args)
        finally:
            with self.lock:
                self.snapshot_busy = False

    def save_snapshot(self, message, info, raw, depth, preview, point_count, age):
        valid = np.isfinite(raw) & (raw > 0)
        in_range = valid & (raw >= self.minimum) & (raw <= self.view_maximum)
        settings = rospy.get_param("/oak", {})
        keys = ("stereo_i_enable_companding", "stereo_i_subpixel", "stereo_i_enable_temporal_filter",
                "stereo_i_temporal_filter_persistency", "camera_i_enable_ir", "camera_i_laser_dot_brightness")
        report = {"stamp": message.header.stamp.to_sec(), "frame_age_s": age,
                  "depth_size": [message.width, message.height],
                  "camera_info_size": [info.width, info.height], "frame": message.header.frame_id,
                  "P": list(info.P), "display_range_m": [self.minimum, self.view_maximum],
                  "raw_valid_fraction": float(valid.mean()), "in_range_fraction": float(in_range.mean()),
                  "filtered_fraction": float((depth > 0).mean()), "displayed_points": point_count,
                  "driver_settings": {key: settings.get(key) for key in keys}}
        try:
            temporary = self.output_dir / "live-obstacle-status.tmp"
            temporary.write_text(json.dumps(report, indent=2) + "\n")
            temporary.replace(self.output_dir / "live-obstacle-status.json")
            temporary = self.output_dir / "live-depth.tmp"
            with temporary.open("wb") as stream:
                np.savez_compressed(stream, raw_depth_m=raw, filtered_depth_m=depth, P=info.P)
            temporary.replace(self.output_dir / "live-depth.npz")
            temporary = self.output_dir / "live-depth-preview.tmp.png"
            if cv2.imwrite(str(temporary), preview):
                temporary.replace(self.output_dir / "live-depth-preview.png")
        except OSError as error:
            rospy.logwarn_throttle(10, "Unable to save depth diagnostics: %s", error)

    def check_freshness(self, _event):
        with self.lock:
            now = time.monotonic()
            age = None
            if self.last_header is not None:
                age = (rospy.Time.now() - self.last_header.stamp).to_sec()
            if (self.last_frame is not None and now - self.last_frame <= 0.5
                    and age is not None and 0 <= age <= self.display_expiry):
                return
            if now - self.last_clear < 0.5:
                return
            self.last_clear = now
            header = self.last_header or Header(stamp=rospy.Time.now(), frame_id=self.frame)
            self.clear_display("Waiting for fresh camera depth", header)
            self.publish_status(header, age, "No fresh depth frames")


if __name__ == "__main__":
    rospy.init_node("obstacle_depth_view")
    viewer = DepthView()
    rospy.spin()
