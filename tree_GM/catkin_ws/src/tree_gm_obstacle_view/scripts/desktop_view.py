#!/usr/bin/env python3
"""Serve ROS measurements to a LAN browser; all 3-D rendering runs in the client."""

import functools
import gzip
import json
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PosePath
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf.transformations import quaternion_matrix
from visualization_msgs.msg import Marker


VIEW_STREAMS = {
    "obstacles": {"camera", "depth", "obstacles"},
    "localization": {"camera", "depth", "camera_pose", "localization_path"},
    "fusion": {"camera", "depth", "fusion_obstacles", "fusion_path", "fusion_route", "camera_pose", "localization_path"},
    "fusion_camera": {"camera", "depth", "obstacles"},
    "planning": {"camera", "depth", "planning_map", "planned_path", "planning_pose"},
    "simulation": {"camera", "depth", "simulation_map", "simulation_inflated",
                   "planned_path", "execution_path", "simulation_pose"},
}


def cloud_bytes(message):
    """Repack finite XYZ and existing RGB without changing geometry or precision."""
    types = {PointField.FLOAT32: "f4", PointField.FLOAT64: "f8"}
    fields = {f.name: f for f in message.fields}
    if not all(n in fields for n in ("x", "y", "z")):
        raise ValueError("Point cloud has no XYZ")
    endian = ">" if message.is_bigendian else "<"
    if message.row_step < message.width * message.point_step:
        raise ValueError("Invalid point cloud row size")
    if len(message.data) < message.row_step * message.height:
        raise ValueError("Incomplete point cloud")
    names, formats, offsets = [], [], []
    for name in ("x", "y", "z"):
        f = fields[name]
        if f.datatype not in types or f.count != 1:
            raise ValueError("Unsupported point coordinate")
        names.append(name)
        formats.append(endian + types[f.datatype])
        offsets.append(f.offset)
    color = fields.get("rgb", fields.get("rgba"))
    if color is not None:
        if color.datatype not in (PointField.FLOAT32, PointField.UINT32) or color.count != 1:
            raise ValueError("Unsupported packed point color")
        names.append("rgb")
        formats.append(endian + "u4")  # Preserve the packed bits, including FLOAT32 RGB.
        offsets.append(color.offset)
    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets,
                      "itemsize": message.point_step})
    source = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                        strides=(message.row_step, message.point_step)).reshape(-1)
    valid = np.isfinite(source["x"]) & np.isfinite(source["y"]) & np.isfinite(source["z"])
    result = np.empty(int(valid.sum()), dtype=[("x", "<f4"), ("y", "<f4"),
                                              ("z", "<f4"), ("rgb", "<u4")])
    for name in ("x", "y", "z"):
        result[name] = source[name][valid]
    result["rgb"] = source["rgb"][valid] & 0xFFFFFF if color is not None else 0xFFAA28
    return result.tobytes(), len(result)


def image_bytes(message, lossless):
    channels = {"mono8": 1, "8UC1": 1, "bgr8": 3, "rgb8": 3}
    count = channels.get(message.encoding)
    if count is None or message.step < message.width * count:
        raise ValueError("Unsupported image format")
    if len(message.data) < message.step * message.height:
        raise ValueError("Incomplete image")
    image = np.ndarray((message.height, message.width, count), dtype=np.uint8,
                       buffer=message.data, strides=(message.step, count, 1))
    if count == 1:
        image = image[:, :, 0]
    elif message.encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    extension, options = (".png", [cv2.IMWRITE_PNG_COMPRESSION, 1]) if lossless else (
        ".jpg", [cv2.IMWRITE_JPEG_QUALITY, 85])
    ok, encoded = cv2.imencode(extension, image, options)
    if not ok:
        raise ValueError("Image encoding failed")
    return encoded.tobytes(), "image/png" if lossless else "image/jpeg"


def path_bytes(message):
    points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                       for p in message.poses], dtype="<f4").reshape(-1, 3)
    # Reject the whole path rather than joining across missing/invalid segments.
    if not np.isfinite(points).all():
        raise ValueError("Invalid trajectory coordinates")
    if any(p.header.frame_id not in ("", message.header.frame_id) for p in message.poses):
        raise ValueError("Trajectory coordinate frames differ")
    return points.tobytes(), len(points)


def planning_goal(coordinates, origin, height):
    basis = quaternion_matrix(origin["quaternion"])[:3, :3]
    position = np.asarray(origin["position"])
    if abs(basis[2, 2]) < 0.1:
        raise ValueError("初始相机姿态接近竖直，请将相机放平后重设观察原点")
    xy = np.asarray(coordinates)
    z = (height - position[2] - basis[2, :2] @ xy) / basis[2, 2]
    return position + basis @ np.r_[xy, z]


class LatestStore:
    """One current value per stream; slow clients skip superseded measurements."""
    def __init__(self):
        self.condition = threading.Condition()
        self.session = uuid4().hex
        self.default_view = "obstacles"
        self.shared_fusion_display = False
        self.sequence = 0
        self.assets = {}
        self.metrics = {}
        self.errors = {}
        self.received = {}
        self.replaced = {}

    def put(self, name, data, metadata, now=None):
        with self.condition:
            self.sequence += 1
            item = dict(metadata, version=self.sequence, received=time.monotonic() if now is None else now)
            self.assets[name] = (item, data)
            self.errors.pop(name, None)
            self.condition.notify_all()

    def metric(self, name, value):
        with self.condition:
            self.sequence += 1
            self.metrics[name] = {"value": value, "received": time.monotonic()}
            self.condition.notify_all()

    def error(self, name, error):
        with self.condition:
            self.errors[name] = str(error)[:250]

    def packet(self, after, ros_now, wait=0.7, include=None):
        with self.condition:
            self.condition.wait_for(lambda: self.sequence > after, timeout=wait)
            metadata = {"session": self.session, "sequence": self.sequence, "server_ros_time": ros_now(),
                        "default_view": self.default_view,
                        "shared_fusion_display": self.shared_fusion_display,
                        "assets": {}, "metrics": {}, "errors": dict(self.errors),
                        "received": dict(self.received), "replaced": dict(self.replaced)}
            parts, offset = [], 0
            for name, (details, data) in self.assets.items():
                item = dict(details)
                item["since_receive_s"] = max(0, time.monotonic() - item.pop("received"))
                metadata["assets"][name] = item
                # Metadata always describes the latest value; binary content is incremental.
                if details["version"] > after and (include is None or name in include):
                    item.update(offset=offset, length=len(data))
                    parts.append(data)
                    offset += len(data)
            for name, details in self.metrics.items():
                metadata["metrics"][name] = dict(
                    value=details["value"], since_receive_s=max(0, time.monotonic() - details["received"]))
            encoded = json.dumps(metadata, ensure_ascii=False, allow_nan=False,
                                 separators=(",", ":")).encode("utf-8")
        return struct.pack("<I", len(encoded)) + encoded + b"".join(parts)


class DesktopView:
    def __init__(self):
        cv2.setNumThreads(1)
        self.store = LatestStore()
        self.pending = {}
        self.last_client = float("-inf")
        self.pending_condition = threading.Condition()
        self.fps = float(rospy.get_param("~max_fps", 10.0))
        if not 1 <= self.fps <= 30:
            raise ValueError("Display rate must be in [1, 30]")
        self.output = Path(rospy.get_param("~output_dir"))
        self.output.mkdir(parents=True, exist_ok=True)
        self.web_root = Path(rospy.get_param("~web_root")).resolve()
        self.fusion_goal = (rospy.Publisher("/fusion/goal", PosePath, queue_size=1)
                            if rospy.get_param("~enable_fusion_goal", False) else None)
        if self.fusion_goal is not None:
            self.store.default_view = "fusion"
        self.subscribers = []
        shared_display = rospy.get_param("~shared_fusion_display", False)
        self.store.shared_fusion_display = shared_display
        streams = [
            ("camera", rospy.get_param("~camera_topic", "/oak/right/image_rect"), Image, "image"),
            ("depth", "/obstacles/depth_color", Image, "image"),
            ("obstacles", "/obstacles/points", PointCloud2, "cloud"),
            ("fusion_cloud", "/fusion/cloud", PointCloud2, "cloud"),
            ("fusion_obstacles", "/fusion/rviz_cloud" if shared_display else "/fusion/front_obstacles", PointCloud2, "cloud"),
            ("planning_map", "/avoidance/occupancy_inflate", PointCloud2, "cloud"),
            ("simulation_map", "/map_generator/global_cloud", PointCloud2, "cloud"),
            ("simulation_inflated", "/grid_map/occupancy_inflate", PointCloud2, "cloud"),
            ("localization_path", "/localization/camera_path", PosePath, "path"),
            ("planned_path", "/avoidance/planned_path", PosePath, "path"),
            ("execution_path", "/odom_visualization/path", PosePath, "path"),
            ("camera_pose", "/localization/camera_pose", PoseStamped, "pose"),
            ("simulation_pose", "/odom_visualization/pose", PoseStamped, "pose"),
            ("planning_pose", "/avoidance/odom", Odometry, "odom"),
        ]
        for name, topic, datatype, kind in streams:
            self.subscribers.append(rospy.Subscriber(
                topic, datatype, functools.partial(self.enqueue, name, kind, topic),
                queue_size=1, buff_size=16 * 1024 * 1024, tcp_nodelay=True))
        for name, topic in (("depth", "/obstacles/status"), ("localization", "/localization/status"),
                            ("visual_quality", "/localization/visual_quality")):
            self.subscribers.append(rospy.Subscriber(
                topic, String, functools.partial(self.on_status, name), queue_size=1))
        self.subscribers.extend((
            rospy.Subscriber("/fusion/planned_path", PosePath, self.on_fusion_path, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber("/fusion/goal", PosePath, self.on_fusion_goal, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber("/fusion/planner/start_occupied", Bool, self.on_start_occupied, queue_size=1),
        ))
        if shared_display:
            self.subscribers.append(rospy.Subscriber(
                "/fusion/rviz_route", Marker, self.on_fusion_marker, queue_size=1, tcp_nodelay=True))
        self.worker = threading.Thread(target=self.process, daemon=True)
        self.worker.start()
        handler = functools.partial(ViewHandler, owner=self)
        self.server = ThreadingHTTPServer(
            (rospy.get_param("~address", "0.0.0.0"), int(rospy.get_param("~port", 8080))), handler)
        self.server.daemon_threads = True
        rospy.on_shutdown(self.stop)
        self.server_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.server_thread.start()
        rospy.loginfo("Desktop viewer listening on %s:%s", *self.server.server_address)
        self.diagnostics = rospy.Timer(rospy.Duration(5), self.save_diagnostics)

    def enqueue(self, name, kind, topic, message):
        with self.pending_condition:
            if name in self.pending:
                self.store.replaced[name] = self.store.replaced.get(name, 0) + 1
            self.store.received[name] = self.store.received.get(name, 0) + 1
            self.pending[name] = (kind, topic, message, time.monotonic(), rospy.Time.now().to_sec())
            self.pending_condition.notify()

    def on_status(self, name, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                raise ValueError("Expected status object")
            # Reject NaN and Infinity before they can poison an HTTP response.
            json.dumps(value, allow_nan=False)
            self.store.metric(name, value)
        except (ValueError, TypeError) as error:
            self.store.error(name + "_status", error)

    def on_fusion_path(self, message):
        stamp = message.header.stamp.to_sec()
        metadata = {"kind": "path", "topic": "/fusion/planned_path", "stamp": stamp,
                    "frame": message.header.frame_id, "stride": 12, "count": 0, "route_state": "cleared"}
        try:
            data, count = path_bytes(message)
            if count >= 2 and message.poses[-1].header.stamp.to_sec() > stamp:
                points = np.frombuffer(data, dtype="<f4").reshape(-1, 3)
                moving = np.any(np.ptp(points, axis=0) > 1e-5)
                metadata.update(count=count, end_stamp=message.poses[-1].header.stamp.to_sec(),
                                route_state="moving" if moving else "hold")
            self.store.put("fusion_path", data if metadata["count"] else b"", metadata)
        except ValueError as error:
            self.store.put("fusion_path", b"", metadata)
            self.store.error("fusion_path", error)

    def on_fusion_marker(self, message):
        if message.ns != "ego_route" or message.id != 0:
            return
        metadata = {"kind": "dashed", "topic": "/fusion/rviz_route",
                    "frame": message.header.frame_id, "stamp": message.header.stamp.to_sec(),
                    "stride": 12, "count": 0, "route_state": "cleared"}
        data = b""
        try:
            if message.action == Marker.ADD:
                if message.type != Marker.LINE_LIST or message.header.frame_id != "global":
                    raise ValueError("Unsupported fusion route marker")
                points = np.array([[p.x, p.y, p.z] for p in message.points], dtype="<f4").reshape(-1, 3)
                color = [message.color.r, message.color.g, message.color.b]
                if len(points) % 2 or not np.isfinite(points).all() or not np.isfinite(color + [message.color.a]).all():
                    raise ValueError("Invalid fusion route marker")
                route_state, _, path_stamp = message.text.partition(" ")
                if path_stamp:
                    seconds, nanoseconds = divmod(int(path_stamp), 1000000000)
                    metadata["path_stamp"] = rospy.Time(seconds, nanoseconds).to_sec()
                data = points.tobytes()
                metadata.update(count=len(points), color=color, alpha=message.color.a,
                                route_state=route_state)
            self.store.put("fusion_route", data, metadata)
        except ValueError as error:
            self.store.put("fusion_route", b"", metadata)
            self.store.error("fusion_route", error)

    def on_fusion_goal(self, message):
        if message.poses:
            stamp = message.header.stamp.to_sec()
            with self.store.condition:
                current = self.store.metrics.get("fusion_goal", {}).get("value", {})
                if stamp > current.get("stamp", 0):
                    self.store.metric("fusion_goal", {"stamp": stamp})

    def on_start_occupied(self, message):
        self.store.metric("fusion_start", {"occupied": message.data})

    def set_fusion_goal(self, payload):
        if self.fusion_goal is None or self.fusion_goal.get_num_connections() == 0:
            raise ValueError("融合规划器尚未连接")
        coordinates = [payload[key] for key in ("forward_m", "left_m")]
        if any(type(v) not in (int, float) or not np.isfinite(v) for v in coordinates):
            raise ValueError("目标坐标无效")
        now = rospy.Time.now()
        with self.store.condition:
            status = self.store.metrics.get("localization", {}).get("value", {})
            cloud = self.store.assets.get("fusion_cloud", ({}, None))[0]
            if not status.get("valid") or not 0 <= now.to_sec() - status["stamp"] <= 0.5:
                raise ValueError("等待有效定位")
            if not status.get("fusion_ready", True):
                raise ValueError(status.get("fusion_block_reason") or "等待稳定的双目参照")
            if payload.get("reference_stamp") != status.get("reference_stamp"):
                raise ValueError("观察原点已更新，请重新选择目标")
            if not cloud.get("count") or not 0 <= now.to_sec() - cloud["stamp"] <= 0.35:
                raise ValueError("等待新鲜的双目点云")
            point = planning_goal(coordinates, status["origin_in_global"], 1.0)
            goal = PoseStamped()
            goal.header.stamp = now
            goal.header.frame_id = "global"
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = point
            goal.pose.orientation.w = 1.0
            message = PosePath(header=goal.header, poses=[goal])
            self.fusion_goal.publish(message)
            self.on_fusion_goal(message)

    def process(self):
        while not rospy.is_shutdown():
            started = time.monotonic()
            with self.pending_condition:
                self.pending_condition.wait_for(lambda: bool(self.pending) or rospy.is_shutdown(), timeout=0.5)
                pending, self.pending = self.pending, {}
            for name, (kind, topic, message, received, received_ros) in pending.items():
                if kind in ("image", "cloud") and time.monotonic() - self.last_client > 3:
                    continue  # Retain paths/poses so a later viewer can inspect the history.
                try:
                    encode_started = time.monotonic()
                    metadata = {"kind": kind, "topic": topic, "stamp": message.header.stamp.to_sec(),
                                "frame": message.header.frame_id,
                                "age_at_receive_ms": (received_ros - message.header.stamp.to_sec()) * 1000}
                    if kind == "image":
                        data, mime = image_bytes(message, name == "depth")
                        metadata.update(mime=mime, width=message.width, height=message.height)
                    elif kind == "cloud":
                        data, count = cloud_bytes(message)
                        metadata.update(count=count, stride=16)
                    elif kind == "path":
                        data, count = path_bytes(message)
                        metadata.update(count=count, stride=12)
                    else:
                        pose = message.pose.pose if kind == "odom" else message.pose
                        xyz = [pose.position.x, pose.position.y, pose.position.z]
                        quaternion = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
                        if not np.isfinite(xyz + quaternion).all() or np.linalg.norm(quaternion) < 0.5:
                            raise ValueError("Invalid pose")
                        metadata.update(position=xyz, quaternion=quaternion)
                        data = b""
                    metadata["encode_ms"] = round((time.monotonic() - encode_started) * 1000, 1)
                    self.store.put(name, data, metadata, received)
                except (ValueError, TypeError, cv2.error) as error:
                    self.store.error(name, error)
                    rospy.logwarn_throttle(5, "Desktop view %s: %s", name, error)
            remaining = 1 / self.fps - (time.monotonic() - started)
            if remaining > 0:
                with self.pending_condition:
                    self.pending_condition.wait_for(rospy.is_shutdown, timeout=remaining)

    def save_diagnostics(self, _event):
        with self.store.condition:
            now = rospy.Time.now().to_sec()
            report = {"stamp": now, "max_fps": self.fps, "render_location": "client",
                      "client_active": time.monotonic() - self.last_client <= 3,
                      "errors": dict(self.store.errors), "received": dict(self.store.received),
                      "superseded_before_encoding": dict(self.store.replaced),
                      "assets": {name: dict(info, source_age_ms=(now - info["stamp"]) * 1000)
                                 for name, (info, _data) in self.store.assets.items()}}
            snapshots = [(filename, self.store.assets[name][1]) for name, filename in (
                ("camera", "desktop-camera.jpg"), ("depth", "desktop-depth.png"),
                ("obstacles", "desktop-cloud.bin")) if name in self.store.assets]
        temporary = self.output / "desktop-view-status.tmp"
        try:
            temporary.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
            temporary.replace(self.output / "desktop-view-status.json")
            for filename, data in snapshots:
                temporary = self.output / (filename + ".tmp")
                temporary.write_bytes(data)
                temporary.replace(self.output / filename)
        except (OSError, ValueError) as error:
            rospy.logwarn_throttle(10, "Unable to save desktop diagnostics: %s", error)

    def stop(self):
        with self.pending_condition:
            self.pending_condition.notify_all()
        self.server.shutdown()
        self.server.server_close()


class ViewHandler(BaseHTTPRequestHandler):
    # HTTP/1.0 closes each response, bounding transport queues to one packet per fetch.
    def __init__(self, *args, owner, **kwargs):
        self.owner = owner
        super().__init__(*args, **kwargs)

    def setup(self):
        super().setup()
        self.connection.settimeout(3)

    def log_message(self, _format, *args):
        pass

    def reply(self, code, data, content_type):
        compressed = (content_type == "application/octet-stream" and len(data) > 512000
                      and "gzip" in self.headers.get("Accept-Encoding", ""))
        if compressed:
            data = gzip.compress(data, compresslevel=1)
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if compressed:
            self.send_header("Content-Encoding", "gzip")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass

    def do_GET(self):
        parsed = urlsplit(self.path)
        if parsed.path == "/api/frame":
            try:
                self.owner.last_client = time.monotonic()
                query = parse_qs(parsed.query)
                after = max(-1, int(query.get("after", ["-1"])[0]))
                if "session" in query and query["session"][0] != self.owner.store.session:
                    after = -1
                include = VIEW_STREAMS.get(query.get("view", [""])[0])
                data = self.owner.store.packet(after, lambda: rospy.Time.now().to_sec(), include=include)
                self.reply(200, data, "application/octet-stream")
            except (ValueError, TypeError):
                self.reply(400, b"Invalid sequence", "text/plain")
            return
        assets = {"/": ("index.html", "text/html; charset=utf-8"),
                  "/view.js": ("view.js", "text/javascript; charset=utf-8"),
                  "/style.css": ("style.css", "text/css; charset=utf-8")}
        if parsed.path not in assets:
            self.reply(404, b"Not found", "text/plain")
            return
        filename, mime = assets[parsed.path]
        self.reply(200, (self.owner.web_root / filename).read_bytes(), mime)

    def do_POST(self):
        if self.path == "/api/fusion/goal":
            try:
                if self.headers.get_content_type() != "application/json":
                    raise ValueError("目标请求需要 JSON")
                length = int(self.headers.get("Content-Length", 0))
                if not 0 < length <= 1024:
                    raise ValueError("目标请求的长度无效")
                payload = json.loads(self.rfile.read(length))
                if not isinstance(payload, dict):
                    raise ValueError("目标请求无效")
                self.owner.set_fusion_goal(payload)
                result = {"success": True, "message": "目标已发给 EGO-Planner，等待规划路线"}
            except (ValueError, KeyError, TypeError, OverflowError, rospy.ROSException) as error:
                result = {"success": False, "message": str(error)}
            self.reply(200 if result["success"] else 400, json.dumps(result, ensure_ascii=False).encode(),
                       "application/json")
            return
        services = {"/api/stationary/start": "/localization/start_stationary_test",
                    "/api/stationary/finish": "/localization/finish_stationary_test",
                    "/api/reference/reset": "/localization/reset_reference"}
        if self.path not in services:
            self.reply(404, b"Not found", "text/plain")
            return
        try:
            rospy.wait_for_service(services[self.path], timeout=0.8)
            response = rospy.ServiceProxy(services[self.path], Trigger)()
            result = {"success": response.success, "message": response.message}
        except (rospy.ROSException, rospy.ServiceException) as error:
            result = {"success": False, "message": str(error)}
        self.reply(200, json.dumps(result, ensure_ascii=False).encode(), "application/json")


if __name__ == "__main__":
    rospy.init_node("desktop_view")
    viewer = DesktopView()
    rospy.spin()
