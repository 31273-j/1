#!/usr/bin/env python3
"""Offline transport/geometry regression checks; never publish simulated ROS data."""
import importlib.util
import gzip
import io
import json
import struct
import sys
import tempfile
import threading
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import Quaternion, Transform, Vector3
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "catkin_ws/src/tree_gm_obstacle_view/scripts"


def module(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + ".py"))
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


view, depth_view = module("desktop_view"), module("depth_view")
checks = []


def passed(name):
    checks.append(name)


def unpack(packet):
    n, = struct.unpack_from("<I", packet)
    return json.loads(packet[4:4+n]), packet[4+n:]


def image_message(array, stamp=100):
    return Image(header=Header(stamp=rospy.Time.from_sec(stamp), frame_id="oak_right_camera_optical_frame"),
                 width=array.shape[1], height=array.shape[0], encoding="16UC1",
                 step=array.shape[1]*2, data=array.astype("<u2").tobytes())


# A browser that connects after a localization fault must still receive the
# last measured path, even if it was published before the browser opened.
viewer = view.DesktopView.__new__(view.DesktopView)
viewer.store = view.LatestStore()
viewer.store.default_view = "fusion"
viewer.pending_condition = threading.Condition()
viewer.last_client = float("-inf")
viewer.fps = 10
pose = view.PoseStamped(header=Header(stamp=rospy.Time.from_sec(100), frame_id="localization_origin"))
pose.pose.orientation.w = 1
path = view.PosePath(header=pose.header, poses=[pose])
viewer.pending = {
    "localization_path": ("path", "/localization/camera_path", path, time.monotonic(), 100),
    "camera_pose": ("pose", "/localization/camera_pose", pose, time.monotonic(), 100),
    "camera": ("image", "/oak/right/image_rect", Image(), time.monotonic(), 100),
}
with patch.object(rospy, "is_shutdown", side_effect=[False, True, True]):
    viewer.process()
metadata, data = unpack(viewer.store.packet(-1, lambda:120, wait=0, include=view.VIEW_STREAMS["fusion"]))
assert metadata["default_view"] == "fusion"
assert metadata["assets"]["localization_path"]["stamp"] == 100
assert metadata["assets"]["localization_path"]["count"] == 1
assert metadata["assets"]["camera_pose"]["position"] == [0, 0, 0]
assert "camera" not in metadata["assets"]
np.testing.assert_array_equal(np.frombuffer(data, dtype="<f4"), [0, 0, 0])
passed("Late browser connections receive the measured localization history, with its original timestamp")


# Verify raw RGB bits, row padding, endian conversion and invalid-point rejection.
for endian in ("<", ">"):
    dtype = np.dtype([("x", endian+"f4"), ("y", endian+"f4"), ("z", endian+"f4"), ("rgb", endian+"u4")])
    xyz = np.array([(1,2,3,0x12ABEF), (-1,.5,2,0xFF2010), (np.nan,0,0,0)], dtype=dtype)
    data = xyz[:2].tobytes()+b"padding!"+xyz[2:].tobytes()+xyz[1:2].tobytes()+b"padding!"
    cloud = PointCloud2(height=2, width=2, point_step=16, row_step=40,
                       is_bigendian=endian==">", data=data,
                       fields=[PointField(n,i*4,PointField.FLOAT32 if i<3 else PointField.UINT32,1)
                               for i,n in enumerate(("x","y","z","rgb"))])
    packed, count = view.cloud_bytes(cloud)
    actual = np.frombuffer(packed, dtype=[("xyz","<f4",3),("rgb","<u4")])
    assert count == 3
    np.testing.assert_array_equal(actual["xyz"], [[1,2,3],[-1,.5,2],[-1,.5,2]])
    np.testing.assert_array_equal(actual["rgb"], [0x12ABEF,0xFF2010,0xFF2010])
passed("XYZ/RGB exact round trip with endian and padded rows; NaN removed")

store = view.LatestStore()
for i in range(100):
    store.put("obstacles", bytes([i]), {"kind":"cloud", "stamp":i, "count":1})
metadata, data = unpack(store.packet(-1, lambda:100, wait=0))
assert len(store.assets) == 1 and data == b"\x63" and metadata["assets"]["obstacles"]["stamp"] == 99
increment, data = unpack(store.packet(metadata["sequence"], lambda:101, wait=0))
assert not data and "offset" not in increment["assets"]["obstacles"]
passed("Slow consumers receive latest value; unchanged geometry not retransmitted")

# Real saved OAK depth, processed offline. This is not a live accuracy measurement.
source = np.load(ROOT / "output/avoidance/live-depth.npz")
raw = source["raw_depth_m"]
filtered = depth_view.supported_depth(raw, .22, 4)
wide = depth_view.supported_depth(raw, .22, 6, 4)
np.testing.assert_array_equal(np.where(wide <= 4, wide, 0), filtered)
assert np.any(wide > 4) and wide.max() <= 6
boundary = np.array([[4.03, 4.03, 4.03], [4.03, 3.99, 4.03], [4.03, 4.03, 4.03]], dtype=np.float32)
assert depth_view.supported_depth(boundary, .22, 6, 4)[1, 1] == 0
passed("Extended depth retains the exact old planning-range pixels, including at the 4 m filter boundary")
colors = depth_view.depth_colors(filtered, .22, 4)
preview = depth_view.depth_preview(filtered, colors, .22, 4)
info = CameraInfo(width=raw.shape[1], height=raw.shape[0], P=source["P"].tolist(),
                  header=Header(frame_id="oak_right_camera_optical_frame"))
header = Header(stamp=rospy.Time.from_sec(100), frame_id=info.header.frame_id)
cloud = depth_view.point_cloud(filtered, colors, info, header, 2)
encoded_cloud, count = view.cloud_bytes(cloud)
assert encoded_cloud == cloud.data and count == cloud.width
point_dtype = np.dtype([("xyz", "<f4", 3), ("rgb", "<u4")])
old_points = np.frombuffer(cloud.data, dtype=point_dtype)["xyz"]
wide_cloud = depth_view.point_cloud(wide, depth_view.depth_colors(wide,.22,6), info, header, 2, 4)
wide_points = np.frombuffer(wide_cloud.data, dtype=point_dtype)["xyz"]
np.testing.assert_array_equal(wide_points[wide_points[:,2] <= 4], old_points)
assert wide_cloud.width > count and len(wide_points[wide_points[:,2] > 4]) <= raw.size / 16
passed("Saved real OAK cloud reaches transport byte-for-byte, including colors")

bridge = module("avoidance_inputs")
aligned = bridge.AvoidanceInputs.__new__(bridge.AvoidanceInputs)
aligned.fusion = True
aligned.planning_max_depth = 4
aligned.localization = {"valid": True, "stamp": 100.15}
aligned.camera_info = info
aligned.front_range, aligned.front_half_width, aligned.front_half_height = 4, 1, .65
aligned.auto_goal_pub = None
aligned.depth_lock = threading.Lock()
newer_stamp = rospy.Time.from_sec(100.18)
newer_cloud = depth_view.point_cloud(filtered, colors, info, Header(stamp=newer_stamp,
                                     frame_id=header.frame_id), 2)
aligned.depth_frames = deque([(cloud, header.stamp.to_nsec()), (newer_cloud, newer_stamp.to_nsec())])
aligned.timing_pub = None
aligned.last_depth_stamp = None
pose_watermark = Header(stamp=rospy.Time.from_sec(100.1))
aligned.odometry_tf = SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
    header=pose_watermark, transform=Transform(translation=Vector3(1,2,3), rotation=Quaternion(0,0,0,1))))
aligned.camera_tf = SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
    transform=Transform(rotation=Quaternion(0,0,0,1))))
world_clouds = []
front_clouds = []
aligned.cloud_pub = SimpleNamespace(publish=world_clouds.append)
aligned.front_obstacles_pub = SimpleNamespace(publish=front_clouds.append)
with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(100.2)):
    aligned.publish_cloud(None)
assert len(world_clouds) == 1
assert len(front_clouds) == 1 and front_clouds[0].header.stamp == header.stamp
world_cloud = world_clouds[0]
assert world_cloud.header.frame_id == "global" and world_cloud.header.stamp == header.stamp
assert 0 < world_cloud.width <= count
world_points = np.frombuffer(world_cloud.data, dtype="<f4").reshape(-1,3)
source_points = bridge.filtered_points(cloud) + [1,2,3]
original_indices = np.unique(np.floor(source_points / .075).astype(np.int32),
                             axis=0, return_index=True)[1]
np.testing.assert_array_equal(bridge.voxel_indices(source_points), original_indices)
np.testing.assert_array_equal(world_points, source_points[original_indices].astype("<f4"))
np.testing.assert_allclose(world_points.min(axis=0), source_points.min(axis=0), atol=.075)
aligned.depth_frames = deque([(wide_cloud, header.stamp.to_nsec()), (newer_cloud, newer_stamp.to_nsec())])
aligned.last_depth_stamp = None
with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(100.2)):
    aligned.publish_cloud(None)
assert world_clouds.pop().data == world_cloud.data
pose_watermark.stamp = rospy.Time.from_sec(100.2)
with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(100.23)):
    aligned.publish_cloud(None)
assert len(world_clouds) == 2 and world_clouds[-1].header.stamp == newer_stamp
aligned.last_depth_stamp = None
aligned.localization["valid"] = False
with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(100.2)):
    aligned.publish_cloud(None)
assert len(world_clouds) == 2
passed("Saved filtered depth is projected into the planner frame at capture time and withheld on invalid localization")
passed("Depth ahead of the pose stream does not starve a newer-than-last frame already covered by the pose history")

# A wide red overlay contains the actual farther samples even when the planning
# input contains only the original near samples or no samples at all.
aligned.localization["valid"] = True
aligned.front_range = 6
aligned.camera_tf = SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
    transform=Transform(rotation=Quaternion(0, np.sqrt(.5), 0, np.sqrt(.5)))))
measured = np.array([[0,0,3.5], [0,0,5.5], [0,0,6.2]], dtype="<f4")
sizes = [(2, 1, [3.5, 5.5]), (1, 0, [5.5]), (3, 1, [3.5, 5.5])]
for length, planned, displayed in sizes:
    points = measured[1:2] if length == 1 else measured[:length]
    sample = PointCloud2(header=header, height=1, width=length, fields=cloud.fields[:3],
                         point_step=12, row_step=length * 12, data=points.tobytes())
    aligned.depth_frames = deque([(sample, header.stamp.to_nsec())])
    aligned.last_depth_stamp = None
    world_clouds.clear()
    with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(100.2)):
        aligned.publish_cloud(None)
    assert len(world_clouds) == planned
    if planned:
        np.testing.assert_allclose(bridge.filtered_points(world_clouds[0]), [[4.5, 2, 3]])
    np.testing.assert_allclose(bridge.filtered_points(front_clouds[-1])[:, 0] - 1, displayed)
passed("The red obstacle view extends to 6 m while EGO receives only the original planning depths")

objects = np.array([[1, 0, 0], [1, 0, -0.6], [1, 0.8, 0], [-1, 0, 0], [3, 0, 0]])
np.testing.assert_array_equal(bridge.frontal_mask(objects, np.zeros(3), [1,0,0], 4,1,.65),
                              [True, True, True, False, True])
np.testing.assert_array_equal(bridge.frontal_mask(objects, np.zeros(3), [-1,0,0], 4,1,.65),
                              [False, False, False, True, False])
assert not bridge.frontal_mask(objects, np.zeros(3), [0,0,1], 4,1,.65).any()
passed("The forward obstacle overlay follows camera yaw and omits points outside the horizontal and height corridor")

pixels = [(row, col) for row in range(6, 16, 2) for col in range(10, 20, 2)]
shape = np.array([((col-info.P[2])/info.P[0], (row-info.P[6])/info.P[5], 1) for row,col in pixels])
colors = bridge.obstacle_colors(shape, info)
assert colors[0] == 0xFF624E and colors[12] == 0xB52D24
rgb_cloud = bridge.point_message(shape, header.stamp, colors)
rgba_bytes, rgba_count = view.cloud_bytes(rgb_cloud)
assert rgba_count == len(shape)
assert np.frombuffer(rgba_bytes, dtype="<u4").reshape(-1, 4)[12, 3] == colors[12]
passed("Obstacle outlines and fills use the same measured depth points and preserve their colors in transport")

goals = []
aligned.auto_goal_pub = SimpleNamespace(get_num_connections=lambda:2, publish=goals.append)
aligned.auto_goal_distance = 3.5
aligned.goal_seen = False
aligned.start_occupied = True
aligned.previous_ready_cloud = aligned.first_ready_cloud = None
with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(101)):
    for frame in range(10):
        stamp = rospy.Time.from_sec(100 + frame * 0.1)
        aligned.maybe_preview_goal(stamp, np.array([1,2,.1]), [0,1,0])
    assert not goals
    aligned.start_occupied = False
    for frame in range(10):
        stamp = rospy.Time.from_sec(101 + frame * 0.1)
        aligned.maybe_preview_goal(stamp, np.array([1,2,.1]), [0,1,0])
assert len(goals) == 1 and goals[0].header.frame_id == "global"
goal = goals[0].poses[0].pose.position
np.testing.assert_allclose([goal.x,goal.y,goal.z], [1,5.5,1])
passed("A steady depth stream submits exactly one forward preview goal to EGO-Planner")
image = Image(header=header, width=preview.shape[1], height=preview.shape[0],
              encoding="bgr8", step=preview.shape[1]*3, data=preview.tobytes())
png, mime = view.image_bytes(image, True)
assert mime == "image/png"
np.testing.assert_array_equal(cv2.imdecode(np.frombuffer(png,np.uint8),cv2.IMREAD_COLOR), preview)
passed("Depth display PNG is lossless")

class Publisher:
    def __init__(self): self.messages=[]
    def publish(self, value): self.messages.append(value)

viewer = depth_view.DepthView.__new__(depth_view.DepthView)
viewer.minimum, viewer.maximum, viewer.view_maximum, viewer.stride, viewer.display_expiry = .22,4,4,2,2
viewer.lock = threading.Lock()
viewer.camera_info = info
viewer.cloud_pub, viewer.image_pub, viewer.status_pub = Publisher(),Publisher(),Publisher()
viewer.last_frame = None
viewer.last_header = None
viewer.last_snapshot = time.monotonic()
viewer.last_clear = 0
viewer.last_health_write = time.monotonic()
viewer.snapshot_busy = False
viewer.superseded_frames = 0
with tempfile.TemporaryDirectory() as temporary:
    viewer.output_dir = Path(temporary)
    raw_mm = np.nan_to_num(raw*1000).clip(0,65535).astype("<u2")
    message = image_message(raw_mm)
    with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(100.525)):
        viewer.process_depth(message)
        status = json.loads(viewer.status_pub.messages[-1].data)
        assert status["state"] == "delayed" and not status["measurement_fresh"]
        assert viewer.cloud_pub.messages[-1].width > 0
        assert viewer.cloud_pub.messages[-1].header.stamp == message.header.stamp
    with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(100.49)):
        viewer.process_depth(message)
        assert json.loads(viewer.status_pub.messages[-1].data)["measurement_fresh"]
    with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(102.1)):
        viewer.check_freshness(None)
        assert viewer.cloud_pub.messages[-1].width == 0
        assert not json.loads(viewer.status_pub.messages[-1].data)["measurement_fresh"]
    info.width += 1
    with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(100.2)):
        viewer.process_depth(message)
        assert viewer.cloud_pub.messages[-1].width == 0
passed("525 ms frames labeled delayed with original stamp; expired/calibration-invalid frames clear")

# Exercise the actual HTTP handler without requiring a network socket.
class Connection:
    def __init__(self, request): self.input=io.BytesIO(request); self.output=io.BytesIO()
    def makefile(self,*args,**kwargs): return self.input
    def sendall(self,data): self.output.write(data)
    def settimeout(self,timeout): pass

owner = SimpleNamespace(store=store, web_root=ROOT/"web/desktop")
connection = Connection(b"GET /view.js HTTP/1.0\r\n\r\n")
view.ViewHandler(connection,("127.0.0.1",1234),None,owner=owner)
assert b"200 OK" in connection.output.getvalue()
assert b"no-store" in connection.output.getvalue()
assert (ROOT/"web/desktop/view.js").read_bytes() in connection.output.getvalue()
connection = Connection(b"GET /../../README.md HTTP/1.0\r\n\r\n")
view.ViewHandler(connection,("127.0.0.1",1234),None,owner=owner)
assert b"404 Not Found" in connection.output.getvalue()
with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(101)):
    connection = Connection(b"GET /api/frame?after=-1 HTTP/1.0\r\n\r\n")
    view.ViewHandler(connection,("127.0.0.1",1234),None,owner=owner)
    packet = connection.output.getvalue().split(b"\r\n\r\n",1)[1]
    metadata,data=unpack(packet)
    assert data == b"\x63" and metadata["server_ros_time"] == 101
passed("Actual HTTP routes, binary framing, no-cache assets and path isolation")

with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(101)):
    connection = Connection(b"GET /api/frame?after=300&session=previous HTTP/1.0\r\n\r\n")
    view.ViewHandler(connection,("127.0.0.1",1234),None,owner=owner)
    packet = connection.output.getvalue().split(b"\r\n\r\n",1)[1]
    metadata, data = unpack(packet)
    assert metadata["session"] == store.session and data == b"\x63"
passed("Browser receives a fresh full packet after the server session changes")

view_store = view.LatestStore()
view_store.put("obstacles", encoded_cloud, {"count": count, "stamp": 100})
view_store.put("fusion_cloud", world_cloud.data, {"count": world_cloud.width, "stamp": 100})
view_store.put("fusion_obstacles", rgba_bytes, {"count": rgba_count, "stamp": 100})
owner_with_clouds = SimpleNamespace(store=view_store)
for selection, stream, expected in [("fusion", "fusion_obstacles", rgba_bytes),
                                    ("fusion_camera", "obstacles", encoded_cloud)]:
    with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(101)):
        request = f"GET /api/frame?after=-1&view={selection} HTTP/1.0\r\n\r\n".encode()
        connection = Connection(request)
        view.ViewHandler(connection, ("127.0.0.1",1234), None, owner=owner_with_clouds)
    packet = connection.output.getvalue().split(b"\r\n\r\n",1)[1]
    metadata, data = unpack(packet)
    assert data == expected and metadata["assets"]["fusion_cloud"]["count"] == world_cloud.width
    assert {name for name, item in metadata["assets"].items() if "offset" in item} == {stream}
passed("Fused and camera views receive only the displayed cloud; planner freshness stays available as metadata")

viewer = view.DesktopView.__new__(view.DesktopView)
viewer.store = view.LatestStore()
goals = []
viewer.fusion_goal = SimpleNamespace(get_num_connections=lambda:1, publish=goals.append)
viewer.store.put("fusion_cloud", b"", {"count":1, "stamp":100})
angle = np.deg2rad(50)
origin = {"position":[2,3,.2], "quaternion":[0,np.sin(angle/2),0,np.cos(angle/2)]}
viewer.store.metric("localization", {"valid":True, "stamp":100, "reference_stamp":99, "origin_in_global":origin})
for reference_stamp, success in [(98, False), (99, True)]:
    payload = json.dumps({"forward_m":2, "left_m":.5, "reference_stamp":reference_stamp}).encode()
    request = (b"POST /api/fusion/goal HTTP/1.0\r\nContent-Type: application/json\r\nContent-Length: "
               + str(len(payload)).encode() + b"\r\n\r\n" + payload)
    with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(100.2)):
        connection = Connection(request)
        view.ViewHandler(connection, ("127.0.0.1",1234), None, owner=viewer)
    assert json.loads(connection.output.getvalue().split(b"\r\n\r\n",1)[1])["success"] == success
assert len(goals) == 1 and goals[0].header.frame_id == "global"
point = goals[0].poses[0].pose.position
basis = view.quaternion_matrix(origin["quaternion"])[:3,:3]
np.testing.assert_allclose((basis.T @ (np.array([point.x,point.y,point.z])-origin["position"]))[:2], [2,.5])
assert np.isclose(point.z, 1)
passed("Click target maps to the planner's fixed height and rejects a mismatched display origin")

rviz = module("fusion_rviz")
shared = rviz.FusionRviz.__new__(rviz.FusionRviz)
shared.lock = threading.Lock()
shared.localization = {"valid": True, "stamp": 100, "reference_stamp": 99}
shared.cloud = world_cloud
shared.cloud.header.stamp = rospy.Time.from_sec(100)
shared.obstacles = shared.shown_cloud = world_cloud
shared.path = None
shared.start_occupied = False
shared.start_cleared_at = rospy.Time()
shared.last_path_stamp = rospy.Time()
shared.shown_path_stamp = None
shared.goal_stamp = rospy.Time.from_sec(99)
shared.cloud_pub, shared.route_pub = Publisher(), Publisher()
shared.publish_status = lambda *args: None
route = view.PosePath(header=Header(stamp=rospy.Time.from_sec(100), frame_id="global"))
for stamp, x in [(100, 0), (101, 1), (102, 2)]:
    pose = view.PoseStamped(header=Header(stamp=rospy.Time.from_sec(stamp), frame_id="global"))
    pose.pose.position.x, pose.pose.position.z = x, 1
    route.poses.append(pose)
shared.on_path(route)
for now in (100.1, 100.2, 100.6, 100.8, 101.1, 102.1):
    shared.localization["stamp"] = now - 0.02
    if now >= 100.8:
        shared.cloud.header.stamp = rospy.Time.from_sec(now)
    if now == 101.1:
        # 点云恢复后先等待新路径；以下消息用同一段几何验证独立的新轨迹时间戳。
        shared.on_path(view.PosePath(header=route.poses[1].header, poses=route.poses[1:]))
    with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(now)):
        shared.refresh(None)
    marker = shared.route_pub.messages[-1]
    viewer.on_fusion_marker(marker)
    metadata, data = viewer.store.assets["fusion_route"]
    if now < 100.6 or now == 101.1:
        source_stamp = 101 if now == 101.1 else 100
        assert marker.header.stamp == rospy.Time.from_sec(now)
        assert marker.text == f"live {rospy.Time.from_sec(source_stamp).to_nsec()}"
        assert metadata["route_state"] == "live" and metadata["path_stamp"] == source_stamp
        points = np.frombuffer(data, dtype="<f4").reshape(-1, 3)
        np.testing.assert_allclose(points[0], [now - 100, 0, 1])
        assert 1.9 < points[-1, 0] <= 2
        assert np.all(points[:, 0] >= np.float32(now - 100))
    else:
        assert marker.action == rviz.Marker.DELETE and metadata["route_state"] == "cleared"
        assert metadata["count"] == 0 and not data
passed("The RViz marker provides the time-clipped EGO path and removes stale or expired geometry")

# 从 RViz 原本的 2D Nav Goal 回调改选。短时断云只转交已有目标的改选，并等待规划器给出有效结果。
clicks = []
shared.goal_pub = SimpleNamespace(get_num_connections=lambda: 1, publish=clicks.append)
shared.goal_stamp = rospy.Time()
shared.localization["stamp"] = 104.95
shared.cloud.header.stamp = rospy.Time.from_sec(104.5)
click = view.PoseStamped(header=Header(frame_id="global"))
with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(105)):
    shared.on_goal(click)
    assert not clicks and "未提交" in shared.goal_feedback
    shared.on_planner_goal(view.PosePath(header=Header(stamp=rospy.Time.from_sec(104)), poses=[click]))
    shared.on_goal(click)
    assert len(clicks) == 1 and clicks[0].header.stamp == rospy.Time.from_sec(105)
    assert "改选请求" in shared.goal_feedback
    shared.on_path(route)
    shared.refresh(None)
    assert shared.route_pub.messages[-1].action == rviz.Marker.DELETE
    shared.cloud.header.stamp = rospy.Time.from_sec(104)
    shared.on_goal(click)
    assert len(clicks) == 1 and "未提交" in shared.goal_feedback
passed("RViz forwards a manual replacement goal during a short cloud gap and waits for a new planner path")

# bool 占用状态和样条属于不同 ROS 话题。覆盖同一规划时刻任意到达顺序及同刻撤线的优先级。
for release, path_first in ((110, False), (120, True)):
    now = rospy.Time.from_sec(release)
    with patch.object(rospy.Time, "now", return_value=now):
        shared.on_start_occupied(rviz.Bool(True))
        shared.cloud.header.stamp = now
        shared.localization["stamp"] = release
        a = view.PoseStamped(header=Header(frame_id="global", stamp=now))
        b = view.PoseStamped(header=Header(frame_id="global", stamp=now + rospy.Duration(1)))
        b.pose.position.x = 1
        new_route = view.PosePath(header=a.header, poses=[a, b])
        if path_first:
            shared.on_path(new_route)
            shared.refresh(None)
            assert shared.route_pub.messages[-1].action == rviz.Marker.DELETE
        shared.on_start_occupied(rviz.Bool(False))
        if not path_first:
            shared.on_path(new_route)
        shared.refresh(None)
        assert shared.route_pub.messages[-1].action == rviz.Marker.ADD
        shared.on_path(view.PosePath(header=a.header))
        shared.on_path(new_route)
        shared.refresh(None)
        assert shared.route_pub.messages[-1].action == rviz.Marker.DELETE
passed("A path stamped at start clearance displays in either arrival order; same-time withdrawal takes priority")
shared.status_pub = SimpleNamespace(get_num_connections=lambda:0)
shared.status_text = "old status"
with patch.object(rviz.PILImage, "new", side_effect=AssertionError("Unsubscribed RViz panel was rendered")):
    rviz.FusionRviz.publish_status(shared, rospy.Time.from_sec(103), False, None, None)
assert shared.status_text is None
passed("A Windows-only viewer skips rendering the unused RViz status image on Jetson")

large = b"point-cloud-pattern" * 40000
store.put("large_cloud", large, {"kind":"cloud", "stamp":100, "count":0})
with patch.object(rospy.Time,"now",return_value=rospy.Time.from_sec(101)):
    connection = Connection(b"GET /api/frame?after=-1 HTTP/1.0\r\nAccept-Encoding: gzip\r\n\r\n")
    view.ViewHandler(connection,("127.0.0.1",1234),None,owner=owner)
    headers, body = connection.output.getvalue().split(b"\r\n\r\n",1)
    assert b"Content-Encoding: gzip" in headers
    metadata, data = unpack(gzip.decompress(body))
    item = metadata["assets"]["large_cloud"]
    assert data[item["offset"]:item["offset"]+item["length"]] == large
passed("Large geometry uses negotiated lossless HTTP compression")

result={"scope":"offline regression using saved real depth and software edge cases",
        "checks":checks,"points":count,"raw_depth_preview_bytes":len(image.data),
        "lossless_png_bytes":len(png),"exact_cloud_bytes":len(encoded_cloud),
        "previous_depth_and_cloud_bytes_per_frame":len(image.data)+len(encoded_cloud),
        "new_depth_and_cloud_bytes_per_frame":len(png)+len(encoded_cloud),
        "windows_gpu_render":"not yet verified","live_latency_improvement":"not yet measured"}
output=ROOT/"output/avoidance/desktop-view-validation.json"
output.write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
