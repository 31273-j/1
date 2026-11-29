#!/usr/bin/env python3
"""Align OAK depth and OpenVINS odometry for EGO-Planner."""

import json
import os
import sys
import threading
import time
from bisect import bisect_left
from collections import deque
from typing import NamedTuple

import cv2
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped
from ego_planner.msg import Bspline
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool, Header, String, Time as TimeMessage
from tf.transformations import quaternion_matrix

PASSAGE_HISTORY_SECONDS = 1.5


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z])


def rotation(quaternion):
    return quaternion_matrix([quaternion.x, quaternion.y, quaternion.z, quaternion.w])[:3, :3]


class AvoidanceInputs:
    def __init__(self):
        self.fusion = rospy.get_param("~fusion", False)
        self.localization = None
        self.reference_stamp = 0.0
        self.reference_closed = False
        self.camera_info = None
        self.depth = None
        self.depth_frames = deque(maxlen=12)
        self.depth_lock = threading.RLock()
        self.cloud_ready = threading.Event()
        self.last_depth_stamp = None
        self.camera_tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.camera_tf)
        self.odometry_tf = tf2_ros.Buffer(rospy.Duration(3))
        self.odom_pub = rospy.Publisher("odom", Odometry, queue_size=1)
        self.cloud_pub = rospy.Publisher("cloud", PointCloud2, queue_size=1)
        self.timing_pub = (rospy.Publisher("input_timing", String, queue_size=20)
                           if rospy.get_param("~trace_timing", False) else None)
        self.info_sub = rospy.Subscriber("/oak/stereo/camera_info", CameraInfo, self.set_info, queue_size=1)
        self.auto_goal_pub = None
        self.review = None
        if self.fusion:
            self.planning_max_depth = float(rospy.get_param("/obstacle_depth_view/max_depth", 4.0))
            self.front_range = float(rospy.get_param("~front_range", 4.0))
            self.front_half_width = float(rospy.get_param("~front_half_width", 1.0))
            self.front_half_height = float(rospy.get_param("~front_half_height", 0.65))
            self.auto_goal_distance = float(rospy.get_param("~auto_goal_distance", 3.5))
            self.front_obstacles_pub = rospy.Publisher("front_obstacles", PointCloud2, queue_size=1)
            self.depth_sub = rospy.Subscriber("/obstacles/points", PointCloud2, self.set_depth, queue_size=1,
                                              buff_size=2 * 1024 * 1024)
            auto_goal = rospy.get_param("~auto_goal", False)
            if rospy.get_param("~review_routes", False):
                self.review = FusionRouteReview()
            if auto_goal or self.review is not None:
                # catkin 的 devel 入口把 __file__ 设为项目内的脚本路径。
                sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
                from depth_view import calibration_error, decode_depth
                self.decode_passage_depth = decode_depth
                self.passage_calibration_error = calibration_error
                # 20 Hz 深度流，留出等待位姿和点云的时间；复核时按采集时间裁到 1.5 秒。
                self.passage_frames = deque(maxlen=48)
                self.passage_pose_stamps = deque(maxlen=512)
                self.goal_seen = False
                self.start_occupied = False
                self.first_ready_cloud = None
                self.previous_ready_cloud = None
                if auto_goal:
                    self.auto_goal_pub = rospy.Publisher("goal", Path, queue_size=1)
                self.goal_sub = rospy.Subscriber("goal", Path, self.on_goal, queue_size=1)
                self.start_sub = rospy.Subscriber("planner/start_occupied", Bool, self.on_start_occupied, queue_size=1)
                self.passage_sub = rospy.Subscriber("/oak/stereo/image_raw", Image, self.on_passage_depth,
                                                    queue_size=1, buff_size=2**21, tcp_nodelay=True)
            self.status_sub = rospy.Subscriber("/localization/status", String, self.on_status, queue_size=20)
        else:
            self.depth_sub = rospy.Subscriber("/oak/stereo/image_raw", Image, self.set_depth, queue_size=1,
                                              buff_size=4 * 1024 * 1024)
        odom_topic = "/localization/validated_odom" if self.fusion else "/ov_msckf/odomimu"
        self.odom_sub = rospy.Subscriber(odom_topic, Odometry, self.on_odom, queue_size=10)
        if self.fusion:
            self.cloud_worker = threading.Thread(target=self.process_fusion_clouds, daemon=True)
            self.cloud_worker.start()
        else:
            self.timer = rospy.Timer(rospy.Duration(0.1), self.publish_cloud)

    def set_info(self, message):
        self.camera_info = message

    def set_depth(self, message):
        frame = (message, rospy.Time.now().to_nsec())
        if self.fusion:
            with self.depth_lock:
                if not self.current_reference(message.header.stamp):
                    return
                if message.width:
                    self.depth_frames.append(frame)
                    self.cloud_ready.set()
                else:
                    self.depth_frames.clear()
        else:
            self.depth = frame

    def on_passage_depth(self, message):
        info = self.camera_info
        stamp = message.header.stamp
        if ((self.goal_seen and self.review is None) or not self.current_reference(stamp)
                or self.passage_calibration_error(message, info)):
            return
        try:
            depth = self.decode_passage_depth(message)
        except ValueError as error:
            rospy.logwarn_throttle(5, str(error))
            return
        with self.depth_lock:
            if ((not self.goal_seen or self.review is not None) and self.current_reference(stamp) and
                    (not self.passage_frames or stamp > self.passage_frames[-1][0])):
                self.passage_frames.append((stamp, info, depth))

    def aligned_depth(self, now):
        status = self.localization
        if (not status or not status.get("valid") or not status.get("fusion_ready", True)
                or not 0 <= now.to_sec() - status["stamp"] <= 0.5):
            return None
        with self.depth_lock:
            frames = tuple(self.depth_frames)
            last_stamp = self.last_depth_stamp
        if not frames:
            return None
        try:
            latest_pose = self.odometry_tf.lookup_transform("global", "imu", rospy.Time(0)).header.stamp
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        # The newest captured depth may be ahead of the validated pose stream.
        # Prefer the latest frame already bracketed by poses instead of waiting
        # for a future transform while older usable depth expires.
        candidates = (frame for frame in frames if frame[0].header.stamp <= latest_pose
                      and (last_stamp is None or frame[0].header.stamp > last_stamp)
                      and 0 <= (now - frame[0].header.stamp).to_sec() <= 0.35)
        return max(candidates, key=lambda frame: frame[0].header.stamp, default=None)

    def on_goal(self, message):
        with self.depth_lock:
            # 暂停期间操作者在本段选的新目标优先，恢复后不要再用自动前向目标将它覆盖。
            if (message.poses and not self.reference_closed
                    and 0 < self.reference_stamp <= message.header.stamp.to_sec() <= rospy.Time.now().to_sec()):
                self.goal_seen = True
                if self.review is not None:
                    self.review.set_goal(message.header.stamp, None)
                else:
                    self.passage_frames.clear()

    def on_start_occupied(self, message):
        with self.depth_lock:
            self.start_occupied = message.data
            if self.review is not None:
                self.review.set_occupied(message.data)

    def current_reference(self, stamp):
        return (not self.reference_closed and self.reference_stamp > 0 and stamp.to_sec() >= self.reference_stamp
                and self.localization and self.localization.get("valid") and self.localization.get("fusion_ready", True))

    def on_status(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            status = None
        with self.depth_lock:
            if not isinstance(status, dict):
                self.localization = None
                if self.auto_goal_pub is not None or self.review is not None:
                    self.passage_frames.clear()
                    self.passage_pose_stamps.clear()
                if self.review is not None:
                    self.review.status(self.reference_stamp, False, 0.)
                return
            reference = status.get("reference_stamp") or 0.0
            if reference and reference < self.reference_stamp:
                return
            phase = status.get("recovery_state")
            closed = (phase in ("waiting_still", "reinitializing") or
                      (not phase and (status.get("estimator_fault") or "请重启定位" in status.get("message", ""))))
            if self.reference_closed and not closed and reference <= self.reference_stamp:
                return
            if (closed and not self.reference_closed) or reference > self.reference_stamp:
                # 位姿插值、缓存深度及自动目标都属于同一个物理原点，不允许在两段之间插值或复用。
                self.depth_frames.clear()
                self.odometry_tf.clear()
                self.last_depth_stamp = None
                if self.auto_goal_pub is not None or self.review is not None:
                    self.goal_seen = self.start_occupied = False
                    self.first_ready_cloud = self.previous_ready_cloud = None
                    self.passage_frames.clear()
                    self.passage_pose_stamps.clear()
            if (self.auto_goal_pub is not None or self.review is not None) and not (status.get("valid") and status.get("fusion_ready", True)):
                self.passage_frames.clear()
                self.passage_pose_stamps.clear()
            self.reference_stamp = max(self.reference_stamp, reference)
            self.reference_closed = bool(closed)
            self.localization = status
            if self.review is not None:
                self.review.status(self.reference_stamp, not closed and status.get("valid") and status.get("fusion_ready", True),
                                   status.get("stamp", 0.))

    def on_odom(self, message):
        pose = message.pose.pose
        twist = message.twist.twist
        if message.header.frame_id != "global" or message.child_frame_id != "imu":
            return
        if not np.isfinite(np.r_[xyz(pose.position), xyz(pose.orientation), pose.orientation.w,
                                 xyz(twist.linear), xyz(twist.angular)]).all():
            return

        # OpenVINS timestamps its Odometry with the IMU clock. Cache that pose for depth alignment.
        transform = TransformStamped(header=message.header, child_frame_id=message.child_frame_id)
        translation = transform.transform.translation
        translation.x, translation.y, translation.z = xyz(pose.position)
        transform.transform.rotation = pose.orientation

        # EGO's velocity input is in global axes. Use a child frame with that orientation.
        basis = rotation(pose.orientation)
        aligned = Odometry(header=message.header, child_frame_id="avoidance_global_aligned_imu")
        aligned.pose.pose.position = pose.position
        aligned.pose.pose.orientation.w = 1.0
        linear, angular = aligned.twist.twist.linear, aligned.twist.twist.angular
        linear.x, linear.y, linear.z = basis @ xyz(twist.linear)
        angular.x, angular.y, angular.z = basis @ xyz(twist.angular)
        with self.depth_lock:
            if self.fusion and not self.current_reference(message.header.stamp):
                return
            self.odometry_tf.set_transform(transform, "openvins_odometry")
            if self.auto_goal_pub is not None and not self.goal_seen:
                self.passage_pose_stamps.append(message.header.stamp.to_nsec())
            self.odom_pub.publish(aligned)
            if self.fusion and any(
                    (self.last_depth_stamp is None or self.last_depth_stamp < frame.header.stamp)
                    and frame.header.stamp <= message.header.stamp for frame, _ in self.depth_frames):
                self.cloud_ready.set()

    def process_fusion_clouds(self):
        period = 0.1
        next_start = time.monotonic()
        while not rospy.is_shutdown():
            # 点云或位姿到达就唤醒同一个线程。短超时用于重试迟到的静态外参或定位状态。
            self.cloud_ready.wait(period)
            remaining = next_start - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            if rospy.is_shutdown():
                return
            # 限速等待期间的新输入已经进入缓存，处理时选择最新可插值的帧。
            self.cloud_ready.clear()
            started = time.monotonic()
            if self.publish_cloud():
                next_start = started + period

    def publish_cloud(self, _event=None):
        now = rospy.Time.now()
        frame = self.aligned_depth(now) if self.fusion else self.depth
        if frame is None:
            return False
        depth, received_ns = frame
        if depth.header.stamp == self.last_depth_stamp:
            return False
        stamp = depth.header.stamp
        age = (now - stamp).to_sec()
        if not 0 <= age <= 0.35:
            return False
        if self.fusion:
            if depth.header.frame_id != "oak_right_camera_optical_frame":
                return True
            camera_points = filtered_points(depth)
        else:
            camera_points = project_depth(depth, self.camera_info)
        if not len(camera_points):
            return True

        try:
            imu_in_world = self.odometry_tf.lookup_transform(
                "global", "imu", stamp, rospy.Duration(0.0 if self.fusion else 0.06)).transform
            camera_in_imu = self.camera_tf.lookup_transform(
                "oak_imu_frame", depth.header.frame_id, rospy.Time(0)).transform
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            rospy.logwarn_throttle(5, "Waiting for OpenVINS odometry and OAK camera transform at the depth frame")
            return True

        world_from_imu = rotation(imu_in_world.rotation)
        world_from_camera = world_from_imu @ rotation(camera_in_imu.rotation)
        imu_position = xyz(imu_in_world.translation)
        camera_position = world_from_imu @ xyz(camera_in_imu.translation) + imu_position
        planning_camera_points = camera_points
        if self.fusion:
            planning_mask = camera_points[:, 2] <= self.planning_max_depth
            planning_camera_points = camera_points[planning_mask]
        world_points = planning_camera_points @ world_from_camera.T + camera_position
        planner_points = world_points
        if self.fusion and len(planner_points):
            # Keep one actual measurement per cell to bound planner/map work.
            planner_points = planner_points[voxel_indices(planner_points)]
        cloud = point_message(planner_points, stamp) if len(planner_points) else None
        if self.review is not None:
            with self.depth_lock:
                if not self.current_reference(stamp) or not 0 <= (rospy.Time.now() - stamp).to_sec() <= 0.35:
                    return True
                raw = next((frame for frame in reversed(self.passage_frames) if frame[0] == stamp), None)
            # 用与规划点云同帧、同位姿的原始深度复核。缺帧立即收回本帧的放行依据。
            evidence = None
            if cloud is not None and raw is not None and raw[1].header.frame_id == depth.header.frame_id:
                evidence = RouteEvidence(raw[2], raw[1].P, camera_position, world_from_camera, planner_points,
                                         self.planning_max_depth)
            self.review.observe(stamp, evidence)
        with self.depth_lock:
            if self.fusion and (not self.current_reference(stamp) or (rospy.Time.now() - stamp).to_sec() > 0.35):
                return True
            self.last_depth_stamp = stamp
            if cloud is not None:
                published_ns = rospy.Time.now().to_nsec() if self.timing_pub is not None else None
                self.cloud_pub.publish(cloud)
                if self.timing_pub is not None:
                    self.timing_pub.publish(String(data=json.dumps({
                        "depth_stamp_ns": stamp.to_nsec(), "bridge_received_ns": received_ns,
                        "bridge_started_ns": now.to_nsec(), "bridge_published_ns": published_ns,
                    })))
        if self.fusion:
            far_camera_points = camera_points[~planning_mask]
            if len(far_camera_points):
                # Do the additional display work after publishing planning input.
                far_world_points = far_camera_points @ world_from_camera.T + camera_position
                world_points = np.concatenate((world_points, far_world_points))
                camera_points = np.concatenate((planning_camera_points, far_camera_points))
            forward = world_from_camera[:, 2]
            mask = frontal_mask(world_points, camera_position, forward, self.front_range,
                                self.front_half_width, self.front_half_height)
            info = self.camera_info
            front = None
            if info is not None and info.header.frame_id == depth.header.frame_id:
                front = point_message(world_points[mask], stamp, obstacle_colors(camera_points[mask], info))
            with self.depth_lock:
                if not self.current_reference(stamp):
                    return True
                if front is not None:
                    self.front_obstacles_pub.publish(front)
            if cloud is not None and self.auto_goal_pub is not None:
                self.maybe_preview_goal(stamp, imu_position, camera_position, world_from_camera, info, camera_in_imu)
        return True

    def maybe_preview_goal(self, stamp, position, camera_position, world_from_camera, info, camera_in_imu):
        with self.depth_lock:
            # 已选的人工目标优先。原始深度必须和用于位姿插值的点云是同一帧。
            if self.goal_seen or self.auto_goal_pub.get_num_connections() < 2:
                return
            if self.start_occupied:
                self.previous_ready_cloud = None
                return
            previous = self.previous_ready_cloud
            self.previous_ready_cloud = stamp
            if previous is None or not 0 < (stamp - previous).to_sec() <= 0.35:
                self.first_ready_cloud = stamp
                return
            if (stamp - self.first_ready_cloud).to_sec() < 0.4:
                return
            cutoff = stamp - rospy.Duration.from_sec(PASSAGE_HISTORY_SECONDS)
            frames = [frame for frame in self.passage_frames if cutoff <= frame[0] <= stamp]
            pose_stamps = sorted(self.passage_pose_stamps)
        if not frames or frames[-1][0] != stamp:
            rospy.loginfo_throttle(2, "穿缝等待 · 缺少与规划点云同一采集时刻的原始深度")
            return
        _, current_info, depth = frames.pop()
        if info is None or info.header.frame_id != current_info.header.frame_id or info.P != current_info.P:
            return
        history = []
        camera_offset = xyz(camera_in_imu.translation)
        camera_basis = rotation(camera_in_imu.rotation)
        for old_stamp, old_info, old_depth in frames:
            if (old_info.P != info.P or old_info.header.frame_id != info.header.frame_id
                    or old_depth.shape != depth.shape):
                continue
            # 仅重投影能由本段实际位姿包围的历史帧，禁止跨位姿中断插值。
            ns = old_stamp.to_nsec()
            i = bisect_left(pose_stamps, ns)
            if i == len(pose_stamps) or (pose_stamps[i] != ns and
                    (i == 0 or pose_stamps[i] - pose_stamps[i - 1] > 100_000_000)):
                continue
            try:
                pose = self.odometry_tf.lookup_transform("global", "imu", old_stamp).transform
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                continue
            basis = rotation(pose.rotation)
            history.append(PassageObservation(old_depth, xyz(pose.translation) + basis @ camera_offset,
                                              basis @ camera_basis))
        gate = []
        target, width, reason = passage_target(depth, info.P, position, camera_position, world_from_camera,
                                               min(self.auto_goal_distance, self.planning_max_depth),
                                               self.front_half_width, history, gate)
        if target is None:
            width_label = "" if width is None else f" · 候选净宽 {width * 100:.1f} 厘米"
            rospy.loginfo_throttle(2, "穿缝等待 · %s%s", reason, width_label)
            return
        with self.depth_lock:
            now = rospy.Time.now()
            if (self.goal_seen or self.start_occupied or not self.current_reference(stamp)
                    or not 0 <= (now - stamp).to_sec() <= 0.35):
                return
            goal = PoseStamped(header=Header(frame_id="global", stamp=now))
            # 规划入口用同一定位段的当前高度，1.0 保持现有 Path 输入协议。
            goal.pose.position.x, goal.pose.position.y = target
            goal.pose.position.z = goal.pose.orientation.w = 1.0
            self.goal_seen = True
            if self.review is not None:
                self.review.set_goal(now, gate[0])
            else:
                self.passage_frames.clear()
            self.auto_goal_pub.publish(Path(header=goal.header, poses=[goal]))
            rospy.loginfo("Gap measured %.3f m; passage goal sent to EGO-Planner (%.2f, %.2f)", width, *target)


def sample_route(message):
    """按实际节点向量求三次 B 样条，每两个样本之间的弧长上界为 2 毫米。"""
    controls = np.array([xyz(p) for p in message.pos_pts])
    knots = np.asarray(message.knots)
    n = len(controls)
    if (message.order != 3 or n < 4 or len(knots) != n + 4 or not np.isfinite(controls).all()
            or not np.isfinite(knots).all() or np.any(np.diff(knots) < 0)):
        raise ValueError("无效的 EGO 样条")
    intervals = knots[4:n + 3] - knots[1:n]
    duration = knots[n] - knots[3]
    if duration <= 0 or np.any(intervals <= 0) or np.any(np.diff(knots[3:n + 1]) <= 0):
        raise ValueError("无效的 EGO 时间节点")
    if np.all(controls == controls[0]):
        return None, duration
    velocity = 3 * np.diff(controls, axis=0) / intervals[:, None]
    # 导数曲线在速度控制点的凸包内。结合 1 毫米余量，样本之间也要满足 25 厘米。
    steps = int(np.ceil(duration * np.linalg.norm(velocity, axis=1).max() / 0.002))
    if not 0 < steps <= 50000:
        raise ValueError("轨迹长度超出融合节点的复核范围")
    times = np.linspace(knots[3], knots[n], steps + 1)
    span = np.clip(np.searchsorted(knots, times, side="right") - 1, 3, n - 1)
    work = [controls[span - 3 + j] for j in range(4)]
    for level in range(1, 4):
        for j in range(3, level - 1, -1):
            left = knots[span - 3 + j]
            alpha = ((times - left) / (knots[span + 1 + j - level] - left))[:, None]
            work[j] = (1 - alpha) * work[j - 1] + alpha * work[j]
    return work[3], duration


class PassageGate(NamedTuple):
    origin: np.ndarray
    axes: np.ndarray
    near: float
    far: float
    low: float
    high: float
    rod_outlines: tuple = ()

    def crossed_by(self, curve):
        reason, _ = self.check_crossing(curve)
        return not reason

    def check_crossing(self, curve):
        along, across, height = ((curve - self.origin) @ self.axes.T).T
        # 沿用原门区及其 1 毫米采样余量。左右值是中心到门口边界的有符号横距。
        slab = (along >= self.near - .001) & (along <= self.far + .001)
        reasons = []
        if not along[0] < self.near:
            reasons.append("起点未在杆区入口前")
        if not along[-1] > self.far:
            reasons.append("终点未越过杆区出口")
        lateral, vertical = across[slab], height[slab]
        if not lateral.size:
            reasons.append("杆区内无轨迹采样点")
        spans = not reasons
        margins = "杆区内无横距及高度读数"
        if lateral.size:
            if not np.all(lateral >= self.low + .251):
                reasons.append("左侧中心横距不足25.1cm")
            if not np.all(lateral <= self.high - .251):
                reasons.append("右侧中心横距不足25.1cm")
            if not np.all(np.abs(vertical) <= .124):
                reasons.append("高度超出±12.4cm")
            margins = (f"杆区中心最小横距 左{100*(lateral.min()-self.low):.2f}cm "
                       f"右{100*(self.high-lateral.max()):.2f}cm，"
                       f"相对测量高度范围[{100*vertical.min():+.2f},{100*vertical.max():+.2f}]cm")
        return "、".join(reasons), (f"纵向穿完整杆区={'是' if spans else '否'}，"
                                   f"起点相对入口{100*(along[0]-self.near):+.2f}cm，"
                                   f"终点相对出口{100*(along[-1]-self.far):+.2f}cm，{margins}")

    def rod_distances(self, curve):
        # 复用选缝时的两杆轮廓，在整条样条上量水平距离，包含尚未进入杆区的弯道。
        # 轮廓只覆盖测量高度附近。投影在轮廓内的中心距记为零，不推断真实桨尖净距。
        xy = (curve - self.origin) @ self.axes[:2].T
        result = []
        for side, hull in zip(("左", "右"), self.rod_outlines):
            # 到包围盒的距离是下界，只对可能改善当前最近距离的样本求到轮廓的距离。
            delta = np.maximum(np.maximum(hull.min(axis=0) - xy, xy - hull.max(axis=0)), 0.)
            lower = np.einsum("ij,ij->i", delta, delta)
            index = int(lower.argmin())

            def distance(i):
                return max(0., -cv2.pointPolygonTest(hull, tuple(xy[i]), True))

            best = distance(index)
            for i in np.flatnonzero(lower <= (best + 1e-6) ** 2):
                d = distance(i)
                if d < best:
                    best, index = d, i
            result.append(f"{side}杆{100*best:.2f}cm（相对入口{100*(xy[index, 0]-self.near):+.2f}cm）")
        return "，".join(result) or "未保存实测杆轮廓"


class RouteEvidence:
    def __init__(self, depth, projection, camera, rotation_matrix, planner_points, max_depth):
        self.depth = depth
        self.projection = projection
        self.camera = camera
        self.rotation = rotation_matrix
        self.planner_points = planner_points
        self.max_depth = max_depth
        self.points = None

    def clears(self, curve):
        if self.points is None:
            # 保留全分辨率有效像素及规划器使用的点。按需展开当前一帧，绝不跨帧拼接障碍。
            v, u = np.nonzero(np.isfinite(self.depth) & (self.depth >= .22) & (self.depth <= self.max_depth))
            if not len(u) or not len(self.planner_points):
                return False
            z = self.depth[v, u]
            p = self.projection
            raw = np.column_stack(((u - p[2]) * z / p[0], (v - p[6]) * z / p[5], z))
            mapped = (self.planner_points - self.camera) @ self.rotation
            self.points = np.ascontiguousarray(np.vstack((raw, mapped)), dtype=np.float32)
        samples = np.ascontiguousarray((curve - self.camera) @ self.rotation, dtype=np.float32)
        radius = .251
        # 包围盒只用于排除不可能靠近曲线的点。最后按欧氏距离逐点核验，不把体素中心当回波。
        lo, hi = samples.min(axis=0) - radius, samples.max(axis=0) + radius
        x, y, z = self.points.T
        nearby = self.points[(x >= lo[0]) & (x <= hi[0]) & (y >= lo[1]) & (y <= hi[1]) &
                             (z >= lo[2]) & (z <= hi[2])]
        for start in range(0, len(samples), 64):
            part = samples[start:start + 64]
            lo, hi = part.min(axis=0) - radius, part.max(axis=0) + radius
            x, y, z = nearby.T
            points = nearby[(x >= lo[0]) & (x <= hi[0]) & (y >= lo[1]) & (y <= hi[1]) &
                            (z >= lo[2]) & (z <= hi[2])]
            if len(points):
                distances, _ = cv2.batchDistance(points, part, cv2.CV_32F, normType=cv2.NORM_L2SQR, K=1)
                if distances.min() <= radius ** 2:
                    return False
        return True


class FusionRouteReview:
    def __init__(self):
        self.lock = threading.RLock()
        self.reference = self.status_stamp = 0.
        self.occupied = False
        self.goal_stamp = self.cloud_stamp = self.last_candidate = rospy.Time()
        self.gate = self.evidence = self.active = None
        self.output = rospy.Publisher("bspline", Bspline, queue_size=5)
        self.replan = rospy.Publisher("planner/route_rejected", TimeMessage, queue_size=5)
        self.sub = rospy.Subscriber("candidate_bspline", Bspline, self.candidate, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(.05), self.expire)

    def clear(self, now, rejected=None):
        self.active = None
        self.output.publish(Bspline(start_time=now))
        if rejected is not None:
            self.replan.publish(TimeMessage(data=rejected))

    def status(self, reference, valid, stamp):
        with self.lock:
            if reference != self.reference:
                self.goal_stamp = self.cloud_stamp = rospy.Time()
                self.gate = self.evidence = None
                self.occupied = False
            if reference != self.reference or not valid:
                self.evidence = None
                if self.active is not None:
                    self.clear(rospy.Time.now(), self.active[0])
            self.reference = reference
            self.status_stamp = stamp if valid else 0.

    def set_goal(self, stamp, gate):
        with self.lock:
            if stamp > self.goal_stamp:
                if self.active is not None:
                    self.clear(rospy.Time.now())
                self.goal_stamp, self.gate = stamp, gate

    def set_occupied(self, occupied):
        with self.lock:
            self.occupied = occupied
            if occupied and self.active is not None:
                self.clear(rospy.Time.now(), self.active[0])

    def fresh(self, now):
        return (self.evidence is not None and self.reference > 0 and not self.occupied
                and self.goal_stamp.to_sec() >= self.reference
                and 0 <= now.to_sec() - self.status_stamp <= .5 and 0 <= (now - self.cloud_stamp).to_sec() <= .35)

    def expire(self, _event):
        with self.lock:
            now = rospy.Time.now()
            if self.active is not None:
                start, end, _ = self.active
                if now >= end:
                    self.clear(now)
                elif not self.fresh(now):
                    self.clear(now, start)

    def observe(self, stamp, evidence):
        with self.lock:
            if stamp <= self.cloud_stamp or stamp.to_sec() < self.reference:
                return
            self.cloud_stamp, self.evidence = stamp, evidence
            if self.active is not None:
                start, _, curve = self.active
                try:
                    clear = self.fresh(rospy.Time.now()) and evidence.clears(curve)
                except (ValueError, cv2.error) as exc:
                    rospy.logwarn_throttle(1, "新深度帧无法复核当前路线 · %s", exc)
                    clear = False
                if not clear or not self.fresh(rospy.Time.now()):
                    self.clear(rospy.Time.now(), start)

    def candidate(self, message):
        gate = None
        with self.lock:
            stamp = message.start_time
            if stamp < self.last_candidate:
                return
            # 同刻的急停可以覆盖运动，迟到的同刻运动样条不能让已撤下的绿线恢复。
            if stamp == self.last_candidate and any(p != message.pos_pts[0] for p in message.pos_pts):
                return
            self.last_candidate = stamp
            now = rospy.Time.now()
            if not message.pos_pts:
                self.clear(now)
                return
            if stamp < self.goal_stamp or stamp.to_sec() < self.reference:
                return
            try:
                curve, duration = sample_route(message)
                end = stamp + rospy.Duration.from_sec(duration)
                if stamp > now or now >= end:
                    raise ValueError("候选路线时间无效")
                if curve is None:
                    # EGO 的原地急停直接传给下游，RViz 不会为零位移样条绘制绿线。
                    self.active = None
                    self.output.publish(message)
                    return
                if not self.fresh(now):
                    raise ValueError("缺少新鲜的定位、点云或原始深度")
                if self.gate is not None:
                    reason, crossing = self.gate.check_crossing(curve)
                    gate, goal_stamp = self.gate, self.goal_stamp
                    if reason:
                        raise ValueError(reason)
                if not self.evidence.clears(curve):
                    raise ValueError("整条轨迹未满足 25 厘米实测净距")
                if not self.fresh(rospy.Time.now()) or rospy.Time.now() >= end:
                    raise ValueError("复核结束时数据已过期")
            except (ValueError, OverflowError, cv2.error) as exc:
                rospy.logwarn_throttle(1, "撤销候选路线，等待新点云重规划 · %s", exc)
                self.clear(rospy.Time.now(), stamp)
                outcome = f"已撤销（{exc}）"
            else:
                self.active = (stamp, end, curve)
                self.output.publish(message)
                outcome = "已采纳"
        if gate is not None:
            # 发布或撤销已完成。用本条曲线及其目标的快照写日志，避免混入下一个目标。
            rospy.loginfo("穿杆复核 · 目标ns=%d 轨迹id=%d 起始ns=%d · %s · %s · 全程中心至实测轮廓水平最近距离 %s",
                          goal_stamp.to_nsec(), message.traj_id, stamp.to_nsec(), outcome, crossing,
                          gate.rod_distances(curve))


def voxel_indices(points):
    cells = np.floor(points / 0.075).astype(np.int32)
    cells -= cells.min(axis=0)
    shape = cells.max(axis=0) + 1
    keys = np.ravel_multi_index(cells.T, shape)
    return np.unique(keys, return_index=True)[1]


def horizontal_forward(camera_forward):
    horizontal = np.asarray(camera_forward[:2])
    norm = np.linalg.norm(horizontal)
    return horizontal / norm if norm >= 0.25 else None


def passage_hulls(depth, projection, imu, camera, world_from_camera, axes, max_distance, half_width):
    """按从左到右的顺序，返回机身高度范围内每根可辨竖杆的实测水平轮廓。"""
    v, u = np.nonzero(np.isfinite(depth) & (depth >= .22))
    z = depth[v, u]
    optical = np.column_stack(((u - projection[2]) * z / projection[0],
                               (v - projection[6]) * z / projection[5], z))
    # 不用单个前后深度切片配对，否则前后错开的中间杆会在切片里消失。
    local = np.einsum('ij,jk->ik', optical, world_from_camera.T @ axes.T) + (camera - imu) @ axes.T
    forward, across, height = local.T
    local = local[(forward >= .35) & (forward <= max_distance) & (np.abs(across) <= half_width)
                  & (np.abs(height) <= .22)]
    if not len(local):
        return []

    # 沿用录包中验证过的 2.5 cm 水平格和 5 cm 高度层。竖杆要在同一水平格跨至少五层。
    row = np.floor((local[:, 0] - .34) / .025).astype(int)
    col = np.floor((local[:, 1] + (half_width + .025)) / .025).astype(int)
    layer = np.clip(np.floor((local[:, 2] + .225) / .05).astype(int), 0, 8)
    shape = (row.max() + 1, col.max() + 1)
    counts = np.bincount((row * shape[1] + col) * 9 + layer, minlength=np.prod(shape) * 9)
    vertical = ((counts.reshape(*shape, 9) > 0).sum(axis=2) >= 5).astype(np.uint8)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(vertical, connectivity=8)
    point_labels = labels[row, col]
    at_body_height = np.abs(local[:, 2]) <= .125
    hulls = []
    for label, (_, _, w, h, _) in enumerate(stats[1:], 1):
        if w * .025 > .225 or h * .025 > .30:
            continue
        points = local[point_labels == label]
        if len(points) < 20 or np.ptp(points[:, 2]) < .18:
            continue
        core = points[np.abs(points[:, 2]) <= .125]
        if len(core) < 6:
            continue
        # 把相邻一格内实际测到的表面算入边缘，净宽量到杆面。
        rim = cv2.dilate((labels == label).astype(np.uint8), np.ones((3, 3), np.uint8))
        xy = local[at_body_height & (rim[row, col] != 0), :2]
        hulls.append((np.median(core[:, 1]), cv2.convexHull(xy.astype(np.float32)).reshape(-1, 2)))
    return [hull for _, hull in sorted(hulls, key=lambda item: item[0])]


def closest_edge_vector(vertices, hull):
    # 起点在一个轮廓的顶点，终点可落在另一个轮廓的边上。退化边按单点处理。
    edge = np.roll(hull, -1, axis=0) - hull
    offset = vertices[:, None] - hull
    fraction = (offset * edge).sum(axis=2) / np.maximum((edge * edge).sum(axis=1), 1e-12)
    vectors = np.clip(fraction, 0., 1.)[:, :, None] * edge - offset
    flat = vectors.reshape(-1, 2)
    return flat[(flat * flat).sum(axis=1).argmin()]


def adjacent_passage_gate(first, second, imu, camera_axes):
    first, second = first.astype(float), second.astype(float)
    # 分离凸轮廓的最近点对至少有一端是顶点。两种顶点到边的方向都要检查。
    across = min((closest_edge_vector(first, second), -closest_edge_vector(second, first)),
                 key=np.linalg.norm)
    width = np.linalg.norm(across)
    if width == 0 or across[1] <= 0:
        return None
    across = across / width
    forward = np.array([across[1], -across[0]])
    axes = np.vstack((forward @ camera_axes[:2], across @ camera_axes[:2], camera_axes[2]))
    low, high = float((first @ across).max()), float((second @ across).min())
    if high <= low:
        return None  # 投影重叠，没有可用开口。
    near = min((first @ forward).min(), (second @ forward).min())
    far = max((first @ forward).max(), (second @ forward).max())
    # 保存目标时刻左右杆的水平轮廓，仅供复核日志测距，坐标顺序为过杆方向、向右。
    basis = np.column_stack((forward, across))
    outlines = tuple(np.ascontiguousarray(hull @ basis, dtype=np.float32) for hull in (first, second))
    return PassageGate(imu.copy(), axes, near, far, low, high, outlines)


def passage_target(depth, projection, imu, camera, world_from_camera, max_distance, half_width, history=(), gate_output=None):
    """Return the preview target, the relevant measured width, and any rejection reason."""
    forward = horizontal_forward(world_from_camera[:, 2])
    if forward is None:
        return None, None, "相机朝向不能用于水平穿缝检查"
    camera_axes = np.array([[*forward, 0.], [forward[1], -forward[0], 0.], [0., 0., 1.]])
    hulls = passage_hulls(depth, projection, imu, camera, world_from_camera, camera_axes, max_distance, half_width)
    # 仅枚举当前可辨的相邻杆，按近处开口优先。编号和世界位置无需人工指定。
    pairs = sorted(zip(hulls, hulls[1:]), key=lambda pair: min(hull[:, 0].min() for hull in pair))
    nearest_width = None
    qualified_rejection = None
    intrinsics = (projection[0], projection[5], projection[2], projection[6])
    for first, second in pairs:
        gate = adjacent_passage_gate(first, second, imu, camera_axes)
        if gate is None:
            continue
        width = gate.high - gate.low
        if nearest_width is None:
            nearest_width = width
        if width < .60:
            continue
        goal_range, check_range = gate.far + .30, gate.far + .50
        align_at = gate.near - .10
        if align_at <= 0:
            reason = "起点已进入进杆对中区"
        elif check_range > max_distance:
            reason = "缝后所需净空超出当前深度检查距离"
        else:
            middle = (gate.low + gate.high) * .5
            slope = (gate.axes[1, :2] @ forward) / (gate.axes[0, :2] @ forward)

            def center(x):
                # 从相机前向起步，在杆前10厘米完成横移，随后沿门口法向居中通过。
                t = np.clip(x / align_at, 0., 1.)
                blend = t**3 * (10 - 15 * t + 6 * t**2)
                return middle * blend + slope * align_at * t * (1 - t)**3 * (1 + 3 * t)

            x, y, h = np.meshgrid(np.linspace(.40, check_range, int(check_range / .05) + 1),
                                  np.linspace(-.25, .25, 11), np.linspace(-.125, .125, 7))
            corridor = np.column_stack((x.ravel(), (y + center(x)).ravel(), h.ravel()))
            world = corridor @ gate.axes + imu
            rays = (world - camera) @ world_from_camera
            reason = passage_clearance_reason(depth, rays, *intrinsics)
            if history and reason != "通道内有实测障碍或净空不足":
                frames = [*history, PassageObservation(depth, camera, world_from_camera)]
                reason = observed_passage_clearance(frames, world, intrinsics, gate.axes, imu, center, check_range, reason)
            if reason is None:
                if gate_output is not None:
                    gate_output.append(gate)
                return imu[:2] + goal_range * gate.axes[0, :2] + middle * gate.axes[1, :2], width, None

        if qualified_rejection is None:
            qualified_rejection = width, reason
    if qualified_rejection is not None:
        width, reason = qualified_rejection
        return None, width, reason
    if nearest_width is not None:
        return None, nearest_width, "候选净宽不足 60 厘米"
    return None, None, "没有测到可确认的相邻竖杆开口"


def passage_clearance_reason(depth, rays, fx, fy, cx, cy):
    if np.any(rays[:, 2] <= 0.22):
        return "通道检查点进入相机近距盲区"
    u = np.rint(fx * rays[:, 0] / rays[:, 2] + cx).astype(int)
    v = np.rint(fy * rays[:, 1] / rays[:, 2] + cy).astype(int)
    if np.any((u < 0) | (u >= depth.shape[1]) | (v < 0) | (v >= depth.shape[0])):
        return "通道检查点超出相机视野"
    observed = depth[v, u]
    valid = np.isfinite(observed) & (observed > 0)
    # 近处实测先说明净空不足；只有其余检查都成立时才把缺失像素作为单独原因。
    if np.any(valid & (observed < rays[:, 2] + 0.04)):
        return "通道内有实测障碍或净空不足"
    if not valid.all():
        return "通道内缺少有效深度，净空未确认"
    return None


class PassageObservation(NamedTuple):
    """采集时刻的米制深度、光心世界位置和相机到世界的旋转。"""
    depth: np.ndarray
    camera: np.ndarray
    rotation: np.ndarray

    def sample(self, world, intrinsics):
        fx, fy, cx, cy = intrinsics
        rays = (world - self.camera) @ self.rotation
        z = rays[:, 2]
        divisor = np.where(z > 0.22, z, 1.)
        u = np.rint(fx * rays[:, 0] / divisor + cx).astype(int)
        v = np.rint(fy * rays[:, 1] / divisor + cy).astype(int)
        inside = (z > 0.22) & (u >= 0) & (u < self.depth.shape[1]) & (v >= 0) & (v < self.depth.shape[0])
        observed = np.full(len(z), np.nan)
        observed[inside] = self.depth[v[inside], u[inside]]
        observed[(observed <= 0) | ~np.isfinite(observed)] = np.nan
        return z, observed, u, v


def observed_passage_clearance(frames, world, intrinsics, axes, imu, center, check_range, reason):
    # 检查点只有被实际射线穿过才算空闲。无深度和画外点不覆盖此前观测。
    # 0 表示无观测，-1 表示检查点被遮挡或净空不足，1 表示实测射线通过。
    state = np.zeros(len(world), dtype=np.int8)
    old_hits = []
    fx, fy, cx, cy = intrinsics
    for index, frame in enumerate(frames):
        z, observed, u, v = frame.sample(world, intrinsics)
        nearer = observed < z + 0.04
        state[observed >= z + 0.04] = 1
        state[nearer] = -1
        if not nearer.any():
            continue
        if index == len(frames) - 1:
            return "通道内有实测障碍或净空不足"
        # 记录实际像素射线的回波位置。遮挡物可能在通道外，不能把后方检查点误作障碍坐标。
        d = observed[nearer]
        hits = np.column_stack(((u[nearer] - cx) * d / fx, (v[nearer] - cy) * d / fy, d))
        hits = hits @ frame.rotation.T + frame.camera
        x, y, h = ((hits - imu) @ axes.T).T
        offset = y - center(x)  # 历史回波与当前机身检查体必须使用同一条进场曲线。
        inside = (x >= 0.40) & (x <= check_range) & (np.abs(offset) <= 0.25) & (np.abs(h) <= 0.125)
        if inside.any():
            old_hits.append((index, np.unique(hits[inside], axis=0)))
    if np.any(state < 0):
        return "最近的有效深度显示通道被遮挡或净空不足"
    if np.any(state == 0):
        return reason or "历史深度未确认通道净空"
    for index, hits in old_hits:
        # 横移后要复查旧回波本身。再看到该表面则重新计数，遮挡或缺测不算穿透。
        confirmations = np.zeros(len(hits), dtype=int)
        for frame in frames[index + 1:]:
            z, observed, _, _ = frame.sample(hits, intrinsics)
            confirmations[np.abs(observed - z) <= 0.04] = 0
            confirmations[observed > z + 0.04] += 1
        if np.any(confirmations < 2):
            return "通道内的旧回波仍需两帧深度复核"
    return None


def frontal_mask(points, camera_position, camera_forward, distance, half_width, half_height):
    """Select measured points near the current forward corridor in gravity-aligned axes."""
    forward = horizontal_forward(camera_forward)
    if forward is None:
        return np.zeros(len(points), dtype=bool)
    relative = points - camera_position
    along = relative[:, :2] @ forward
    across = relative[:, :2] @ np.array([-forward[1], forward[0]])
    return (along > 0) & (along <= distance) & (np.abs(across) <= half_width) & (np.abs(relative[:, 2]) <= half_height)


def obstacle_colors(points, info):
    """Trace silhouettes and depth edges on the sampled image, then color measured surfaces."""
    if not len(points):
        return np.empty(0, dtype="<u4")
    x, y, depth = points.T
    # DepthView samples every other pixel. Points reproject to that same lattice.
    u = np.rint((info.P[0] * x / depth + info.P[2]) / 2).astype(int)
    v = np.rint((info.P[5] * y / depth + info.P[6]) / 2).astype(int)
    image = np.zeros(((info.height + 1) // 2, (info.width + 1) // 2), dtype=np.float32)
    np.clip(u, 0, image.shape[1] - 1, out=u)
    np.clip(v, 0, image.shape[0] - 1, out=v)
    image[v, u] = depth
    mask = (image > 0).astype(np.uint8)
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    outline = np.zeros_like(mask)
    corners = [cv2.approxPolyDP(contour, 0.8, True) for contour in contours]
    cv2.drawContours(outline, corners, -1, 1, 1)
    nearest = np.where(mask, image, np.float32(np.inf))
    kernel = np.ones((3, 3), dtype=np.uint8)
    depth_jump = cv2.dilate(image, kernel) - cv2.erode(nearest, kernel)
    edges = (outline != 0) | (depth_jump > 0.07 + 0.04 * image)
    return np.where(edges[v, u], 0xFF624E, 0xB52D24).astype("<u4")


def point_message(points, stamp, colors=None):
    fields = [PointField(name, offset, PointField.FLOAT32, 1)
              for name, offset in (("x", 0), ("y", 4), ("z", 8))]
    stride = 12
    if colors is None:
        data = points.astype("<f4").tobytes()
    else:
        stride = 16
        fields.append(PointField("rgb", 12, PointField.UINT32, 1))
        packed = np.empty((len(points), 4), dtype="<f4")
        packed[:, :3] = points
        packed.view("<u4")[:, 3] = colors
        data = packed.tobytes()
    return PointCloud2(header=Header(frame_id="global", stamp=stamp), height=1, width=len(points),
                       fields=fields, point_step=stride, row_step=stride * len(points), is_dense=True, data=data)


def project_depth(depth, info):
    if info is None:
        return ()
    if (depth.encoding != "16UC1" or depth.header.frame_id != info.header.frame_id
            or (depth.width, depth.height) != (info.width, info.height)
            or min(info.P[0], info.P[5]) <= 0 or depth.step < depth.width * 2
            or len(depth.data) < depth.height * depth.step):
        rospy.logwarn_throttle(5, "OAK depth and camera calibration are incompatible")
        return ()
    dtype = np.dtype(">u2" if depth.is_bigendian else "<u2")
    image = np.ndarray((depth.height, depth.width), dtype=dtype, buffer=depth.data, strides=(depth.step, 2))
    stride = 8
    sampled = image[::stride, ::stride]
    rows, cols = np.nonzero((sampled >= 350) & (sampled <= 4500))
    z = sampled[rows, cols] * 0.001
    return np.column_stack(((cols * stride - info.P[2]) * z / info.P[0],
                            (rows * stride - info.P[6]) * z / info.P[5], z))


def filtered_points(cloud):
    fields = [(field.name, field.offset, field.datatype, field.count) for field in cloud.fields[:3]]
    if (fields != [(name, offset, PointField.FLOAT32, 1) for name, offset in zip("xyz", (0, 4, 8))]
            or cloud.height != 1 or cloud.point_step < 12 or cloud.row_step < cloud.width * cloud.point_step
            or len(cloud.data) < cloud.row_step):
        rospy.logwarn_throttle(5, "Invalid filtered obstacle point cloud")
        return ()
    dtype = ">f4" if cloud.is_bigendian else "<f4"
    points = np.ndarray((cloud.width, 3), dtype=dtype, buffer=cloud.data, strides=(cloud.point_step, 4))
    return points[np.isfinite(points).all(axis=1)]


if __name__ == "__main__":
    rospy.init_node("avoidance_inputs")
    inputs = AvoidanceInputs()
    rospy.spin()
