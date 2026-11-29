#!/usr/bin/env python3
"""Observe OpenVINS camera motion and operator-confirmed stationary drift."""

import json
import math
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
from PIL import Image as PILImage, ImageDraw, ImageFont
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as PosePath
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Header, String, Time as TimeMessage
from std_srvs.srv import Trigger, TriggerResponse
from tf.transformations import euler_from_matrix, quaternion_from_matrix, quaternion_matrix


class VisualReferenceGuard:
    """Admit navigation only while its near stereo references remain observable."""

    def __init__(self):
        self.stamp = None
        self.state = None
        self.weak_since = None
        self.started = False
        self.lost = False

    def observe(self, report):
        stamp = report.get("stamp")
        if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            return
        if self.stamp is not None and stamp <= self.stamp:
            return
        count = report.get("stable_near_matches")
        state = report.get("state")
        weak = (self.started and state in ("weak", "too_far", "too_close")
                and isinstance(count, int) and count <= 5)
        if weak:
            if self.weak_since is None or stamp - self.stamp > 0.65:
                self.weak_since = stamp
            if stamp - self.weak_since >= 1.0:
                self.lost = True
        else:
            self.weak_since = None
        self.stamp, self.state = stamp, state

    def block_reason(self, now):
        if self.lost:
            return "近处双目参照持续丢失，请对准固定纹理后重启定位"
        if self.stamp is None or not 0 <= now - self.stamp <= 1.0:
            return "等待新鲜的双目参照诊断"
        if self.state not in ("good", "weak", "too_far", "too_close"):
            return "双目参照诊断暂不可用"
        if not self.started and self.state != "good":
            return "等待稳定的近处双目参照，请对准固定纹理"
        return ""


def transform_matrix(position, quaternion):
    values = np.array([quaternion.x, quaternion.y, quaternion.z, quaternion.w], dtype=float)
    translation = np.array([position.x, position.y, position.z], dtype=float)
    if not np.isfinite(np.r_[values, translation]).all() or np.linalg.norm(values) < 0.5:
        raise ValueError("Invalid pose values")
    matrix = quaternion_matrix(values)
    matrix[:3, 3] = translation
    return matrix


def camera_state(odometry, imu_to_camera):
    pose = odometry.pose.pose
    world_to_imu = transform_matrix(pose.position, pose.orientation)
    twist = odometry.twist.twist
    velocity = np.array([twist.linear.x, twist.linear.y, twist.linear.z])
    angular = np.array([twist.angular.x, twist.angular.y, twist.angular.z])
    if not np.isfinite(np.r_[velocity, angular]).all():
        raise ValueError("Invalid velocity values")
    world_to_camera = world_to_imu @ imu_to_camera
    # OpenVINS odomimu expresses twist in IMU axes. Include camera lever-arm motion.
    camera_velocity_imu = velocity + np.cross(angular, imu_to_camera[:3, 3])
    camera_velocity = imu_to_camera[:3, :3].T @ camera_velocity_imu
    return world_to_camera, camera_velocity


def orientation_degrees(matrix):
    return np.degrees(euler_from_matrix(matrix, axes="sxyz"))


def rotation_angle_degrees(rotation):
    cosine = np.clip((np.trace(rotation) - 1) / 2, -1, 1)
    return math.degrees(math.acos(float(cosine)))


def camera_attitude(relative):
    # In the reference camera's forward/left/up coordinates, with nose-up positive.
    forward = relative[:3, 0]
    horizontal = math.hypot(forward[0], forward[1])
    attitude = {
        "elevation_deg": math.degrees(math.atan2(forward[2], horizontal)),
        "heading_deg": None,
        "roll_deg": None,
        "total_deg": rotation_angle_degrees(relative[:3, :3]),
    }
    # When the camera is nearly vertical, small estimate noise can swing both
    # heading and roll dramatically. The full rotation angle is still defined.
    if horizontal >= math.sin(math.radians(1)):
        attitude["heading_deg"] = math.degrees(math.atan2(forward[1], forward[0]))
        attitude["roll_deg"] = math.degrees(math.atan2(relative[2, 1], relative[2, 2]))
    return attitude


def attitude_text(attitude):
    def direction(degrees, positive, negative):
        if degrees is None:
            return "—"
        if abs(degrees) < 0.005:
            return "0.00°"
        return f"{positive if degrees > 0 else negative} {abs(degrees):.2f}°"

    heading = direction(attitude["heading_deg"], "左转", "右转")
    elevation = direction(attitude["elevation_deg"], "抬头", "低头")
    roll = direction(attitude["roll_deg"], "右侧低", "左侧低")
    return f"{heading}   {elevation}   {roll}"


class StationaryRun:
    def __init__(self, camera_pose, stamp, duration):
        self.initial = camera_pose.copy()
        self.started = stamp
        self.initial_inverse = np.linalg.inv(self.initial)
        self.duration = duration
        self.samples = 0
        self.elapsed = 0.0
        self.minimum = np.zeros(3)
        self.maximum = np.zeros(3)
        self.sum_squared_position = 0.0
        self.max_position = 0.0
        self.max_angle = 0.0
        self.position = np.zeros(3)
        self.angles = np.zeros(3)
        self.angle = 0.0
        self.state = "running"
        self.reason = ""
        self.add(camera_pose, stamp)

    def add(self, camera_pose, stamp):
        relative = self.initial_inverse @ camera_pose
        self.position = relative[:3, 3]
        self.angles = orientation_degrees(relative)
        self.attitude = camera_attitude(relative)
        self.angle = self.attitude["total_deg"]
        displacement = float(np.linalg.norm(self.position))
        self.minimum = np.minimum(self.minimum, self.position)
        self.maximum = np.maximum(self.maximum, self.position)
        self.max_position = max(self.max_position, displacement)
        self.max_angle = max(self.max_angle, self.angle)
        self.sum_squared_position += displacement * displacement
        self.samples += 1
        self.elapsed = max(0.0, stamp - self.started)
        if self.elapsed >= self.duration:
            self.state = "completed"

    def report(self):
        return {"state": self.state, "reason": self.reason, "duration_s": self.elapsed,
                "start_stamp": self.started, "initial_global_camera": self.initial.tolist(),
                "requested_duration_s": self.duration, "samples": self.samples,
                "position_delta_cm": (self.position * 100).tolist(),
                "position_drift_cm": float(np.linalg.norm(self.position) * 100),
                "max_position_drift_cm": self.max_position * 100,
                "rms_position_drift_cm": math.sqrt(self.sum_squared_position / self.samples) * 100,
                "position_peak_to_peak_cm": ((self.maximum - self.minimum) * 100).tolist(),
                "roll_pitch_yaw_delta_deg": self.angles.tolist(), "angle_drift_deg": self.angle,
                "max_angle_drift_deg": self.max_angle,
                "attitude_offset_deg": self.attitude,
                "operator_confirmed_stationary": True}


def dashboard(status, font):
    canvas = PILImage.new("RGB", (600, 760), (22, 27, 36))
    draw = ImageDraw.Draw(canvas)
    rows = [("摄像机定位", (225, 234, 245)),
            (status["message"], (110, 225, 180) if status["valid"] else (255, 185, 95))]
    if status["valid"] and "position_start_m" in status:
        x, y, z = status["position_start_m"]
        attitude = status.get("attitude_offset_deg")
        if attitude is not None:
            angles = attitude_text(attitude)
            angle_title = f"相对参考朝向   总旋转 {attitude['total_deg']:.2f}°"
        else:
            roll, pitch, yaw = status["roll_pitch_yaw_deg"]
            angles = f"横滚 {roll:+.2f}  俯仰 {pitch:+.2f}  偏航 {yaw:+.2f}"
            angle_title = "相对参考朝向  角度 / 度"
        forward, left, up = status["velocity_camera_mps"]
        rows += [("相对启动坐标  位移 / 米", (150, 185, 225)),
                 (f"前后 {x:+.3f}    左右 {y:+.3f}    上下 {z:+.3f}", (235, 235, 235)),
                 ("正方向为前、左、上", (190, 200, 215)),
                 (angle_title, (150, 185, 225)),
                 (angles, (235, 235, 235)),
                 ("相机当前朝向  速度 / 米每秒", (150, 185, 225)),
                 (f"前后 {forward:+.3f}  左右 {left:+.3f}  上下 {up:+.3f}", (235, 235, 235)),
                 ("方向  " + status["motion_direction"], (110, 225, 180)),
                 (f"数据帧龄  {status['source_age_ms']:.0f} 毫秒", (190, 200, 215))]
    run = status.get("stationary")
    if run:
        labels = {"running": "采样中", "completed": "采样完成", "invalid": "采样失效"}
        rows += [("静止漂移  " + labels[run["state"]], (150, 185, 225)),
                 (f"时长 {run['duration_s']:.1f} 秒   样本 {run['samples']}", (235, 235, 235)),
                 (f"位置漂移 {run['position_drift_cm']:.2f} 厘米", (235, 235, 235)),
                 (f"最大偏移 {run['max_position_drift_cm']:.2f} 厘米", (235, 235, 235)),
                 (f"姿态漂移 {run['angle_drift_deg']:.2f} 度", (235, 235, 235)),
                 (f"最大姿态偏移 {run['max_angle_drift_deg']:.2f} 度", (235, 235, 235))]
        if "attitude_offset_deg" in run:
            rows.append((attitude_text(run["attitude_offset_deg"]), (235, 235, 235)))
        if run["reason"]:
            rows.append((run["reason"], (255, 185, 95)))
    else:
        rows += [("静止测试尚未开始", (150, 185, 225)),
                 ("固定相机后调用开始采样服务", (190, 200, 215))]
    for index, (text, color) in enumerate(rows):
        draw.text((18, 14 + 36 * index), text, font=font, fill=color)
    return np.asarray(canvas)


class LocalizationView:
    def __init__(self):
        self.camera_frame = rospy.get_param("~camera_frame", "oak_right_camera_frame")
        self.duration = float(rospy.get_param("~stationary_seconds", 60.0))
        self.direction_threshold = float(rospy.get_param("~direction_threshold", 0.03))
        self.max_speed = float(rospy.get_param("~max_observed_speed_mps", 3.0))
        if self.duration <= 0 or self.direction_threshold < 0 or not math.isfinite(self.max_speed) or self.max_speed <= 0:
            raise ValueError("Invalid measurement duration or direction display threshold")
        self.output_dir = Path(rospy.get_param("~output_dir"))
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 23)
        self.lock = threading.Lock()
        self.tf_buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf_buffer)
        self.tf_static = tf2_ros.StaticTransformBroadcaster()
        self.tf_dynamic = tf2_ros.TransformBroadcaster()
        self.imu_to_camera = None
        self.origin = None
        self.origin_in_global = None
        self.reference_stamp = None
        self.reference_requested_at = None
        self.reference_lost = False
        self.estimate_rejected = False
        self.latest = None
        self.last_received = None
        self.last_written = 0.0
        self.path = deque(maxlen=3000)
        self.last_path_stamp = 0.0
        self.run = None
        self.run_saved = False
        self.run_name = None
        self.status = {"valid": False, "message": "等待定位初始化与摄像机坐标",
                       "reference_stamp": None}
        self.auto_recovery = rospy.get_param("~bench_auto_recovery", False)
        self.recovery_state = "ready"
        self.session = None
        self.restart_target = None
        self.last_request = 0.
        self.suspect_ns = None
        self.fault_pending = False
        self.reported_fault_session = None
        self.raw_previous = None
        self.pose_pub = rospy.Publisher("/localization/camera_pose", PoseStamped, queue_size=1)
        self.odom_pub = (rospy.Publisher("/localization/validated_odom", Odometry, queue_size=1)
                         if rospy.get_param("~publish_validated_odom", False) else None)
        self.visual_guard = VisualReferenceGuard() if rospy.get_param("~require_visual_reference", False) else None
        self.velocity_pub = rospy.Publisher("/localization/camera_velocity", TwistStamped, queue_size=1)
        self.path_pub = rospy.Publisher("/localization/camera_path", PosePath, queue_size=1)
        self.dashboard_pub = rospy.Publisher("/localization/dashboard", Image, queue_size=1)
        self.status_pub = rospy.Publisher("/localization/status", String, queue_size=1)
        if self.auto_recovery:
            import cv2
            import message_filters
            # catkin 的 devel 转发入口将 __file__ 设为真实脚本路径。
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            from bench_recovery_motion import BenchRecoveryMotion
            from bench_drift_check import BenchDriftCheck
            from stereo_quality import mono_image
            cv2.setNumThreads(1)
            self.mono_image = mono_image
            self.motion = BenchRecoveryMotion()
            self.drift = BenchDriftCheck(rospy.get_param("~stereo_chain"))
            self.restart_pub = rospy.Publisher("/ov_msckf/restart_session", TimeMessage, queue_size=1)
            self.session_sub = rospy.Subscriber("/ov_msckf/session", TimeMessage, self.on_session, queue_size=1)
            self.session_fault_sub = rospy.Subscriber("/ov_msckf/fault_session", TimeMessage,
                                                      self.on_session_fault, queue_size=1)
            self.imu_sub = rospy.Subscriber("/oak/imu/data", Imu, self.on_imu, queue_size=100)
            self.raw_pose_sub = rospy.Subscriber("/ov_msckf/poseimu", PoseWithCovarianceStamped,
                                                 self.on_raw_pose, queue_size=20)
            self.stereo_subs = [message_filters.Subscriber("/oak/" + side + "/image_rect", Image,
                                queue_size=4, buff_size=2**21) for side in ("left", "right")]
            self.stereo_sync = message_filters.ApproximateTimeSynchronizer(self.stereo_subs, 6, 0.005)
            self.stereo_sync.registerCallback(self.on_stereo)
        self.services = [rospy.Service("/localization/start_stationary_test", Trigger, self.start_test),
                         rospy.Service("/localization/finish_stationary_test", Trigger, self.finish_test),
                         rospy.Service("/localization/reset_reference", Trigger, self.reset_reference)]
        self.subscriber = rospy.Subscriber("/ov_msckf/odomimu", Odometry, self.on_odometry, queue_size=1)
        self.fault_sub = rospy.Subscriber("/ov_msckf/localization_fault", String, self.on_estimator_fault, queue_size=1)
        if self.visual_guard is not None:
            self.visual_sub = rospy.Subscriber("/localization/visual_quality", String, self.on_visual_quality, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.refresh)

    def on_visual_quality(self, message):
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(report, dict):
            return
        with self.lock:
            self.visual_guard.observe(report)

    def on_raw_pose(self, message):
        if self.recovery_state == "ready" and message.header.frame_id == "global":
            if self.session is None or message.header.stamp < self.session:
                return
            pose = message.pose.pose
            try:
                self.drift.pose(message.header.stamp.to_nsec(), transform_matrix(pose.position, pose.orientation))
            except ValueError:
                return

    def on_imu(self, message):
        if self.recovery_state != "ready":
            w, a = message.angular_velocity, message.linear_acceleration
            self.motion.observe_imu(message.header.stamp.to_sec(), (w.x, w.y, w.z), (a.x, a.y, a.z))

    def on_stereo(self, left, right):
        try:
            l_image, r_image = self.mono_image(left), self.mono_image(right)
        except ValueError:
            if self.recovery_state != "ready":
                self.motion.reset()
            return
        if self.recovery_state == "ready":
            self.drift.stereo(left.header.stamp.to_nsec(), l_image, r_image)
        else:
            self.motion.observe_stereo(left.header.stamp.to_sec(), right.header.stamp.to_sec(),
                                       l_image, r_image, rospy.Time.now().to_sec())

    def clear_reference(self):
        self.origin = None
        self.origin_in_global = None
        self.reference_stamp = None
        self.reference_lost = False
        self.latest = self.last_received = self.raw_previous = None
        self.path.clear()
        self.last_path_stamp = 0.
        self.path_pub.publish(PosePath(header=Header(stamp=rospy.Time.now(), frame_id="localization_origin")))

    def on_session(self, message):
        with self.lock:
            if message.data.is_zero() or (self.session is not None and message.data <= self.session):
                return
            if self.session is not None:
                # 即使估计器意外重启，也不能把新世界系的位姿接在旧轨迹末端。
                if self.recovery_state == "ready":
                    self.motion.reset()
                self.clear_reference()
                self.drift.reset()
                if self.visual_guard is not None:
                    self.visual_guard = VisualReferenceGuard()
                self.suspect_ns = None
                self.estimate_rejected = self.fault_pending = False
                self.restart_target = None
                self.recovery_state = "reinitializing"
                self.status = {"valid": False, "reference_stamp": None, "message": "新估计器已启动，等待静止及有效位姿"}
            self.session = message.data
            self.reference_requested_at = self.session.to_sec()
            if self.reported_fault_session == self.session:
                self.apply_session_fault()

    def on_session_fault(self, message):
        with self.lock:
            if message.data.is_zero() or (self.session is not None and message.data < self.session):
                return
            # 两个 latched 话题首次连接时的到达顺序不固定。
            self.reported_fault_session = message.data
            if message.data == self.session:
                self.apply_session_fault()

    def apply_session_fault(self):
        if self.recovery_state == "ready":
            # 被拒绝的修正没有实际应用；尚无独立位移证据时只暂停当前路线。
            self.fault_pending = True
            self.status.update(valid=False, message="OpenVINS 报告估计故障，暂停规划，等待双目复核")
        elif self.recovery_state == "reinitializing" and self.restart_target is None:
            # 新实例初始化失败，仍在已确认的漂移恢复过程中，须重新证实停稳。
            self.reject_estimate("新估计器初始化失败，重新观察停稳")

    def update_recovery(self):
        now = rospy.Time.now()
        checked_session = self.session
        evidence = self.drift.check(now.to_nsec()) if self.recovery_state == "ready" else None
        with self.lock:
            if evidence and checked_session == self.session and self.recovery_state == "ready":
                stamp, error, limit, measured, estimated = evidence
                if error > limit:
                    self.reject_estimate(f"双目位移 {measured:.2f} m，定位 {estimated:.2f} m，向量相差 {error:.2f} m")
                elif self.suspect_ns is not None and stamp >= self.suspect_ns:
                    self.suspect_ns = None
            if self.recovery_state == "ready":
                return
            elapsed = self.motion.progress(now.to_sec())
            self.status["still_seconds"] = float(elapsed)
            if self.recovery_state == "waiting_still":
                self.status["message"] = f"定位漂移，请放稳相机 · {elapsed:.1f} / 5.0 秒"
                if elapsed < 5.0 or self.session is None:
                    return
                self.recovery_state = "reinitializing"
                self.restart_target = self.session
            if self.restart_target is not None:
                self.status["message"] = "已停稳 5 秒，等待 OpenVINS 新实例"
                # 未收到新进程的启动确认时仅向原进程重试。重复消息对新进程无效。
                if time.monotonic() - self.last_request >= 1.:
                    self.last_request = time.monotonic()
                    self.restart_pub.publish(TimeMessage(data=self.restart_target))

    def invalidate(self, message):
        self.status.update(valid=False, message=message)
        if self.origin is not None and (not self.auto_recovery or self.estimate_rejected):
            self.reference_lost = True
        if self.run is not None and self.run.state == "running":
            self.run.state = "invalid"
            self.run.reason = message

    def reject_estimate(self, reason):
        self.estimate_rejected = True
        if self.auto_recovery:
            self.motion.reset()
            self.recovery_state = "waiting_still"
            self.invalidate(reason)
            self.status.update(drift_reason=reason, recovery_state="waiting_still", fusion_ready=False)
            self.status_pub.publish(String(data=json.dumps(self.status, ensure_ascii=False)))
            self.path_pub.publish(PosePath(header=Header(stamp=rospy.Time.now(), frame_id="localization_origin")))
            return
        self.invalidate(reason + "，请重启定位")

    def on_estimator_fault(self, message):
        reason = message.data.strip()
        if reason:
            with self.lock:
                if self.auto_recovery:
                    # 此旧话题没有时间戳。只接受带当前进程标识的 fault_session 控制恢复。
                    return
                if not self.estimate_rejected:
                    self.reject_estimate(reason)
                self.status["estimator_fault"] = reason

    def on_odometry(self, message):
        with self.lock:
            if self.estimate_rejected:
                return
            if self.auto_recovery:
                if self.session is None or message.header.stamp < self.session or self.restart_target is not None:
                    return
                if self.fault_pending:
                    return
                if self.recovery_state == "reinitializing" and self.motion.progress(rospy.Time.now().to_sec()) < 5.:
                    return
            if message.header.frame_id != "global" or message.child_frame_id != "imu":
                self.invalidate("定位输入坐标系异常")
                return
            stamp = message.header.stamp.to_sec()
            if self.reference_requested_at is not None and stamp <= self.reference_requested_at:
                return
            age = (rospy.Time.now() - message.header.stamp).to_sec()
            if not 0 <= age <= 0.5:
                self.invalidate("定位数据过期或时钟异常")
                return
            if self.latest is not None and not self.auto_recovery:
                if stamp == self.latest[0]:
                    return
                if not 0 < stamp - self.latest[0] <= 0.5:
                    self.invalidate("定位时间中断，需确认后重设参考点")
                    return
            if self.reference_lost:
                return
            try:
                if self.imu_to_camera is None:
                    transform = self.tf_buffer.lookup_transform(
                        "oak_imu_frame", self.camera_frame, rospy.Time(0), rospy.Duration(0.03)).transform
                    self.imu_to_camera = transform_matrix(transform.translation, transform.rotation)
                camera, velocity = camera_state(message, self.imu_to_camera)
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as error:
                self.status.update(valid=False, message="等待或检查摄像机外参")
                rospy.logwarn_throttle(3, str(error))
                return
            except ValueError as error:
                self.invalidate("定位位姿或速度数值异常")
                rospy.logwarn_throttle(3, str(error))
                return
            speed = float(np.linalg.norm(velocity))
            if self.auto_recovery:
                if self.raw_previous:
                    previous_stamp, previous_position = self.raw_previous
                    dt = stamp - previous_stamp
                    if dt <= 0:
                        return
                    step = np.linalg.norm(camera[:3, 3] - previous_position)
                    if (dt > 0.5 or step > 0.15 + self.max_speed * dt) and self.suspect_ns is None:
                        self.suspect_ns = message.header.stamp.to_nsec()
                self.raw_previous = stamp, camera[:3, 3].copy()
                if self.suspect_ns is not None:
                    self.status.update(valid=False, message="位姿连续性待双目复核，暂停规划")
                    self.drift.request_check(self.suspect_ns)
                    return
            elif speed > self.max_speed:
                self.reject_estimate(f"估计速度 {speed:.1f} m/s 超过手持测试上限 {self.max_speed:g} m/s")
                return
            if self.latest is not None and not self.auto_recovery:
                dt = stamp - self.latest[0]
                step = float(np.linalg.norm(camera[:3, 3] - self.latest[1][:3, 3]))
                if step > 0.15 + self.max_speed * dt:
                    self.reject_estimate(f"定位在 {dt * 1000:.0f} ms 内跳变 {step:.2f} m")
                    return
            if self.origin is None:
                self.origin = camera.copy()
                self.origin_in_global = {
                    "position": self.origin[:3, 3].tolist(),
                    "quaternion": quaternion_from_matrix(self.origin).tolist(),
                }
                self.reference_stamp = stamp
                self.reference_requested_at = None
                self.tf_static.sendTransform(self.transform_message(
                    self.origin, message.header.stamp, "global", "localization_origin"))
                self.recovery_state = "ready"
            relative = np.linalg.inv(self.origin) @ camera
            quaternion = quaternion_from_matrix(relative)
            directions = []
            for value, positive, negative in zip(velocity, ("前", "左", "上"), ("后", "右", "下")):
                if abs(value) >= self.direction_threshold:
                    directions.append(positive if value > 0 else negative)
            self.status = {"valid": True, "message": "定位输出更新中", "stamp": stamp,
                           "reference_stamp": self.reference_stamp,
                           "origin_in_global": self.origin_in_global,
                           "camera_reference": self.camera_frame, "source_age_ms": age * 1000,
                           "position_start_m": relative[:3, 3].tolist(),
                           "orientation_start_xyzw": quaternion.tolist(),
                           "roll_pitch_yaw_deg": orientation_degrees(relative).tolist(),
                           "attitude_offset_deg": camera_attitude(relative),
                           "velocity_camera_mps": velocity.tolist(),
                           "motion_direction": "、".join(directions) or "低于方向显示阈值",
                           "direction_threshold_mps": self.direction_threshold}
            self.latest = (stamp, camera, message.header.stamp)
            self.last_received = time.monotonic()
            if self.run is not None and self.run.state == "running":
                self.run.add(camera, stamp)
            if self.odom_pub is not None and (self.visual_guard is None or
                                              not self.visual_guard.block_reason(rospy.Time.now().to_sec())):
                self.odom_pub.publish(message)
                if self.visual_guard is not None:
                    self.visual_guard.started = True
            pose = PoseStamped(header=Header(stamp=message.header.stamp, frame_id="localization_origin"))
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = relative[:3, 3]
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = quaternion
            self.pose_pub.publish(pose)
            twist = TwistStamped(header=Header(stamp=message.header.stamp, frame_id="localization_camera"))
            twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z = velocity
            self.velocity_pub.publish(twist)
            self.tf_dynamic.sendTransform(self.transform_message(
                relative, message.header.stamp, "localization_origin", "localization_camera"))
            if stamp - self.last_path_stamp >= 0.1:
                self.path.append(pose)
                self.last_path_stamp = stamp
                self.path_pub.publish(PosePath(header=pose.header, poses=list(self.path)))

    @staticmethod
    def transform_message(matrix, stamp, parent, child):
        message = TransformStamped(header=Header(stamp=stamp, frame_id=parent), child_frame_id=child)
        message.transform.translation.x, message.transform.translation.y, message.transform.translation.z = matrix[:3, 3]
        quaternion = quaternion_from_matrix(matrix)
        rotation = message.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = quaternion
        return message

    def start_test(self, _request):
        with self.lock:
            if not self.status["valid"] or self.latest is None or time.monotonic() - self.last_received > 0.5:
                return TriggerResponse(success=False, message="需要新鲜有效的定位数据")
            if self.run is not None and self.run.state == "running":
                return TriggerResponse(success=False, message="静止测试正在进行")
            try:
                self.save_finished_run()
            except OSError:
                return TriggerResponse(success=False, message="上一段测试结果保存失败，请检查输出目录")
            self.run = StationaryRun(self.latest[1], self.latest[0], self.duration)
            self.run_saved = False
            self.run_name = "stationary-" + time.strftime("%Y%m%d-%H%M%S") + "-" + str(time.time_ns()) + ".json"
            return TriggerResponse(success=True, message="已开始静止采样，请保持相机固定")

    def finish_test(self, _request):
        with self.lock:
            if self.run is None or self.run.state != "running":
                return TriggerResponse(success=False, message="没有进行中的静止测试")
            self.run.state = "completed"
            if self.run.samples < 2:
                self.run.state = "invalid"
                self.run.reason = "有效样本不足"
            return TriggerResponse(success=True, message="静止采样已结束")

    def reset_reference(self, _request):
        with self.lock:
            if self.auto_recovery and (self.recovery_state != "ready" or self.fault_pending or self.suspect_ns is not None):
                return TriggerResponse(success=False, message="定位尚未恢复，当前不能设置参考点")
            if self.estimate_rejected:
                return TriggerResponse(success=False, message="定位估计已失效，请重启定位")
            if self.run is not None and self.run.state == "running":
                return TriggerResponse(success=False, message="请先结束当前静止测试")
            self.clear_reference()
            self.reference_requested_at = rospy.Time.now().to_sec()
            self.status = {"valid": False, "message": "等待下一帧建立新的启动参考点",
                           "reference_stamp": None}
            self.status_pub.publish(String(data=json.dumps(self.status, ensure_ascii=False)))
            return TriggerResponse(success=True, message="下一帧有效定位将建立新参考点")

    def write_report(self, name, report):
        temporary = self.output_dir / (name + ".tmp")
        temporary.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
        temporary.replace(self.output_dir / name)

    def save_finished_run(self):
        if self.run is None or self.run.state == "running" or self.run_saved:
            return
        report = self.run.report()
        report["camera_frame"] = self.camera_frame
        report["source_topic"] = "/ov_msckf/odomimu"
        self.write_report(self.run_name, report)
        self.run_saved = True

    def refresh(self, _event):
        if self.auto_recovery:
            self.update_recovery()
        with self.lock:
            now = time.monotonic()
            if (not self.estimate_rejected and self.last_received is not None and now - self.last_received > 0.5
                    and not self.fault_pending and self.suspect_ns is None):
                self.invalidate("等待新鲜定位输入" if self.auto_recovery else "定位中断，需确认后重设参考点")
            if self.latest is not None:
                self.status["source_age_ms"] = (rospy.Time.now() - self.latest[2]).to_sec() * 1000
            if self.run is not None:
                self.status["stationary"] = self.run.report()
            if self.visual_guard is not None:
                reason = self.visual_guard.block_reason(rospy.Time.now().to_sec())
                self.status.update(fusion_ready=self.status["valid"] and not reason,
                                   fusion_block_reason=reason)
            if self.auto_recovery:
                self.status["recovery_state"] = self.recovery_state
                if self.visual_guard is None:
                    self.status["fusion_ready"] = self.status["valid"] and self.recovery_state == "ready"
            payload = json.dumps(self.status, ensure_ascii=False)
            status_snapshot = json.loads(payload)
            stamp = self.latest[2] if self.latest is not None else rospy.Time.now()
            try:
                if now - self.last_written >= 1:
                    self.write_report("status.json", self.status)
                    self.last_written = now
                self.save_finished_run()
            except OSError as error:
                rospy.logwarn_throttle(10, "Unable to save localization report: %s", error)
            self.status_pub.publish(String(data=payload))
        # Rendering must not hold the odometry callback lock.
        pixels = dashboard(status_snapshot, self.font)
        self.dashboard_pub.publish(Image(header=Header(stamp=stamp, frame_id="localization_origin"),
                                         width=pixels.shape[1], height=pixels.shape[0], encoding="rgb8",
                                         step=pixels.shape[1] * 3, data=pixels.tobytes()))


if __name__ == "__main__":
    rospy.init_node("localization_view")
    observer = LocalizationView()
    rospy.spin()
