#!/usr/bin/env python3
"""Display the live ground-planner inputs and trajectory in RViz."""

import json
import math
import textwrap
import threading

import rospy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from PIL import Image as PILImage, ImageDraw, ImageFont
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool, Header, String
from visualization_msgs.msg import Marker


def dashed_points(path, now):
    points = []
    dash, gap = 0.16, 0.10
    visible, remaining = True, dash
    for start, end in zip(path.poses, path.poses[1:]):
        a, b = start.pose.position, end.pose.position
        dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        # 由相邻样本的计划时间插值。虚线的分段仍以原轨迹为基准，刷新时远处的线段不会来回滑动。
        if now >= end.header.stamp:
            cut = length
        elif now > start.header.stamp:
            fraction = (now - start.header.stamp).to_sec() / (end.header.stamp - start.header.stamp).to_sec()
            cut = fraction * length
        else:
            cut = 0.0
        offset = 0.0
        while offset < length - 1e-8:
            step = min(remaining, length - offset)
            begin = max(offset, cut)
            # 若当前时刻恰在虚线空隙内，补出起点到下一个分界的短段，让线头对准插值位置。
            if begin < offset + step - 1e-8 and (visible or not points):
                for distance in (begin, offset + step):
                    ratio = distance / length
                    points.append(Point(a.x + dx * ratio, a.y + dy * ratio, a.z + dz * ratio))
            offset += step
            remaining -= step
            if remaining < 1e-8:
                visible = not visible
                remaining = dash if visible else gap
    return points


class FusionRviz:
    def __init__(self):
        self.lock = threading.Lock()
        self.localization = None
        self.reference_stamp = None
        self.reference_closed = False
        self.cloud = self.obstacles = self.path = self.shown_cloud = None
        self.empty_frames = 0
        self.start_occupied = False
        self.start_cleared_at = rospy.Time()
        self.last_path_stamp = rospy.Time()
        self.shown_path_stamp = None
        self.last_route_points = []
        self.history_visible = None
        self.goal_stamp = rospy.Time()
        self.status_text = None
        self.goal_feedback = ""
        self.font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 20)
        self.cloud_pub = rospy.Publisher("/fusion/rviz_cloud", PointCloud2, queue_size=1, latch=True)
        self.route_pub = rospy.Publisher("/fusion/rviz_route", Marker, queue_size=1, latch=True)
        self.history_pub = rospy.Publisher("/fusion/rviz_route_history", Marker, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher("/fusion/rviz_status", Image, queue_size=1, latch=True)
        self.goal_pub = rospy.Publisher("/fusion/goal", Path, queue_size=1)
        self.subscribers = [
            rospy.Subscriber("/localization/status", String, self.on_status, queue_size=1),
            rospy.Subscriber("/fusion/cloud", PointCloud2, self.on_cloud, queue_size=1,
                             buff_size=2 * 1024 * 1024),
            rospy.Subscriber("/fusion/front_obstacles", PointCloud2, self.on_obstacles, queue_size=1,
                             buff_size=2 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/fusion/planned_path", Path, self.on_path, queue_size=8),
            rospy.Subscriber("/fusion/rviz_goal", PoseStamped, self.on_goal, queue_size=1),
            rospy.Subscriber("/fusion/goal", Path, self.on_planner_goal, queue_size=1),
            rospy.Subscriber("/fusion/planner/start_occupied", Bool, self.on_start_occupied, queue_size=1),
        ]
        self.timer = rospy.Timer(rospy.Duration(0.05), self.refresh)

    def on_status(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            status = None
        with self.lock:
            previously_valid = (self.localization or {}).get("valid")
            status = status if isinstance(status, dict) else {}
            reference = status.get("reference_stamp")
            if reference is not None and self.reference_stamp is not None and reference < self.reference_stamp:
                return
            recovery = status.get("recovery_state")
            closed = recovery in ("waiting_still", "reinitializing") or (
                recovery is None and not status.get("valid") and "内跳变" in status.get("message", ""))
            # 等待重建时，延迟到达的同一旧段“有效”消息不能重新画出已清除的绿线。
            if self.reference_closed and not closed and (reference is None or reference == self.reference_stamp):
                return
            self.reference_closed = closed
            self.localization = status
            if reference is not None and self.reference_stamp != reference:
                self.reference_stamp = reference
                self.path = self.cloud = self.obstacles = None
                self.last_route_points = []
                self.empty_frames = 0
                self.goal_stamp = rospy.Time()
                self.goal_feedback = ""
                self.last_path_stamp = max(self.last_path_stamp, rospy.Time.from_sec(reference))
            # 暂时没有位姿或点云仍属于原定位段，可以显示上一条路线。确认漂移后旧坐标失去意义。
            # 旧版录包没有恢复状态，沿用当时观察节点明确发出的相邻位置突跳告警。
            if closed:
                self.last_route_points = []
            if previously_valid and not (status.get("valid") and status.get("fusion_ready", True)):
                # 清掉旧坐标系已接收和仍在传输的路线。定位恢复后等待新规划。
                self.path = None
                self.goal_stamp = rospy.Time()
                self.goal_feedback = ""
                self.last_path_stamp = max(self.last_path_stamp, rospy.Time.now())

    def on_cloud(self, message):
        with self.lock:
            if self.reference_stamp is not None and message.header.stamp.to_sec() < self.reference_stamp:
                return
            self.cloud = message

    def on_path(self, message):
        with self.lock:
            stamp = message.header.stamp
            # 同一时间戳以撤线为准，避免延迟到达的旧路径覆盖急停或新的人工目标。
            if stamp < self.goal_stamp or stamp < self.last_path_stamp or stamp < self.start_cleared_at:
                return
            if stamp == self.last_path_stamp and message.poses:
                # ROS 时间可能未前进。允许停驻样条覆盖同刻的运动路线，禁止同刻的运动路线复绿。
                if self.path is None or not self.path.poses or dashed_points(message, stamp):
                    return
            self.last_path_stamp = stamp
            status = self.localization or {}
            usable = (message.header.frame_id == "global" and status.get("valid")
                      and status.get("fusion_ready", True))
            self.path = message if usable else None
            if usable and message.poses:
                self.goal_feedback = ""

    def on_obstacles(self, message):
        with self.lock:
            if (message.header.frame_id != "global"
                    or (self.reference_stamp is not None and message.header.stamp.to_sec() < self.reference_stamp)):
                return
            if message.width:
                self.empty_frames = 0
            elif self.empty_frames < 2:
                self.empty_frames += 1
            if message.width or self.empty_frames >= 2:
                self.obstacles = message

    def on_planner_goal(self, message):
        with self.lock:
            if (message.poses and message.header.stamp > self.goal_stamp and
                    (self.reference_stamp is None or message.header.stamp.to_sec() >= self.reference_stamp)):
                self.goal_stamp = message.header.stamp
                self.goal_feedback = ""

    def on_start_occupied(self, message):
        with self.lock:
            if message.data != self.start_occupied:
                if message.data:
                    self.path = None
                else:
                    # 占用状态没有源时间戳。以解除的接收时刻为下限，保留同一时刻先到的样条；
                    # 真正的停驻和撤线仍由有源时间戳的路径消息决定。
                    self.start_cleared_at = rospy.Time.now()
                    if self.path is not None and self.path.header.stamp < self.start_cleared_at:
                        self.path = None
            self.start_occupied = message.data

    def localization_ready(self, now):
        status = self.localization or {}
        return (status.get("valid") and status.get("fusion_ready", True)
                and 0 <= now.to_sec() - status.get("stamp", float("-inf")) <= 0.5)

    def ready(self, now, max_cloud_age=0.35):
        return (self.localization_ready(now)
                and self.cloud is not None and self.cloud.width
                and self.cloud.header.frame_id == "global"
                and 0 <= (now - self.cloud.header.stamp).to_sec() <= max_cloud_age)

    def on_goal(self, message):
        with self.lock:
            now = rospy.Time.now()
            point = message.pose.position
            if message.header.frame_id != "global" or not all(map(math.isfinite, (point.x, point.y))):
                self.goal_feedback = "目标坐标无效，请在俯视图中重新选点"
                rospy.logwarn("RViz goal must contain valid coordinates in the global frame")
                return
            ready = self.ready(now)
            # 同一有效定位段内可以改选目标。EGO 会等到点云恢复、起点空闲后再求解。
            may_replace = not self.goal_stamp.is_zero() and self.localization_ready(now)
            if (not ready and not may_replace) or not self.goal_pub.get_num_connections():
                self.goal_feedback = "刚才的目标未提交，恢复供数后请重新选点"
                rospy.logwarn("Waiting for valid localization, fresh depth and EGO-Planner")
                return
            self.goal_feedback = "" if ready else "已发出改选请求，等待 EGO 返回新路线"
            self.goal_stamp = now
            message.header.stamp = now
            point.z = 1.0
            self.goal_pub.publish(Path(header=message.header, poses=[message]))
            rospy.loginfo("RViz goal sent to EGO-Planner: (%.2f, %.2f, %.2f)", point.x, point.y, point.z)

    def publish_status(self, now, ready, obstacles, route_state):
        if not self.status_pub.get_num_connections():
            self.status_text = None
            return
        if not self.localization_ready(now):
            status = self.localization or {}
            if not status.get("valid"):
                detail = status.get("message", "等待定位初始化")
            else:
                detail = status.get("fusion_block_reason") or "定位数据已过期"
        elif route_state == "live":
            detail = "绿虚线 · EGO 按计划时间剩余的路线"
        elif route_state == "elapsed":
            detail = "上一条规划路线已到期"
        elif not ready:
            detail = self.goal_feedback or "等待新鲜的双目点云"
        elif self.start_occupied:
            detail = "规划起点与障碍安全边界重叠，请移到开阔位置"
        elif not self.goal_pub.get_num_connections():
            detail = "等待 EGO-Planner 连接"
        elif self.goal_feedback:
            detail = self.goal_feedback
        elif self.goal_stamp.is_zero():
            detail = "等待目标 · 用 2D Nav Goal 在俯视图选点"
        elif route_state == "hold":
            detail = "当前输出为保持位置，等待新路线"
        elif route_state == "cleared":
            detail = "规划器已撤线，等待新路线"
        elif (now - self.goal_stamp).to_sec() < 2:
            detail = "目标已发送，等待 EGO 规划"
        else:
            detail = "目标已发送，暂未收到可用路线"
        if self.history_visible:
            detail = "上次路线 · 当前暂停（灰虚线）。" + detail
        points = ("等待前方障碍数据" if self.localization_ready(now)
                  else "全局点云暂停 · 可查看实时深度")
        if obstacles is not None:
            delayed = (now - obstacles.header.stamp).to_sec() > 0.35
            if delayed:
                points = "深度更新暂缓 · 保留上一帧"
            else:
                points = "前方有候选障碍" if obstacles.width else "前方通行区域当前无红点"
        text = (points, detail)
        if self.status_text == text:
            return
        self.status_text = text
        detail = "\n".join(textwrap.wrap(detail, width=25))
        height = 75 + 25 * detail.count("\n")
        picture = PILImage.new("RGB", (540, height), (18, 24, 33))
        draw = ImageDraw.Draw(picture)
        draw.text((12, 7), points, font=self.font, fill=(245, 146, 137))
        draw.text((12, 39), detail, font=self.font, fill=(217, 231, 247))
        self.status_pub.publish(Image(header=Header(stamp=now), height=height, width=540,
                                      step=1620, encoding="rgb8", data=picture.tobytes()))

    def refresh(self, _event):
        with self.lock:
            now = rospy.Time.now()
            ready = self.ready(now)
            localized = self.localization_ready(now)
            obstacles = self.obstacles
            # The viewer may briefly hold the latest measurement. Planner freshness
            # still derives from the unbuffered /fusion/cloud timestamps.
            cloud = (obstacles if localized and obstacles is not None
                     and 0 <= (now - obstacles.header.stamp).to_sec() <= 0.75 else None)
            if cloud is not self.shown_cloud:
                self.cloud_pub.publish(cloud if cloud is not None else PointCloud2(
                    header=Header(frame_id="global", stamp=now), height=1,
                    fields=self.shown_cloud.fields, point_step=self.shown_cloud.point_step))
                self.shown_cloud = cloud
            route = self.path
            if route is not None and not localized:
                self.path = route = None
                self.last_path_stamp = max(self.last_path_stamp, now)
            elif route is not None and not ready and route.header.stamp == self.shown_path_stamp:
                # 本地已经因点云过期撤下的绿线，只能由一条新规划替换；恢复供数本身不能使旧线复绿。
                self.path = route = None
            points = []
            route_state = None
            if route is not None and self.goal_stamp <= route.header.stamp <= now:
                if not route.poses:
                    route_state = "cleared"
                elif now >= route.poses[-1].header.stamp:
                    route_state = "elapsed"
                elif ready and not self.start_occupied:
                    # 只显示当前时刻之后的 EGO 轨迹。停驻样条的剩余路程为零。
                    points = dashed_points(route, now)
                    route_state = "live" if points else "hold"
            visible = bool(points)
            source_stamp = route.header.stamp if visible else rospy.Time()
            if visible:
                # 存下刚绘出的世界坐标。暂停时保持这些点，恢复供数后只能用有效的新规划替换。
                self.last_route_points = points
            if visible or self.shown_path_stamp != source_stamp:
                marker = Marker(header=Header(frame_id="global", stamp=now), ns="ego_route", id=0, type=Marker.LINE_LIST)
                # LINE_LIST does not display text. Include the source path stamp so
                # the desktop can match this marker to the current EGO output.
                marker.text = f"live {route.header.stamp.to_nsec()}" if visible else "cleared"
                marker.pose.orientation.w = 1.0
                marker.scale.x = 0.05
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = (0.25, 1.0, 0.3, 1.0)
                marker.points = points
                marker.action = Marker.ADD if points else Marker.DELETE
                self.route_pub.publish(marker)
                self.shown_path_stamp = source_stamp
            show_history = not visible and bool(self.last_route_points)
            if show_history != self.history_visible:
                # 历史线单独发布，控制和订阅实时绿线的客户端不会收到旧路径。
                marker = Marker(header=Header(frame_id="global", stamp=now), ns="paused_route",
                                id=0, type=Marker.LINE_LIST)
                marker.pose.orientation.w = 1.0
                marker.scale.x = 0.045
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = (0.66, 0.69, 0.73, 0.95)
                marker.points = self.last_route_points if show_history else []
                marker.action = Marker.ADD if show_history else Marker.DELETE
                self.history_pub.publish(marker)
                self.history_visible = show_history
            self.publish_status(now, ready, cloud, route_state)


if __name__ == "__main__":
    rospy.init_node("fusion_rviz_data")
    viewer = FusionRviz()
    rospy.spin()
