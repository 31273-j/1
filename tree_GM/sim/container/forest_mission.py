"""Jetson 桌面的纯仿真任务入口。Gazebo 真值不参与定位或路线跟踪。"""
import argparse
import json
import math
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import Bool, String
from tf.transformations import euler_matrix, quaternion_matrix

from sitl_link import SitlLink, mav


TAKEOFF_HEIGHT = 1.2
# 终点放在起点前方第二组树干之后；中间的绕行路线仍由 EGO 根据相机观测实时生成。
GOAL_DISTANCE = 16.0


def xyz(point):
    return np.array([point.x, point.y, point.z])


class Navigation:
    def __init__(self, publish_goal=True):
        model = Path(__file__).resolve().parents[1] / "models/tree_gm_quad/model.sdf"
        pose = ET.parse(model).findtext(".//link[@name='base']/sensor[@name='oak_imu']/pose")
        roll, pitch, yaw = map(float, pose.split()[3:])
        # 模型给出 IMU 在机体中的安装方向。飞控水平速度使用机首方向，而不是 IMU 的 X 轴。
        self.imu_from_body = euler_matrix(roll, pitch, yaw)[:3, :3].T
        self.lock = threading.RLock()
        self.clear_observations()
        self.goal_pub = rospy.Publisher("/fusion/goal", RosPath, queue_size=1) if publish_goal else None
        self.subs = [
            rospy.Subscriber("/localization/status", String, self.on_status, queue_size=1),
            rospy.Subscriber("/localization/validated_odom", Odometry, self.on_odom, queue_size=1),
            rospy.Subscriber("/fusion/planned_path", RosPath, self.on_path, queue_size=3),
            rospy.Subscriber("/fusion/planner/start_occupied", Bool, self.on_occupied, queue_size=1),
            rospy.Subscriber("/fusion/goal", RosPath, self.on_goal, queue_size=2)]

    def clear_observations(self):
        # 时钟回退后，两轮仿真的时间戳不可比较。旧路线与目标时间戳必须一起丢弃。
        self.status = {}
        self.odom = self.route = None
        self.route_stamp = self.newest_goal = 0.
        self.goal_xy = None
        self.occupied = False

    def on_status(self, msg):
        with self.lock:
            try:
                state = json.loads(msg.data)
                if not isinstance(state, dict):
                    state = {}
                for field in ("stamp", "reference_stamp"):
                    state[field] = float(state.get(field) or 0)
                self.status = state
            except (TypeError, ValueError):
                self.status = {}

    def on_occupied(self, msg):
        with self.lock:
            self.occupied = msg.data

    def on_goal(self, msg):
        stamp = msg.header.stamp.to_sec()
        with self.lock:
            if stamp < self.newest_goal:
                return
            self.newest_goal, self.goal_xy = stamp, None
            # 原程序用同一 global 帧的一条带时间戳的目标消息声明开口，z=1 是接口标志。
            if stamp > 0 and msg.header.frame_id == "global" and len(msg.poses) == 1:
                pose = msg.poses[0]
                point = xyz(pose.pose.position)
                if (pose.header.frame_id == "global" and pose.header.stamp == msg.header.stamp
                        and np.isfinite(point).all() and point[2] == 1.):
                    self.goal_xy = point[:2]

    def on_odom(self, msg):
        if msg.header.frame_id != "global" or msg.child_frame_id != "imu":
            return
        q = msg.pose.pose.orientation
        quat = np.array([q.x, q.y, q.z, q.w])
        pos = xyz(msg.pose.pose.position)
        if not np.isfinite(pos).all() or not 0.99 <= np.linalg.norm(quat) <= 1.01:
            return
        forward = (quaternion_matrix(quat)[:3, :3] @ self.imu_from_body)[:, 0]
        if math.hypot(*forward[:2]) < 0.1:
            return
        with self.lock:
            self.odom = msg.header.stamp.to_sec(), pos, math.atan2(forward[1], forward[0])

    def on_path(self, msg):
        stamp = msg.header.stamp.to_sec()
        route = None
        if msg.header.frame_id == "global" and len(msg.poses) >= 2:
            times = np.array([p.header.stamp.to_sec() for p in msg.poses])
            points = np.array([xyz(p.pose.position) for p in msg.poses])
            if (all(p.header.frame_id == "global" for p in msg.poses) and times[0] == stamp
                    and np.all(np.diff(times) > 0) and np.isfinite(points).all()
                    and np.any(np.ptp(points, axis=0) > 1e-6)):
                route = times, points
        with self.lock:
            # 同时刻撤线优先；原地急停样条、空路径都要立即清除旧目标速度。
            if stamp > self.route_stamp or (stamp == self.route_stamp and route is None):
                self.route_stamp, self.route = stamp, route

    def ready(self, now):
        state = self.status
        return (state.get("valid") is True and state.get("fusion_ready") is True
                and (state.get("reference_stamp") or 0) > 0 and self.odom is not None
                and 0 <= now - state.get("stamp", -1.) <= 0.5
                and state["reference_stamp"] <= self.odom[0] <= now <= self.odom[0] + 0.5)

    def send_goal(self, now, target):
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = rospy.Time.from_sec(now), "global"
        pose.pose.position.x, pose.pose.position.y = target
        # EGO 的融合目标接口从有效里程计取高度，z=1 沿用现有的目标协议。
        pose.pose.position.z = pose.pose.orientation.w = 1.
        self.goal_pub.publish(RosPath(header=pose.header, poses=[pose]))
        return pose.header.stamp.to_sec()

    def speed(self, now, goal_stamp):
        if self.occupied or self.route is None or self.route_stamp < goal_stamp:
            return None
        times, points = self.route
        if not times[0] <= now < times[-1]:
            return None
        _, position, yaw = self.odom
        # 在同一 global 帧内取当前时刻和短前视点。过期/偏离轨迹时悬停，不直切到远处目标。
        ahead = min(now + 0.12, times[-1])
        current = np.array([np.interp(now, times, axis) for axis in points.T])
        target = np.array([np.interp(ahead, times, axis) for axis in points.T])
        if np.linalg.norm(current - position) > 0.45:
            return None
        velocity = (target - current) / max(0.001, ahead - now) + (current - position)
        velocity *= min(1., 1.2 / max(np.linalg.norm(velocity), 1e-8))
        x, y, z = velocity
        c, s = math.cos(yaw), math.sin(yaw)
        return c*x + s*y, s*x - c*y, -z


class Mission:
    def __init__(self, link, nav, forest_passage=False):
        self.link, self.nav = link, nav
        self.forest_passage = forest_passage
        self.phase, self.message = "idle", "等待开始"
        self.target = self.reference = self.pending = None
        self.goal_stamp = self.last_tick = self.last_clock = float("-inf")
        self.alt0 = 0.

    def can_start(self, now):
        return (self.phase == "idle" and now >= self.last_clock
                and self.link.verified(now) and not self.link.armed)

    def can_land(self, now):
        return (self.phase not in ("land", "landing") and now >= self.last_clock
                and self.link.verified(now) and self.link.armed)

    def start(self, now):
        if self.can_start(now):
            self.phase, self.message = "preflight", "等待虚拟飞控就绪"
            self.target = self.reference = self.pending = None
            self.retry_goal = not self.forest_passage
            self.followed_route = False

    def request_land(self, now):
        if self.can_land(now):
            self.phase, self.message = "land", "等待降落确认"
            self.pending = None

    def interrupted(self, reason):
        self.pending = None
        self.phase, self.message = "interrupted", reason

    def send(self, now, cmd, *args):
        self.link.command(now, cmd, *args)
        self.pending = cmd, now

    def update(self, now):
        if now < self.last_clock:
            # arm 阶段已发出解锁请求，即使确认尚未到达，也要按进行中的任务中止。
            on_ground = self.phase in ("idle", "ground_wait", "preflight", "mode") and not self.link.armed
            self.link.reset()
            self.nav.clear_observations()
            self.target = self.reference = self.pending = None
            self.goal_stamp = self.last_tick = float("-inf")
            if on_ground:
                self.phase, self.message = "ground_wait", "仿真时钟已重置，等待新的飞控心跳和仿真数据"
            else:
                self.interrupted("仿真时钟已重置，任务已中止")
        self.last_clock = now
        # 先检查时钟，再收包，防止把旧连接缓冲的心跳和指令确认当成本轮数据。
        self.link.poll(now)
        self.tick(now)

    def tick(self, now):
        link = self.link
        if 0 <= now - self.last_tick < 0.05:
            return
        self.last_tick = now
        if not link.verified(now):
            if self.phase not in ("idle", "ground_wait", "preflight", "interrupted", "land"):
                self.interrupted("SITL 遥测中断，任务已中止")
            elif self.phase in ("idle", "preflight"):
                self.message = "等待本机 SITL 心跳和仿真数据"
            return
        if self.phase == "ground_wait":
            if link.armed:
                self.interrupted("时钟重置后飞控报告已解锁，等待降落")
            else:
                self.phase, self.message = "idle", "等待开始"
            return
        if self.phase == "idle":
            if link.armed:
                self.message = "虚拟飞控已解锁"
            elif self.message.startswith("等待") or self.message == "虚拟飞控已解锁":
                self.message = "等待开始"
            return
        if self.phase == "interrupted":
            if not link.armed:
                self.phase = "idle"
                self.message += " · 已确认上锁，可重新开始"
            elif link.mode == mav.COPTER_MODE_GUIDED:
                link.velocity(now)
            return
        if self.phase in ("takeoff", "climb", "navigate", "hold") and (not link.armed or link.mode != mav.COPTER_MODE_GUIDED):
            self.interrupted("飞控已退出引导飞行，任务已中止")
            return

        if self.pending:
            cmd, sent = self.pending
            result = link.acks.get(cmd)
            if result not in (None, mav.MAV_RESULT_ACCEPTED, mav.MAV_RESULT_IN_PROGRESS):
                self.interrupted(f"飞控拒绝指令 {cmd}（结果 {result}） {link.notice}")
                return
            if now - sent > 12:
                self.interrupted(f"飞控未确认指令 {cmd}，请检查飞控状态")
                return

        if self.phase == "preflight":
            flags = mav.EKF_POS_HORIZ_ABS | mav.EKF_POS_VERT_ABS
            if link.armed:
                self.interrupted("虚拟飞控已解锁，请先降落再开始新任务")
            elif (not link.fresh("GLOBAL_POSITION_INT", now) or not link.fresh("EKF_STATUS_REPORT", now)
                  or link.ekf_flags & flags != flags):
                self.message = "等待虚拟飞控建立水平位置和高度"
            else:
                self.alt0 = link.altitude
                self.send(now, mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mav.COPTER_MODE_GUIDED)
                self.phase, self.message = "mode", "等待飞控切换 GUIDED"
        elif self.phase == "mode" and link.mode == mav.COPTER_MODE_GUIDED:
            self.send(now, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            self.phase, self.message = "arm", "等待飞控解锁"
        elif self.phase == "arm" and link.armed:
            if link.mode != mav.COPTER_MODE_GUIDED:
                self.interrupted("虚拟飞控模式已改变")
                return
            self.send(now, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, self.alt0 + TAKEOFF_HEIGHT)
            self.phase, self.message = "takeoff", "飞控已解锁，已请求原地起飞"
        elif self.phase == "takeoff" and link.acks.get(mav.MAV_CMD_NAV_TAKEOFF) == mav.MAV_RESULT_ACCEPTED:
            self.pending = None
            self.climb_since = now
            self.phase, self.message = "climb", "飞控已接受起飞，等待实际高度上升"
        elif self.phase == "climb":
            if link.fresh("GLOBAL_POSITION_INT", now) and link.altitude - self.alt0 >= TAKEOFF_HEIGHT - 0.12:
                self.phase = "navigate"
                self.message = f"已达到起飞高度 · 相对起点 {link.altitude - self.alt0:.2f} 米，等待视觉定位"
            elif now - self.climb_since > 40:
                self.interrupted("起飞指令已接受，但未达到实测高度；可结束并降落")
            else:
                self.message = f"起飞中 · 相对起点 {link.altitude - self.alt0:.2f} / {TAKEOFF_HEIGHT:.1f} 米"
        elif self.phase == "navigate":
            self.navigate(now)
        elif self.phase == "hold":
            link.velocity(now)
        elif self.phase == "land":
            if not link.armed:
                self.phase, self.message = "idle", "已确认上锁"
                return
            self.send(now, mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mav.COPTER_MODE_LAND)
            self.phase, self.message = "landing", "已请求降落，等待飞控确认"
        elif self.phase == "landing" and link.mode == mav.COPTER_MODE_LAND:
            self.pending = None
            self.message = "虚拟飞机正在降落"
            if not link.armed:
                self.phase, self.message = "idle", "已降落并上锁"

    def navigate(self, now):
        nav, link = self.nav, self.link
        if not nav.ready(now):
            link.velocity(now)
            self.message = "原地悬停 · 等待有效视觉定位"
            return
        _, pos, yaw = nav.odom
        if self.forest_passage:
            # 普通穿林只消费原程序的目标与复核后的路线。重建定位后必须等新定位段的目标。
            if nav.goal_xy is None or not nav.status["reference_stamp"] <= nav.newest_goal <= now:
                self.target = None
                self.followed_route = False
                link.velocity(now)
                self.message = "原地悬停 · 等待原程序确认树间开口"
                return
            if (self.target is None or self.goal_stamp != nav.newest_goal
                    or self.reference != nav.status["reference_stamp"]):
                self.goal_stamp, self.reference = nav.newest_goal, nav.status["reference_stamp"]
                self.target = nav.goal_xy.copy()
                self.followed_route = False
        elif self.target is None:
            if nav.goal_pub.get_num_connections() < 2:
                link.velocity(now)
                self.message = "原地悬停 · 等待规划器接收目标"
                return
            self.target = pos.copy()
            self.target[:2] += GOAL_DISTANCE * np.array([math.cos(yaw), math.sin(yaw)])
            self.reference = nav.status["reference_stamp"]
            self.goal_stamp = nav.send_goal(now, self.target[:2])
        if self.reference != nav.status["reference_stamp"] or nav.newest_goal > self.goal_stamp:
            link.velocity(now)
            self.phase, self.message = "hold", "定位原点或目标已变更，原地悬停"
            return
        distance = np.linalg.norm(self.target - (pos[:2] if self.forest_passage else pos))
        if distance <= 0.20 and (self.followed_route or not self.forest_passage):
            link.velocity(now)
            if self.forest_passage:
                self.request_land(now)
                self.message = "已到达原程序的树间目标，准备降落"
            else:
                self.phase, self.message = "hold", "已到达穿林目标，原地悬停"
            return
        velocity = nav.speed(now, self.goal_stamp)
        if velocity is None:
            link.velocity(now)
            if self.retry_goal and nav.route_stamp < self.goal_stamp and now - self.goal_stamp > 3:
                # 定位首次可用时，规划器可能稍晚收到第一条里程计。仅补发一次同一终点。
                self.goal_stamp = nav.send_goal(now, self.target[:2])
                self.retry_goal = False
            self.message = ("原地悬停 · 规划起点被占用" if nav.occupied else
                            "原地悬停 · 等待当前可执行的 EGO 路线")
        else:
            self.followed_route = True
            self.retry_goal = False
            link.velocity(now, *velocity)
            self.message = f"正在跟随 EGO 路线 · 距目标 {distance:.2f} 米"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--forest-passage", action="store_true")
    args = parser.parse_args(rospy.myargv()[1:])
    if rosgraph.get_master_uri().rstrip("/") != "http://127.0.0.1:11321":
        raise SystemExit("任务面板仅用于板端独立仿真 master")
    rospy.init_node("forest_mission", disable_signals=not args.forest_passage)
    if rospy.get_param("/use_sim_time", False) is not True:
        raise SystemExit("仿真时钟未启用")
    link, nav = SitlLink(), Navigation(publish_goal=not args.forest_passage)
    mission = Mission(link, nav, args.forest_passage)
    last = None

    def step():
        nonlocal last
        now = rospy.Time.now().to_sec()
        try:
            with nav.lock:
                mission.update(now)
        except OSError as exc:
            link.reset()
            if mission.phase not in ("idle", "ground_wait", "preflight"):
                mission.interrupted(f"SITL 连接断开 · {exc}")
        label = mission.message
        if label.startswith(("起飞中 ·", "正在跟随 EGO 路线 ·")):
            label = label.split(" ·", 1)[0]
        key = (mission.phase, label)
        if key != last:
            print(f"仿真 {now:.2f}s · {mission.phase} · {mission.message}", flush=True)
            last = key
        return now

    if args.forest_passage:
        # 用墙钟轮询以便仿真时钟尚未启动或已暂停时仍能退出。每次启动只执行一次穿林。
        started = False
        try:
            while not rospy.is_shutdown():
                now = step()
                if not started and now > 0 and mission.can_start(now):
                    mission.start(now)
                    started = True
                time.sleep(0.05)
        finally:
            link.reset()
        return

    import tkinter as tk
    from tkinter import ttk
    root = tk.Tk()
    root.title("树林仿真 · 飞行控制")
    frame = ttk.Frame(root, padding=14)
    frame.pack(fill="both", expand=True)
    status = tk.StringVar(value="等待本机 SITL")
    ttk.Label(frame, textvariable=status, wraplength=355).pack(anchor="w", pady=(0, 12))
    start = ttk.Button(frame, text="开始穿林", state="disabled",
                       command=lambda: mission.start(rospy.Time.now().to_sec()))
    start.pack(side="left")
    land = ttk.Button(frame, text="结束并降落", state="disabled",
                      command=lambda: mission.request_land(rospy.Time.now().to_sec()))
    land.pack(side="left", padx=10)

    def update():
        now = step()
        status.set(mission.message)
        start.state(["!disabled"] if mission.can_start(now) else ["disabled"])
        land.state(["!disabled"] if mission.can_land(now) else ["disabled"])
        if rospy.is_shutdown():
            root.destroy()
        else:
            root.after(50, update)

    def close():
        now = rospy.Time.now().to_sec()
        if mission.can_land(now):
            mission.request_land(now)
        elif (mission.phase in ("idle", "ground_wait", "preflight", "mode") and not link.armed
              or mission.phase == "interrupted" and link.verified(now) and not link.armed):
            root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    root.after(0, update)
    try:
        root.mainloop()
    finally:
        link.reset()
        rospy.signal_shutdown("关闭仿真任务面板")


if __name__ == "__main__":
    main()
