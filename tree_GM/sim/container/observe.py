#!/usr/bin/env python3
"""在本机仿真 master 上观察输入、定位和绿线，按实际收到的消息报告。"""

import json
import threading
import time

import rospy
from nav_msgs.msg import Path
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker


def route_visible(path, marker, now):
    # 规划路径和 RViz 的实时标记必须来自同一次规划。撤线和历史灰线都不计入。
    return (path is not None and marker is not None and bool(path.poses)
            and path.header.stamp <= now < path.poses[-1].header.stamp
            and marker.ns == "ego_route" and marker.action == Marker.ADD
            and marker.type == Marker.LINE_LIST and len(marker.points) >= 2
            and marker.text == f"live {path.header.stamp.to_nsec()}"
            and 0 <= (now - marker.header.stamp).to_sec() <= 0.35)


def main():
    rospy.init_node("sim_first_run_observer", anonymous=True)
    lock = threading.Lock()
    samples = {}

    def save(value, key):
        with lock:
            samples[key] = value

    def image(msg, key):
        if msg.width and msg.height and len(msg.data) >= msg.height * msg.step:
            save(f"{msg.width}×{msg.height} {msg.encoding}", key)

    def localization(msg):
        try:
            state = json.loads(msg.data)
            save(state.get("fusion_ready") is True, "ready")
        except (ValueError, AttributeError):
            return

    def cloud(msg):
        save((msg.header.stamp, msg.width * msg.height), "cloud")

    images = {key: rospy.Subscriber(topic, Image, image, callback_args=key,
                                    queue_size=1, buff_size=2**21)
              for key, topic in (("rgb", "/oak/rgb/image_raw"), ("depth", "/oak/stereo/image_raw"))}
    subs = [rospy.Subscriber("/localization/status", String, localization, queue_size=1),
            rospy.Subscriber("/fusion/front_obstacles", PointCloud2, cloud, queue_size=1, buff_size=2**21),
            rospy.Subscriber("/fusion/planned_path", Path, save, callback_args="path", queue_size=2),
            rospy.Subscriber("/fusion/rviz_route", Marker, save, callback_args="marker", queue_size=2)]
    previous = None
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        with lock:
            state = samples.copy()
        # 两路图像只取首帧格式。持续订阅会增加板端全分辨率图像复制开销。
        for key in tuple(images):
            if key in state:
                images.pop(key).unregister()
        stamp, count = state.get("cloud", (rospy.Time(), 0))
        has_points = count > 0 and 0 <= (now - stamp).to_sec() <= 0.35
        live = bool(route_visible(state.get("path"), state.get("marker"), now))
        report = (state.get("rgb"), state.get("depth"), state.get("ready"), has_points, live)
        if report != previous:
            rgb, depth, ready, _, _ = report
            print(f"仿真 {now.to_sec():.2f}s | 彩色首帧 {rgb or '等待'} | 深度首帧 {depth or '等待'}"
                  f" | 定位 { {None: '等待', False: '未就绪', True: '就绪'}[ready]}"
                  f" | 前方障碍点 {'已收到' if has_points else '等待有效点'}"
                  f" | 当前规划绿线 {'已发布' if live else '等待有效路线'}", flush=True)
            previous = report
        time.sleep(0.10)
    for sub in subs:
        sub.unregister()


if __name__ == "__main__":
    main()
