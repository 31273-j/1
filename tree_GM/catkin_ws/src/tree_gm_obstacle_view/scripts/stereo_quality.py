#!/usr/bin/env python3
"""Observe the geometry of the synchronized rectified images used for localization."""

import json
import threading

import cv2
import message_filters
import numpy as np
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


# Observation bands for this bench camera. They are not sensor range limits.
REFERENCE_MIN_M = 0.4
REFERENCE_MAX_M = 4.0


def mono_image(message):
    if message.encoding not in ("mono8", "8UC1"):
        raise ValueError("需要矫正后的灰度图")
    if message.step < message.width or len(message.data) < message.step * message.height:
        raise ValueError("双目图像尺寸异常")
    return np.ndarray((message.height, message.width), np.uint8,
                      buffer=message.data, strides=(message.step, 1))


class StereoQuality:
    def __init__(self):
        self.detector = cv2.ORB_create(800)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.last_stamp = None
        self.previous_descriptors = None
        self.previous_lifetime = {}
        self.quality = "warming"
        self.last_observation = None
        self.streak = 0

    def matches(self, source, target):
        if source is None or target is None or len(target) < 2:
            return []
        matches = []
        for neighbors in self.matcher.knnMatch(source, target, k=2):
            if len(neighbors) == 2 and neighbors[0].distance < 0.7 * neighbors[1].distance:
                matches.append(neighbors[0])
        # A scene feature gets at most one vote, even with repeated textures.
        unique = {}
        for match in sorted(matches, key=lambda item: item.distance):
            unique.setdefault(match.trainIdx, match)
        return unique.values()

    def measure(self, left, right, stamp, disparity_scale):
        width, height = left.shape[1], left.shape[0]
        left_points, left_desc = self.detector.detectAndCompute(left, None)
        right_points, right_desc = self.detector.detectAndCompute(right, None)
        consecutive = self.last_stamp is not None and 0 < stamp - self.last_stamp <= 0.5
        lifetime = {}
        if consecutive:
            lifetime = {m.trainIdx: self.previous_lifetime.get(m.queryIdx, 0) + 1
                        for m in self.matches(self.previous_descriptors, left_desc)}
        else:
            self.quality = "warming"
            self.last_observation = None
            self.streak = 0
        self.last_stamp = stamp
        self.previous_descriptors = left_desc
        self.previous_lifetime = lifetime

        distances, near_cells = [], set()
        near, stable_near, too_close = 0, 0, 0
        for match in self.matches(left_desc, right_desc):
            x, y = left_points[match.queryIdx].pt
            rx, ry = right_points[match.trainIdx].pt
            disparity = x - rx
            if disparity <= 1.5 or abs(y - ry) > 1.5:
                continue
            distance = disparity_scale / disparity
            distances.append(distance)
            if distance < REFERENCE_MIN_M:
                too_close += 1
            elif distance <= REFERENCE_MAX_M:
                near += 1
                near_cells.add((int(4 * x / width), int(4 * y / height)))
                if lifetime.get(match.queryIdx, 0) >= 2:
                    stable_near += 1

        weak = (near < 55 or near < 0.2 * len(distances) or len(near_cells) < 5 or stable_near < 20)
        too_far = len(distances) - near - too_close
        if weak and too_close >= 15 and too_close >= 0.6 * len(distances):
            observation = "too_close"
        elif weak and too_far >= 15 and too_far >= 0.6 * len(distances):
            observation = "too_far"
        elif weak:
            observation = "weak"
        else:
            observation = "good"
        self.streak = min(3, self.streak + 1) if observation == self.last_observation else 1
        self.last_observation = observation
        if self.streak == 3:
            self.quality = observation
        return {"stamp": stamp, "state": self.quality, "stereo_matches": len(distances),
                "near_matches": near, "stable_near_matches": stable_near, "near_cells": len(near_cells),
                "reference_range_m": [REFERENCE_MIN_M, REFERENCE_MAX_M], "too_close_matches": too_close,
                "median_range_m": float(np.median(distances)) if distances else None}


class QualityNode:
    def __init__(self):
        cv2.setNumThreads(1)
        self.analyzer = StereoQuality()
        self.publisher = rospy.Publisher("/localization/visual_quality", String, queue_size=1)
        self.lock = threading.Lock()
        self.calibration = {}
        self.pending = None
        self.last_stamp = None
        self.info = [
            rospy.Subscriber(f"/oak/{side}/camera_info", CameraInfo, self.on_info, callback_args=side, queue_size=1)
            for side in ("left", "right")
        ]
        self.images = [message_filters.Subscriber(f"/oak/{side}/image_rect", Image,
                                                  queue_size=3, buff_size=2 * 1024 * 1024)
                       for side in ("left", "right")]
        self.sync = message_filters.ApproximateTimeSynchronizer(self.images, queue_size=6, slop=0.005)
        self.sync.registerCallback(self.enqueue)
        self.timer = rospy.Timer(rospy.Duration(0.2), self.process)

    def on_info(self, message, side):
        with self.lock:
            self.calibration[side] = message

    def enqueue(self, left, right):
        with self.lock:
            self.pending = (left, right)

    def process(self, _event):
        with self.lock:
            pending, self.pending = self.pending, None
            info = self.calibration.copy()
        if pending is None:
            return
        left, right = pending
        stamp = left.header.stamp.to_sec()
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        if not 0 <= (rospy.Time.now() - left.header.stamp).to_sec() <= 0.75:
            return
        try:
            for side, image in (("left", left), ("right", right)):
                calibration = info.get(side)
                if (calibration is None or calibration.header.frame_id != image.header.frame_id
                        or (calibration.width, calibration.height) != (image.width, image.height)):
                    raise ValueError("等待匹配的双目标定")
            scale = abs(info["left"].P[3] - info["right"].P[3])
            if scale <= 0 or not np.isfinite(scale):
                raise ValueError("双目投影的基线无效")
            report = self.analyzer.measure(mono_image(left), mono_image(right), stamp, scale)
        except (ValueError, cv2.error) as error:
            report = {"stamp": stamp, "state": "unavailable", "message": str(error)}
        self.publisher.publish(String(data=json.dumps(report, ensure_ascii=False, allow_nan=False)))


if __name__ == "__main__":
    rospy.init_node("stereo_quality")
    node = QualityNode()
    rospy.spin()
