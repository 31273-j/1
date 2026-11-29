"""板端手持台架的停稳判定，只使用有采集时间的校正双目图像和 IMU。"""

import math
import threading

import cv2
import numpy as np


class BenchRecoveryMotion:
    REQUIRED_SECONDS = 5.0
    # 当前台架的图像为 20 Hz、IMU 约 80 Hz；两路驱动的消息到达延迟可以不同。
    PAIR_GAP = 0.085
    IMU_GAP = 0.035
    MAX_AGE = 0.20
    VISION_INTERVAL = 0.18

    def __init__(self):
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        with self.lock:
            self.imu_stamp = None
            self.imu_since = None
            self.gravity = None
            self.left_stamp = self.right_stamp = None
            self._clear_visual()

    def _clear_visual(self):
        self.anchor_images = None
        self.anchor_points = None
        self.previous_points = None
        self.previous_good = None
        self.last_previews = None
        self.visual_since = self.checked_stamp = None

    def observe_imu(self, stamp, angular_velocity, linear_acceleration):
        with self.lock:
            if not math.isfinite(stamp):
                self.imu_stamp = self.imu_since = None
                return
            if self.imu_stamp is not None and not 0 < stamp - self.imu_stamp <= self.IMU_GAP:
                self.imu_since = None
            self.imu_stamp = stamp
            gyro = np.asarray(angular_velocity, dtype=float)
            acc = np.asarray(linear_acceleration, dtype=float)
            if (gyro.shape != (3,) or acc.shape != (3,) or not np.isfinite(gyro).all() or not np.isfinite(acc).all()
                    or np.linalg.norm(gyro) > 0.05 or abs(np.linalg.norm(acc) - 9.81) > 0.35):
                self.imu_since = None
                return
            # 静止加速度向量应与本段起点一致，单看模长无法检测缓慢倾斜。
            if self.imu_since is None or np.linalg.norm(acc - self.gravity) > 0.22:
                self.gravity = acc.copy()
                self.imu_since = stamp

    @staticmethod
    def _track(first, second, points, levels):
        moved, status, errors = cv2.calcOpticalFlowPyrLK(
            first, second, points, None, winSize=(19, 19), maxLevel=levels)
        if moved is None:
            return points, np.zeros(len(points), dtype=bool)
        good = status.ravel().astype(bool) & (errors.ravel() < 16) & np.isfinite(moved).all(axis=(1, 2))
        return moved, good

    @staticmethod
    def _distributed(points, shape):
        if len(points) < 16:
            return False
        height, width = shape
        cells = (points.reshape(-1, 2) * [3 / width, 3 / height]).astype(int)
        return len(np.unique(cells[:, 0] + 3 * cells[:, 1])) >= 4

    def _set_visual_anchor(self, left, right, stamp):
        corners = cv2.goodFeaturesToTrack(left, maxCorners=180, qualityLevel=0.025, minDistance=9, blockSize=5)
        if corners is None or len(corners) < 16:
            return
        # 用左右一致、分布跨多个区域且有可测视差的物点。远处几乎零视差无法约束平移。
        xy = np.rint(corners[:, 0]).astype(int)
        strength = cv2.cornerMinEigenVal(left, blockSize=5)
        corners = corners[strength[xy[:, 1], xy[:, 0]] >= 0.0007]
        if len(corners) < 16:
            return
        matched, good = self._track(left, right, corners, 3)
        back, reverse_good = self._track(right, left, matched, 3)
        disparity = corners[:, 0, 0] - matched[:, 0, 0]
        good &= (reverse_good & (np.linalg.norm((back - corners)[:, 0], axis=1) < 0.8)
                 & (np.abs(corners[:, 0, 1] - matched[:, 0, 1]) < 1.4) & (disparity >= 3.0))
        if not self._distributed(corners[good], left.shape):
            return
        self.anchor_images = (left.copy(), right.copy())
        self.anchor_points = (corners[good], matched[good])
        self.previous_points = self.anchor_points
        self.previous_good = np.ones(np.count_nonzero(good), dtype=bool)
        self.visual_since = stamp

    def _matches_anchor(self, left, right):
        current = []
        good = np.ones(len(self.anchor_points[0]), dtype=bool)
        for first, second, points in zip(self.anchor_images, (left, right), self.anchor_points):
            moved, tracked = self._track(first, second, points, 1)
            current.append(moved)
            good &= tracked
        common = good & self.previous_good
        if np.count_nonzero(common) < 0.6 * len(good) or not self._distributed(self.anchor_points[0][common], left.shape):
            return False
        # 同时约束前后两次检查与五秒开始时的图像；每帧极小的位移也不能无限累加。
        for now, start, previous in zip(current, self.anchor_points, self.previous_points):
            for reference in (start, previous):
                displacement = np.linalg.norm((now[common] - reference[common])[:, 0], axis=1)
                if np.percentile(displacement, 75) > 1.4:
                    return False
        self.previous_points, self.previous_good = current, good
        return True

    def observe_stereo(self, left_stamp, right_stamp, left, right, now):
        with self.lock:
            if (not all(math.isfinite(s) for s in (left_stamp, right_stamp, now))
                    or abs(left_stamp - right_stamp) > 0.005 or not 0 <= now - max(left_stamp, right_stamp) <= self.MAX_AGE
                    or left.ndim != 2 or left.shape != right.shape or left.dtype != np.uint8 or right.dtype != np.uint8
                    or min(left.shape) < 20):
                self._clear_visual()
                return
            if self.left_stamp is not None and not (0 < left_stamp - self.left_stamp <= self.PAIR_GAP
                                                    and 0 < right_stamp - self.right_stamp <= self.PAIR_GAP):
                self._clear_visual()
            self.left_stamp, self.right_stamp = left_stamp, right_stamp
            # 大幅运动时 IMU 已否定静止，跳过无助于倒计时的图像跟踪，给板端估计器留出算力。
            if self.imu_since is None or abs(left_stamp - self.imu_stamp) > self.MAX_AGE:
                self._clear_visual()
                return
            if self.anchor_images is not None and left.shape != self.anchor_images[0].shape:
                self._clear_visual()
            # 每一对都检查低分辨率图像，单帧遮挡或两次光流检查之间的大变化也要打断计时。
            previews = tuple(np.ascontiguousarray(image[::8, ::8]) for image in (left, right))
            if any(cv2.meanStdDev(image)[1][0, 0] < 7 for image in previews):
                self._clear_visual()
                return
            if self.last_previews is not None:
                for current, previous in zip(previews, self.last_previews):
                    if current.shape != previous.shape or np.mean(cv2.absdiff(current, previous) > 22) > 0.18:
                        self._clear_visual()
                        break
            self.last_previews = previews
            if self.checked_stamp is not None and left_stamp - self.checked_stamp < self.VISION_INTERVAL:
                return
            if self.anchor_images is not None and not self._matches_anchor(left, right):
                self._clear_visual()
            if self.anchor_images is None:
                self._set_visual_anchor(left, right, left_stamp)
            self.checked_stamp = left_stamp

    def progress(self, now):
        """返回图像与 IMU 已共同覆盖的静止时长，断流时墙上时钟不能替传感器倒计时。"""
        with self.lock:
            if not math.isfinite(now):
                self.imu_since = None
                self._clear_visual()
                return 0.0
            if self.imu_stamp is None or not 0 <= now - self.imu_stamp <= self.MAX_AGE:
                self.imu_since = None
            if self.left_stamp is None or not 0 <= now - self.left_stamp <= self.MAX_AGE:
                self._clear_visual()
            if self.visual_since is None or self.imu_since is None:
                return 0.0
            since = max(self.visual_since, self.imu_since)
            through = min(self.checked_stamp, self.imu_stamp)
            return min(self.REQUIRED_SECONDS, max(0.0, through - since))
