"""在手持台架上用采集时刻一致的双目图像复核原始位姿突跳。"""

import threading
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import yaml


class BenchDriftCheck:
    def __init__(self, chain_path):
        with Path(chain_path).open() as stream:
            # OpenCV 在 Kalibr 文件首行使用自己的 YAML 版本标记。
            chain = yaml.safe_load(stream.read().replace("%YAML:1.0", "", 1))
        left, right = chain["cam0"], chain["cam1"]
        self.size = tuple(left["resolution"])
        self.imu_from_left = np.asarray(left["T_imu_cam"])
        self.left_from_imu = np.linalg.inv(self.imu_from_left)
        self.baseline = np.linalg.norm(self.imu_from_left[:3, 3] - np.asarray(right["T_imu_cam"])[:3, 3])
        fx, fy, cx, cy = left["intrinsics"]
        self.K = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
        self.lock = threading.Lock()
        self.frames = {}
        self.poses = deque(maxlen=24)
        self.candidates = deque(maxlen=24)
        self.verify_after = None

    def reset(self):
        with self.lock:
            self.frames.clear()
            self.poses.clear()
            self.candidates.clear()
            self.verify_after = None

    def request_check(self, stamp_ns):
        with self.lock:
            self.verify_after = stamp_ns

    def stereo(self, stamp_ns, left, right):
        if left.shape[::-1] != self.size or left.shape != right.shape:
            return
        with self.lock:
            self.frames[stamp_ns] = (left, right)
            if len(self.frames) > 36:
                del self.frames[min(self.frames)]

    def pose(self, stamp_ns, transform):
        with self.lock:
            if self.poses and stamp_ns <= self.poses[-1][0]:
                return
            # 快跳比较相邻相机更新，慢漂另与约半秒前的同一 IMU 原点比较。
            # 这里只决定是否值得做图像复核，绝不单凭速度、转角或距离清线。
            anchors = list(self.poses)[-1:]
            for anchor in reversed(self.poses):
                if stamp_ns - anchor[0] >= 500_000_000:
                    anchors.append(anchor)
                    break
            for index, (previous, pose) in enumerate(anchors):
                dt = (stamp_ns - previous) * 1e-9
                delta = np.linalg.norm(transform[:3, 3] - pose[:3, 3])
                threshold = 0.15 + 3. * dt if index == 0 else 0.55
                requested = self.verify_after is not None and self.verify_after <= stamp_ns
                if dt <= 0.8 and (delta > threshold or (requested and index == 1)):
                    self.candidates.append((previous, stamp_ns, pose, transform))
            if self.verify_after is not None and stamp_ns >= self.verify_after:
                self.verify_after = None
            self.poses.append((stamp_ns, transform))

    def check(self, now_ns):
        with self.lock:
            for item in reversed(self.candidates):
                a, b, p0, p1 = item
                if now_ns - b > 900_000_000:
                    self.candidates.clear()
                    return None
                # ROS1 C++ 将时间转为 double 再写回消息，会有亚微秒舍入误差。
                ka = min(self.frames, key=lambda t: abs(t-a), default=None)
                kb = min(self.frames, key=lambda t: abs(t-b), default=None)
                if ka is not None and abs(ka-a) <= 2000 and abs(kb-b) <= 2000:
                    left, right = self.frames[ka]
                    current = self.frames[kb][0]
                    self.candidates.clear()
                    break
            else:
                return None
        try:
            relative = self.image_motion(left, right, current)
        except cv2.error:
            # 退化几何不能作为漂移证据，继续等待后续图像。
            return None
        if relative is None:
            return None
        # PnP 给出前一左目到当前左目的坐标变换。统一为起始 IMU 轴和 IMU 原点，
        # 包括镜头转动时的杆臂位移，然后比较三维位移向量。
        measured = (self.imu_from_left @ np.linalg.inv(relative) @ self.left_from_imu)[:3, 3]
        estimated = p0[:3, :3].T @ (p1[:3, 3] - p0[:3, 3])
        error = np.linalg.norm(estimated - measured)
        dt = (b - a) * 1e-9
        # 更长间隔和大幅真实运动保留较大的几何误差余量。
        limit = max(0.20 if dt < 0.25 else 0.40, 0.25 * np.linalg.norm(measured))
        return b, float(error), float(limit), float(np.linalg.norm(measured)), float(np.linalg.norm(estimated))

    def image_motion(self, left, right, current):
        points = cv2.goodFeaturesToTrack(left, 420, 0.012, 8)
        if points is None or len(points) < 32:
            return None
        def track(target):
            points2, ok, _ = cv2.calcOpticalFlowPyrLK(left, target, points, None)
            back, back_ok, _ = cv2.calcOpticalFlowPyrLK(target, left, points2, None)
            keep = ok.ravel().astype(bool) & back_ok.ravel().astype(bool)
            keep &= np.linalg.norm((points - back).reshape(-1, 2), axis=1) < 0.8
            return points2.reshape(-1, 2), keep
        stereo, good_stereo = track(right)
        image, good_image = track(current)
        uv = points.reshape(-1, 2)
        disparity = uv[:, 0] - stereo[:, 0]
        valid = good_stereo & good_image & (disparity > 2.5) & (np.abs(uv[:, 1] - stereo[:, 1]) < 1.3)
        if np.count_nonzero(valid) < 32:
            return None
        z = self.K[0, 0] * self.baseline / disparity[valid]
        xyz = np.column_stack(((uv[valid, 0] - self.K[0, 2]) * z / self.K[0, 0],
                               (uv[valid, 1] - self.K[1, 2]) * z / self.K[1, 1], z))
        image = image[valid]
        ok, r, t, inliers = cv2.solvePnPRansac(xyz, image, self.K, None, iterationsCount=80,
                                               reprojectionError=1.5, flags=cv2.SOLVEPNP_EPNP)
        if not ok or inliers is None or len(inliers) < max(28, 0.65 * len(image)):
            return None
        idx = inliers.ravel()
        cells = (image[idx] * 4 / np.asarray(self.size)).astype(int)
        if len(np.unique(cells, axis=0)) < 6:
            return None
        r, t = cv2.solvePnPRefineLM(xyz[idx], image[idx], self.K, None, r, t)
        relative = np.eye(4)
        relative[:3, :3] = cv2.Rodrigues(r)[0]
        relative[:3, 3] = t.ravel()
        return relative if np.isfinite(relative).all() else None
