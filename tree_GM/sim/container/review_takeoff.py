"""用同一段起飞的 Gazebo 真值比较两次回放，同时核对现场录到的深度显示链。"""
import csv
import json
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

import numpy as np
import rosbag

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "catkin_ws/src/tree_gm_obstacle_view/scripts"))
from depth_view import decode_depth


def truth_interval(bag, mission):
    model = ET.parse(ROOT / "sim/models/tree_gm_quad/model.sdf")
    mount = model.findtext(".//link[@name='base']/sensor[@name='oak_imu']/pose")
    dx, dy, dz = map(float, mount.split()[:3])
    samples = []
    for _, msg, _ in bag.read_messages(topics=["/sim/body_truth"]):
        q = msg.pose.orientation
        # 模型真值是机体中心；按本帧姿态把安装杆臂投到世界 Z，得到与 poseimu 一致的物理点。
        offset = 2*(q.x*q.z-q.w*q.y)*dx + 2*(q.y*q.z+q.w*q.x)*dy + (1-2*(q.x*q.x+q.y*q.y))*dz
        samples.append((msg.header.stamp.to_sec(), msg.pose.position.z + offset))
    if len(samples) < 2:
        raise ValueError("包中缺少带仿真时间的 /sim/body_truth")
    times, heights = np.asarray(samples).T.copy()
    if np.any(np.diff(times) <= 0):
        raise ValueError("真值时间重复或回退，无法对齐")
    takeoff = re.search(r"仿真 ([\d.]+)s · takeoff ·", mission)
    land = re.search(r"仿真 ([\d.]+)s · land ·", mission)
    if not takeoff or not land:
        raise ValueError("任务日志没有完整的起飞和降落请求")
    start, end = float(takeoff[1]), float(land[1])
    ground = heights[(times >= start-2) & (times < start)]
    if not len(ground) or times[-1] < end or end <= start:
        raise ValueError("真值未覆盖起飞前地面和空中时段")
    heights -= np.median(ground)
    airborne = times[(times >= start) & (times < end) & (heights >= 0.15)]
    if not len(airborne):
        raise ValueError("真值未记录到相对地面上升 15 厘米")
    return times, heights, start, float(airborne[0]), end


def rounded(value):
    return round(float(value), 4) if value is not None else None


def localization(bag, truth):
    times, heights, start, lift, end = truth
    poses, ready = [], []
    for topic, msg, received in bag.read_messages(topics=["/ov_msckf/poseimu", "/localization/status"]):
        if topic == "/ov_msckf/poseimu":
            poses.append((msg.header.stamp.to_sec(), msg.pose.pose.position.z))
        elif lift <= received.to_sec() < end:
            state = json.loads(msg.data)
            ready.append((received.to_sec(), bool(state.get("valid") and state.get("fusion_ready"))))
    p = sorted((t, z) for t, z in poses if start-2 <= t < end)
    airborne = [(t, z) for t, z in p if t >= lift]
    result = dict(air_pose_count=len(airborne), air_status_count=len(ready),
                  first_air_ready_s=next((rounded(t) for t, ok in ready if ok), None),
                  first_air_pose_s=rounded(airborne[0][0]) if airborne else None)
    # 不把首个空中位姿当作地面零点。比较同一段位移时，报告起始高度和时间覆盖。
    aligned = []
    for t, z in p:
        j = np.searchsorted(times, t)
        if 0 < j < len(times) and times[j]-times[j-1] <= 0.3:
            aligned.append((t, z, np.interp(t, times[j-1:j+1], heights[j-1:j+1])))
    if aligned and airborne:
        t0, z0, h0 = aligned[0]
        air = np.asarray([a for a in aligned if a[0] >= lift]).reshape(-1, 3)
        if len(air):
            error = (air[:, 1]-z0) - (air[:, 2]-h0)
            result.update(alignment_start_s=rounded(t0), truth_height_at_alignment_m=rounded(h0),
                          last_aligned_air_pose_s=rounded(air[-1, 0]), aligned_air_pose_count=len(air),
                          relative_rise_rmse_m=rounded(np.sqrt(np.mean(error**2))),
                          relative_rise_max_abs_error_m=rounded(max(abs(error))))
    return result


def depth_windows(bag, start, end):
    rows = []
    for t in np.arange(start, end, 1.0):
        rows.append(dict(from_s=rounded(t), until_s=rounded(min(t+1, end)), raw=0, preview=0,
                         raw_in_range=[], preview_colored=[], states=Counter()))
    topics = ["/oak/stereo/image_raw", "/obstacles/depth_color", "/obstacles/status"]
    for topic, msg, received in bag.read_messages(topics=topics):
        # 用输出到达时间划窗。失帧时看门狗会再次发布带旧帧头的灰图，也必须计入。
        t = received.to_sec()
        if not start <= t < end:
            continue
        row = rows[int(t-start)]
        if topic == topics[0]:
            d = decode_depth(msg)
            row["raw"] += 1
            row["raw_in_range"].append(float(np.mean((d >= 0.22) & (d <= 6.0))))
        elif topic == topics[1]:
            if msg.encoding != "bgr8" or msg.height <= 76:
                raise ValueError("预览格式与当前 depth_view 不符")
            # 排除底部 76 行文字和色条；全灰占位图的实际画面彩色占比为零。
            rgb = np.ndarray((msg.height-76, msg.width, 3), np.uint8, buffer=msg.data,
                             strides=(msg.step, 3, 1))
            colored = (rgb[:, :, 0] != rgb[:, :, 1]) | (rgb[:, :, 1] != rgb[:, :, 2])
            row["preview"] += 1
            row["preview_colored"].append(float(colored.mean()))
        else:
            row["states"][json.loads(msg.data).get("state", "unknown")] += 1
    for row in rows:
        for key in ("raw_in_range", "preview_colored"):
            values = row.pop(key)
            row[key+"_min_fraction"] = rounded(min(values)) if values else None
    return rows


def update_decisions(directory, start, end):
    stamps = set()
    accepted = override = 0
    files = sorted(directory.glob("update-trace-*.csv"))
    for path in files:
        with path.open() as stream:
            for row in csv.DictReader(stream):
                t = float(row["camera_stamp_s"])
                if start <= t < end:
                    stamps.add(round(t, 9))
                    if row["stage"].startswith("zupt_accepted"):
                        accepted += 1
                        if row["disparity_passed"] == "1" and float(row["chi2"]) > float(row["chi2_limit"]):
                            override += 1
    return dict(trace_files=len(files), traced_air_camera_stamps=len(stamps),
                air_zupt_accepted=accepted if files else None,
                air_zupt_accepted_above_imu_limit=override if files else None), stamps


def main():
    capture, review = map(Path, sys.argv[1:])
    mission = (capture.parent/"mission.log").read_text()
    with rosbag.Bag(str(capture)) as b:
        truth = truth_interval(b, mission)
        times, heights, start, lift, end = truth
        report = dict(capture=str(capture), takeoff_command_s=start, lift_15cm_s=rounded(lift),
                      land_command_s=end, max_rise_m=rounded(max(heights[(times >= start) & (times < end)])),
                      live_localization=localization(b, truth), depth_per_second=depth_windows(b, start-2, end))
    report["replay"] = {}
    covered = []
    for setting in ("0.5", "0.0"):
        with rosbag.Bag(str(review/setting/"estimate.bag")) as b:
            report["replay"][setting] = localization(b, truth)
        decisions, stamps = update_decisions(review/setting, lift, end)
        report["replay"][setting].update(decisions)
        covered.append(stamps)
    report["air_camera_stamps_in_one_trace_only"] = len(covered[0] ^ covered[1]) if all(covered) else None
    path = review/"comparison.json"
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    print(f"真值上升 {report['max_rise_m']:.2f} 米。结果文件：{path}")
    for name, values in [("现场", report["live_localization"]), *report["replay"].items()]:
        ready = values["first_air_ready_s"]
        print(f"{name}：空中位姿 {values['air_pose_count']} 帧，首次空中就绪 "
              + (f"{ready:.2f} 秒" if ready is not None else "未观测到"))


if __name__ == "__main__":
    main()
