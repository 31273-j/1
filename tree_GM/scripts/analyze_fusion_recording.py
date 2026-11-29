#!/usr/bin/env python3
"""Summarize localization and measured planning-input times from a ROS bag."""

import argparse
import json
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path

import rosbag


TOPICS = [
    "/obstacles/status", "/fusion/input_timing", "/fusion/planner/timing",
    "/fusion/goal", "/fusion/planned_path", "/localization/status",
    "/localization/visual_quality", "/ov_msckf/localization_fault",
    "/ov_msckf/poseimu", "/ov_msckf/odomimu",
]


def milliseconds(start, end):
    if isinstance(start, int) and isinstance(end, int) and 0 < start <= end:
        return (end - start) / 1e6
    return None


def summarize(values):
    samples = sorted(v for v in values if v is not None)
    if not samples:
        return {"samples": 0}
    return {
        "samples": len(samples),
        "median_ms": round(statistics.median(samples), 1),
        "p95_ms": round(samples[math.ceil(0.95 * len(samples)) - 1], 1),
        "max_ms": round(samples[-1], 1),
    }


def analyze(file):
    frames = defaultdict(dict)
    counts = Counter()
    statuses, faults, goals, routes, invalidations = [], [], [], [], []
    last_position = None
    last_attitude = None
    last_visual = None
    peak_position_m = None
    raw_previous = {}
    raw_largest_steps = {}
    with rosbag.Bag(str(file)) as bag:
        begin_ns = int(round(bag.get_start_time() * 1e9))

        def elapsed(stamp_ns):
            return round((stamp_ns - begin_ns) / 1e9, 3)

        for topic, message, read_at in bag.read_messages(topics=TOPICS):
            counts[topic] += 1
            arrival = elapsed(read_at.to_nsec())
            if topic in ("/ov_msckf/poseimu", "/ov_msckf/odomimu"):
                position = message.pose.pose.position
                xyz = (position.x, position.y, position.z)
                stamp = message.header.stamp.to_nsec()
                last = raw_previous.get(topic)
                if last is None or stamp > last[0]:
                    raw_previous[topic] = stamp, xyz, message.header.frame_id
                    if last is not None and last[2] == message.header.frame_id:
                        step = math.sqrt(sum((a - b) ** 2 for a, b in zip(xyz, last[1])))
                        if step > raw_largest_steps.get(topic, {}).get("step_m", -1):
                            raw_largest_steps[topic] = {"at_s": elapsed(stamp), "step_m": step,
                                                        "interval_ms": milliseconds(last[0], stamp)}
            elif topic == "/localization/visual_quality":
                entry = json.loads(message.data)
                last_visual = {"at_s": arrival, **{
                    key: entry.get(key) for key in ("state", "near_matches", "stable_near_matches", "median_range_m")
                }}
            elif topic == "/ov_msckf/localization_fault":
                faults.append({"at_s": arrival, "message": message.data, "last_visual_sample": last_visual})
            elif topic == "/fusion/goal" and message.poses:
                goal = message.poses[0].pose.position
                goals.append({"at_s": arrival, "target_m": [goal.x, goal.y, goal.z]})
            elif topic == "/fusion/planned_path":
                if not message.poses:
                    routes.append({"at_s": arrival, "event": "cleared"})
            elif topic in ("/localization/status", "/obstacles/status", "/fusion/input_timing",
                           "/fusion/planner/timing"):
                entry = json.loads(message.data)
                if topic == "/localization/status":
                    state = {key: entry[key] for key in ("valid", "message", "fusion_ready", "fusion_block_reason")
                             if key in entry}
                    if not statuses or statuses[-1]["state"] != state:
                        statuses.append({"at_s": arrival, "state": state,
                                         "position_m": entry.get("position_start_m"),
                                         "last_visual_sample": last_visual})
                    if entry.get("valid") and entry.get("position_start_m") is not None:
                        last_position = entry["position_start_m"]
                        last_attitude = entry.get("attitude_offset_deg")
                        distance = math.sqrt(sum(value * value for value in last_position))
                        peak_position_m = max(peak_position_m or 0.0, distance)
                elif topic == "/obstacles/status" or topic == "/fusion/input_timing":
                    stamp = entry.get("depth_stamp_ns")
                    if stamp:
                        frames[stamp].update(entry)
                elif entry["event"] == "cloud":
                    # The C++ timestamps are receipt at the planner's subscriber and
                    # execution of its freshness callback, on the same Jetson clock.
                    frame = frames[entry["stamp_ns"]]
                    frame["planner_received_ns"] = entry["received_ns"]
                    frame["planner_callback_ns"] = entry["observed_ns"]
                elif entry["event"] in ("route", "hold"):
                    routes.append({"at_s": elapsed(entry["observed_ns"]), "event": entry["event"]})
                elif entry["event"] == "invalidated":
                    now = entry["observed_ns"]
                    invalidations.append((entry["cloud_stamp_ns"], {
                        "at_s": elapsed(now),
                        "depth_age_ms": milliseconds(entry["cloud_stamp_ns"], now),
                        "odom_age_ms": milliseconds(entry["odom_stamp_ns"], now),
                    }))

    stages = {
        "capture_to_depth_host": ("capture_ns", "depth_received_ns"),
        "depth_processing_and_queue": ("depth_received_ns", "cloud_published_ns"),
        "filtered_cloud_to_bridge": ("cloud_published_ns", "bridge_received_ns"),
        "bridge_waiting_for_tick": ("bridge_received_ns", "bridge_started_ns"),
        "bridge_alignment_and_packing": ("bridge_started_ns", "bridge_published_ns"),
        "bridge_to_planner_receipt": ("bridge_published_ns", "planner_received_ns"),
        "planner_callback_queue": ("planner_received_ns", "planner_callback_ns"),
        "capture_to_planner_callback": ("capture_ns", "planner_callback_ns"),
    }
    for stamp, frame in frames.items():
        frame["capture_ns"] = stamp
    for stamp, event in invalidations:
        frame = frames.get(stamp, {})
        event["last_depth_frame_stages_ms"] = {
            name: duration for name, (start, end) in stages.items()
            if (duration := milliseconds(frame.get(start), frame.get(end))) is not None
        }
    return {
        "bag": str(file),
        "message_counts": dict(counts),
        "latency": {
            name: summarize(milliseconds(frame.get(start), frame.get(end)) for frame in frames.values())
            for name, (start, end) in stages.items()
        },
        "localization": {
            "last_valid_position_m": last_position,
            "last_valid_attitude_offset_deg": last_attitude,
            "max_distance_from_observation_origin_m": peak_position_m,
            "largest_raw_pose_steps": raw_largest_steps,
            "status_changes": statuses,
            "estimator_faults": faults,
        },
        "goals": goals,
        "route_events": routes,
        "route_invalidations": [event for _, event in invalidations],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="a fusion or OpenVINS recording")
    args = parser.parse_args()
    print(json.dumps(analyze(args.bag), ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
