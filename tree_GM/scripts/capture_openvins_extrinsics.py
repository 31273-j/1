#!/usr/bin/env python3
"""Capture the installed driver's ROS-frame geometry before generating VIO config."""
import json
from pathlib import Path

import rospy
import tf

root = Path(__file__).resolve().parents[1]
rospy.init_node('capture_openvins_extrinsics', anonymous=True)
listener = tf.TransformListener()
rospy.sleep(1)
frames = {}
for side in ('left', 'right'):
    camera = 'oak_' + side + '_camera_optical_frame'
    listener.waitForTransform('oak_imu_frame', camera, rospy.Time(0), rospy.Duration(5))
    position, quaternion = listener.lookupTransform('oak_imu_frame', camera, rospy.Time(0))
    transform = tf.transformations.quaternion_matrix(quaternion)
    transform[:3, 3] = position
    frames[side] = transform.tolist()
output = root / 'output/openvins/ros-imu-camera-frames.json'
output.parent.mkdir(exist_ok=True, parents=True)
output.write_text(json.dumps(frames, indent=2))
print('Saved ROS IMU/camera frame transforms:', output)
