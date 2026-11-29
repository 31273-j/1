#!/usr/bin/env python3
import json
import rospy
from sensor_msgs.msg import Image, Imu
rospy.init_node('oak_health_check', anonymous=True)
results = {}
for topic, cls in [('/oak/rgb/image_raw', Image), ('/oak/stereo/image_raw', Image), ('/oak/imu/data', Imu)]:
    try:
        msg = rospy.wait_for_message(topic, cls, timeout=15)
        results[topic] = dict(ok=True, stamp=msg.header.stamp.to_sec())
        if cls is Image:
            results[topic].update(width=msg.width, height=msg.height, encoding=msg.encoding)
    except rospy.ROSException as exc:
        results[topic] = dict(ok=False, reason=str(exc))
print(json.dumps(results, indent=2))
raise SystemExit(0 if all(r['ok'] for r in results.values()) else 1)
