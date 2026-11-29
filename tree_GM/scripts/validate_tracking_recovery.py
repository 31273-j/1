#!/usr/bin/env python3
"""Replay saved stereo images and inject feature loss, away from live topics."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

root = Path(__file__).resolve().parents[1]
out = root / 'output/diagnosis'
config = (root / 'config/oak_stereo.yaml').read_text()
config = config.replace('/oak/left/image_rect', '/recovery_test/left')
config = config.replace('/oak/right/image_rect', '/recovery_test/right')
config = config.replace('"cam0.yaml"', '"../../config/cam0.yaml"')
config = config.replace('"cam1.yaml"', '"../../config/cam1.yaml"')
(out / 'replay').mkdir(exist_ok=True)
config = config.replace(str(root / 'output') + '/', str(out / 'replay') + '/')
(out / 'replay.yaml').write_text(config)
frames = np.load(out / 'stereo_pairs.npz')
rospy.init_node('recovery_fault_injection', anonymous=True)
publishers = [rospy.Publisher('/recovery_test/' + s, Image, queue_size=1)
              for s in ('left', 'right')]


def run(name, baseline=False):
    records = []
    sub = rospy.Subscriber('/' + name + '/odometry', Odometry,
                           lambda m: records.append((time.monotonic(),
                               [m.pose.pose.position.x, m.pose.pose.position.y,
                                m.pose.pose.position.z])), queue_size=100)
    env = os.environ.copy()
    if baseline:
        env['LD_LIBRARY_PATH'] = str(out / 'baseline') + ':' + env.get('LD_LIBRARY_PATH', '')
        command = [str(out / 'vins_node-before'), str(out / 'replay.yaml'), '__name:=' + name,
                   '/tf:=/recovery_test/tf']
    else:
        launch = out / 'replay.launch'
        launch.write_text('<launch><node pkg="vins" type="vins_node" name="' + name +
                          '" args="' + str(out / 'replay.yaml') +
                          '" respawn="true" respawn_delay="1" output="screen">'
                          '<remap from="/tf" to="/recovery_test/tf"/></node></launch>')
        command = ['roslaunch', str(launch)]
    logpath = out / (name + '.log')
    with logpath.open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   env=env, start_new_session=True)
        try:
            deadline = time.monotonic() + 12
            while not all(p.get_num_connections() for p in publishers):
                if time.monotonic() > deadline:
                    raise RuntimeError('Test estimator did not subscribe')
                rospy.sleep(0.1)
            phases = {}
            index = 0
            for phase, seconds in [('warmup', 5), ('feature_loss', 2), ('recovery', 7)]:
                start = time.monotonic()
                while time.monotonic() - start < seconds:
                    stamp = rospy.Time.now()
                    for side, publisher in zip(('left', 'right'), publishers):
                        image = frames[side][index % len(frames[side])]
                        if phase == 'feature_loss':
                            image = np.zeros_like(image)
                        msg = Image()
                        msg.header.stamp = stamp
                        msg.height, msg.width = image.shape
                        msg.encoding = 'mono8'
                        msg.step = msg.width
                        msg.data = image.tobytes()
                        publisher.publish(msg)
                    index += 1
                    rospy.sleep(0.05)
                phases[phase] = (start, time.monotonic())
        finally:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            sub.unregister()
    text = logpath.read_text(errors='replace')
    result = {'tracking_loss_restarts': text.count('Stereo tracking lost:'),
              'insufficient_feature_messages': text.count('feature tracking not enough')}
    for phase, (start, end) in phases.items():
        values = [p for t, p in records if start + 0.5 <= t < end]
        result[phase + '_odometry_messages'] = len(values)
    points = np.array([p for _, p in records])
    result['largest_position_step_m'] = float(np.linalg.norm(np.diff(points, axis=0), axis=1).max()) if len(points) > 1 else None
    print(name, json.dumps(result), flush=True)
    return result


results = {'baseline': run('baseline_validation', True),
           'repaired': run('repaired_validation')}
(out / 'recovery_validation.json').write_text(json.dumps(results, indent=2))
fixed = results['repaired']
assert fixed['warmup_odometry_messages'] > 10, results
assert fixed['tracking_loss_restarts'] >= 1, results
assert fixed['feature_loss_odometry_messages'] == 0, results
assert fixed['recovery_odometry_messages'] > 10, results
assert fixed['largest_position_step_m'] < 0.1, results
print('PASS: feature loss stops odometry and a fresh estimator recovers.')
