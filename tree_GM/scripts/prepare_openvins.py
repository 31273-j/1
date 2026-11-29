#!/usr/bin/env python3
"""Generate an experimental OpenVINS profile from saved OAK factory geometry.

T_destination_source maps source-frame points into destination-frame points.
DepthAI EEPROM translations are centimetres; OpenVINS uses metres.
Factory IMU geometry is an initial guess, not a measured Kalibr calibration.
"""
import json
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'config/openvins'
OUT.mkdir(exist_ok=True)
cal = json.loads((ROOT / 'config/oak_calibration.json').read_text())


def transform(e):
    t = np.eye(4)
    t[:3, :3] = e['rotationMatrix']
    t[:3, 3] = [e['translation'][k] / 100 for k in ('x', 'y', 'z')]
    return t


graph = {}
for socket, c in cal['cameraData']:
    e = c['extrinsics']
    dst = e['toCameraSocket']
    if dst >= 0:
        t = transform(e)
        graph.setdefault(socket, []).append((dst, t))
        graph.setdefault(dst, []).append((socket, np.linalg.inv(t)))


def between(src, dst):
    queue = [(src, np.eye(4))]
    seen = set()
    while queue:
        node, current = queue.pop(0)
        if node == dst:
            return current
        if node in seen:
            continue
        seen.add(node)
        queue += [(n, t @ current) for n, t in graph.get(node, []) if n not in seen]
    raise ValueError('Missing factory camera transform')


imu_ref = cal['imuExtrinsics']['toCameraSocket']
t_ref_imu = transform(cal['imuExtrinsics'])
info = json.loads((ROOT / 'config/rect_camera_info.json').read_text())['right']
k = info['K']
cameras = {}
for i, (socket, rect_key) in enumerate([(1, 'rectifiedRotationLeft'), (2, 'rectifiedRotationRight')]):
    t_rect_raw = np.eye(4)
    t_rect_raw[:3, :3] = cal['stereoRectificationData'][rect_key]
    t_rect_imu = t_rect_raw @ between(imu_ref, socket) @ t_ref_imu
    t_imu_rect = np.linalg.inv(t_rect_imu)
    assert np.allclose(t_imu_rect[:3, :3].T @ t_imu_rect[:3, :3], np.eye(3), atol=1e-5)
    cameras['cam' + str(i)] = dict(
        T_imu_cam=t_imu_rect.tolist(), cam_overlaps=[1 - i], camera_model='pinhole',
        distortion_model='radtan', distortion_coeffs=[0.0] * 4,
        intrinsics=[k[0], k[4], k[2], k[5]], resolution=[info['width'], info['height']],
        rostopic='/oak/' + ('left' if i == 0 else 'right') + '/image_rect')

relative = np.linalg.inv(np.array(cameras['cam0']['T_imu_cam'])) @ np.array(cameras['cam1']['T_imu_cam'])
assert 0.07 < np.linalg.norm(relative[:3, 3]) < 0.08
assert relative[0, 3] > 0

# Rectified images are a virtual parallel pair in the right-camera projection.
# Use the right rectified camera as the IMU anchor and the measured baseline.
# Keep the separately composed EEPROM result in the audit file for comparison.
factory_relative = relative.copy()
baseline = np.linalg.norm(relative[:3, 3])
ros_frames_file = ROOT / 'output/openvins/ros-imu-camera-frames.json'
extrinsic_source = 'SDK factory IMU frame (not necessarily the ROS IMU report frame)'
if ros_frames_file.exists():
    ros_frames = json.loads(ros_frames_file.read_text())
    t_rosimu_right = np.array(ros_frames['right'])
    t_rect_raw = np.eye(4)
    t_rect_raw[:3, :3] = cal['stereoRectificationData']['rectifiedRotationRight']
    cameras['cam1']['T_imu_cam'] = (t_rosimu_right @ np.linalg.inv(t_rect_raw)).tolist()
    extrinsic_source = 'Published ROS oak_imu_frame -> oak_right_camera_optical_frame TF, then rectification'
t_right_left = np.eye(4)
t_right_left[0, 3] = -baseline
cameras['cam0']['T_imu_cam'] = (np.array(cameras['cam1']['T_imu_cam']) @ t_right_left).tolist()
relative = np.linalg.inv(np.array(cameras['cam0']['T_imu_cam'])) @ np.array(cameras['cam1']['T_imu_cam'])


def write_yaml(path, data, comment=''):
    class OpenCVDumper(yaml.SafeDumper):
        def increase_indent(self, flow=False, indentless=False):
            return super().increase_indent(flow, False)

    def sequence(dumper, value):
        flat = all(not isinstance(x, (dict, list)) for x in value)
        return dumper.represent_sequence('tag:yaml.org,2002:seq', value, flow_style=flat)

    OpenCVDumper.add_representer(list, sequence)
    path.write_text('%YAML:1.0\n' + comment + yaml.dump(data, Dumper=OpenCVDumper, sort_keys=False))


write_yaml(OUT / 'kalibr_imucam_chain.yaml', cameras,
           '# ' + extrinsic_source + '\n')
imu_template = ROOT / 'openvins_ws/src/open_vins/config/euroc_mav/kalibr_imu_chain.yaml'
imu = yaml.safe_load('\n'.join(imu_template.read_text().splitlines()[1:]))
imu['imu0'].update(accelerometer_noise_density=0.03, accelerometer_random_walk=0.003,
                   gyroscope_noise_density=0.003, gyroscope_random_walk=0.0001,
                   rostopic='/oak/imu/data', update_rate=100.0, time_offset=0.0)
write_yaml(OUT / 'kalibr_imu_chain.yaml', imu,
           '# Conservative experiment noise assumptions; not an Allan-variance calibration.\n')
template = ROOT / 'openvins_ws/src/open_vins/config/euroc_mav/estimator_config.yaml'
est = yaml.safe_load('\n'.join(template.read_text().splitlines()[1:]))
est.update(calib_cam_extrinsics=False, calib_cam_intrinsics=False, calib_cam_timeoffset=False,
           max_clones=10, max_slam=10, max_slam_in_update=10, max_msckf_in_update=40,
           num_pts=150, num_opencv_threads=2, track_frequency=25.0,
           try_zupt=True, zupt_only_at_beginning=True, zupt_chi2_multipler=1,
           init_dyn_use=False, record_timing_information=True,
           record_timing_filepath=str(ROOT / 'output/openvins/timing.txt'))
write_yaml(OUT / 'estimator_config.yaml', est)
(ROOT / 'output/openvins/geometry.json').write_text(json.dumps(dict(
    source=extrinsic_source + '; camera rectification included; noise assumed',
    T_cam0_cam1=relative.tolist(), EEPROM_independent_rectification_relative=factory_relative.tolist(),
    cameras=cameras), indent=2))
print('OpenVINS profile generated; stereo baseline (m):', np.linalg.norm(relative[:3, 3]))
