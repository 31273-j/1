#!/usr/bin/env python3
"""仅调度官方程序与记录原消息；不计算、修改或发布定位/规划结果。"""
import csv
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import xmlrpc.client

import rosbag
import rospy
from sensor_msgs.msg import Image, Imu

TRIAL = Path(__file__).resolve().parents[1]
CANDIDATE = TRIAL.parent
BAG = CANDIDATE / 'output/diagnosis/calibration/uncal_startstop_occlusion_2026-12-04-17-51-10.bag'
GUIDED_RUN = CANDIDATE / 'output/diagnosis/calibration/guided-recovery-20261205-121757-mvauf8op'
CLAHE_BASELINE = TRIAL / 'runs/recovery-guided-20261205-130739-l6qt0a_0'
BOARD_BASELINE = TRIAL / 'runs/recovery-guided-20261205-140543-8wbvtkaz'
PORT = 11343
URI = 'http://127.0.0.1:11343'
RATE = 0.25
INPUTS = ['/oak/left/image_rect', '/oak/right/image_rect', '/oak/imu/data']
OUTPUTS = ['/recovery/vio/' + suffix for suffix in
           ['poseimu', 'odomimu', 'loop_pose', 'loop_feats', 'loop_intrinsics', 'loop_extrinsic']]
OUTPUTS += ['/recovery/loop/' + suffix for suffix in
            ['pose_rect', 'odometry_rect', 'pose_graph_path', 'pose_graph', 'match_image']]


class TimedTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 2
        return connection


def main():
    args = sys.argv[1:]
    if args not in ([], ['--num-pts-300'], ['--guided-recovery'], ['--guided-clahe'], ['--board-none']):
        raise RuntimeError('只接受无参数基线、--num-pts-300、--guided-recovery、--guided-clahe 或 --board-none。')
    num_pts_300 = args == ['--num-pts-300']
    guided_clahe = args == ['--guided-clahe']
    board_none = args == ['--board-none']
    histogram_method = 'CLAHE' if guided_clahe else 'NONE' if board_none else None
    guided_run = GUIDED_RUN
    if guided_clahe:
        # 固定使用刚完成的对照录包，避免选中后续同名实验。
        guided_run = CANDIDATE / 'output/diagnosis/calibration/guided-recovery-20261205-130511-u_o69okf'
    if board_none:
        guided_run = CANDIDATE / 'output/diagnosis/calibration/guided-recovery-20261205-140255-mq4mepsm'
    guided_recovery = args == ['--guided-recovery'] or histogram_method is not None
    bag_path = guided_run / 'sensors.bag' if guided_recovery else BAG
    config_source = CANDIDATE / 'config/openvins'
    baseline = TRIAL / 'runs/recovery-20261204-190655-i28xpzrp'
    config_changes = {}
    if num_pts_300:
        config_source = Path(__file__).resolve().parent / 'num_pts_300_config'
        config_changes['num_pts'] = {'before': 150, 'after': 300}
    if histogram_method is not None:
        baseline = BOARD_BASELINE if board_none else CLAHE_BASELINE
        config_changes['histogram_method'] = {'before': 'HISTOGRAM', 'after': histogram_method}
    if num_pts_300 or guided_recovery:
        reference = json.loads((baseline / 'manifest.json').read_text())
        if histogram_method is not None and (Path(reference['bag']) != bag_path or reference['replay_rate'] != RATE):
            raise RuntimeError('本次诊断输入或播放速度与对照基线不同。')
        expected_hashes = reference['config_sha256']
        for name, expected_hash in expected_hashes.items():
            original = (CANDIDATE / 'config/openvins' / name).read_bytes()
            if hashlib.sha256(original).hexdigest() != expected_hash:
                raise RuntimeError('正式配置与已录基线不同，停止对照：' + name)
            if num_pts_300 and name == 'estimator_config.yaml':
                if original.count(b'\nnum_pts: 150\n') != 1:
                    raise RuntimeError('基线 num_pts 配置不符合预期。')
                original = original.replace(b'\nnum_pts: 150\n', b'\nnum_pts: 300\n')
            if (config_source / name).read_bytes() != original:
                raise RuntimeError('诊断配置超出单项变更范围：' + name)
    if not bag_path.is_file():
        raise RuntimeError('找不到指定的原始录包：' + str(bag_path))
    # 拒绝加入已有 master；所有操作仅限本次创建的独立试验。
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', PORT))
    if shutil.disk_usage(TRIAL).free < 1024**3:
        raise RuntimeError('磁盘不足 1 GiB，未启动试验；不会自动删除文件。')
    with rosbag.Bag(str(bag_path)) as bag:
        start = bag.get_start_time()
        duration = bag.get_end_time() - start
        topics = bag.get_type_and_topic_info().topics
        expected = {topic: topics[topic].message_count for topic in INPUTS}
    run_parent = TRIAL / 'runs'
    run_parent.mkdir(exist_ok=True)
    run_prefix = 'recovery-numpts300-' if num_pts_300 else 'recovery-'
    if guided_recovery:
        run_prefix = 'recovery-guided-clahe-' if guided_clahe else 'recovery-guided-'
    if board_none:
        run_prefix = 'recovery-board-none-'
    result = Path(tempfile.mkdtemp(prefix=time.strftime(run_prefix + '%Y%m%d-%H%M%S-'), dir=str(run_parent)))
    config_dir = result / 'openvins-config'
    shutil.copytree(config_source, config_dir)
    if histogram_method is not None:
        # 只替换回放副本中的这一项，正式配置仍作为同包基线。
        estimator = config_dir / 'estimator_config.yaml'
        data = estimator.read_bytes()
        original = b'\nhistogram_method: HISTOGRAM\n'
        if data.count(original) != 1:
            raise RuntimeError('基线 histogram_method 与预期不符。')
        replacement = f'\nhistogram_method: {histogram_method}\n'.encode('ascii')
        estimator.write_bytes(data.replace(original, replacement, 1))
    (result / 'pose_graph').mkdir()
    # 只替换官方配置中的保存路径；回环判定参数逐项保持原值。
    loop_text = (TRIAL / 'src/ov_secondary/config/master_config.yaml').read_text()
    loop_text = loop_text.replace('output_path: "~/output/"', 'output_path: ' + json.dumps(str(result)))
    loop_text = loop_text.replace('pose_graph_save_path: "~/output/pose_graph/"',
                                  'pose_graph_save_path: ' + json.dumps(str(result / 'pose_graph')))
    (result / 'loop_config.yaml').write_text(loop_text)
    manifest = {
        'diagnostic_only': True, 'bag': str(bag_path), 'bag_start': start, 'bag_duration': duration,
        'expected_input_messages': expected, 'replay_rate': RATE, 'master_uri': URI,
        'entry': 'official run_subscribe_msckf; same-run raw/corrected pose comparison',
        'estimator_overrides': {'init_imu_thresh': 1.0, 'try_zupt': True, 'verbosity': 'ALL'},
        'loop_parameters': 'official defaults; output paths only changed',
        'comparison_baseline': str(baseline) if config_changes else None,
        'config_changes': config_changes,
        'config_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in config_dir.iterdir() if p.is_file()},
        'commands': {}, 'process_exit_codes': {},
    }
    if guided_recovery:
        manifest['capture_instructions'] = str(guided_run / 'instructions.json')
    (result / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print('仅回放已有录包，不打开相机、不连接飞控。', flush=True)
    print('结果目录：' + str(result), flush=True)
    print(f'录包播放约 {duration / RATE / 60:.1f} 分钟，另需等待节点启动和收尾。', flush=True)
    base = {key: os.environ[key] for key in ('HOME', 'USER', 'PATH', 'LANG') if key in os.environ}
    base.update(ROS_MASTER_URI=URI, ROS_IP='127.0.0.1', PYTHONNOUSERSITE='1',
                ROS_HOME=str(result / 'ros-home'), ROS_LOG_DIR=str(result / 'ros-log'))
    os.environ.update({key: base[key] for key in ('ROS_MASTER_URI', 'ROS_IP', 'ROS_HOME', 'ROS_LOG_DIR')})
    children, logs, subscribers = {}, [], []
    header_file = None
    lock = threading.Lock()
    counts = {topic: 0 for topic in INPUTS}
    status = 'incomplete'

    def spawn(name, args, workspaces=()):
        # OpenVINS 使用原有 OpenCV 4.2 环境，回环单独使用 OpenCV 3，不能混用。
        setup = ['source /opt/ros/noetic/setup.bash']
        setup += ['source ' + shlex.quote(str(path)) + ' --extend' for path in workspaces]
        script = '; '.join(setup) + '; exec "$@"'
        log = (result / (name + '.log')).open('w')
        logs.append(log)
        manifest['commands'][name] = {'argv': [str(a) for a in args], 'setup': setup}
        child = subprocess.Popen(['/bin/bash', '--noprofile', '--norc', '-c', script, name]
                                 + [str(a) for a in args], env=base, stdin=subprocess.DEVNULL,
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        children[name] = child
        return child

    def guard():
        if shutil.disk_usage(TRIAL).free < 1024**3:
            raise RuntimeError('磁盘余量低于 1 GiB，停止本次试验并保留已有记录。')
        for name, child in children.items():
            if name != 'player' and child.poll() is not None:
                raise RuntimeError(name + ' 提前退出，退出码 ' + str(child.returncode))

    def wait_until(check, seconds, reason):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            guard()
            try:
                if check():
                    return
            except (OSError, xmlrpc.client.Error):
                pass
            time.sleep(0.2)
        raise RuntimeError('等待超时：' + reason)

    def stop(name):
        child = children.get(name)
        if child is None:
            return
        if child.poll() is None:
            # 只关闭本次 Popen 创建的进程组；不使用 rosnode kill/pkill。
            for sig, seconds in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
                try:
                    os.killpg(child.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    child.wait(timeout=seconds)
                    break
                except subprocess.TimeoutExpired:
                    continue
        manifest['process_exit_codes'][name] = child.poll()

    try:
        spawn('master', ['roscore', '-p', str(PORT)])
        master = xmlrpc.client.ServerProxy(URI, transport=TimedTransport())
        wait_until(lambda: master.getPid('/recovery_probe')[0] == 1, 20, '独立 ROS master')
        assert master.setParam('/recovery_probe', '/use_sim_time', True)[0] == 1
        rospy.init_node('recovery_input_observer', disable_signals=True)
        header_file = (result / 'received_input_headers.csv').open('w', newline='')
        writer = csv.writer(header_file)
        writer.writerow(['topic', 'seq', 'stamp_secs', 'stamp_nsecs', 'frame_id', 'receipt_wall_time'])

        def observe(msg, topic):
            # 只记录接收到的消息头，不发布、重写、平滑任何算法输入输出。
            with lock:
                counts[topic] += 1
                writer.writerow([topic, msg.header.seq, msg.header.stamp.secs,
                                 msg.header.stamp.nsecs, msg.header.frame_id, time.time()])

        for topic in INPUTS:
            msg_type = Imu if topic.endswith('/data') else Image
            subscribers.append(rospy.Subscriber(topic, msg_type, observe, callback_args=topic,
                                                queue_size=1000, buff_size=8 * 1024 * 1024))
        spawn('recorder', ['rosbag', 'record', '--lz4', '-O', result / 'diagnostic_outputs.bag']
              + OUTPUTS + ['__name:=recovery_recorder'])
        ov_binary = CANDIDATE / 'openvins_ws/devel_opencv42/lib/ov_msckf/run_subscribe_msckf'
        spawn('openvins', [ov_binary, config_dir / 'estimator_config.yaml',
                          '__name:=vio', '__ns:=/recovery', '_verbosity:=ALL',
                          '_init_imu_thresh:=1.0', '_try_zupt:=true', '_save_total_state:=true',
                          '_filepath_est:=' + str(result / 'state_estimate.txt'),
                          '_filepath_std:=' + str(result / 'state_deviation.txt'),
                          '_filepath_gt:=' + str(result / 'state_groundtruth.txt'),
                          '_record_timing_filepath:=' + str(result / 'timing.txt'),
                          '_publish_global_to_imu_tf:=false', '_publish_calibration_tf:=false'],
              [CANDIDATE / 'openvins_ws/devel_opencv42/setup.bash'])
        remaps = {'/cam0/image_raw': '/oak/left/image_rect',
                  '/vins_estimator/extrinsic': '/recovery/vio/loop_extrinsic',
                  '/vins_estimator/keyframe_point': '/recovery/vio/loop_feats',
                  '/vins_estimator/keyframe_pose': '/recovery/vio/loop_pose',
                  '/vins_estimator/intrinsics': '/recovery/vio/loop_intrinsics',
                  '/vins_estimator/pose': '/recovery/vio/poseimu',
                  '/vins_estimator/odometry': '/recovery/vio/odomimu'}
        spawn('loop', [TRIAL / 'secondary-devel-opencv3/lib/loop_fusion/loop_fusion_node',
                       result / 'loop_config.yaml', '__name:=loop', '__ns:=/recovery']
              + [a + ':=' + b for a, b in remaps.items()],
              [TRIAL / 'bridge-devel-opencv3/setup.bash', TRIAL / 'secondary-devel-opencv3/setup.bash'])

        def ready():
            code, _, state = master.getSystemState('/recovery_probe')
            if code != 1:
                return False
            subs = dict(state[1])
            return (all('/recovery/vio' in subs.get(t, []) for t in INPUTS)
                    and all('/recovery_recorder' in subs.get(t, []) for t in OUTPUTS)
                    and '/recovery/loop' in subs.get('/recovery/vio/loop_intrinsics', []))

        wait_until(ready, 90, '定位订阅、回环内参订阅及结果录制器')
        (result / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        player = spawn('player', ['rosbag', 'play', '--clock', '--rate', str(RATE), '--delay', '2',
                                  bag_path, '--topics'] + INPUTS + ['__name:=recovery_player'])
        begin = time.monotonic()
        last_print = begin
        while player.poll() is None:
            guard()
            now = time.monotonic()
            if now - begin > duration / RATE + 120:
                raise RuntimeError('回放超时，保留日志后停止本次试验。')
            if now - last_print >= 30:
                with lock:
                    print('收到输入：' + str(counts), flush=True)
                last_print = now
            time.sleep(0.5)
        if player.returncode != 0:
            raise RuntimeError('rosbag play 退出码 ' + str(player.returncode))
        print('输入播放结束，等待回环处理队列 15 秒。', flush=True)
        drain_end = time.monotonic() + 15
        while time.monotonic() < drain_end:
            guard()
            time.sleep(0.5)
        status = 'playback_finished_analysis_pending'
    except KeyboardInterrupt:
        status = 'interrupted'
        print('收到中断，只关闭本次试验进程。', flush=True)
    except Exception as exc:
        status = 'failed'
        manifest['error'] = repr(exc)
        print('试验未完成：' + str(exc), flush=True)
    finally:
        # 先停止数据产生端，再收尾录包，最后关闭独立 master。
        for name in ('player', 'openvins', 'loop', 'recorder'):
            stop(name)
        if rospy.core.is_initialized():
            rospy.signal_shutdown('diagnostic trial complete')
        stop('master')
        if header_file:
            header_file.close()
        for log in logs:
            log.close()
        manifest['status'] = status
        manifest['observed_input_messages'] = counts
        manifest['observation_note'] = '观察节点收到不等于估计器完整处理；需结合视觉更新日志继续核验。'
        output_bag = result / 'diagnostic_outputs.bag'
        if output_bag.is_file():
            try:
                with rosbag.Bag(str(output_bag)) as recorded:
                    manifest['output_topic_counts'] = {
                        topic: info.message_count
                        for topic, info in recorded.get_type_and_topic_info().topics.items()}
                if status == 'playback_finished_analysis_pending' and any(
                        manifest['output_topic_counts'].get(topic, 0) == 0
                        for topic in ('/recovery/vio/poseimu', '/recovery/loop/pose_rect')):
                    status = 'playback_finished_missing_pose_output'
            except Exception as exc:
                manifest['output_bag_error'] = repr(exc)
                status = 'output_bag_unreadable'
        elif status == 'playback_finished_analysis_pending':
            status = 'output_bag_missing'
        manifest['status'] = status
        manifest['free_mib_end'] = shutil.disk_usage(TRIAL).free // 1024**2
        (result / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        print('结果目录：' + str(result), flush=True)
        print('状态：' + status + '；尚未据此判断恢复效果。', flush=True)
    return 0 if status == 'playback_finished_analysis_pending' else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as exc:
        print('未启动回放：' + str(exc), file=sys.stderr)
        sys.exit(1)
