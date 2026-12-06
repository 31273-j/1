#!/usr/bin/env python3
"""仅录制相机原消息并提示实验动作，不运行或改变定位算法。"""
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import tempfile
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
DESTINATION = ROOT / 'output/diagnosis/calibration'
TOPICS = ['/oak/left/image_rect', '/oak/right/image_rect',
          '/oak/left/camera_info', '/oak/right/camera_info', '/oak/imu/data', '/tf_static']
PHASES = [
    (0, 5, '放稳相机，保持不动。'),
    (5, 12, '正常拿起、移动一下，再放稳；用于初始化。'),
    (12, 22, '保持不动，记住相机的位置和朝向。'),
    (22, 30, '现在挡住左右镜头！相机保持不动，尽量用纸板遮挡，别碰镜头。'),
    (30, 42, '现在移开遮挡！镜头前保持清楚，相机继续不动。'),
    (42, 52, '保持朝向，缓慢横移约 10 厘米，再回到原位置。'),
    (52, 60, '放稳相机，镜头前不要遮挡，保持不动直到结束。'),
]
OCCLUSION_LENGTHS = {'--cover-1s': 1, '--cover-6s': 6}
LOOP_REFERENCE_PHASES = [
    (0, 5, '相机在 A 点放稳，朝向固定的有纹理场景。'),
    (5, 48, '现在从 A 点出发，带着相机在附近绕一小圈，再放回 A 点，对准原朝向。提前回到就放稳。'),
    (48, 60, '在 A 点保持不动，直到录制结束。'),
]
RESERVE = 1024**3
RECORD_ALLOWANCE = 650 * 1024**2


def check_ros(args):
    result = subprocess.run(args, capture_output=True, text=True, timeout=8, check=False)
    if result.returncode:
        raise RuntimeError('相机检查失败：' + result.stderr.strip())
    return result.stdout.strip()


def main():
    args = sys.argv[1:]
    preview = '--preview' in args
    if preview:
        args.remove('--preview')
    loop_reference = args == ['--loop-reference']
    if args and not loop_reference and (len(args) != 1 or args[0] not in OCCLUSION_LENGTHS):
        raise RuntimeError('仅支持 --cover-1s、--cover-6s、--loop-reference 和 --preview。无参数沿用原录包流程。')
    cover_seconds = OCCLUSION_LENGTHS.get(args[0]) if args else None
    phases = PHASES
    if loop_reference:
        # 使用桌面固定标记作为返回参考，保留充足的清楚图像让回环记录历史关键帧。
        phases = LOOP_REFERENCE_PHASES
    if cover_seconds is not None:
        # 保持两组的移开时间相同，只改变开始遮挡的时刻。实际遮挡时长以双目原图为准。
        cover_start = 30 - cover_seconds
        phases = PHASES[:3] + [
            (22, cover_start, '准备挡板，先放在视野外，等下一条提示。相机保持不动。'),
            (cover_start, 30, '现在挡住左右镜头！保持相机不动。'),
            (30, 45, '现在移开挡板！相机原地不动，直到录制结束。'),
        ]
    duration_seconds = phases[-1][1]
    if preview:
        for start, end, message in phases:
            print(f'{start:02d}～{end:02d} 秒：{message}')
        return 0
    free = shutil.disk_usage(ROOT).free
    if free < RESERVE + RECORD_ALLOWANCE:
        raise RuntimeError(f'剩余 {free // 1024**2} MiB；录包并保留回放空间需要至少 '
                           f'{(RESERVE + RECORD_ALLOWANCE) // 1024**2} MiB。未启动录制，不会自动删除文件。')
    # 拒绝沿用诊断回放的仿真时钟；不修改任何 master 参数。
    sim_time = subprocess.run(['rosparam', 'get', '/use_sim_time'], capture_output=True,
                              text=True, timeout=8, check=False)
    if sim_time.stdout.strip().lower() == 'true':
        raise RuntimeError('当前相机 master 使用仿真时钟，请先核查启动现场。')
    mode = check_ros(['rosparam', 'get', '/oak/imu_i_gyro_mode'])
    if mode != 'GYROSCOPE_UNCALIBRATED':
        raise RuntimeError('陀螺仪模式与前次诊断不同：' + mode + '；未录制，不自动更改模式。')
    for topic in (TOPICS[0], TOPICS[1], '/oak/imu/data'):
        check_ros(['rostopic', 'echo', '-n', '1', topic + '/header'])
    if loop_reference:
        print('相机数据检查通过。请标出相机起点 A 和朝向，选一条连接线够长的小圈路线，全程保持镜头无遮挡。', flush=True)
    else:
        print('相机数据检查通过。请把相机朝向有纹理的桌面或物体，准备好遮挡纸板。', flush=True)
    print('请一直看本终端的提示，不需要自己计时。提示音是否响取决于终端设置。', flush=True)
    input('准备好后按回车开始录制：')
    DESTINATION.mkdir(parents=True, exist_ok=True)
    result = Path(tempfile.mkdtemp(prefix=time.strftime('guided-recovery-%Y%m%d-%H%M%S-'),
                                   dir=str(DESTINATION)))
    bag = result / 'sensors.bag'
    # 提示依赖录包进程的开始日志；用行缓冲让管道及时收到完整一行。
    command = ['stdbuf', '-oL', '-eL', 'rosbag', 'record', '--lz4', '-O', str(bag)] + TOPICS
    metadata = {'diagnostic_only': True, 'command': command, 'imu_gyro_mode': mode,
                'master_uri': os.environ.get('ROS_MASTER_URI'),
                'phases': phases, 'events': [], 'status': 'starting'}
    if cover_seconds is not None:
        metadata['planned_occlusion_seconds'] = cover_seconds
    if loop_reference:
        metadata['test_variant'] = 'loop_reference'
    ready = threading.Event()
    child = None
    reader = None
    started = None
    log = (result / 'recorder.log').open('w')

    def guard():
        if child.poll() is not None:
            raise RuntimeError('录包进程提前退出，请查看 recorder.log。')
        if shutil.disk_usage(ROOT).free < RESERVE:
            raise RuntimeError('磁盘余量低于 1 GiB，本次提前结束；不会自动删除文件。')

    try:
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, bufsize=1, start_new_session=True)

        def read_log():
            for line in child.stdout:
                log.write(line)
                log.flush()
                if 'Recording to' in line:
                    ready.set()

        reader = threading.Thread(target=read_log, daemon=True)
        reader.start()
        deadline = time.monotonic() + 15
        print('正在等待录包器开始写入……', flush=True)
        while not ready.wait(0.1):
            guard()
            if time.monotonic() > deadline:
                raise RuntimeError('15 秒内未收到开始写入确认。')
        started = time.monotonic()
        metadata['cue_start_wall_time'] = time.time()
        print('录制开始！跟随下面每次出现的新提示。', flush=True)
        for start, end, message in phases:
            guard()
            metadata['events'].append({'scheduled_second': start,
                                       'elapsed_second': time.monotonic() - started,
                                       'wall_time': time.time(), 'instruction': message})
            print(f'\n\a【{start:02d}～{end:02d} 秒】{message}', flush=True)
            while time.monotonic() - started < end:
                guard()
                elapsed = time.monotonic() - started
                print(f'\r本动作还剩 {max(0, end - elapsed):4.1f} 秒；全程 {elapsed:4.1f}/{duration_seconds} 秒 ',
                      end='', flush=True)
                time.sleep(0.2)
            print(flush=True)
        metadata['status'] = 'actions_finished'
    except (KeyboardInterrupt, Exception) as exc:
        metadata['status'] = 'interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed'
        metadata['error'] = repr(exc)
        print('\n录制提前结束：' + str(exc), flush=True)
    finally:
        # 仅关闭本脚本创建的录包进程组，不停止相机或其他 ROS 节点。
        if child is not None:
            for sig, timeout in ((signal.SIGINT, 15), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
                if child.poll() is not None:
                    break
                try:
                    os.killpg(child.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    child.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    pass
            metadata['recorder_exit_code'] = child.poll()
        if reader:
            reader.join(timeout=3)
        if reader is None or not reader.is_alive():
            log.close()
        metadata['free_mib_end'] = shutil.disk_usage(ROOT).free // 1024**2
        if metadata['status'] == 'actions_finished':
            metadata['status'] = ('recorded_analysis_pending' if bag.is_file() and child.returncode == 0
                                  else 'recording_finalize_failed')
        (result / 'instructions.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + '\n')
        print('\n结果目录：' + str(result), flush=True)
        print('状态：' + metadata['status'] + '。动作执行情况仍需检查原始图像。', flush=True)
    return 0 if metadata['status'] == 'recorded_analysis_pending' else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (KeyboardInterrupt, Exception) as exc:
        print('未开始录制：' + str(exc), file=sys.stderr)
        sys.exit(1)
