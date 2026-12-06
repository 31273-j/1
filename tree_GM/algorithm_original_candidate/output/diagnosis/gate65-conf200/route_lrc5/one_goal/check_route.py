"""从已记录的规划样条读取穿杆位置、高度和地图占用。只分析离线数据。"""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag
import yaml
from scipy.interpolate import BSpline, PPoly
from scipy.spatial.transform import Rotation


def main(result):
    geometry = json.loads((result / 'geometry.json').read_text())
    params = yaml.safe_load((result / 'ego.yaml').read_text())
    grid = params['grid_map']
    resolution = grid['resolution']
    origin = np.array([-grid['map_size_x'] / 2, -grid['map_size_y'] / 2, grid['ground_height']])
    cells = np.load(result / 'map.npy')
    occupied = set(map(tuple, np.floor((cells - origin) / resolution).astype(int)))
    gate = np.array(geometry['gate'])
    view = geometry['view']
    projection = np.array(view['projection']).reshape(3, 4)
    rotation = Rotation.from_quat(view['q'])
    with rosbag.Bag(str(result / 'events.bag')) as bag:
        plans = [(m, t.to_nsec()) for _, m, t in bag.read_messages(topics=['/gate65/bspline'])]
    if not plans:
        raise ValueError('没有记录到原版 EGO 样条')
    print('实载航点数', params['fsm']['waypoint_num'], '，规划样条数', len(plans))
    baseline = result.parent.parent / 'after_motion_153932' / 'timeline-gzKUe0' / 'map.npy'
    same_baseline = np.array_equal(cells, np.load(baseline))
    stable = (result / 'map-stability.txt').read_text().strip() == 'True'
    print('地图与双航点对照逐格一致', same_baseline, '，本轮规划前后地图一致', stable)
    end_ns = int((result / 'observation-end.ns').read_text())
    first_ns = plans[0][0].start_time.to_nsec()
    initial_z = None
    heights = []
    hit_cells = set()
    forward_crossings = 0
    frame_seen = False
    frame_outside = False
    last_point = None
    for i, (msg, receipt_ns) in enumerate(plans):
        knots = np.array(msg.knots)
        order = msg.order
        controls = np.array([[p.x, p.y, p.z] for p in msg.pos_pts])
        curve = BSpline(knots, controls, order, extrapolate=False)
        base = knots[order]
        start_ns = msg.start_time.to_nsec()
        next_ns = plans[i + 1][1] if i + 1 < len(plans) else end_ns
        # 重规划时只考察录包订阅者收到新路线之前的旧段，不把被替换的后半段算进去。
        lower = base + max(0, receipt_ns - start_ns) * 1e-9
        upper = min(knots[-order - 1], base + (next_ns - start_ns) * 1e-9)
        if lower >= upper:
            continue
        if initial_z is None:
            initial_z = curve(base)[2]

        def roots(values, derivative=False):
            scalar = BSpline(knots, values, order)
            if derivative:
                scalar = scalar.derivative()
            result_roots = PPoly.from_spline(scalar).roots(extrapolate=False)
            return result_roots[np.isfinite(result_roots) & (result_roots >= lower) & (result_roots <= upper)]

        height_times = np.r_[lower, upper, roots(controls[:, 2], derivative=True)]
        heights.extend(curve(height_times)[:, 2])
        plane = (controls[:, :2] - gate[:2]) @ geometry['normal']
        for timestamp in np.unique(roots(plane)):
            if curve.derivative()(timestamp)[:2] @ geometry['normal'] <= 0:
                continue
            p = curve(timestamp)
            lateral = p[:2] @ geometry['along']
            left = 100 * (lateral - geometry['left_edge'])
            right = 100 * (geometry['right_edge'] - lateral)
            forward_crossings += 1
            print('第 %d 条样条在 %.2f 秒越过杆平面，中心距①内沿 %.1f 厘米、距②内沿 %.1f 厘米，升降 %+.1f 厘米。' %
                  (i + 1, timestamp - base + (start_ns - first_ns) * 1e-9, left, right, 100 * (p[2] - initial_z)))

        # 用穿越格子边界的时刻划段，检查各段内部和端点，避免等间距采样漏掉很短的占用段。
        breaks = [lower, upper]
        for axis in range(3):
            indexes = np.floor((controls[:, axis] - origin[axis]) / resolution).astype(int)
            for index in range(indexes.min(), indexes.max() + 1):
                breaks.extend(roots(controls[:, axis] - (origin[axis] + index * resolution)))
        optical = rotation.apply(controls) + view['offset']
        pixel = optical @ projection[:, :3].T + projection[:, 3]
        limits = (optical[:, 2] - 0.22, pixel[:, 0], view['width'] * pixel[:, 2] - pixel[:, 0],
                  pixel[:, 1], view['height'] * pixel[:, 2] - pixel[:, 1])
        for values in limits:
            breaks.extend(roots(values))
        breaks = np.unique(breaks)
        samples = curve(np.r_[breaks, (breaks[:-1] + breaks[1:]) / 2])
        indexes = np.floor((samples - origin) / resolution).astype(int)
        hit_cells.update(occupied.intersection(map(tuple, indexes)))
        camera = rotation.apply(samples) + view['offset']
        visible_range = camera[camera[:, 2] >= 0.22]
        if len(visible_range):
            frame_seen = True
            pixel = visible_range @ projection[:, :3].T + projection[:, 3]
            uv = pixel[:, :2] / pixel[:, 2, None]
            inside = (uv[:, 0] >= 0) & (uv[:, 0] < view['width']) & (uv[:, 1] >= 0) & (uv[:, 1] < view['height'])
            frame_outside |= not bool(np.all(inside))
        last_point = curve(upper)
    if last_point is None:
        raise ValueError('观察时段内没有可核对的样条区间')
    print('向前越过杆平面 %d 次；相对规划起点高度最低 %+.1f、最高 %+.1f 厘米。' %
          (forward_crossings, 100 * (min(heights) - initial_z), 100 * (max(heights) - initial_z)))
    print('按已发布地图，路线碰到的不同膨胀占用格数', len(hit_cells))
    print('相机前方 22 厘米以外的路线全部落在静止右目画面内', frame_seen and not frame_outside)
    ahead = (last_point[:2] - gate[:2]) @ geometry['normal']
    print('最后核对位置在杆平面前向 %+.1f 厘米，距杆后终点 %.1f 厘米。' %
          (100 * ahead, 100 * np.linalg.norm(last_point - geometry['end'])))


if __name__ == '__main__':
    main(Path(sys.argv[1]).resolve())
