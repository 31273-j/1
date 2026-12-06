"""双杆台架测量，输入为实际点云、TF 和发布的样条。仅将实测航点写入测试 launch。"""
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rosbag
import rospy
from scipy.interpolate import BSpline, PPoly
from scipy.spatial.transform import Rotation
from tf2_py import BufferCore
import yaml

HERE = Path(__file__).resolve().parent
OPTICAL = 'oak_right_camera_optical_frame'
RIGHT = '/oak/right/image_rect'
CLOUD = '/candidate/cloud_global'
ODOM = '/ov_msckf/odomimu'


def xyz(v):
    return np.array([v.x, v.y, v.z])


def image(m):
    assert m.encoding == 'mono8'
    return np.frombuffer(m.data, 'u1').reshape(m.height, m.step)[:, :m.width]


def points(m):
    fields = {f.name: f for f in m.fields}
    offsets = [fields[k].offset for k in 'xyz']
    if [fields[k].datatype for k in 'xyz'] != [7, 7, 7] or offsets != [0, 4, 8] or m.height != 1:
        raise ValueError('点云布局与此次全局点云配置不一致')
    return np.ndarray((m.width, 3), '>f4' if m.is_bigendian else '<f4', buffer=m.data,
                      strides=(m.point_step, 4))


def align_patch(ref, img, x):
    # 只用于在这次右图辨认 ① 和 ②。全局杆位均由本次点云和 TF 计算。
    t = ref[185:345, x-16:x+16].astype(float)
    t -= t.mean()
    best = (-1, 0, 0)
    for dy in range(-12, 13):
        for dx in range(-16, 17):
            a = img[185+dy:345+dy, x-16+dx:x+16+dx].astype(float)
            a -= a.mean()
            score = np.sum(a*t) / max(1, np.linalg.norm(a)*np.linalg.norm(t))
            if score > best[0]:
                best = (score, dx, dy)
    if best[0] < 0.72 or abs(best[1]) == 16 or abs(best[2]) == 12:
        raise ValueError('本次画面与已确认的两杆位置无法可靠对应，需检查录下的右图')
    return best


def write_plan(out, gate, end):
    # 复用上次已运行的原版规划节点，只覆盖本次实测航点，建图与起点由 shell 分两步回放。
    template = HERE.parent / 'ir-test-SXDgMR/compare.launch'
    node = ET.parse(str(template)).getroot().find("node[@pkg='ego_planner']")
    node.find('rosparam').set('file', str(HERE.parents[3] / 'config/ego_cloud.yaml'))
    for i, waypoint in enumerate((gate, end)):
        for j, axis in enumerate('xyz'):
            node.find("param[@name='fsm/waypoint%d_%s']" % (i, axis)).set('value', '%.9f' % waypoint[j])
    launch = ET.Element('launch')
    ET.SubElement(launch, 'param', name='/use_sim_time', value='false')
    launch.append(node)
    ET.ElementTree(launch).write(str(out/'plan.launch'), encoding='utf-8')


def scene(out):
    tf = BufferCore(rospy.Duration(60))
    with rosbag.Bag(str(HERE.parent/'lrc-PIPGUm/lrc-5.bag')) as refbag:
        ref = image(next(refbag.read_messages(topics=[RIGHT])).message)
    with rosbag.Bag(str(out/'scene.bag')) as bag:
        img = image(next(bag.read_messages(topics=[RIGHT])).message)
        offsets = [align_patch(ref, img, col) for col in (165, 354)]
        intr = next(bag.read_messages(topics=['/oak/stereo/camera_info'])).message
        assert intr.header.frame_id == OPTICAL and (intr.width, intr.height) == (640, 400)
        odoms = []
        for topic, m, _ in bag.read_messages(topics=['/tf_static', '/tf', ODOM]):
            if topic == ODOM:
                if m.header.frame_id != 'global':
                    raise ValueError('定位参考系不是本次规划使用的 global')
                odoms.append(xyz(m.pose.pose.position))
            else:
                add = tf.set_transform_static if topic == '/tf_static' else tf.set_transform
                for tr in m.transforms:
                    add(tr, 'bag')
        if not odoms or not np.isfinite(odoms).all():
            raise ValueError('缺少有限的真实定位')
        start = odoms[0]
        travel = np.max(np.linalg.norm(np.array(odoms)-start, axis=1))
        clouds = bag.get_message_count([CLOUD])
        selected = set(np.linspace(1, clouds-2, min(12, max(0, clouds-2)), dtype=int))
        rods = [[], []]
        view = None
        used = 0
        for i, (_, m, _) in enumerate(bag.read_messages(topics=[CLOUD])):
            if i not in selected or m.width == 0 or m.header.frame_id != 'global':
                continue
            if not tf.can_transform_core(OPTICAL, 'global', m.header.stamp)[0]:
                continue
            tr = tf.lookup_transform_core(OPTICAL, 'global', m.header.stamp).transform
            q = tr.rotation
            if view is None:
                view = dict(q=[q.x,q.y,q.z,q.w], offset=xyz(tr.translation).tolist(),
                            projection=list(intr.P), width=intr.width, height=intr.height)
            world = points(m)
            opt = Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(world) + xyz(tr.translation)
            good = np.isfinite(opt).all(axis=1) & (opt[:,2] >= 1.30) & (opt[:,2] <= 1.68)
            w, c = world[good], opt[good]
            u = c[:,0]*intr.P[0]/c[:,2] + intr.P[2]
            v = c[:,1]*intr.P[5]/c[:,2] + intr.P[6]
            for j, (intercept, slope) in enumerate(((153, 0.049), (349, 0.015))):
                _, dx, dy = offsets[j]
                near = (abs(u-(intercept+dx+slope*(v-dy))) < 8) & (v-dy >= 140) & (v-dy <= 360)
                rods[j].append(w[near])
            used += 1
    if used < 3:
        raise ValueError('同一时刻具有全局点云和有效 TF 的样本不足')
    surfaces, evidence = [], []
    for samples in rods:
        slices = [a[np.abs(a[:,2]-start[2]) <= 0.04] for a in samples]
        hits = sum(len(s) >= 3 for s in slices)
        same_height = hits >= 3
        pts = np.vstack(slices if same_height else samples)
        if len(pts) < 10:
            raise ValueError('实测点不足以在当前场景确定两根杆')
        surfaces.append(pts[:,:2])
        evidence.append(dict(height_supported=bool(same_height), height_frames=hits,
                             used_points=len(pts), z_range=[float(pts[:,2].min()),float(pts[:,2].max())]))
    left, right = [np.median(a, axis=0) for a in surfaces]
    along = (right-left) / np.linalg.norm(right-left)
    normal = np.array([-along[1], along[0]])
    if np.dot(normal,(left+right)/2-start[:2]) < 0:
        normal *= -1
    # 采用稳健的内沿分位数，避免单个噪点决定杆缝中心。测得宽度单独输出。
    le, re = np.percentile(surfaces[0] @ along,95), np.percentile(surfaces[1] @ along,5)
    if re <= le:
        raise ValueError('两根杆的实测内沿次序异常')
    gate = np.r_[along*(le+re)/2 + normal*np.dot(normal,(left+right)/2), start[2]]
    end = gate + np.r_[normal*0.30, 0.]
    geo = dict(start=start.tolist(), gate=gate.tolist(), end=end.tolist(), left=left.tolist(),
               right=right.tolist(), along=along.tolist(), normal=normal.tolist(),
               left_edge=float(le), right_edge=float(re), sampled_clouds=used, rods=evidence,
               odom_spread_m=float(travel), image_matches=offsets, view=view)
    (out/'geometry.json').write_text(json.dumps(geo,indent=2))
    write_plan(out,gate,end)
    print('点云测得杆缝约 %.1f cm；采样 %d 帧；静置期间定位最大变化 %.1f cm。' % ((re-le)*100,used,travel*100))
    print('起点高度附近测到①、②的帧数分别为', [e['height_frames'] for e in evidence])


def save_map(out, final=False):
    from sensor_msgs.msg import PointCloud2
    rospy.init_node('gate_map_snapshot', anonymous=True, disable_signals=True)
    until = time.monotonic()+30
    while time.monotonic() < until:
        m = rospy.wait_for_message('/gate65/inflated', PointCloud2, timeout=12)
        if m.header.frame_id == 'global' and m.width:
            p = points(m).copy()
            if final:
                same = np.array_equal(p, np.load(out/'map.npy'))
                (out/'map-stability.txt').write_text(str(same))
                print('规划前后两张膨胀地图完全一致', same)
            else:
                np.save(out/'map.npy', p)
                print('已保存原版 EGO 膨胀地图，体素数',len(p))
            return
    raise ValueError('未收到非空的 global 膨胀地图')


def route(out):
    g = json.loads((out/'geometry.json').read_text())
    with (out/'spline.yaml').open() as f:
        msg = next(yaml.safe_load_all(f))
    k, knots = msg['order'], np.asarray(msg['knots'])
    ctr = np.array([[v[key] for key in 'xyz'] for v in msg['pos_pts']])
    curve = BSpline(knots,ctr,k,extrapolate=False)
    a,b = knots[k],knots[-k-1]
    center = np.array(g['gate'])
    normal = np.array(g['normal'])
    proj = BSpline(knots,(ctr[:,:2]-center[:2])@normal,k)
    roots = PPoly.from_spline(proj).roots(extrapolate=False)
    crosses = sorted(set(round(float(r),9) for r in roots if a<=r<=b and proj.derivative()(r)>0))
    occupied = np.load(out/'map.npy')
    grid = yaml.safe_load((out/'ego.yaml').read_text())['grid_map']
    res = float(grid['resolution'])
    assert abs(res-0.05)<1e-9 and abs(grid['obstacles_inflation']-0.25)<1e-9
    origin = np.array([-grid['map_size_x']/2,-grid['map_size_y']/2,grid['ground_height']])
    from scipy.spatial import cKDTree
    tree = cKDTree(np.floor((occupied-origin)/res).astype(int))
    def hits(pts):
        return tree.query(np.floor((np.asarray(pts)-origin)/res).astype(int), k=1)[0] == 0
    samples = curve(np.linspace(a,b,2001))
    print('规划前后地图一致', (out/'map-stability.txt').read_text())
    print('在起点高度，两杆中心估计位置所在格的占用', hits([list(g[key])+[center[2]] for key in ('left','right')]).tolist())
    print('样条取样 2001 点，落入已发布膨胀占用格的点数',int(hits(samples).sum()))
    print('整段样条相对起点高度范围 %.1f 到 %.1f cm' % ((samples[:,2].min()-g['start'][2])*100,(samples[:,2].max()-g['start'][2])*100))
    if not crosses:
        print('该条样条没有向前穿过杆平面。')
    for r in crosses:
        p = curve(r)
        lateral = np.dot(p[:2],g['along'])
        print('穿过杆平面时，规划中心距①内沿 %.1f cm、距②内沿 %.1f cm，相对起点升降 %+.1f cm。' %
              ((lateral-g['left_edge'])*100,(g['right_edge']-lateral)*100,(p[2]-g['start'][2])*100))
        view = g['view']
        optical = Rotation.from_quat(view['q']).apply(p) + np.array(view['offset'])
        pixel = np.array(view['projection']).reshape(3,4) @ np.r_[optical,1.]
        if pixel[2] > 0:
            u,v = pixel[:2]/pixel[2]
            print('穿杆点投到本次静止右目画面 (%.1f, %.1f)，是否在画面内' % (u,v),
                  bool(0<=u<view['width'] and 0<=v<view['height']))
        else:
            print('穿杆点在本次静止右目相机后方。')
    print('路线终点在杆平面前向 %.1f cm。' % (np.dot(samples[-1,:2]-center[:2],normal)*100))


if __name__ == '__main__':
    out, mode = Path(sys.argv[1]), sys.argv[2]
    if mode == 'scene':
        scene(out)
    elif mode in ('map','final-map'):
        save_map(out, mode == 'final-map')
    elif mode == 'route':
        route(out)
