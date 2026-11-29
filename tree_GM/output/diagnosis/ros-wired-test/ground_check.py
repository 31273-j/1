"""在 DroneSim 中运行。读取现有 Gazebo，再用 SSH 让 Jetson 同时接收真实传感器消息。"""
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import threading
import time
from urllib.parse import urlsplit
from xmlrpc.client import ServerProxy, Transport


BOARD = "192.168.77.1"
PC = "192.168.77.2"
ROOT = "/home/nvidia/tree_GM"
REL = "output/diagnosis/ros-wired-test"
EXPECTED = {
    "左目": ("/oak/left/image_rect", "sensor_msgs/Image"),
    "右目": ("/oak/right/image_rect", "sensor_msgs/Image"),
    "深度": ("/oak/stereo/image_raw", "sensor_msgs/Image"),
    "IMU": ("/oak/imu/data", "sensor_msgs/Imu"),
    "时钟": ("/clock", "rosgraph_msgs/Clock"),
}


class TimedTransport(Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 3
        return connection


def call(master, method, *args):
    code, message, value = getattr(master, method)("/tree_gm_ground_check", *args)
    if code != 1:
        raise RuntimeError(f"{method}：{message}")
    return value


def graph(uri):
    with ServerProxy(uri, transport=TimedTransport()) as master:
        # run_id 由 roscore 设置。裸 rosmaster 没有此参数时，用 master 自报地址、PID 和时钟发布者入口比对。
        if call(master, "hasParam", "/run_id"):
            identity = [call(master, "getParam", "/run_id")]
        else:
            owners = dict(call(master, "getSystemState")[0]).get("/clock", [])
            identity = [call(master, "getUri"), call(master, "getPid"),
                        sorted(call(master, "lookupNode", name) for name in owners)]
        return identity, dict(call(master, "getPublishedTopics", "")), dict(call(master, "getSystemState")[2])


def get_server():
    servers = []
    for path in Path("/proc").glob("[0-9]*/comm"):
        try:
            if path.read_text().strip() == "gzserver":
                servers.append(path.parent)
        except (OSError, UnicodeError):
            continue
    if len(servers) != 1:
        raise RuntimeError(f"当前 WSL 中找到 {len(servers)} 个 gzserver，无法确定窗口对应的仿真进程。")
    proc = servers[0]
    permitted = (b"ROS_MASTER_URI", b"ROS_IP", b"ROS_HOSTNAME", b"GAZEBO_MASTER_URI")
    environment = {}
    for item in (proc / "environ").read_bytes().split(b"\0"):
        key, _, value = item.partition(b"=")
        if key in permitted:
            environment[key.decode()] = os.fsdecode(value)
    uri = environment.get("ROS_MASTER_URI", "http://localhost:11311")
    for arg in (proc / "cmdline").read_bytes().split(b"\0"):
        if arg.startswith(b"__master:="):
            uri = os.fsdecode(arg.split(b":=", 1)[1])
    return proc.name, environment, uri


def inspect_wsl():
    info = {}
    try:
        pid, env, uri = get_server()
        info.update(pid=pid, uri=uri)
        identity, topics, services = graph(uri)
        info.update(identity=identity, model="未发现查询模型列表的服务")
        info["topics"] = {t: k for t, k in topics.items() if k in {x[1] for x in EXPECTED.values()}}
        names = [s for s in services if s.endswith("/get_world_properties")]
        if names:
            service = "/gazebo/get_world_properties" if "/gazebo/get_world_properties" in names else names[0]
            # 调用只读模型查询；查询失败也继续测试数据流。沿用 gzserver 的通告设置。
            try:
                import yaml
                client_env = {k: v for k, v in os.environ.items() if k not in ("ROS_IP", "ROS_HOSTNAME")}
                result = subprocess.run(["bash", "-c", 'source /opt/ros/noetic/setup.bash && exec rosservice call "$1"',
                                         "ground-check", service],
                                        env={**client_env, **env, "ROS_MASTER_URI": uri},
                                        text=True, capture_output=True, timeout=6, check=True)
                response = yaml.safe_load(result.stdout)
                if not response.get("success"):
                    raise ValueError(response.get("status_message", "服务未返回模型列表"))
                models = response["model_names"]
                info["model"] = f"共 {len(models)} 个模型；tree_gm_quad " + ("在场" if "tree_gm_quad" in models else "不在场")
            except Exception as exc:
                info["model"] = f"模型查询未确认（{exc}）"
    except Exception as exc:
        info["error"] = f"{type(exc).__name__}：{exc}"
    return info


def choose_topics(topics):
    selected = {}
    for label, (preferred, msg_type) in EXPECTED.items():
        if topics.get(preferred) == msg_type:
            selected[label] = preferred
            continue
        # 兼容实际场景的 /sim 等命名。图像须是原始 Image；不把彩色图或多个候选猜作深度。
        word = {"左目": "left", "右目": "right", "深度": "depth"}.get(label)
        matches = [t for t, kind in topics.items() if kind == msg_type
                   and (word is None or word in t.lower().replace("_", "/").split("/"))]
        if len(matches) == 1:
            selected[label] = matches[0]
        else:
            print(f"{label}：{'未注册' if not matches else '存在多个候选 ' + ', '.join(matches)}")
    return selected


def sample(uri, selected):
    os.environ.update(ROS_MASTER_URI=uri, ROS_IP=BOARD)
    for name in ("ROS_HOSTNAME", "ROS_IPV6", "ROS_NAMESPACE"):
        os.environ.pop(name, None)
    import rospy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, Imu

    rospy.init_node("tree_gm_ground_check", anonymous=True, disable_rostime=True, disable_rosout=True)
    classes = {"sensor_msgs/Image": Image, "sensor_msgs/Imu": Imu, "rosgraph_msgs/Clock": Clock}
    stats = {key: [] for key in selected}
    window = None
    lock = threading.Lock()

    def receive(msg, label):
        # 仅保留到达时刻和消息时间戳，不保存像素和 IMU 原始数据。
        arrived = time.monotonic()
        stamp = msg.clock if label == "时钟" else msg.header.stamp
        with lock:
            if window is not None and window <= arrived < window + 10:
                stats[label].append((arrived, stamp.to_nsec()))

    subs = [rospy.Subscriber(t, classes[EXPECTED[k][1]], receive, callback_args=k,
                             queue_size=20, buff_size=4 * 1024 * 1024) for k, t in selected.items()]
    time.sleep(2)
    with lock:
        window = time.monotonic()
    print("开始同时采样 10 秒（墙钟）", flush=True)
    time.sleep(10)
    for sub in subs:
        sub.unregister()
    ok = True
    for k in EXPECTED:
        rows = stats.get(k, [])
        if k not in selected:
            ok = False
            continue
        stamps = {s for _, s in rows}
        print(f"{k} {selected[k]}：{len(rows)} 条，{len(rows)/10:.1f} Hz，不同采集时刻 {len(stamps)} 个")
        ok = ok and len(stamps) >= 2
        if k == "时钟" and len(rows) >= 2 and rows[-1][0] > rows[0][0]:
            elapsed = (rows[-1][1] - rows[0][1]) / 1e9
            print(f"收到的仿真时钟倍率约 {elapsed/(rows[-1][0]-rows[0][0]):.2f}")
    return ok


def on_jetson(info):
    print(f"WSL gzserver PID={info.get('pid','未知')}，使用 master={info.get('uri','未知')}")
    if "error" in info:
        raise RuntimeError("WSL 端未取得正在运行的 Gazebo 对应的 ROS 图：" + info["error"])
    print("WSL 模型检查：" + info["model"])
    print("WSL 已注册的传感器和时钟：" + (", ".join(sorted(info["topics"])) or "无"))
    route = subprocess.check_output(["ip", "-4", "route", "get", PC], text=True)
    if "dev eth0" not in route or f"src {BOARD}" not in route:
        raise RuntimeError("到 Windows 的选路与有线配置不符：" + route.strip())
    original = urlsplit(info["uri"])
    # localhost 仅属于原进程所在主机。通过有线入口查询，只有同一轮 ROS 的标识一致才订阅。
    port = original.port or 80
    candidates = [f"http://{BOARD}:11321", f"http://{PC}:{port}"]
    if original.hostname in (BOARD, PC):
        candidates.insert(0, f"http://{original.hostname}:{port}")
    for uri in dict.fromkeys(candidates):
        try:
            identity, topics, _ = graph(uri)
        except Exception as exc:
            print(f"Jetson 访问 {uri}：{exc}")
            continue
        if identity != info["identity"]:
            print(f"{uri} 有响应，但与 Gazebo 的 master 标识不同")
            continue
        print(f"已从 Jetson 确认同一轮仿真的 master：{uri}")
        selected = choose_topics(topics)
        if not selected:
            raise RuntimeError("当前 ROS 图没有可采样的传感器或仿真时钟。")
        return sample(uri, selected)
    raise RuntimeError("Jetson 未能通过有线入口访问 Gazebo 当前使用的同一个 ROS master。")


def main():
    if sys.argv[1:] == ["jetson"]:
        try:
            ok = on_jetson(json.load(sys.stdin))
        except Exception as exc:
            print(f"地面检查停止：{exc}", flush=True)
            return 1
        print("四路与时钟均已收到多个采集时刻的消息，实际频率见上表。" if ok else "地面检查未通过，见上面的缺测话题或帧数。")
        return 0 if ok else 1
    info = inspect_wsl()
    print("WSL 检查完成，正在通过 SSH 让 Jetson 核对；两端结果将保存到板端。", flush=True)
    # 只通过 SSH 传送发现结果；传感器采样走原生 ROS，SSH 终端是否加载过 ROS 环境无关。
    command = (f"set -eo pipefail; cd {ROOT}; source openvins_ws/devel/setup.bash; "
               f"dir=$(mktemp -d {REL}/ground-$(date +%Y%m%d-%H%M%S)-XXXXXX); "
               'echo "结果文件：$PWD/$dir/ground.log"; '
               f'timeout -k 5s 65s /usr/bin/python3 -u {REL}/ground_check.py jetson 2>&1 | tee "$dir/ground.log"')
    ssh = ["ssh", "-o", "ConnectTimeout=8", "nvidia@" + BOARD, "bash -c " + shlex.quote(command)]
    return subprocess.run(ssh, input=json.dumps(info), text=True).returncode


if __name__ == "__main__":
    sys.exit(main())
