"""ROS Noetic 有线联调。两端使用 TCPROS String 交换本轮随机值，只访问测试话题。"""
import argparse
from http.client import HTTPException
import os
import socket
import sys
import threading
import time
import uuid
from urllib.parse import urlsplit
from xmlrpc.client import Error, ServerProxy, Transport


MASTER = "http://192.168.77.1:11321"
IPS = {"jetson": "192.168.77.1", "wsl": "192.168.77.2"}
TOPIC = "/tree_gm/wired_test/from_"


class ShortTimeout(Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = 2
        return conn


def wait_master():
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        try:
            with ServerProxy(MASTER, transport=ShortTimeout()) as master:
                code, detail, uri = master.getUri("/tree_gm_wired_check")
            if code == 1:
                print("已读到 ROS master 的 XML-RPC 响应：", uri, flush=True)
                return
            error = detail
        except (OSError, Error) as exc:
            error = str(exc)
        time.sleep(.5)
    raise SystemExit(f"未能访问仿真 ROS master {MASTER}：{error}")


def ros_call(proxy, method, *args):
    code, detail, value = getattr(proxy, method)("/wired_return_check", *args)
    if code != 1:
        raise ValueError(f"{method}：{detail}")
    return value


def check_wsl_return(previous):
    # ROS master 只提供发现服务。回程检查在 Jetson 发起，且只访问本次探针通告的有线地址。
    topic = TOPIC + "wsl"
    phase = "查询本轮 WSL 发布者"
    try:
        with ServerProxy(MASTER, transport=ShortTimeout()) as master:
            publishers = dict(ros_call(master, "getSystemState")[0]).get(topic, [])
            nodes = [name for name in publishers if name.startswith("/wired_check_wsl_")]
            if len(nodes) != 1:
                return None
            uri = ros_call(master, "lookupNode", nodes[0])
        identity = (nodes[0], uri)
        if identity == previous:
            return previous
        previous = identity
        phase = f"Jetson 访问 WSL 节点入口 {uri}"
        print(f"回程检查：{phase}", flush=True)
        if urlsplit(uri).hostname != IPS["wsl"] or urlsplit(uri).scheme != "http":
            raise ValueError("通告的节点入口与本轮测试地址不符")
        with ServerProxy(uri, transport=ShortTimeout()) as node:
            pid = ros_call(node, "getPid")
            print(f"回程检查：节点入口已响应，进程号 {pid}。", flush=True)
            phase = "向 WSL 节点协商测试话题的数据端口"
            kind, host, port = ros_call(node, "requestTopic", topic, [["TCPROS"]])
        if kind != "TCPROS" or host != IPS["wsl"] or not isinstance(port, int) or not 0 < port < 65536:
            raise ValueError(f"返回的端点与本轮有线测试不符：{kind} {host}:{port}")
        phase = f"Jetson 连接 WSL 数据端口 {host}:{port}"
        # 短连接仅检查 TCP 能否建立。最终通不通过仍由原探针交换的 ROS 消息判定。
        with socket.create_connection((host, port), timeout=2, source_address=(IPS["jetson"], 0)):
            print(f"回程检查：{host}:{port} TCP 已连接，等待 ROS 消息回执。", flush=True)
    except (OSError, HTTPException, Error, ValueError) as error:
        print(f"回程检查失败：{phase}；{type(error).__name__} {error}", flush=True)
    return previous


class Exchange:
    def __init__(self):
        self.token = uuid.uuid4().hex
        self.peer = None
        self.acknowledged = False
        self.lock = threading.Lock()

    def receive(self, message):
        fields = message.data.split()
        if len(fields) != 2:
            return
        peer, echo = fields
        if peer == self.token or len(peer) != 32 or any(c not in "0123456789abcdef" for c in peer):
            return
        with self.lock:
            # 对端重启会换随机值，之前的回执不能用于本轮。只有原样回传自己的值才算双向。
            if self.peer != peer:
                self.peer, self.acknowledged = peer, False
            if echo == self.token:
                self.acknowledged = True

    def state(self):
        with self.lock:
            return self.peer, self.acknowledged


def run(role):
    other = "wsl" if role == "jetson" else "jetson"
    # WSL 的 .77.2 是待验证的对外通告地址，监听方式由 ROS 决定，不修改 WSL 网卡。
    os.environ.update(ROS_MASTER_URI=MASTER, ROS_IP=IPS[role])
    for variable in ("ROS_HOSTNAME", "ROS_IPV6", "ROS_NAMESPACE"):
        os.environ.pop(variable, None)
    import rospy
    from std_msgs.msg import String

    print(f"{role}：master={MASTER}，本端通告地址={IPS[role]}", flush=True)
    wait_master()
    rospy.init_node("wired_check_" + role, anonymous=True, disable_rostime=True, disable_rosout=True)
    exchange = Exchange()
    pub = rospy.Publisher(TOPIC + role, String, queue_size=1, latch=False)
    sub = rospy.Subscriber(TOPIC + other, String, exchange.receive, queue_size=1)
    print(f"节点地址：{rospy.get_node_uri()}，本轮随机值：{exchange.token}", flush=True)
    print(f"等待 {other}……", flush=True)
    start = time.monotonic()
    duration = 900 if role == "jetson" else 45
    peer_seen = passed_at = None
    next_status = start + 10
    checked_wsl, next_check = None, start + 2
    while not rospy.is_shutdown():
        now = time.monotonic()
        peer, confirmed = exchange.state()
        pub.publish(String(data=f"{exchange.token} {peer or '-'}"))
        if peer != peer_seen:
            print(f"收到 {other} 的随机值 {peer}，正在通过 ROS 回传。", flush=True)
            peer_seen, passed_at = peer, None
        if confirmed and passed_at is None:
            print(f"PASS {role}：收到 {other} 原样回传的 {exchange.token}，ROS 消息已双向通过。", flush=True)
            passed_at = now
        # 多发几次回执，让对端也能独立验收，然后 Jetson 才关闭测试 master。
        if passed_at is not None:
            if now - passed_at >= (4 if role == "jetson" else 2):
                return 0
        elif now - start >= duration:
            print(f"未通过：{'已收到对端消息，但未收到本轮回执' if peer else '未收到对端测试消息'}。", flush=True)
            return 1
        if now >= next_status:
            print(f"等待中：发布连接 {pub.get_num_connections()}，订阅连接 {sub.get_num_connections()}，"
                  f"收到对端消息={'是' if peer else '否'}。", flush=True)
            next_status = now + (30 if role == "jetson" else 10)
        if role == "jetson" and not confirmed and now >= next_check:
            checked_wsl = check_wsl_return(checked_wsl)
            next_check = time.monotonic() + 3
        time.sleep(.25)
    return 0 if passed_at is not None else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=IPS)
    sys.exit(run(parser.parse_args().role))
