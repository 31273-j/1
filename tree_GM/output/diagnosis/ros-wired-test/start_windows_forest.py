"""在 WSL 启动原项目树林与机体，通过 SSH 将 Gazebo ROS 端口送到 Jetson。"""
import argparse
import contextlib
import hashlib
import json
import os
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import sys
import tarfile
import tempfile
import time
from urllib.parse import urlsplit

import ground_check as check


BASE = Path(__file__).resolve().parent
ROOT = Path(check.ROOT)
DEST = "nvidia@" + check.BOARD


def wait_for(operation, seconds, description, alive):
    deadline = time.monotonic() + seconds
    error = "尚未就绪"
    while alive() and time.monotonic() < deadline:
        try:
            value = operation()
            if value is not None:
                return value
        except Exception as exc:
            error = str(exc)
        time.sleep(.5)
    raise RuntimeError(f"{description}失败：{error}")


def board_master():
    # 专用端口空闲才创建 master，退出只收回这个子进程。
    uri = f"http://{check.BOARD}:11321"
    try:
        with socket.socket() as sock:
            sock.bind(("0.0.0.0", 11321))
    except OSError as exc:
        raise RuntimeError(f"11321 已被占用或不可监听，请先结束旧仿真：{exc}")
    os.environ.update(ROS_MASTER_URI=uri, ROS_IP=check.BOARD)
    for name in ("ROS_HOSTNAME", "ROS_IPV6", "ROS_NAMESPACE"):
        os.environ.pop(name, None)
    run = Path(tempfile.mkdtemp(prefix="windows-forest-", dir=BASE))
    os.environ.update(ROS_HOME=str(run), ROS_LOG_DIR=str(run / "roslog"))
    with (run / "master.log").open("w") as log:
        child = subprocess.Popen(["roscore", "-p", "11321"], stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        def stop(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGHUP, stop)
        try:
            identity = wait_for(lambda: check.graph(uri)[0], 20, "Jetson master 启动", lambda: child.poll() is None)
            with check.ServerProxy(uri, transport=check.TimedTransport()) as master:
                check.call(master, "setParam", "/use_sim_time", True)
            print("READY " + json.dumps({"identity": identity, "log": str(run / "master.log")}), flush=True)
            import select
            # SSH 调用方持有标准输入。断线或主动关闭输入时，立刻收回本入口创建的 master。
            while child.poll() is None:
                if select.select([sys.stdin], [], [], .5)[0] and os.read(sys.stdin.fileno(), 1) == b"":
                    break
        except KeyboardInterrupt:
            pass
        finally:
            stop_process(child)


def stop_process(child):
    if child is None or child.poll() is not None:
        return
    # 只终止本入口创建的进程组，先给 ROS 正常注销和日志收尾的时间。
    try:
        os.killpg(child.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        child.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGTERM)
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()


def close_old_gazebo():
    servers, clients = [], []
    for path in Path("/proc").glob("[0-9]*/comm"):
        try:
            if path.parent.stat().st_uid != os.getuid():
                continue
            name = path.read_text().strip()
            if name == "gzserver":
                servers.append(int(path.parent.name))
            elif name == "gzclient":
                clients.append(int(path.parent.name))
        except OSError:
            continue
    if len(servers) > 1 or len(clients) > 1:
        raise RuntimeError("当前 WSL 有多份 Gazebo，请先关闭多余窗口，再启动本入口。")
    # 用户已授权重启当前窗口。只向本用户、已识别的 Gazebo PID 发信号。
    for pid in clients + servers:
        print(f"结束旧 Gazebo 进程 {pid}", flush=True)
        with contextlib.suppress(ProcessLookupError):
            os.kill(pid, signal.SIGINT)
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        remaining = [pid for pid in clients + servers if Path(f"/proc/{pid}").exists()]
        if not remaining:
            return
        time.sleep(.3)
    if clients or servers:
        raise RuntimeError("旧 Gazebo 尚未退出，请关闭旧窗口后重新启动。")


def ensure_plugins(project):
    import glob
    directories = os.environ.get("GAZEBO_PLUGIN_PATH", "").split(":") + [
        "/opt/ros/noetic/lib", "/usr/local/lib", "/usr/lib/x86_64-linux-gnu",
        "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins"]
    # 已有仿真环境可能把 Classic 飞控插件放在自定义目录，通过原进程映射补充查找。
    for p in Path("/proc").glob("[0-9]*/maps"):
        try:
            if (p.parent / "comm").read_text().strip() == "gzserver":
                for row in p.read_text().splitlines():
                    if row.endswith("/libArduPilotPlugin.so"):
                        directories.append(str(Path(row.split()[-1]).parent))
        except OSError:
            continue
    for filename in ("libgazebo_ros_camera.so", "libgazebo_ros_depth_camera.so",
                     "libgazebo_ros_imu_sensor.so", "libLiftDragPlugin.so"):
        if not any(d and (Path(d) / filename).is_file() for d in directories):
            raise RuntimeError(f"WSL 缺少 {filename}，需要先补齐对应 Gazebo/ROS 插件。")
    plugin = next((Path(d) / "libArduPilotPlugin.so" for d in directories
                   if d and (Path(d) / "libArduPilotPlugin.so").is_file()), None)
    if plugin is None:
        # 只用项目自带的固定版本源码，在 WSL 编译本机架构；缺开发依赖时退出报告。
        archive, = glob.glob(str(project / "sim/container/gazebo-plugin-*.tar.gz"))
        digest = hashlib.sha256(Path(archive).read_bytes()).hexdigest()
        source = Path.home() / ".cache/tree_gm" / ("classic-plugin-" + digest)
        source.mkdir(parents=True, exist_ok=True)
        plugin = source / "build/libArduPilotPlugin.so"
        if not plugin.is_file():
            subprocess.run(["tar", "-xzf", archive, "-C", str(source)], check=True)
            print("正在编译 WSL 架构的 Classic 飞控插件。", flush=True)
            subprocess.run(["cmake", "-S", str(source), "-B", str(source / "build"),
                            "-DCMAKE_BUILD_TYPE=Release"], check=True)
            subprocess.run(["cmake", "--build", str(source / "build"), "--target", "ArduPilotPlugin",
                            "--parallel", "2"], check=True)
    directories.insert(0, str(plugin.parent))
    return ":".join(d for d in dict.fromkeys(directories) if d)


def wsl_start():
    run = Path(tempfile.mkdtemp(prefix="tree-gm-forest-", dir=Path.home()))
    socket_path = str(run / "ssh-control")
    options = ["-o", "ControlPath=" + socket_path, "-o", "ConnectTimeout=8",
               "-o", "ServerAliveInterval=10", "-o", "ServerAliveCountMax=3"]
    ssh = ["ssh", *options]
    connection = master = launch = None
    print(f"本轮 WSL 日志：{run}", flush=True)
    failure = None
    try:
        # SSH 复用同一条认证连接。后续拷贝、master 生命周期及端口转发共用该连接。
        connection = subprocess.Popen([*ssh, "-M", "-N", "-o", "ControlMaster=yes", DEST],
                                      start_new_session=True)
        def authenticated():
            test = subprocess.run([*ssh, "-O", "check", DEST], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return True if test.returncode == 0 else None
        wait_for(authenticated, 120, "SSH 登录", lambda: connection.poll() is None)
        files = "sim/forest sim/models sim/two_poles.world sim/container/gazebo-plugin-*.tar.gz launch/fusion_sim.launch"
        command = f"cd {shlex.quote(str(ROOT))} && tar -czf - {files}"
        archive = run / "project.tar.gz"
        with archive.open("wb") as out:
            subprocess.run([*ssh, DEST, command], stdout=out, check=True)
        # 包来自本项目。限定普通文件和目录，禁止链接及越界路径写入。
        project = run / "project"
        project.mkdir()
        with tarfile.open(archive) as bundle:
            for member in bundle.getmembers():
                target = (project / member.name).resolve()
                if project not in target.parents or not (member.isfile() or member.isdir()):
                    raise RuntimeError(f"场景包包含不支持的条目 {member.name}")
            bundle.extractall(project)
        plugin_path = ensure_plugins(project)
        master_command = (f"source {ROOT}/openvins_ws/devel/setup.bash && exec /usr/bin/python3 -u "
                          f"{ROOT}/{check.REL}/start_windows_forest.py --board-master")
        # 该 SSH 子进程持有板端 master，关闭入口时由信号正常结束。
        master = subprocess.Popen([*ssh, DEST, "bash -c " + shlex.quote(master_command)],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None, text=True,
                                  start_new_session=True)
        import select
        def ready():
            if select.select([master.stdout], [], [], .1)[0]:
                line = master.stdout.readline().strip()
                print("Jetson：" + line, flush=True)
                if line.startswith("READY "):
                    return json.loads(line[6:])
            return None
        wait_for(ready, 25, "板端主节点", lambda: master.poll() is None)
        close_old_gazebo()
        env = {k: v for k, v in os.environ.items() if k not in ("ROS_HOSTNAME", "ROS_IPV6", "ROS_NAMESPACE",
                                                              "LIBGL_ALWAYS_SOFTWARE", "__GLX_VENDOR_LIBRARY_NAME")}
        # Gazebo 的 ROS 节点通告回环地址；同号 SSH 回程端口在 Jetson 上原样接通。
        # 两端 ROS 仍交换原始消息，解决 WSL 动态端口无法从物理网卡入站的问题。
        env.update(ROS_MASTER_URI=f"http://{check.BOARD}:11321", ROS_IP="127.0.0.1",
                   GAZEBO_MASTER_URI="http://127.0.0.1:11355", GAZEBO_PLUGIN_PATH=plugin_path,
                   GAZEBO_MODEL_DATABASE_URI="", ROS_HOME=str(run / "ros"))
        world = project / "forest.world"
        subprocess.run([sys.executable, str(project / "sim/forest/prepare_world.py"), str(world),
                        "--forest-passage"], check=True)
        with (run / "gazebo.log").open("w") as log:
            launch = subprocess.Popen(["roslaunch", "--wait", str(project / "launch/fusion_sim.launch"),
                                       "fusion:=false", "forest_passage:=true", "world_file:=" + str(world)],
                                      env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def endpoints():
            with check.ServerProxy(env["ROS_MASTER_URI"], transport=check.TimedTransport()) as graph:
                uri = check.call(graph, "lookupNode", "/gazebo")
            parsed = urlsplit(uri)
            if parsed.hostname != "127.0.0.1" or not parsed.port:
                raise RuntimeError("Gazebo 未按预期通告本地端口：" + uri)
            with check.ServerProxy(uri, transport=check.TimedTransport()) as node:
                protocol, host, port = check.call(node, "requestTopic", "/clock", [["TCPROS"]])
            if protocol != "TCPROS" or host != "127.0.0.1" or not isinstance(port, int):
                raise RuntimeError("Gazebo 返回了非预期的 ROS 数据端点")
            return parsed.port, port
        xml_port, tcp_port = wait_for(endpoints, 90, "Gazebo 原始消息端口", lambda: launch.poll() is None)
        forwards = []
        for port in sorted({xml_port, tcp_port}):
            forwards.extend(["-R", f"127.0.0.1:{port}:127.0.0.1:{port}"])
        subprocess.run([*ssh, "-O", "forward", "-o", "ExitOnForwardFailure=yes", *forwards, DEST], check=True)
        print(f"已接通 Gazebo 节点端口 {xml_port} 和数据端口 {tcp_port}。", flush=True)
        # 等项目机体加载并完成话题注册，再复用现有地面实收检查。
        def sensors():
            _, topics, _ = check.graph(env["ROS_MASTER_URI"])
            return True if all(topics.get(t) == kind for t, kind in check.EXPECTED.values()) else None
        wait_for(sensors, 60, "机体与四路传感器加载（详见 gazebo.log）", lambda: launch.poll() is None)
        result = check.main()
        print("地面验证通过。" if result == 0 else "地面实收未通过，查看板端 ground.log。", flush=True)
        print("树林窗口将保持打开。此轮用于地面数据验证；Ctrl+C 结束本轮。", flush=True)
        while launch.poll() is None and master.poll() is None and connection.poll() is None:
            time.sleep(1)
    except Exception as error:
        failure = str(error)
        raise
    finally:
        stop_process(launch)
        # 启动失败也回存具体错误和 Gazebo 日志末尾，用户只需通知 Jetson 端读取结果。
        if failure and connection is not None and connection.poll() is None:
            log = run / "gazebo.log"
            report = {"error": failure, "wsl_log": str(run),
                      "gazebo_tail": log.read_text(errors="replace")[-12000:] if log.exists() else ""}
            save_command = f"/usr/bin/python3 {ROOT}/{check.REL}/start_windows_forest.py --save-status"
            with contextlib.suppress(OSError, subprocess.SubprocessError):
                subprocess.run([*ssh, DEST, save_command], input=json.dumps(report), text=True, timeout=10,
                               check=False)
        # 先关闭输入，给板端 helper 正常结束自己创建的 roscore，随后再收回 SSH 转发。
        if master is not None:
            with contextlib.suppress(OSError):
                master.stdin.close()
            with contextlib.suppress(subprocess.TimeoutExpired):
                master.wait(timeout=18)
        subprocess.run([*ssh, "-O", "exit", DEST], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        stop_process(master)
        stop_process(connection)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--board-master", action="store_true")
    parser.add_argument("--save-status", action="store_true")
    args = parser.parse_args()
    try:
        if args.save_status:
            report = json.load(sys.stdin)
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", prefix="windows-start-error-",
                                             suffix=".json", dir=BASE, delete=False) as status:
                json.dump(report, status, ensure_ascii=False, indent=2)
                print(f"板端启动错误记录：{status.name}", flush=True)
        elif args.board_master:
            board_master()
        else:
            wsl_start()
    except KeyboardInterrupt:
        print("已结束本轮。", flush=True)
    except Exception as error:
        print(f"启动停止：{error}", file=sys.stderr, flush=True)
        sys.exit(1)
