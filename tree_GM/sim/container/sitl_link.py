"""本机 ArduCopter SITL 的 MAVLink 连接，使用本次固件生成的协议。"""
import select
import socket
import time

import sitl_mav as mav


class SitlLink:
    def __init__(self):
        self.sock = None
        self.retry_at = 0.0
        self.reset()

    def reset(self):
        if self.sock is not None:
            self.sock.close()
        self.sock = self.codec = self.system = None
        self.samples = {}
        self.mode = None
        self.armed = False
        self.altitude = None
        self.ekf_flags = 0
        self.notice = ""
        self.acks = {}
        self.yaw_rate = 0.0
        self.last_heartbeat = self.last_request = float("-inf")

    def write(self, data):
        self.sock.sendall(data)

    def poll(self, now):
        wall = time.monotonic()
        if self.sock is None:
            if wall < self.retry_at:
                return
            self.retry_at = wall + 1.0
            try:
                self.sock = socket.create_connection(("127.0.0.1", 5760), timeout=0.1)
            except OSError:
                return
            self.codec = mav.MAVLink(self, srcSystem=255, srcComponent=mav.MAV_COMP_ID_MISSIONPLANNER)
            self.codec.robust_parsing = True
        for _ in range(16):
            if not select.select([self.sock], [], [], 0)[0]:
                break
            data = self.sock.recv(32768)
            if not data:
                raise ConnectionError("SITL 已断开")
            for msg in self.codec.parse_buffer(data) or ():
                self.receive(msg, now)
        if now - self.last_heartbeat >= 1:
            self.codec.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.last_heartbeat = now
        if self.system and now - self.last_request >= 3 and not all(
                self.fresh(k, now) for k in ("SIMSTATE", "EKF_STATUS_REPORT", "GLOBAL_POSITION_INT")):
            self.codec.request_data_stream_send(self.system, mav.MAV_COMP_ID_AUTOPILOT1,
                                                mav.MAV_DATA_STREAM_ALL, 5, 1)
            self.last_request = now

    def receive(self, msg, now):
        kind = msg.get_type()
        if msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
            return
        if kind == "HEARTBEAT":
            if msg.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA or msg.type != mav.MAV_TYPE_QUADROTOR:
                return
            if self.system is None:
                self.system = msg.get_srcSystem()
        if self.system is None or msg.get_srcSystem() != self.system:
            return
        self.samples[kind] = now
        if kind == "HEARTBEAT":
            self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            self.mode = msg.custom_mode
        elif kind == "GLOBAL_POSITION_INT":
            self.altitude = msg.relative_alt * 0.001
        elif kind == "EKF_STATUS_REPORT":
            self.ekf_flags = msg.flags
        elif kind == "COMMAND_ACK" and msg.target_system in (0, 255):
            self.acks[msg.command] = msg.result
        elif kind == "STATUSTEXT" and msg.severity <= mav.MAV_SEVERITY_WARNING:
            self.notice = msg.text

    def fresh(self, kind, now):
        return kind in self.samples and 0 <= now - self.samples[kind] <= 3.0

    def verified(self, now):
        # SIMSTATE 由 ArduPilot 的仿真后端发送；同一连接、同一飞控的心跳和仿真回报均须有效。
        return self.fresh("HEARTBEAT", now) and self.fresh("SIMSTATE", now)

    def command(self, now, cmd, *values):
        if not self.verified(now):
            raise ConnectionError("等待本机 SITL 身份确认")
        self.acks.pop(cmd, None)
        self.codec.command_long_send(self.system, mav.MAV_COMP_ID_AUTOPILOT1, cmd, 0,
                                     *(list(values) + [0.] * (7 - len(values))))

    def velocity(self, now, forward=0., right=0., down=0.):
        if not self.verified(now):
            raise ConnectionError("SITL 遥测过期")
        # 速度使用水平机首前/右/下，偏航角速度取零，忽略位置、加速度和绝对航向。
        mask = (mav.POSITION_TARGET_TYPEMASK_X_IGNORE | mav.POSITION_TARGET_TYPEMASK_Y_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_Z_IGNORE | mav.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_AY_IGNORE | mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE)
        self.codec.set_position_target_local_ned_send(int(now * 1000) & 0xffffffff, self.system, 1,
                                                       mav.MAV_FRAME_BODY_NED, mask, 0, 0, 0,
                                                       forward, right, down, 0, 0, 0, 0, self.yaw_rate)
