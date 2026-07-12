#!/usr/bin/env python3
"""Jetson-local gateway for the Unitree server and A8 camera."""

import json
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from urllib.parse import urlparse

import websocket


WS_URL = os.environ.get("UNITREE_ROBOT_WS_URL", "ws://127.0.0.1/ws/robot?deviceId=robot01&token=change-me")
STATE_DIR = Path(os.environ.get("UNITREE_STATE_DIR", "/var/lib/unitree-agent"))
GIMBAL_IP = os.environ.get("UNITREE_A8_GIMBAL_IP", "192.168.144.25")
GIMBAL_PORT = int(os.environ.get("UNITREE_A8_GIMBAL_PORT", "37260"))
A8_IFACE = os.environ.get("UNITREE_A8_IFACE", "eno1")
A8_RTSP_URL = os.environ.get("UNITREE_A8_RTSP_URL", "rtsp://192.168.144.25:8554/main.264")
STATUS_INTERVAL = float(os.environ.get("UNITREE_STATUS_INTERVAL_SECONDS", "5"))
GIMBAL_WATCHDOG = float(os.environ.get("UNITREE_A8_GIMBAL_WATCHDOG_SECONDS", "0.22"))
DRIVE_WATCHDOG = float(os.environ.get("UNITREE_DRIVE_WATCHDOG_SECONDS", "0.3"))
STREAM_STALL_SECONDS = float(os.environ.get("UNITREE_STREAM_STALL_SECONDS", "15"))
STREAM_TRANSCODE = os.environ.get("UNITREE_STREAM_TRANSCODE", "0") == "1"
STREAM_PROFILE = os.environ.get("UNITREE_STREAM_PROFILE", "1080p25")


def publish_rtsp_url():
    explicit = os.environ.get("UNITREE_PUBLISH_RTSP_URL")
    if explicit:
        return explicit
    host = urlparse(WS_URL).hostname or "127.0.0.1"
    return f"rtsp://{host}:8554/robot01"


PUBLISH_RTSP_URL = publish_rtsp_url()
PROFILES = {
    "720p25": (1280, 720),
    "1080p25": (1920, 1080),
    "2k25": (2560, 1440),
    "4k25": (3840, 2160),
}


def log(message):
    print(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {message}", flush=True)


def clamp(value, minimum=-100, maximum=100):
    try:
        return max(minimum, min(maximum, int(value)))
    except (TypeError, ValueError):
        return 0


def crc16_ccitt(data):
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class SiyiClient:
    CMD_GIMBAL_ROTATION = 0x07
    CMD_CENTER = 0x08
    CMD_ZOOM = 0x05

    def __init__(self, host=GIMBAL_IP, port=GIMBAL_PORT):
        self.host, self.port = host, port
        self.sequence = 0
        self.move_deadline = 0.0

    def frame(self, command, payload=b"", ack=True):
        sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0xFFFF
        raw = bytearray(b"\x55\x66")
        raw.append(0x01 if ack else 0x00)
        raw.extend(struct.pack("<H", len(payload)))
        raw.extend(struct.pack("<H", sequence))
        raw.append(command)
        raw.extend(payload)
        raw.extend(struct.pack("<H", crc16_ccitt(bytes(raw))))
        return bytes(raw)

    def send(self, command, payload=b"", ack=True):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.settimeout(0.25)
                sock.sendto(self.frame(command, payload, ack), (self.host, self.port))
                if not ack:
                    return True, "sent"
                response, _ = sock.recvfrom(1024)
                return bool(response), "ack" if response else "empty A8 response"
        except OSError as exc:
            return False, f"A8 UDP error: {exc}"

    def move(self, yaw, pitch):
        yaw, pitch = clamp(yaw), clamp(pitch)
        ok, message = self.send(self.CMD_GIMBAL_ROTATION, struct.pack("bb", yaw, pitch), ack=False)
        if ok and (yaw or pitch):
            self.move_deadline = time.monotonic() + GIMBAL_WATCHDOG
        return ok, message

    def stop(self):
        self.move_deadline = 0.0
        return self.send(self.CMD_GIMBAL_ROTATION, b"\x00\x00", ack=False)

    def center(self):
        self.move_deadline = 0.0
        return self.send(self.CMD_CENTER, b"\x01")

    def zoom(self, direction):
        values = {"in": 1, "out": -1, "stop": 0}
        if direction not in values:
            return False, "camera_zoom direction must be in, out, or stop"
        return self.send(self.CMD_ZOOM, struct.pack("b", values[direction]), ack=False)

    def tick(self):
        if self.move_deadline and time.monotonic() >= self.move_deadline:
            self.stop()


class LocalRosPublisher:
    """Publishes the existing host-local Int32 command topic from the container."""

    def __init__(self):
        self.node = None
        self.publisher = None
        self.error = ""
        self.lock = threading.Lock()

    def start(self):
        try:
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import Int32
            rclpy.init(args=None)
            self.node = Node("unitree_robot_agent")
            self.publisher = self.node.create_publisher(Int32, "/app_publish", 10)
            self._rclpy, self._message_type = rclpy, Int32
            return True
        except Exception as exc:
            self.error = str(exc)
            return False

    def publish(self, command):
        if self.publisher is None:
            return False, self.error or "ROS2 publisher is unavailable"
        try:
            message = self._message_type()
            message.data = int(command)
            with self.lock:
                self.publisher.publish(message)
            return True, f"published /app_publish={command}"
        except Exception as exc:
            self.error = str(exc)
            return False, self.error

    def status(self):
        return {"enabled": True, "online": self.publisher is not None, "state": "local" if self.publisher else "unavailable", "topic": "/app_publish", "lastError": self.error}

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
        if getattr(self, "_rclpy", None) is not None:
            self._rclpy.shutdown()


class DriveController:
    def __init__(self):
        self.moving, self.deadline = False, 0.0
        self.last = {"vx": 0, "vy": 0, "yawRate": 0, "speedMode": "normal"}

    def move(self, vx, vy, yaw_rate, speed_mode="normal"):
        self.last = {"vx": clamp(vx), "vy": clamp(vy), "yawRate": clamp(yaw_rate), "speedMode": str(speed_mode)}
        self.moving = any((self.last["vx"], self.last["vy"], self.last["yawRate"]))
        self.deadline = time.monotonic() + DRIVE_WATCHDOG if self.moving else 0.0
        return True, f"drive dry-run {self.last}"

    def stop(self):
        self.moving, self.deadline = False, 0.0
        self.last.update(vx=0, vy=0, yawRate=0)
        return True, "drive stop dry-run"

    def tick(self):
        if self.moving and time.monotonic() >= self.deadline:
            self.stop()

    def status(self):
        return {"backend": "dry-run", "dryRun": True, "moving": self.moving, "lastCommand": self.last}


class TaskController:
    def __init__(self, ros):
        self.ros, self.state, self.route = ros, "idle", None

    def command(self, value, state, route=None):
        ok, message = self.ros.publish(value)
        if ok:
            self.state, self.route = state, route
        return ok, message

    def startup(self): return self.command(1, "started")
    def begin(self, route):
        if route not in ("blue", "yellow"):
            return False, "begin route must be blue or yellow"
        return self.command(2, "explaining", route)
    def home(self): return self.command(3, "returning_home")
    def shutdown(self): return self.command(4, "shutdown_requested")
    def pause(self): return self.command(5, "paused", self.route)
    def resume(self): return self.command(6, "explaining", self.route)
    def status(self): return {"backend": "ros2-local-app-publish", "dryRun": False, "state": self.state, "route": self.route}


class StreamController:
    def __init__(self):
        self.process, self.desired, self.last_error = None, False, ""
        self.profile = STREAM_PROFILE if STREAM_PROFILE in PROFILES else "1080p25"

    def command(self):
        width, height = PROFILES[self.profile]
        base = ["ffmpeg", "-nostdin", "-hide_banner", "-fflags", "nobuffer", "-flags", "low_delay", "-rtsp_transport", "tcp", "-i", A8_RTSP_URL, "-an"]
        if STREAM_TRANSCODE and self.profile != "4k25":
            base += ["-vf", f"fps=25,scale={width}:{height}:force_original_aspect_ratio=decrease,pad={width}:{height}:(ow-iw)/2:(oh-ih)/2", "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency", "-pix_fmt", "yuv420p", "-g", "25"]
        else:
            base += ["-c:v", "copy"]
        return base + ["-muxdelay", "0", "-muxpreload", "0", "-f", "rtsp", "-rtsp_transport", "tcp", PUBLISH_RTSP_URL]

    def start(self):
        self.desired = True
        if self.process and self.process.poll() is None:
            return True, "stream already running"
        STATE_DIR.mkdir(parents=True, exist_ok=True)
        log_file = open(STATE_DIR / "ffmpeg.log", "ab", buffering=0)
        try:
            self.process = subprocess.Popen(self.command(), stdout=log_file, stderr=subprocess.STDOUT, start_new_session=True)
            (STATE_DIR / "ffmpeg.pid").write_text(str(self.process.pid))
            return True, f"stream started pid={self.process.pid}"
        except OSError as exc:
            self.last_error = str(exc)
            return False, self.last_error

    def stop(self):
        self.desired = False
        if not self.process or self.process.poll() is not None:
            return True, "stream already stopped"
        self.process.terminate()
        return True, "stream stop requested"

    def tick(self):
        if self.desired and self.process and self.process.poll() is not None:
            self.last_error = f"ffmpeg exited {self.process.returncode}; restarting"
            self.process = None
            time.sleep(min(STREAM_STALL_SECONDS, 1))
            self.start()

    def status(self):
        return {"running": bool(self.process and self.process.poll() is None), "pid": self.process.pid if self.process else None, "profile": self.profile, "lastError": self.last_error}


class RobotAgent:
    def __init__(self, ros, stream):
        self.ros, self.stream = ros, stream
        self.gimbal, self.drive, self.task = SiyiClient(), DriveController(), TaskController(ros)
        self.ws, self.ws_lock = None, threading.Lock()

    def send(self, payload):
        with self.ws_lock:
            if self.ws and self.ws.sock and self.ws.sock.connected:
                self.ws.send(json.dumps(payload))

    def status(self):
        link = Path(f"/sys/class/net/{A8_IFACE}/carrier").read_text().strip() == "1" if Path(f"/sys/class/net/{A8_IFACE}/carrier").exists() else False
        return {"a8": {"iface": A8_IFACE, "ip": GIMBAL_IP, "link": link, "state": "online" if link else "link-down"}, "drive": self.drive.status(), "task": self.task.status(), "jetson": self.ros.status(), "stream": self.stream.status()}

    def handle(self, _, raw):
        try:
            payload = json.loads(raw)
        except json.JSONDecodeError:
            return
        request_id, args = payload.get("requestId", ""), payload.get("args") or {}
        if payload.get("type") == "stream_control":
            ok, message = self.stream.start() if payload.get("action") == "start_stream" else self.stream.stop() if payload.get("action") == "stop_stream" else (False, "unknown stream action")
        elif payload.get("type") == "command":
            action = payload.get("action")
            actions = {
                "drive_move": lambda: self.drive.move(args.get("vx"), args.get("vy"), args.get("yawRate"), args.get("speedMode", "normal")),
                "drive_stop": self.drive.stop, "gimbal_move": lambda: self.gimbal.move(args.get("yawSpeed"), args.get("pitchSpeed")),
                "gimbal_stop": self.gimbal.stop, "gimbal_center": self.gimbal.center, "camera_zoom": lambda: self.gimbal.zoom(args.get("direction")),
                "startup": self.task.startup, "shutdown": self.task.shutdown, "home": self.task.home, "pause": self.task.pause, "resume": self.task.resume, "begin": lambda: self.task.begin(args.get("route")),
            }
            ok, message = actions[action]() if action in actions else (False, f"unsupported command action: {action}")
        else:
            return
        if not payload.get("noAck"):
            self.send({"type": "ack", "requestId": request_id, "ok": ok, "message": message})

    def run(self):
        while True:
            self.ws = websocket.WebSocketApp(WS_URL, on_message=self.handle, on_open=lambda _: log("robot websocket connected"), on_error=lambda _, err: log(f"websocket error: {err}"))
            thread = threading.Thread(target=self.ws.run_forever, kwargs={"ping_interval": 20, "ping_timeout": 10}, daemon=True)
            thread.start()
            while thread.is_alive():
                self.gimbal.tick(); self.drive.tick(); self.stream.tick()
                self.send({"type": "status", "status": self.status()})
                time.sleep(STATUS_INTERVAL)
            time.sleep(5)


def self_test():
    assert crc16_ccitt(b"123456789") == 0x31C3
    assert clamp(140) == 100 and clamp("bad") == 0
    client = SiyiClient()
    assert client.frame(client.CMD_CENTER, b"\x01").startswith(b"\x55\x66")
    class FakeRos:
        def publish(self, value): return True, f"published {value}"
    task = TaskController(FakeRos())
    assert task.startup()[0] and task.begin("blue")[0] and task.home()[0] and task.shutdown()[0] and task.pause()[0] and task.resume()[0]
    assert not task.begin("invalid")[0]
    log("self-test passed")


def main():
    if "--self-test" in sys.argv:
        self_test(); return
    ros = LocalRosPublisher()
    if not ros.start():
        raise RuntimeError(f"unable to start local ROS2 publisher: {ros.error}")
    try:
        RobotAgent(ros, StreamController()).run()
    finally:
        ros.close()


if __name__ == "__main__":
    main()
