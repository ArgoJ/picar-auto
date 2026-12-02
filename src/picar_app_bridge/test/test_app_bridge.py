#!/usr/bin/env python3
"""End-to-End Tests fuer picar_app_bridge (HTTP /health, MJPEG Streams, WebSocket Steuerung & Safety)."""
import base64
import json
import os
import signal
import socket
import struct
import subprocess
import time
import urllib.request

import cv2
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, CompressedImage, Image, Range
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger


@pytest.fixture(scope='module')
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def stop_proc(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def ws_connect(port: int) -> socket.socket:
    sock = socket.create_connection(('127.0.0.1', port), timeout=3.0)
    key = base64.b64encode(os.urandom(16)).decode('ascii')
    req = (
        'GET /ws HTTP/1.1\r\n'
        f'Host: 127.0.0.1:{port}\r\n'
        'Upgrade: websocket\r\nConnection: Upgrade\r\n'
        f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n'
    )
    sock.sendall(req.encode('ascii'))
    resp = b''
    while b'\r\n\r\n' not in resp:
        resp += sock.recv(1024)
    assert b'101 Switching Protocols' in resp
    return sock


def ws_send_json(sock: socket.socket, obj: dict) -> None:
    payload = json.dumps(obj).encode('utf-8')
    mask = os.urandom(4)
    header = bytearray([0x81])
    n = len(payload)
    if n < 126:
        header.append(0x80 | n)
    else:
        header.append(0x80 | 126)
        header.extend(struct.pack('!H', n))
    header.extend(mask)
    masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
    sock.sendall(bytes(header) + masked)


def ws_recv_json(sock: socket.socket) -> dict:
    def exact(n: int) -> bytes:
        buf = b''
        while len(buf) < n:
            chunk = sock.recv(n - len(buf))
            assert chunk, 'WebSocket geschlossen'
            buf += chunk
        return buf

    hdr = exact(2)
    length = hdr[1] & 0x7F
    if length == 126:
        length = struct.unpack('!H', exact(2))[0]
    elif length == 127:
        length = struct.unpack('!Q', exact(8))[0]
    data = exact(length)
    return json.loads(data.decode('utf-8'))


def test_app_bridge_streams_and_control(ros_context):
    port = 18089
    proc = subprocess.Popen(
        ['ros2', 'run', 'picar_app_bridge', 'app_bridge_node', '--ros-args', '-p', f'port:={port}'],
        start_new_session=True,
    )
    node = Node('test_app_bridge_ros')
    cmds, brakes, arm_twists, stops, beeps = [], [], [], [], []
    ws_service_calls = []

    node.create_subscription(Twist, '/cmd_vel_raw', cmds.append, 20)
    node.create_subscription(Bool, '/picar/brake', brakes.append, 20)
    node.create_subscription(TwistStamped, '/picar/arm/cmd_twist', arm_twists.append, 20)
    node.create_subscription(Bool, '/picar/motor/stop', stops.append, 20)
    node.create_subscription(Int32, '/picar/buzzer/beep', beeps.append, 20)
    node.create_service(
        Trigger, '/picar/ws2812/next_mode',
        lambda _req, res: (ws_service_calls.append(1), setattr(res, 'success', True),
                           setattr(res, 'message', 'WS2812 Modus: normal'), res)[-1],
    )

    pub_front = node.create_publisher(Image, '/camera/image_raw', 2)
    pub_arm = node.create_publisher(CompressedImage, '/arm_camera/image_raw/compressed', 2)
    pub_bat = node.create_publisher(BatteryState, '/picar/battery/state', 10)
    pub_rng = node.create_publisher(Range, '/picar/ultrasonic/range', 10)
    pub_ws_state = node.create_publisher(String, '/picar/ws2812/status', 10)

    try:
        # 1. Warten bis HTTP /health erreichbar ist
        end = time.time() + 6.0
        health = None
        while time.time() < end:
            try:
                with urllib.request.urlopen(f'http://127.0.0.1:{port}/health', timeout=1.0) as r:
                    health = json.loads(r.read().decode('utf-8'))
                    break
            except Exception:
                time.sleep(0.1)
        assert health and health['ok'] is True

        # 2. Kamera-Bilder und Telemetrie publizieren
        bgr = np.full((60, 80, 3), (0, 200, 50), dtype=np.uint8)
        raw_img = Image()
        raw_img.width, raw_img.height, raw_img.step = 80, 60, 80 * 3
        raw_img.encoding = 'bgr8'
        raw_img.data = bgr.tobytes()

        ok, enc = cv2.imencode('.jpg', bgr)
        assert ok
        comp_img = CompressedImage()
        comp_img.format = 'jpeg'
        comp_img.data = enc.tobytes()

        bat = BatteryState()
        bat.voltage, bat.percentage = 7.85, 0.74
        rng = Range()
        rng.range = 0.42

        for _ in range(10):
            pub_front.publish(raw_img)
            pub_arm.publish(comp_img)
            pub_bat.publish(bat)
            pub_rng.publish(rng)
            pub_ws_state.publish(String(data='police'))
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)

        # 3. Snapshots + MJPEG Stream fuer beide Kameras pruefen
        for cam in ('front', 'arm'):
            with urllib.request.urlopen(f'http://127.0.0.1:{port}/snapshot/{cam}', timeout=2.0) as r:
                jpg = r.read()
                assert jpg[:2] == b'\xff\xd8' and jpg[-2:] == b'\xff\xd9'

        with urllib.request.urlopen(f'http://127.0.0.1:{port}/stream/arm', timeout=2.0) as r:
            chunk = r.read(256)
            assert b'--picarframe' in chunk and b'image/jpeg' in chunk

        # 4. WebSocket verbinden: Telemetrie empfangen & Befehle senden
        ws = ws_connect(port)
        try:
            telem = ws_recv_json(ws)
            assert telem['type'] == 'telemetry'
            assert telem['battery_v'] == pytest.approx(7.85, abs=0.05)
            assert telem['distance_m'] == pytest.approx(0.42, abs=0.02)
            assert telem['ws2812'] == 'police'
            assert telem['front_cam_ok'] is True and telem['arm_cam_ok'] is True

            ws_send_json(ws, {'type': 'drive', 'linear': 0.6, 'angular': -0.4})
            ws_send_json(ws, {'type': 'brake', 'active': True})
            ws_send_json(ws, {'type': 'arm', 'r': 1.0, 'phi': -0.5, 'z': 0.5})
            ws_send_json(ws, {'type': 'action', 'name': 'ws2812_next'})
            ws_send_json(ws, {'type': 'action', 'name': 'buzzer_beep'})

            end = time.time() + 2.0
            while time.time() < end and not (cmds and brakes and arm_twists and ws_service_calls and beeps):
                rclpy.spin_once(node, timeout_sec=0.02)
            assert cmds[-1].linear.x == pytest.approx(0.6, abs=0.01)
            assert cmds[-1].angular.z == pytest.approx(-0.4, abs=0.01)
            assert brakes[-1].data is True
            assert arm_twists[-1].twist.linear.x == pytest.approx(0.15, abs=0.01)
            assert len(ws_service_calls) == 1
            assert beeps[-1].data == 150
        finally:
            ws.close()

        # 5. Nach Disconnect muss Safety-Stop (linear=0 & brake=False) kommen
        end = time.time() + 1.5
        while time.time() < end and (cmds[-1].linear.x != 0.0 or brakes[-1].data is not False):
            rclpy.spin_once(node, timeout_sec=0.02)
        assert cmds[-1].linear.x == 0.0
        assert brakes[-1].data is False
    finally:
        node.destroy_node()
        stop_proc(proc)
