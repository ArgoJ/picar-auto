#!/usr/bin/env python3
"""
Leichtgewichtige HTTP-MJPEG + RFC-6455-WebSocket Bridge fuer die PiCar Flutter App.
Keine externen pip-Pakete noetig (reine Python-Stdlib + OpenCV/NumPy + rclpy).

Endpunkte (Standard-Port 8080):
  GET /health          -> JSON Status
  GET /stream/front    -> MJPEG Stream von /camera/image_raw (On-Demand JPEG)
  GET /stream/arm      -> MJPEG Stream von /arm_camera/image_raw/compressed (Zero-Copy)
  GET /snapshot/front  -> Einzelbild JPEG Frontkamera
  GET /snapshot/arm    -> Einzelbild JPEG Armkamera
  GET /ws              -> WebSocket fuer Steuerung (drive/brake/arm/action/estop) & Telemetrie
"""

import asyncio
import base64
import hashlib
import json
import struct
import threading
import time
from typing import Dict, Optional, Set, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CompressedImage, Image, Range
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger

WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
MJPEG_BOUNDARY = b'picarframe'


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def encode_raw_image_to_jpeg(msg: Image, quality: int = 72) -> Optional[bytes]:
    """Konvertiert sensor_msgs/Image (bgr8/rgb8/mono8) on-demand in JPEG-Bytes."""
    if msg is None or not msg.data or msg.width == 0 or msg.height == 0:
        return None

    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    try:
        if enc in ('bgr8', 'rgb8'):
            row_bytes = msg.step
            frame = raw.reshape((msg.height, row_bytes))[:, : msg.width * 3]
            frame = frame.reshape((msg.height, msg.width, 3))
            if enc == 'rgb8':
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif enc in ('bgra8', 'rgba8'):
            row_bytes = msg.step
            frame = raw.reshape((msg.height, row_bytes))[:, : msg.width * 4]
            frame = frame.reshape((msg.height, msg.width, 4))
            code = cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR
            frame = cv2.cvtColor(frame, code)
        elif enc == 'mono8':
            frame = raw.reshape((msg.height, msg.step))[:, : msg.width]
        else:
            return None
        ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        return buf.tobytes() if ok else None
    except Exception:
        return None


def build_ws_frame(payload: bytes, opcode: int = 0x1) -> bytes:
    """Erstellt einen unmasked Server->Client RFC-6455 Frame."""
    header = bytearray([0x80 | (opcode & 0x0F)])
    n = len(payload)
    if n < 126:
        header.append(n)
    elif n < 65536:
        header.append(126)
        header.extend(struct.pack('!H', n))
    else:
        header.append(127)
        header.extend(struct.pack('!Q', n))
    return bytes(header) + payload


async def read_ws_frame(reader: asyncio.StreamReader) -> Tuple[Optional[int], bytes]:
    """Liest einen RFC-6455 Frame (Client->Server masked). Gibt (None, b'') bei EOF zurueck."""
    try:
        hdr = await reader.readexactly(2)
    except (asyncio.IncompleteReadError, ConnectionError):
        return None, b''

    opcode = hdr[0] & 0x0F
    masked = (hdr[1] & 0x80) != 0
    length = hdr[1] & 0x7F
    if length == 126:
        length = struct.unpack('!H', await reader.readexactly(2))[0]
    elif length == 127:
        length = struct.unpack('!Q', await reader.readexactly(8))[0]
    if length > 1024 * 1024:
        return None, b''

    mask_key = await reader.readexactly(4) if masked else b''
    data = await reader.readexactly(length) if length > 0 else b''
    if masked and data:
        data = bytes(b ^ mask_key[i & 3] for i, b in enumerate(data))
    return opcode, data


class AppBridgeNode(Node):
    """ROS 2 Bridge Node mit integriertem asyncio HTTP/MJPEG + WebSocket Server."""

    def __init__(self) -> None:
        super().__init__('app_bridge_node')

        self.host = self.declare_parameter('host', '0.0.0.0').value
        self.port = int(self.declare_parameter('port', 8080).value)
        self.cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel_raw').value
        self.front_topic = self.declare_parameter('front_camera_topic', '/camera/image_raw').value
        self.arm_topic = self.declare_parameter('arm_camera_topic', '/arm_camera/image_raw/compressed').value
        self.jpeg_quality = int(clamp(self.declare_parameter('jpeg_quality', 72).value, 25, 95))
        self.max_linear = float(self.declare_parameter('max_linear_speed', 1.0).value)
        self.max_fps = float(clamp(self.declare_parameter('max_stream_fps', 20.0).value, 1.0, 30.0))

        # Kamera-Puffer (On-Demand Encoding fuer Front, Zero-Copy fuer Arm)
        self._cam_lock = threading.Lock()
        self._front_raw: Optional[Image] = None
        self._front_seq = 0
        self._front_jpeg_cache: Tuple[int, Optional[bytes]] = (-1, None)
        self._front_ts = 0.0

        self._arm_jpeg: Optional[bytes] = None
        self._arm_seq = 0
        self._arm_ts = 0.0

        # Telemetrie-Status
        self._state_lock = threading.Lock()
        self._telemetry: Dict[str, object] = {
            'battery_v': None,
            'battery_pct': None,
            'low_battery': False,
            'distance_m': None,
            'abs_state': 'INACTIVE',
            'ws2812': 'off',
            'led_mask': 0,
            'estop': False,
        }

        # Steuerungs-Zustand (sendet nur aktiv, damit BT-Gamepad nicht ueberschrieben wird)
        self._app_driving = False
        self._app_braking = False
        self._last_drive_ts = 0.0

        # ROS 2 Publisher
        self.pub_cmd = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.pub_brake = self.create_publisher(Bool, '/picar/brake', 10)
        self.pub_arm_twist = self.create_publisher(TwistStamped, '/picar/arm/cmd_twist', 10)
        self.pub_stop = self.create_publisher(Bool, '/picar/motor/stop', 10)
        self.pub_beep = self.create_publisher(Int32, '/picar/buzzer/beep', 10)

        # ROS 2 Service-Clients
        self.srv_clients = {
            'ws2812_next': self.create_client(Trigger, '/picar/ws2812/next_mode'),
            'led_toggle': self.create_client(Trigger, '/picar/led/toggle'),
            'gripper_toggle': self.create_client(Trigger, '/gripper/toggle'),
            'arm_home': self.create_client(Trigger, '/picar/arm/home'),
        }

        # ROS 2 Subscriptions
        sensor_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, self.front_topic, self._on_front_img, sensor_qos)
        self.create_subscription(CompressedImage, self.arm_topic, self._on_arm_img, sensor_qos)
        self.create_subscription(BatteryState, '/picar/battery/state', self._on_battery, 10)
        self.create_subscription(Bool, '/picar/battery/low_alarm', self._on_low_bat, 10)
        self.create_subscription(Range, '/picar/ultrasonic/range', self._on_range, 10)
        self.create_subscription(String, '/picar/abs/state', self._on_abs_state, 10)
        self.create_subscription(String, '/picar/ws2812/status', self._on_ws2812_status, 10)
        self.create_subscription(Int32, '/picar/led/status', self._on_led_status, 10)

        # Watchdog fuer App-Fahrbefehle (20 Hz)
        self.create_timer(0.05, self._watchdog_tick)

        # Asyncio HTTP/WS Server in eigenem Thread starten
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._ws_clients: Set[Tuple[asyncio.StreamWriter, asyncio.Lock]] = set()
        self._server_ready = threading.Event()
        self._bound_port = self.port
        self._thread = threading.Thread(target=self._run_server_thread, daemon=True)
        self._thread.start()
        self._server_ready.wait(timeout=5.0)

        self.get_logger().info(
            f'AppBridgeNode aktiv auf http://{self.host}:{self._bound_port} '
            f'(cmd_vel={self.cmd_vel_topic}, front={self.front_topic}, arm={self.arm_topic})'
        )

    # ------------------------------------------------------------------
    # ROS 2 Callbacks
    # ------------------------------------------------------------------
    def _on_front_img(self, msg: Image) -> None:
        with self._cam_lock:
            self._front_raw = msg
            self._front_seq += 1
            self._front_ts = time.monotonic()

    def _on_arm_img(self, msg: CompressedImage) -> None:
        if not msg.data:
            return
        with self._cam_lock:
            self._arm_jpeg = bytes(msg.data)
            self._arm_seq += 1
            self._arm_ts = time.monotonic()

    def _on_battery(self, msg: BatteryState) -> None:
        pct = msg.percentage * 100.0 if msg.percentage <= 1.05 else msg.percentage
        with self._state_lock:
            self._telemetry['battery_v'] = round(float(msg.voltage), 2)
            self._telemetry['battery_pct'] = int(round(clamp(pct, 0.0, 100.0)))

    def _on_low_bat(self, msg: Bool) -> None:
        with self._state_lock:
            self._telemetry['low_battery'] = bool(msg.data)

    def _on_range(self, msg: Range) -> None:
        val = float(msg.range)
        with self._state_lock:
            self._telemetry['distance_m'] = round(val, 2) if np.isfinite(val) and val > 0.0 else None

    def _on_abs_state(self, msg: String) -> None:
        with self._state_lock:
            self._telemetry['abs_state'] = msg.data

    def _on_ws2812_status(self, msg: String) -> None:
        with self._state_lock:
            self._telemetry['ws2812'] = msg.data

    def _on_led_status(self, msg: Int32) -> None:
        with self._state_lock:
            self._telemetry['led_mask'] = int(msg.data)

    def _watchdog_tick(self) -> None:
        if self._app_driving and (time.monotonic() - self._last_drive_ts) > 0.45:
            self._stop_app_drive()

    def _stop_app_drive(self) -> None:
        if self._app_driving:
            self._app_driving = False
            self.pub_cmd.publish(Twist())
        if self._app_braking:
            self._app_braking = False
            self.pub_brake.publish(Bool(data=False))

    # ------------------------------------------------------------------
    # Kamera-Zugriff (On-Demand Encoding)
    # ------------------------------------------------------------------
    def get_camera_jpeg(self, which: str, last_seq: int) -> Tuple[int, Optional[bytes]]:
        if which == 'arm':
            with self._cam_lock:
                if self._arm_seq == last_seq or self._arm_jpeg is None:
                    return self._arm_seq, None
                return self._arm_seq, self._arm_jpeg

        with self._cam_lock:
            seq = self._front_seq
            if seq == last_seq or self._front_raw is None:
                return seq, None
            if self._front_jpeg_cache[0] == seq:
                return seq, self._front_jpeg_cache[1]
            raw_msg = self._front_raw

        jpg = encode_raw_image_to_jpeg(raw_msg, self.jpeg_quality)
        with self._cam_lock:
            if self._front_seq == seq:
                self._front_jpeg_cache = (seq, jpg)
        return seq, jpg

    def get_telemetry_payload(self) -> dict:
        now_m = time.monotonic()
        with self._cam_lock:
            front_ok = (now_m - self._front_ts) < 3.0 and self._front_seq > 0
            arm_ok = (now_m - self._arm_ts) < 3.0 and self._arm_seq > 0
        with self._state_lock:
            data = dict(self._telemetry)
        data['type'] = 'telemetry'
        data['front_cam_ok'] = front_ok
        data['arm_cam_ok'] = arm_ok
        return data

    # ------------------------------------------------------------------
    # Befehle aus der App -> ROS 2
    # ------------------------------------------------------------------
    def handle_ws_command(self, msg: dict, reply_cb) -> None:
        ctype = msg.get('type', '')

        if ctype == 'drive':
            lin = clamp(msg.get('linear', 0.0), -1.0, 1.0) * self.max_linear
            ang = clamp(msg.get('angular', 0.0), -1.0, 1.0)
            active = abs(lin) > 0.01 or abs(ang) > 0.01
            if active or self._app_driving:
                tw = Twist()
                tw.linear.x = lin
                tw.angular.z = ang
                self.pub_cmd.publish(tw)
                self._app_driving = active
                self._last_drive_ts = time.monotonic()

        elif ctype == 'brake':
            active = bool(msg.get('active', False))
            self._app_braking = active
            self.pub_brake.publish(Bool(data=active))

        elif ctype == 'arm':
            tw = TwistStamped()
            tw.header.stamp = self.get_clock().now().to_msg()
            tw.twist.linear.x = clamp(msg.get('r', 0.0), -1.0, 1.0) * 0.15
            tw.twist.angular.z = clamp(msg.get('phi', 0.0), -1.0, 1.0) * 1.0
            tw.twist.linear.z = clamp(msg.get('z', 0.0), -1.0, 1.0) * 0.12
            self.pub_arm_twist.publish(tw)

        elif ctype == 'estop':
            active = bool(msg.get('active', False))
            with self._state_lock:
                self._telemetry['estop'] = active
            if active:
                self._stop_app_drive()
            self.pub_stop.publish(Bool(data=active))
            reply_cb({'type': 'action_result', 'name': 'estop', 'ok': True,
                      'message': 'Notstopp aktiv' if active else 'Notstopp aufgehoben'})

        elif ctype == 'action':
            name = str(msg.get('name', ''))
            if name == 'buzzer_beep':
                self.pub_beep.publish(Int32(data=150))
                reply_cb({'type': 'action_result', 'name': name, 'ok': True, 'message': 'Hupe'})
                return

            client = self.srv_clients.get(name)
            if client is None:
                reply_cb({'type': 'action_result', 'name': name, 'ok': False, 'message': 'Unbekannte Aktion'})
                return
            if not client.service_is_ready():
                reply_cb({'type': 'action_result', 'name': name, 'ok': False, 'message': 'Service nicht bereit'})
                return

            fut = client.call_async(Trigger.Request())

            def _done(f) -> None:
                try:
                    res = f.result()
                    reply_cb({'type': 'action_result', 'name': name,
                              'ok': bool(res.success), 'message': res.message})
                except Exception as exc:
                    reply_cb({'type': 'action_result', 'name': name, 'ok': False, 'message': str(exc)})

            fut.add_done_callback(_done)

    # ------------------------------------------------------------------
    # Asyncio HTTP / MJPEG / WebSocket Server
    # ------------------------------------------------------------------
    def _run_server_thread(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._serve())
        finally:
            self._loop.close()

    async def _serve(self) -> None:
        server = await asyncio.start_server(self._handle_client, self.host, self.port)
        self._bound_port = server.sockets[0].getsockname()[1]
        self._server_ready.set()
        telemetry_task = asyncio.create_task(self._telemetry_loop())
        try:
            async with server:
                await server.serve_forever()
        except asyncio.CancelledError:
            pass
        finally:
            telemetry_task.cancel()

    async def _telemetry_loop(self) -> None:
        while True:
            await asyncio.sleep(0.2)
            if not self._ws_clients:
                continue
            frame = build_ws_frame(json.dumps(self.get_telemetry_payload()).encode('utf-8'))
            dead = []
            for entry in list(self._ws_clients):
                writer, lock = entry
                try:
                    async with lock:
                        writer.write(frame)
                        await writer.drain()
                except Exception:
                    dead.append(entry)
            for entry in dead:
                self._ws_clients.discard(entry)

    async def _handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            req_line = await asyncio.wait_for(reader.readline(), timeout=5.0)
            if not req_line:
                return
            parts = req_line.decode('latin-1').strip().split(' ')
            if len(parts) < 2:
                return
            path = parts[1].split('?', 1)[0]

            headers: Dict[str, str] = {}
            while True:
                line = await asyncio.wait_for(reader.readline(), timeout=5.0)
                if not line or line in (b'\r\n', b'\n'):
                    break
                if b':' in line:
                    k, v = line.decode('latin-1').split(':', 1)
                    headers[k.strip().lower()] = v.strip()

            if path == '/ws' and headers.get('upgrade', '').lower() == 'websocket':
                await self._handle_websocket(reader, writer, headers)
            elif path in ('/stream/front', '/stream/arm'):
                await self._handle_mjpeg(writer, 'front' if path.endswith('front') else 'arm')
            elif path in ('/snapshot/front', '/snapshot/arm'):
                await self._handle_snapshot(writer, 'front' if path.endswith('front') else 'arm')
            elif path == '/health':
                body = json.dumps({'ok': True, **self.get_telemetry_payload()}).encode('utf-8')
                writer.write(
                    b'HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n'
                    b'Access-Control-Allow-Origin: *\r\n'
                    + f'Content-Length: {len(body)}\r\nConnection: close\r\n\r\n'.encode('ascii')
                    + body
                )
                await writer.drain()
            else:
                writer.write(b'HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n')
                await writer.drain()
        except Exception:
            pass
        finally:
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass

    async def _handle_snapshot(self, writer: asyncio.StreamWriter, which: str) -> None:
        _, jpg = self.get_camera_jpeg(which, -1)
        if not jpg:
            writer.write(b'HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n')
            await writer.drain()
            return
        writer.write(
            b'HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nCache-Control: no-store\r\n'
            b'Access-Control-Allow-Origin: *\r\n'
            + f'Content-Length: {len(jpg)}\r\nConnection: close\r\n\r\n'.encode('ascii')
            + jpg
        )
        await writer.drain()

    async def _handle_mjpeg(self, writer: asyncio.StreamWriter, which: str) -> None:
        writer.write(
            b'HTTP/1.1 200 OK\r\n'
            b'Content-Type: multipart/x-mixed-replace; boundary=' + MJPEG_BOUNDARY + b'\r\n'
            b'Cache-Control: no-store, no-cache, must-revalidate\r\n'
            b'Access-Control-Allow-Origin: *\r\n'
            b'Connection: close\r\n\r\n'
        )
        await writer.drain()

        last_seq = -1
        min_interval = 1.0 / self.max_fps
        while rclpy.ok():
            t0 = time.monotonic()
            seq, jpg = self.get_camera_jpeg(which, last_seq)
            if jpg is not None:
                last_seq = seq
                part = (
                    b'--' + MJPEG_BOUNDARY + b'\r\n'
                    b'Content-Type: image/jpeg\r\n'
                    + f'Content-Length: {len(jpg)}\r\n\r\n'.encode('ascii')
                    + jpg + b'\r\n'
                )
                writer.write(part)
                await writer.drain()
                dt = time.monotonic() - t0
                await asyncio.sleep(max(0.005, min_interval - dt))
            else:
                await asyncio.sleep(0.03)

    async def _handle_websocket(
        self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter, headers: Dict[str, str]
    ) -> None:
        key = headers.get('sec-websocket-key', '')
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode('ascii')).digest()).decode('ascii')
        writer.write(
            b'HTTP/1.1 101 Switching Protocols\r\n'
            b'Upgrade: websocket\r\nConnection: Upgrade\r\n'
            + f'Sec-WebSocket-Accept: {accept}\r\n\r\n'.encode('ascii')
        )
        await writer.drain()

        send_lock = asyncio.Lock()
        client_entry = (writer, send_lock)
        self._ws_clients.add(client_entry)

        def send_json_threadsafe(payload: dict) -> None:
            if not self._loop or self._loop.is_closed():
                return
            frame = build_ws_frame(json.dumps(payload).encode('utf-8'))

            async def _send() -> None:
                try:
                    async with send_lock:
                        writer.write(frame)
                        await writer.drain()
                except Exception:
                    pass

            self._loop.call_soon_threadsafe(asyncio.create_task, _send())

        # Initiale Telemetrie sofort schicken
        async with send_lock:
            writer.write(build_ws_frame(json.dumps(self.get_telemetry_payload()).encode('utf-8')))
            await writer.drain()

        try:
            while rclpy.ok():
                opcode, data = await read_ws_frame(reader)
                if opcode is None or opcode == 0x8:
                    break
                if opcode == 0x9:  # Ping -> Pong
                    async with send_lock:
                        writer.write(build_ws_frame(data, opcode=0xA))
                        await writer.drain()
                elif opcode == 0x1:  # Text JSON
                    try:
                        cmd = json.loads(data.decode('utf-8'))
                        if isinstance(cmd, dict):
                            self.handle_ws_command(cmd, send_json_threadsafe)
                    except Exception:
                        pass
        finally:
            self._ws_clients.discard(client_entry)
            if not self._ws_clients:
                self._stop_app_drive()

    def shutdown(self) -> None:
        self._stop_app_drive()
        if self._loop and self._loop.is_running():
            self._loop.call_soon_threadsafe(self._loop.stop)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AppBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
