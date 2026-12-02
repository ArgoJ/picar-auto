#!/usr/bin/env python3
"""Integration tests for picar_ws2812 (normal/breathing/police modes + ABS red override)."""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, String, UInt8MultiArray
from std_srvs.srv import Trigger


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def stop_node(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def wait_for(node, pred, timeout=2.0):
    end = time.time() + timeout
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.04)
        if pred():
            return True
    return False


def test_mode_cycle_and_abs_red_override(ros_context):
    """Starts in off, overrides to [255, 0, 0] on ABS brake, and cycles off -> normal -> breathing -> police -> off."""
    proc = subprocess.Popen(["ros2", "run", "picar_ws2812", "ws2812_mode_node"], start_new_session=True)
    client = Node("test_ws2812_modes")
    statuses, pixels = [], []
    client.create_subscription(String, "picar/ws2812/status", lambda m: statuses.append(m.data), 20)
    client.create_subscription(UInt8MultiArray, "picar/ws2812/pixels", lambda m: pixels.append(list(m.data)), 50)
    pub_brake = client.create_publisher(Float32, "picar/motor/brake", 10)
    srv_next = client.create_client(Trigger, "picar/ws2812/next_mode")

    try:
        assert srv_next.wait_for_service(timeout_sec=5.0)

        # Default mode is "off" -> sends [0, 0, 0]; ABS brake still overrides to red and restores "off"
        assert wait_for(client, lambda: [0, 0, 0] in pixels, timeout=1.5)
        pixels.clear()
        b = Float32()
        b.data = 1.0
        pub_brake.publish(b)
        assert wait_for(client, lambda: bool(statuses) and statuses[-1] == "abs_brake")
        assert wait_for(client, lambda: [255, 0, 0] in pixels)
        b.data = 0.0
        pub_brake.publish(b)
        assert wait_for(client, lambda: bool(statuses) and statuses[-1] == "off")

        # Cycle through all 4 modes: off -> normal -> breathing -> police -> off
        for expected in ("normal", "breathing", "police", "off"):
            fut = srv_next.call_async(Trigger.Request())
            assert wait_for(client, fut.done)
            assert fut.result().success and expected in fut.result().message
            assert wait_for(client, lambda: bool(statuses) and statuses[-1] == expected)

        # Verify police outputs blue and red frames, and ABS brake overrides & restores police
        for _ in range(3):  # off -> normal -> breathing -> police
            fut = srv_next.call_async(Trigger.Request())
            assert wait_for(client, fut.done)
        pixels.clear()
        assert wait_for(
            client,
            lambda: [0, 0, 200] in pixels and [200, 0, 0] in pixels,
            timeout=1.5,
        )

        pixels.clear()
        b.data = 1.0
        pub_brake.publish(b)
        assert wait_for(client, lambda: bool(statuses) and statuses[-1] == "abs_brake")
        assert wait_for(client, lambda: [255, 0, 0] in pixels)

        # Coast sentinel (0.02) keeps red override active
        b.data = 0.02
        pub_brake.publish(b)
        time.sleep(0.08)
        rclpy.spin_once(client, timeout_sec=0.02)
        assert statuses[-1] == "abs_brake"

        # Release brake -> restores previous mode ("police")
        b.data = 0.0
        pub_brake.publish(b)
        assert wait_for(client, lambda: bool(statuses) and statuses[-1] == "police")

        # Empty / short Joy messages must NOT switch mode, and rapid bounce must debounce
        pub_joy = client.create_publisher(Joy, "joy", 10)
        assert wait_for(client, lambda: pub_joy.get_subscription_count() > 0)
        pub_joy.publish(Joy())
        short_joy = Joy()
        short_joy.buttons = [0, 0, 0]
        pub_joy.publish(short_joy)
        time.sleep(0.1)
        rclpy.spin_once(client, timeout_sec=0.02)
        assert statuses[-1] == "police"

        # Valid press on button 9 + immediate bounce -> switches exactly ONCE (police -> off)
        press = Joy()
        press.buttons = [0] * 13
        press.buttons[9] = 1
        release = Joy()
        release.buttons = [0] * 13
        pub_joy.publish(press)
        time.sleep(0.03)
        pub_joy.publish(release)
        time.sleep(0.03)
        pub_joy.publish(press)  # within 300ms debounce -> must be ignored
        assert wait_for(client, lambda: bool(statuses) and statuses[-1] == "off")
        time.sleep(0.1)
        rclpy.spin_once(client, timeout_sec=0.02)
        assert statuses[-1] == "off"
    finally:
        client.destroy_node()
        stop_node(proc)
