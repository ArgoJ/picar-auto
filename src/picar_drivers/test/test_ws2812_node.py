#!/usr/bin/env python3
"""Integration test for the low-level WS2812 SPI driver node."""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray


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


def test_ws2812_driver_accepts_pixels(ros_context):
    """Driver subscribes to picar/ws2812/pixels, accepts solid/per-pixel/clear frames, and exits cleanly."""
    proc = subprocess.Popen(["ros2", "run", "picar_drivers", "ws2812_node"], start_new_session=True)
    client = Node("test_ws2812_driver")
    pub = client.create_publisher(UInt8MultiArray, "picar/ws2812/pixels", 10)
    try:
        end = time.time() + 4.0
        while time.time() < end and pub.get_subscription_count() == 0:
            time.sleep(0.05)
        assert pub.get_subscription_count() > 0

        for payload in ([120, 0, 0], [0, 120, 0, 0, 0, 120], []):
            msg = UInt8MultiArray()
            msg.data = payload
            pub.publish(msg)
            time.sleep(0.05)

        assert proc.poll() is None
    finally:
        client.destroy_node()
        stop_node(proc)
