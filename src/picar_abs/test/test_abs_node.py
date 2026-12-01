#!/usr/bin/env python3
"""Integration tests for picar_abs (abs_node)."""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import Bool, Float32, String


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def start_abs_node():
    return subprocess.Popen(["ros2", "run", "picar_abs", "abs_node"], start_new_session=True)


def stop_node(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def drain(node, n=100):
    for _ in range(n):
        rclpy.spin_once(node, timeout_sec=0.0)


def make_joy(btn_b=0, btn_lb=0):
    msg = Joy()
    msg.buttons = [0, btn_b, 0, 0, btn_lb, 0]
    msg.axes = [0.0] * 8
    return msg


def make_imu(ax_base=0.0, wz_base=0.0):
    msg = Imu()
    msg.header.frame_id = "imu_link"
    msg.linear_acceleration.y = -ax_base  # yaw=+pi/2 -> ax_base = -ay_imu
    msg.linear_acceleration.z = 9.81
    msg.angular_velocity.z = wz_base
    return msg


def wait_for_sub(pub, timeout=4.0):
    end = time.time() + timeout
    while time.time() < end:
        if pub.get_subscription_count() > 0:
            return True
        time.sleep(0.05)
    return False


def test_passthrough_and_standstill_hold(ros_context):
    """Normal /cmd_vel passes through; Button B at standstill engages HOLD without reversing."""
    proc = start_abs_node()
    client = Node("test_abs_1")
    cmds, brakes, states = [], [], []
    client.create_subscription(Twist, "picar/motor/cmd_vel", cmds.append, 20)
    client.create_subscription(Float32, "picar/motor/brake", brakes.append, 20)
    client.create_subscription(String, "picar/abs/state", states.append, 20)
    pub_cmd = client.create_publisher(Twist, "cmd_vel", 10)
    pub_joy = client.create_publisher(Joy, "joy", 10)

    try:
        assert wait_for_sub(pub_cmd) and wait_for_sub(pub_joy)

        # Button B at standstill -> HOLD (brake=1.0), no reverse pulse
        pub_joy.publish(make_joy(btn_b=1))
        end = time.time() + 1.0
        while time.time() < end and not any(s.data == "HOLD" for s in states):
            drain(client, 20)
            time.sleep(0.02)
        assert any(s.data == "HOLD" for s in states)
        assert any(b.data > 0.95 for b in brakes)
        assert all(m.linear.x >= -0.01 for m in cmds)

        # Release B -> INACTIVE + brake=0.0
        brakes.clear()
        states.clear()
        pub_joy.publish(make_joy(btn_b=0))
        end = time.time() + 1.0
        while time.time() < end and not any(s.data == "INACTIVE" for s in states):
            drain(client, 20)
            time.sleep(0.02)
        assert any(b.data < 0.05 for b in brakes)

        # Pass-through when not braking
        cmds.clear()
        t = Twist()
        t.linear.x, t.angular.z = 0.65, 0.35
        pub_cmd.publish(t)
        end = time.time() + 1.0
        while time.time() < end and not cmds:
            drain(client, 20)
            time.sleep(0.02)
        assert cmds and cmds[-1].linear.x == pytest.approx(0.65, abs=0.01)
        assert cmds[-1].angular.z == pytest.approx(0.35, abs=0.01)
    finally:
        client.destroy_node()
        stop_node(proc)


def test_abs_brake_override_yaw_release_and_hold(ros_context):
    """Button B overrides throttle while keeping steering, releases on yaw slip, and stops in HOLD."""
    proc = start_abs_node()
    client = Node("test_abs_2")
    cmds, brakes, states = [], [], []
    client.create_subscription(Twist, "picar/motor/cmd_vel", cmds.append, 50)
    client.create_subscription(Float32, "picar/motor/brake", brakes.append, 50)
    client.create_subscription(String, "picar/abs/state", states.append, 50)
    pub_cmd = client.create_publisher(Twist, "cmd_vel", 10)
    pub_joy = client.create_publisher(Joy, "joy", 10)
    pub_imu = client.create_publisher(Imu, "picar/imu/data", 20)

    try:
        assert wait_for_sub(pub_cmd) and wait_for_sub(pub_joy) and wait_for_sub(pub_imu)

        drive = Twist()
        drive.linear.x, drive.angular.z = 0.9, 0.25
        t0 = time.time()
        while time.time() - t0 < 0.55:
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(0.0, 0.0))
            drain(client, 20)
            time.sleep(0.02)

        # Press Button B while still publishing forward throttle
        pub_joy.publish(make_joy(btn_b=1, btn_lb=1))
        end = time.time() + 0.5
        while time.time() < end and not any(s.data == "BRAKE" for s in states):
            pub_joy.publish(make_joy(btn_b=1, btn_lb=1))
            pub_imu.publish(make_imu(-3.0, 0.2))
            drain(client, 20)
            time.sleep(0.01)
        assert any(s.data == "BRAKE" for s in states)

        drain(client, 200)
        cmds.clear()
        brakes.clear()
        states.clear()

        # Active braking pulse: negative counter-torque, steering preserved, zero forward leak
        t1 = time.time()
        while time.time() - t1 < 0.08:
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(-3.0, 0.2))
            drain(client, 20)
            time.sleep(0.015)
        assert any(m.linear.x < -0.1 for m in cmds)
        assert all(m.linear.x <= 0.0 for m in cmds)
        assert any(abs(m.angular.z - 0.25) < 0.01 for m in cmds)

        # Yaw instability -> RELEASE with brake=0.0 (coast for lateral grip)
        brakes.clear()
        t2 = time.time()
        while time.time() - t2 < 0.14:
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(-1.0, 3.0))
            drain(client, 20)
            time.sleep(0.015)
        assert any(s.data == "RELEASE" for s in states)
        assert any(b.data < 0.05 for b in brakes)

        # Continue until stop -> HOLD (brake=1.0)
        t3 = time.time()
        while time.time() - t3 < 1.5 and not any(s.data == "HOLD" for s in states):
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(-4.0, 0.0))
            drain(client, 20)
            time.sleep(0.02)
        assert states[-1].data == "HOLD"
        assert brakes[-1].data > 0.95
    finally:
        client.destroy_node()
        stop_node(proc)
