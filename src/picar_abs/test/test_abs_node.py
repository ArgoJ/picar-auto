#!/usr/bin/env python3
"""Integration tests for compact picar_abs (non-negative brake with wheel_radius)."""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import Float32, String


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def start_abs_node(extra_args=None):
    cmd = ["ros2", "run", "picar_abs", "abs_node"]
    if extra_args:
        cmd.extend(extra_args)
    return subprocess.Popen(cmd, start_new_session=True)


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


def make_joy(btn_b=0):
    msg = Joy()
    msg.buttons = [0, btn_b, 0, 0, 0, 0]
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
    """Normal /cmd_vel_raw passes through to /cmd_vel; Button B at standstill holds brake=1.0 without throttle cmd."""
    proc = start_abs_node()
    client = Node("test_abs_1")
    cmds, brakes, states = [], [], []
    client.create_subscription(Twist, "cmd_vel", cmds.append, 20)
    client.create_subscription(Float32, "picar/motor/brake", brakes.append, 20)
    client.create_subscription(String, "picar/abs/state", states.append, 20)
    pub_cmd = client.create_publisher(Twist, "cmd_vel_raw", 10)
    pub_joy = client.create_publisher(Joy, "joy", 10)

    try:
        assert wait_for_sub(pub_cmd) and wait_for_sub(pub_joy)

        pub_joy.publish(make_joy(btn_b=1))
        end = time.time() + 1.0
        while time.time() < end and not any(s.data == "HOLD" for s in states):
            drain(client, 20)
            time.sleep(0.02)
        assert any(s.data == "HOLD" for s in states)
        assert any(b.data > 0.95 for b in brakes)
        assert not cmds, "Brake must not emit any motor throttle command"

        brakes.clear()
        states.clear()
        pub_joy.publish(make_joy(btn_b=0))
        end = time.time() + 1.0
        while time.time() < end and not any(s.data == "INACTIVE" for s in states):
            drain(client, 20)
            time.sleep(0.02)
        assert any(b.data < 0.05 for b in brakes)

        cmds.clear()
        t = Twist()
        t.linear.x, t.angular.z = 0.65, 0.35
        pub_cmd.publish(t)
        end = time.time() + 1.0
        while time.time() < end and not cmds:
            drain(client, 20)
            time.sleep(0.02)
        assert cmds and cmds[-1].linear.x == pytest.approx(0.65, abs=0.01)
    finally:
        client.destroy_node()
        stop_node(proc)


def test_non_negative_abs_braking_and_slip_release(ros_context):
    """ABS brakes purely in [0, 1] (never negative), releases on yaw slip, and finishes in HOLD."""
    proc = start_abs_node()
    client = Node("test_abs_2")
    cmds, brakes, states = [], [], []
    client.create_subscription(Twist, "cmd_vel", cmds.append, 50)
    client.create_subscription(Float32, "picar/motor/brake", brakes.append, 50)
    client.create_subscription(String, "picar/abs/state", states.append, 50)
    pub_cmd = client.create_publisher(Twist, "cmd_vel_raw", 10)
    pub_joy = client.create_publisher(Joy, "joy", 10)
    pub_imu = client.create_publisher(Imu, "picar/imu/data", 20)

    try:
        assert wait_for_sub(pub_cmd) and wait_for_sub(pub_joy) and wait_for_sub(pub_imu)

        drive = Twist()
        drive.linear.x, drive.angular.z = 0.9, 0.2
        t0 = time.time()
        while time.time() - t0 < 0.55:
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(0.0, 0.0))
            drain(client, 20)
            time.sleep(0.02)

        # Press Button B while still publishing /cmd_vel
        pub_joy.publish(make_joy(btn_b=1))
        end = time.time() + 0.5
        while time.time() < end and not any(s.data == "BRAKE" for s in states):
            pub_joy.publish(make_joy(btn_b=1))
            pub_imu.publish(make_imu(-2.5, 0.1))
            drain(client, 20)
            time.sleep(0.01)
        assert any(s.data == "BRAKE" for s in states)

        drain(client, 200)
        cmds.clear()
        brakes.clear()
        states.clear()

        # Braking phase: strictly brake in [0.0, 1.0], NEVER forward or negative throttle on /cmd_vel
        t1 = time.time()
        while time.time() - t1 < 0.10:
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(-2.5, 0.1))
            drain(client, 20)
            time.sleep(0.015)
        assert not cmds, f"No /cmd_vel must be emitted while braking, got {[m.linear.x for m in cmds]}"
        assert brakes and all(0.0 <= b.data <= 1.0 for b in brakes)
        assert any(b.data >= 0.70 for b in brakes)

        # Yaw instability -> RELEASE with brake=0.0
        brakes.clear()
        t2 = time.time()
        while time.time() - t2 < 0.12:
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(-1.0, 3.0))
            drain(client, 20)
            time.sleep(0.015)
        assert any(s.data == "RELEASE" for s in states)
        assert any(b.data < 0.05 for b in brakes)

        # Finish braking -> HOLD (brake=1.0)
        t3 = time.time()
        while time.time() - t3 < 1.0 and not any(s.data == "HOLD" for s in states):
            pub_cmd.publish(drive)
            pub_imu.publish(make_imu(-4.0, 0.0))
            drain(client, 20)
            time.sleep(0.02)
        assert states[-1].data == "HOLD"
        assert brakes[-1].data > 0.95
    finally:
        client.destroy_node()
        stop_node(proc)


def test_wheel_radius_scales_braking(ros_context):
    """Larger wheel_radius yields higher initial brake duty (longer lever arm) than smaller wheel_radius."""
    def first_brake_for_radius(radius):
        proc = start_abs_node(["--ros-args", "-p", f"wheel_radius:={radius}"])
        client = Node(f"test_abs_r_{int(radius * 1000)}")
        brakes, states = [], []
        client.create_subscription(Float32, "picar/motor/brake", brakes.append, 20)
        client.create_subscription(String, "picar/abs/state", states.append, 20)
        pub_cmd = client.create_publisher(Twist, "cmd_vel_raw", 10)
        pub_joy = client.create_publisher(Joy, "joy", 10)
        pub_imu = client.create_publisher(Imu, "picar/imu/data", 20)
        try:
            assert wait_for_sub(pub_cmd) and wait_for_sub(pub_joy) and wait_for_sub(pub_imu)
            drive = Twist()
            drive.linear.x = 0.8
            t0 = time.time()
            while time.time() - t0 < 0.45:
                pub_cmd.publish(drive)
                pub_imu.publish(make_imu(0.0, 0.0))
                drain(client, 20)
                time.sleep(0.02)
            brakes.clear()
            states.clear()
            pub_joy.publish(make_joy(btn_b=1))
            end = time.time() + 0.5
            while time.time() < end and not brakes:
                pub_imu.publish(make_imu(-3.5, 0.0))
                drain(client, 20)
                time.sleep(0.01)
            assert brakes and any(s.data == "BRAKE" for s in states)
            return brakes[0].data
        finally:
            client.destroy_node()
            stop_node(proc)

    b_small = first_brake_for_radius(0.020)
    b_large = first_brake_for_radius(0.055)
    assert 0.20 <= b_small < b_large <= 1.0


def test_bluetooth_glitch_and_no_stale_cmd_replay(ros_context):
    """Brief BT button drop must not leak /cmd_vel, and releasing B must not replay stale throttle."""
    proc = start_abs_node()
    client = Node("test_abs_bt")
    cmds, brakes, states = [], [], []
    client.create_subscription(Twist, "cmd_vel", cmds.append, 50)
    client.create_subscription(Float32, "picar/motor/brake", brakes.append, 50)
    client.create_subscription(String, "picar/abs/state", states.append, 50)
    pub_cmd = client.create_publisher(Twist, "cmd_vel_raw", 10)
    pub_joy = client.create_publisher(Joy, "joy", 10)

    try:
        assert wait_for_sub(pub_cmd) and wait_for_sub(pub_joy)
        drive = Twist()
        drive.linear.x = 0.9
        t0 = time.time()
        while time.time() - t0 < 0.35:
            pub_cmd.publish(drive)
            drain(client, 20)
            time.sleep(0.02)

        # Engage brake and wait until active
        pub_joy.publish(make_joy(btn_b=1))
        end = time.time() + 0.5
        while time.time() < end and not any(s.data in ("BRAKE", "HOLD") for s in states):
            drain(client, 20)
            time.sleep(0.01)
        drain(client, 200)
        cmds.clear()
        brakes.clear()

        # Simulate brief 25ms Bluetooth button-B dropout while /cmd_vel_raw still arrives
        pub_joy.publish(make_joy(btn_b=0))
        pub_cmd.publish(drive)
        time.sleep(0.025)
        drain(client, 50)
        pub_joy.publish(make_joy(btn_b=1))
        pub_cmd.publish(drive)
        time.sleep(0.03)
        drain(client, 50)
        assert not cmds, f"BT glitch leaked /cmd_vel: {[m.linear.x for m in cmds]}"

        # Stop sending /cmd_vel_raw (LB released) and release B -> must NOT replay stale 0.9
        states.clear()
        pub_joy.publish(make_joy(btn_b=0))
        end = time.time() + 0.6
        while time.time() < end and not any(s.data == "INACTIVE" for s in states):
            drain(client, 20)
            time.sleep(0.02)
        drain(client, 100)
        assert any(s.data == "INACTIVE" for s in states)
        assert brakes[-1].data < 0.005
        assert not cmds, f"Stale /cmd_vel replayed on brake release: {[m.linear.x for m in cmds]}"
    finally:
        client.destroy_node()
        stop_node(proc)
