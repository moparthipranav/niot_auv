"""Zero position: the Jetson's reset_origin packet makes the present position (0, 0)."""
import json
import os
import pty
import select
import time
import tty

import rclpy
from std_msgs.msg import Empty

from test_dvl_loss import Pi, encode_packet, read_packet  # noqa: F401  (Pi fixture helpers)
from test_dvl_loss import start_pi  # noqa: F401  (pytest fixture)


def last_odom(pi, seconds, commands=()):
    """Send these packets repeatedly for a while; return the last odometry the Pi sent."""
    deadline = time.monotonic() + seconds
    odom = None
    while time.monotonic() < deadline:
        for command in commands:
            os.write(pi.master_fd, encode_packet(command))
        ready, _, _ = select.select([pi.master_fd], [], [], 0.1)
        if ready:
            pi.rx_buffer.extend(os.read(pi.master_fd, 8192))
            while b"\n" in pi.rx_buffer:
                line, _, remainder = pi.rx_buffer.partition(b"\n")
                pi.rx_buffer = bytearray(remainder)
                packet = json.loads(line.decode("utf-8"))
                if packet.get("odom"):
                    odom = packet["odom"]
    assert odom is not None, "Pi daemon sent no odometry"
    return odom


RESET = {"type": "reset_origin"}
DISABLE = {"type": "enable", "enabled": False}


def test_reset_origin_zeroes_position(start_pi):
    pi = start_pi()  # the simulated DVL reports 0.2 m/s forward, so x keeps growing
    assert last_odom(pi, 2.0, [DISABLE])["x"] > 0.2
    os.write(pi.master_fd, encode_packet(RESET))
    assert abs(last_odom(pi, 0.3, [DISABLE])["x"]) < 0.15


def test_reset_origin_is_refused_while_enabled(start_pi):
    pi = start_pi()
    before = last_odom(pi, 2.0, [{"type": "enable", "enabled": True}])["x"]
    after = last_odom(pi, 0.5, [{"type": "enable", "enabled": True}, RESET])["x"]
    assert before > 0.2 and after >= before


def test_fake_odom_follows_reset(start_pi):
    pi = start_pi(extra_args=["--fake-odom"])
    odom = last_odom(pi, 1.0, [DISABLE])
    assert (odom["x"], odom["y"]) == (10.0, 14.0)
    os.write(pi.master_fd, encode_packet(RESET))
    odom = last_odom(pi, 0.5, [DISABLE])
    assert (odom["x"], odom["y"]) == (0.0, 0.0)


def test_bridge_forwards_reset_origin():
    from jetson_pi_bridge import JetsonPiBridge

    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    rclpy.init(args=["--ros-args", "-p", f"serial_port:={os.ttyname(slave_fd)}"], domain_id=89)
    bridge = JetsonPiBridge()
    node = rclpy.create_node("reset_sender")
    pub = node.create_publisher(Empty, "/navigation/reset_origin", 10)
    try:
        deadline = time.monotonic() + 5.0
        while pub.get_subscription_count() == 0:
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=0.05)
        pub.publish(Empty())
        packet = None
        while packet is None or packet.get("type") != "reset_origin":
            assert time.monotonic() < deadline
            rclpy.spin_once(bridge, timeout_sec=0.05)
            ready, _, _ = select.select([master_fd], [], [], 0.0)
            if ready:
                packet = read_packet(master_fd)
    finally:
        bridge._stop.set()
        node.destroy_node()
        bridge.destroy_node()
        rclpy.shutdown()
        os.close(master_fd)
        os.close(slave_fd)
