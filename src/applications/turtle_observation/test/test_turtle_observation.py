"""Test local sensor aggregation without hardware."""

import math
import os
import subprocess
import time

from nav_msgs.msg import Odometry
from nlink_interfaces.msg import LinktrackNode2, LinktrackNodeframe2
from px4_msgs.msg import SensorGps
import rclpy
from robot_interfaces.msg import TurtleObservation


def test_observation(tmp_path, monkeypatch):
    """Verify packet identity, time wrap, freshness and no-fix handling."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    rclpy.init()
    node = rclpy.create_node('test_observation')
    observed = []
    node.create_subscription(TurtleObservation, '/turtle/observation', observed.append, 20)
    uwb = node.create_publisher(LinktrackNodeframe2, '/nlink_linktrack_nodeframe2', 10)
    vio = node.create_publisher(Odometry, '/Odometry', 10)
    gps = node.create_publisher(SensorGps, '/fmu/out/vehicle_gps_position', 10)
    process = subprocess.Popen([os.environ['TURTLE_PUBLISHER']])

    def wait_for(predicate):
        end = time.monotonic() + 5
        while not predicate():
            assert process.poll() is None and time.monotonic() < end
            rclpy.spin_once(node, timeout_sec=0.02)

    def send(stamp):
        count = len(observed)
        frame = LinktrackNodeframe2(id=3, system_time=stamp, local_time=456)
        frame.nodes = [LinktrackNode2(id=4, dis=1.75, fp_rssi=-68.0, rx_rssi=-60.0)]
        uwb.publish(frame)
        uwb.publish(frame)
        wait_for(lambda: len(observed) > count)
        result = observed[-1]
        assert result.domain_id == node.context.get_domain_id() and result.id == 3
        assert result.system_time == stamp
        assert result.odom.header.stamp.sec == stamp // 1000
        assert result.odom.header.stamp.nanosec == (stamp % 1000)*1000000
        assert [(d.id, d.dis, d.fp_rssi, d.rx_rssi) for d in result.distances] == [
            (4, 1.75, -68.0, -60.0)]
        return result

    try:
        wait_for(lambda: all(p.get_subscription_count() for p in (uwb, vio, gps))
                 and node.count_publishers('/turtle/observation') == 1)
        missing = send(2**32 - 1)
        assert not missing.has_odom and not missing.has_rtk
        assert missing.odom_age_ms == missing.rtk_age_ms == -1
        odom = Odometry()
        odom.header.stamp = node.get_clock().now().to_msg()
        odom.pose.pose.position.x = 1.5
        odom.pose.pose.orientation.w = 1.0
        vio.publish(odom)
        gps.publish(SensorGps(timestamp_sample=time.monotonic_ns()//1000))
        time.sleep(0.03)
        indoor = send(0)
        assert indoor.has_odom and indoor.odom.pose.pose == odom.pose.pose
        assert indoor.has_rtk and not indoor.rtk_fixed
        gps.publish(SensorGps(timestamp_sample=time.monotonic_ns()//1000,
                             fix_type=6, latitude_deg=30.1, longitude_deg=110.2))
        time.sleep(0.03)
        outdoor = send(20)
        assert outdoor.rtk_fixed and outdoor.latitude_deg == 30.1
        time.sleep(0.35)
        expired = send(40)
        assert not expired.has_rtk and not expired.has_odom and not expired.rtk_fixed
        assert math.isnan(expired.latitude_deg)
        assert len(observed) == 4
    finally:
        process.terminate()
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
