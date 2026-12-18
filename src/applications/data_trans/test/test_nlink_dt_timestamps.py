"""Exercise bridge clocks, UWB frame freshness, RSSI and malformed payload recovery."""

import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from nav_msgs.msg import Odometry
from nlink_interfaces.msg import LinktrackNode0, LinktrackNode2, LinktrackNodeDtInfo
from nlink_interfaces.msg import LinktrackNodeframe0
from nlink_interfaces.msg import LinktrackNodeframe2, RobotDistance
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import serialize_message
from robot_interfaces.msg import RobotOdomDist


DISTANCE_CASES = [
    [],
    [(3, 2.5, -88.5, -80.5), (201, 7.25, -91.0, -90.5), (255, 4.0, 0.0, 0.0)],
]


def distance_values(message):
    return [(item.id, item.dis, item.fp_rssi, item.rx_rssi) for item in message.distances]


@pytest.fixture(scope='module')
def bridge(tmp_path_factory, request):
    executable = os.environ['NLINK_DT_NODE_EXECUTABLE']
    namespace = '/timestamp_test_' + uuid.uuid4().hex
    directory = tmp_path_factory.mktemp('nlink_dt')
    previous_log_dir = os.environ.get('ROS_LOG_DIR')
    os.environ['ROS_LOG_DIR'] = str(directory)
    context = Context()
    process = None
    node = None
    executor = None
    try:
        rclpy.init(context=context)
        node = rclpy.create_node('test', namespace=namespace, context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        received = []
        transmitted = []
        node.create_subscription(RobotOdomDist, 'robot_odom_dist', received.append, 10)
        node.create_subscription(
            LinktrackNodeDtInfo, 'nlink_linktrack_data_transmission', transmitted.append, 10)
        frame2_pub = node.create_publisher(LinktrackNodeframe2, 'nlink_linktrack_nodeframe2', 10)
        frame0_pub = node.create_publisher(LinktrackNodeframe0, 'nlink_linktrack_nodeframe0', 10)
        odom_pub = node.create_publisher(Odometry, 'odometry', 10)

        with Path(directory, 'bridge.log').open('w+') as output:
            command = [
                executable, '--ros-args', '-r', '__ns:=' + namespace,
                '-p', 'odom_topic:=odometry', '-p', 'use_sim_time:=true',
            ]
            if hasattr(request, 'param'):
                command += ['-p', f'frame2_max_age_ms:={request.param}']
            process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT)

            def wait_for(predicate, publish=None):
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    assert process.poll() is None, Path(output.name).read_text()
                    if predicate():
                        return
                    if publish:
                        publish()
                    executor.spin_once(timeout_sec=0.05)
                assert predicate(), Path(output.name).read_text()

            wait_for(lambda: all(publisher.get_subscription_count() > 0 for publisher in (
                frame2_pub, frame0_pub, odom_pub)))
            yield received, transmitted, frame2_pub, frame0_pub, odom_pub, wait_for, process
    finally:
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context.ok():
            context.shutdown()
        if previous_log_dir is None:
            os.environ.pop('ROS_LOG_DIR', None)
        else:
            os.environ['ROS_LOG_DIR'] = previous_log_dir


@pytest.mark.parametrize('uwb_ms', [12345, 1000, 4294967295, 0])
@pytest.mark.parametrize('samples', DISTANCE_CASES, ids=['empty', 'multiple'])
def test_local_preserves_clocks_distances_and_rssi(bridge, uwb_ms, samples):
    received, transmitted, frame2_pub, _, odom_pub, wait_for, _ = bridge
    received.clear()
    transmitted.clear()
    source_id = 18 if samples else 17
    frame = LinktrackNodeframe2(id=source_id, local_time=777, system_time=uwb_ms)
    frame.nodes = [LinktrackNode2(id=target, dis=distance, fp_rssi=fp, rx_rssi=rx)
                   for target, distance, fp, rx in samples]
    odometry = Odometry()
    odometry.pose.pose.position.x = 4.5
    odometry.pose.pose.orientation.w = 1.0
    before_ns = time.time_ns()

    def publish():
        odom_pub.publish(odometry)
        frame2_pub.publish(frame)

    def matching(message):
        return (message.id == source_id and message.system_time == uwb_ms
                and message.odom.pose.pose.position.x == 4.5
                and distance_values(message) == samples)

    wait_for(lambda: any(matching(message) for message in received)
             and any(message.id == source_id and message.system_time == uwb_ms
                     and distance_values(message) == samples
                     for message in transmitted), publish)
    after_ns = time.time_ns()
    result = next(message for message in received if matching(message))
    sent = next(message for message in transmitted
                if message.id == source_id and message.system_time == uwb_ms
                and distance_values(message) == samples)
    assert result.odom.pose.pose.orientation.w == 1.0
    assert sent.pose.position.x == 4.5
    assert sent.pose.orientation.w == 1.0
    local_ns = result.local_time.sec * 1000000000 + result.local_time.nanosec
    assert before_ns <= local_ns <= after_ns


@pytest.mark.parametrize('uwb_ms', [12345, 1000, 4294967295, 0])
@pytest.mark.parametrize('samples', DISTANCE_CASES, ids=['empty', 'multiple'])
def test_remote_preserves_clocks_distances_and_rssi(bridge, uwb_ms, samples):
    received, _, _, frame0_pub, _, wait_for, _ = bridge
    received.clear()
    payload = LinktrackNodeDtInfo(id=23, system_time=uwb_ms)
    payload.pose.position.x = 8.5
    payload.pose.orientation.w = 1.0
    payload.distances = [RobotDistance(id=target, dis=distance, fp_rssi=fp, rx_rssi=rx)
                         for target, distance, fp, rx in samples]
    remote = LinktrackNode0(id=23, data=list(serialize_message(payload)))
    frame = LinktrackNodeframe0(nodes=[remote])
    before_ns = time.time_ns()

    def matching(message):
        return (message.id == 23 and message.system_time == uwb_ms
                and distance_values(message) == samples)

    wait_for(lambda: any(matching(message) for message in received),
             lambda: frame0_pub.publish(frame))
    after_ns = time.time_ns()
    result = next(message for message in received if matching(message))
    assert result.system_time == uwb_ms
    local_ns = result.local_time.sec * 1000000000 + result.local_time.nanosec
    assert before_ns <= local_ns <= after_ns
    assert result.odom.pose.pose.position.x == 8.5
    assert result.odom.pose.pose.orientation.w == 1.0


@pytest.mark.parametrize('cut', [0, 1, 4, -1], ids=['empty', 'one-byte', 'header', 'truncated'])
def test_remote_skips_malformed_payload_and_processes_next_node(bridge, cut):
    received, _, _, frame0_pub, _, wait_for, _ = bridge
    received.clear()
    stamp = 200000 + cut
    samples = [(19, 3.25, -89.5, -83.0)]
    payload = LinktrackNodeDtInfo(id=42, system_time=stamp)
    payload.pose.orientation.w = 1.0
    payload.distances = [RobotDistance(id=target, dis=distance, fp_rssi=fp, rx_rssi=rx)
                         for target, distance, fp, rx in samples]
    invalid = LinktrackNode0(id=42, data=list(serialize_message(payload)[:cut]))
    payload.id = 43
    valid = LinktrackNode0(id=43, data=list(serialize_message(payload)))
    frame = LinktrackNodeframe0(nodes=[invalid, valid])

    def matching(message):
        return (message.id == 43 and message.system_time == stamp
                and distance_values(message) == samples)

    wait_for(lambda: any(matching(message) for message in received),
             lambda: frame0_pub.publish(frame))
    assert not any(message.id == 42 for message in received)


def observe_for(wait_for, duration, publish=None):
    end = time.monotonic() + duration
    wait_for(lambda: time.monotonic() >= end, publish)


def test_local_resumes_on_new_empty_frame_while_peer_output_is_uninterrupted(bridge):
    received, transmitted, frame2_pub, frame0_pub, odom_pub, wait_for, _ = bridge
    received.clear()
    transmitted.clear()
    source_id = 61
    old_frame = LinktrackNodeframe2(id=source_id, system_time=4294967295)
    old_frame.nodes = [LinktrackNode2(id=3, dis=2.5, fp_rssi=-88.5, rx_rssi=-80.5)]
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0

    def publish_initial():
        odom_pub.publish(odom)
        frame2_pub.publish(old_frame)

    def local_stamps(messages):
        return [msg.system_time for msg in messages if msg.id == source_id]

    wait_for(lambda: local_stamps(received) and local_stamps(transmitted), publish_initial)

    # Keep updating local odometry and receiving remote packets while Frame2 stops.
    odom.pose.pose.position.x = 5.0
    peer = LinktrackNodeDtInfo(id=62, system_time=12000)
    peer.pose.orientation.w = 1.0
    raw = LinktrackNodeframe0(nodes=[LinktrackNode0(id=62, data=list(serialize_message(peer)))])

    def publish_odom_and_peer():
        odom_pub.publish(odom)
        frame0_pub.publish(raw)

    observe_for(wait_for, 0.45, publish_odom_and_peer)
    assert any(msg.id == peer.id and msg.system_time == peer.system_time for msg in received)
    assert local_stamps(received) == local_stamps(transmitted) == [old_frame.system_time]

    # Republishing the same UWB frame gives it a recent DDS stamp but no new UWB data.
    observe_for(wait_for, 0.45, publish_initial)
    assert local_stamps(received) == local_stamps(transmitted) == [old_frame.system_time]

    # Zero is a valid wrapped timestamp, including for a frame without distances.
    new_frame = LinktrackNodeframe2(id=source_id, system_time=0)
    wait_for(lambda: 0 in local_stamps(received) and 0 in local_stamps(transmitted),
             lambda: frame2_pub.publish(new_frame))
    local = next(msg for msg in received if msg.id == source_id and msg.system_time == 0)
    serial = next(msg for msg in transmitted if msg.id == source_id and msg.system_time == 0)
    assert local.odom.pose.pose.position.x == serial.pose.position.x == 5.0
    assert not local.distances and not serial.distances


@pytest.mark.parametrize('bridge', [300], indirect=True)
def test_local_drops_frame_delayed_before_callback(bridge):
    received, transmitted, frame2_pub, _, odom_pub, wait_for, process = bridge
    received.clear()
    transmitted.clear()
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    observe_for(wait_for, 0.25, lambda: odom_pub.publish(odom))
    late = LinktrackNodeframe2(id=63, system_time=30000)
    # The age limit exceeds a send period, so ignoring publication age would
    # transmit the sample regardless of timer phase after the process resumes.
    process.send_signal(signal.SIGSTOP)
    try:
        _, status = os.waitpid(process.pid, os.WUNTRACED)
        assert os.WIFSTOPPED(status)
        frame2_pub.publish(late)
        time.sleep(0.55)
    finally:
        process.send_signal(signal.SIGCONT)

    observe_for(wait_for, 0.45, lambda: odom_pub.publish(odom))
    assert not any(msg.id == late.id for msg in received + transmitted)

    fresh = LinktrackNodeframe2(id=late.id, system_time=late.system_time + 20)
    wait_for(lambda: all(any(msg.id == fresh.id and msg.system_time == fresh.system_time
                             for msg in messages) for messages in (received, transmitted)),
             lambda: frame2_pub.publish(fresh))
