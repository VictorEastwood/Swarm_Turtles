"""Verify persisted logger output, bounded queues, restart indices and SQLite backups."""

import json
import math
import os
from pathlib import Path
import sqlite3
import subprocess
import time
import uuid

from nav_msgs.msg import Odometry
from nlink_interfaces.msg import LinktrackNode2, LinktrackNodeframe2
from px4_msgs.msg import SensorGps
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import deserialize_message
from robot_interfaces.msg import RobotDistance, RobotOdomDist


@pytest.fixture
def ros(tmp_path):
    context = Context()
    rclpy.init(context=context)
    namespace = '/recording_' + uuid.uuid4().hex
    node = rclpy.create_node('test', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    processes = []
    streams = []

    def start(executable, parameters):
        log = tmp_path / ('process_' + str(len(processes)) + '.log')
        stream = log.open('w')
        streams.append(stream)
        command = [os.environ[executable], '--ros-args', '-r', '__ns:=' + namespace]
        for name, value in parameters.items():
            command += ['-p', name + ':=' + str(value)]
        environment = dict(os.environ, ROS_LOG_DIR=str(tmp_path / 'ros_logs'))
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                   env=environment)
        processes.append((process, log))
        return process, log

    def wait_for(predicate, publish=None):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            for process, log in processes:
                assert process.poll() is None, log.read_text()
            if predicate():
                return
            if publish:
                publish()
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), '\n'.join(log.read_text() for _, log in processes)

    try:
        yield node, start, wait_for
    finally:
        for process, _ in processes:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=8)
        for stream in streams:
            stream.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def query(path, sql):
    if not path.exists():
        return []
    with sqlite3.connect('file:' + str(path) + '?mode=ro', uri=True) as connection:
        try:
            return connection.execute(sql).fetchall()
        except sqlite3.OperationalError:
            return []


def test_local_identity_first_frame_and_restart(ros, tmp_path):
    node, start, wait_for = ros
    root = tmp_path / 'local'
    odom = node.create_publisher(Odometry, 'odom', 10)
    uwb = node.create_publisher(LinktrackNodeframe2, 'frame', 10)
    gps = node.create_publisher(SensorGps, 'gps', 10)
    parameters = {'output_root': root, 'odometry_topic': 'odom', 'node_frame2_topic': 'frame',
                  'rtk_topic': 'gps', 'commit_period_ms': 20}
    process, _ = start('LOCAL_LOGGER_EXECUTABLE', parameters)
    wait_for(lambda: all(p.get_subscription_count() > 0 for p in (odom, uwb, gps)))
    assert not list(root.rglob('*.db'))
    pose = Odometry()
    pose.pose.pose.position.x = 4.25
    pose.pose.pose.orientation.w = 1.0
    truth = SensorGps(latitude_deg=22.0, longitude_deg=114.0, fix_type=6)
    for _ in range(3):
        odom.publish(pose)
        gps.publish(truth)
        time.sleep(0.05)
    frame = LinktrackNodeframe2(id=0, system_time=4294967295, local_time=77)
    frame.nodes = [LinktrackNode2(id=7, dis=2.5, fp_rssi=-88.5, rx_rssi=-80.0)]
    uwb.publish(frame)
    path = root / 'local_000/run_000001/local_data_id_000.db'
    wait_for(lambda: query(path, 'SELECT system_time FROM uwb_frames') == [(4294967295,)])
    assert query(path, 'SELECT fp_rssi,rx_rssi FROM uwb_distances') == [(-88.5, -80.0)]
    assert query(path, 'SELECT position_x FROM uwb_frames') == [(4.25,)]
    assert query(path, 'SELECT latitude_deg,longitude_deg FROM rtk_samples') == [(22.0, 114.0)]
    process.terminate()
    assert process.wait(timeout=8) == 0
    process2, _ = start('LOCAL_LOGGER_EXECUTABLE', parameters)
    # wait_for checks the first child too, so use a bounded direct discovery loop here.
    deadline = time.monotonic() + 5
    second = root / 'local_000/run_000002/local_data_id_000.db'
    while time.monotonic() < deadline and not query(second, 'SELECT system_time FROM uwb_frames'):
        assert process2.poll() is None
        uwb.publish(frame)
        time.sleep(0.05)
    assert query(second, 'SELECT system_time FROM uwb_frames')
    first_meta = json.loads((path.parent / 'run.json').read_text())
    second_meta = json.loads((second.parent / 'run.json').read_text())
    assert first_meta['run_uuid'] != second_meta['run_uuid']
    assert first_meta['status'] == 'closed'


def test_received_messages_are_split_by_source_and_committed(ros, tmp_path):
    node, start, wait_for = ros
    root = tmp_path / 'received'
    publisher = node.create_publisher(RobotOdomDist, 'messages', 10)
    start('ODOM_LOGGER_EXECUTABLE', {
        'output_root': root, 'receiver_id': 1,
        'odom_dist_topic': 'messages', 'commit_period_ms': 20})
    wait_for(lambda: publisher.get_subscription_count() == 1)
    expected = {}
    for source in (1, 2, 7):
        message = RobotOdomDist(id=source, system_time=12345)
        message.local_time.sec = 55
        message.local_time.nanosec = 123
        message.odom.pose.pose.position.x = source + 0.25
        message.odom.pose.pose.orientation.w = 1.0
        message.odom.twist.twist.linear.y = 7.5
        message.odom.pose.covariance[0] = 0.125
        message.distances = [RobotDistance(id=201, dis=4.25, fp_rssi=-90.5, rx_rssi=-80.0)]
        expected[source] = message
        publisher.publish(message)
    run = root / 'receiver_001/run_000001'
    for source, message in expected.items():
        path = run / f'odom_dist_id_{source:03d}.db'
        wait_for(lambda: bool(query(path, 'SELECT payload FROM messages')))
        payload = query(path, 'SELECT payload FROM messages')[0][0]
        assert deserialize_message(payload, RobotOdomDist) == message
        assert query(path, 'SELECT target_id,distance_m,fp_rssi,rx_rssi FROM distances') == [
            (201, 4.25, -90.5, -80.0)]
        assert query(path, 'SELECT COUNT(DISTINCT source_id) FROM messages') == [(1,)]
        progress = query(path, "SELECT value FROM metadata WHERE key='last_committed_receive_seq'")
        assert int(progress[0][0]) > 0
    assert len(list(run.glob('*.db'))) == 3
    invalid = RobotOdomDist(id=7, system_time=12346)
    invalid.distances = [RobotDistance(
        id=201, dis=float('nan'), fp_rssi=float('nan'), rx_rssi=-80.0)]
    publisher.publish(invalid)
    path = run / 'odom_dist_id_007.db'
    wait_for(lambda: query(path, 'SELECT COUNT(*) FROM messages') == [(2,)])
    raw = query(path, 'SELECT payload FROM messages ORDER BY id DESC LIMIT 1')[0][0]
    restored = deserialize_message(raw, RobotOdomDist)
    assert math.isnan(restored.distances[0].dis)
    assert math.isnan(restored.distances[0].fp_rssi)
    structured = query(
        path, 'SELECT distance_m,fp_rssi FROM distances ORDER BY message_id DESC LIMIT 1')
    assert structured == [(None, None)]


def test_queue_is_bounded_while_waiting_for_receiver_id(ros, tmp_path):
    node, start, wait_for = ros
    root = tmp_path / 'bounded'
    publisher = node.create_publisher(RobotOdomDist, 'messages', 10)
    uwb = node.create_publisher(LinktrackNodeframe2, 'frame', 10)
    _, log = start('ODOM_LOGGER_EXECUTABLE', {
        'output_root': root, 'odom_dist_topic': 'messages', 'node_frame2_topic': 'frame',
        'queue_capacity': 3, 'commit_period_ms': 20})
    wait_for(lambda: publisher.get_subscription_count() == 1 and uwb.get_subscription_count() == 1)
    for stamp in range(4):
        publisher.publish(RobotOdomDist(id=7, system_time=stamp))
    wait_for(lambda: 'OdomDist queue overflow:' in log.read_text())
    assert not list(root.rglob('*.db'))
    uwb.publish(LinktrackNodeframe2(id=1))
    path = root / 'receiver_001/run_000001/odom_dist_id_007.db'
    wait_for(lambda: len(query(path, 'SELECT system_time FROM messages')) == 3)
    stamps = query(path, 'SELECT system_time FROM messages ORDER BY receive_seq')
    assert stamps == [(1,), (2,), (3,)]
    wait_for(lambda: (path.parent / 'run.json').exists())
    assert json.loads((path.parent / 'run.json').read_text())['queue_overflow_drops'] == '1'


def test_shutdown_commits_pending_received_message(ros, tmp_path):
    node, start, wait_for = ros
    root = tmp_path / 'shutdown'
    publisher = node.create_publisher(RobotOdomDist, 'messages', 10)
    process, _ = start('ODOM_LOGGER_EXECUTABLE', {
        'output_root': root, 'receiver_id': 1, 'odom_dist_topic': 'messages',
        'commit_period_ms': 10000, 'commit_interval': 10000})
    wait_for(lambda: publisher.get_subscription_count() == 1)
    publisher.publish(RobotOdomDist(id=2, system_time=999))
    path = root / 'receiver_001/run_000001/odom_dist_id_002.db'
    wait_for(path.exists)
    process.terminate()
    assert process.wait(timeout=8) == 0
    assert query(path, 'SELECT system_time FROM messages') == [(999,)]
    assert json.loads((path.parent / 'run.json').read_text())['status'] == 'closed'


def make_source(path, robot):
    connection = sqlite3.connect(path)
    connection.executescript('''
        PRAGMA journal_mode=WAL;
        CREATE TABLE uwb_frames(id INTEGER,robot_id INTEGER,local_time INTEGER,system_time INTEGER,
            position_x REAL,position_y REAL,orientation_x REAL,orientation_y REAL,
            orientation_z REAL,orientation_w REAL);
        CREATE TABLE uwb_distances(uwb_frame_id INTEGER,target_id INTEGER,distance_m REAL);
        CREATE TABLE rtk_samples(id INTEGER,uwb_system_time INTEGER,latitude_deg REAL,
            longitude_deg REAL,fix_type INTEGER);
    ''')
    connection.executemany('INSERT INTO uwb_frames VALUES(?,?,?,?,?,?,?,?,?,?)',
                           [(k, robot, k * 20, 1000 + k * 20, float(k), 0, 0, 0, 0, 1)
                            for k in range(3)])
    connection.executemany('INSERT INTO rtk_samples VALUES(?,?,?,?,?)',
                           [(k, 1000 + k * 20, 22.0, 114.0, 6) for k in range(3)])
    connection.commit()
    return connection


def test_collector_exports_active_wal_and_rejects_duplicate_ids(tmp_path):
    one = tmp_path / 'local_data_id_001.db'
    seven = tmp_path / 'local_data_id_007.db'
    first, second = make_source(one, 1), make_source(seven, 7)
    output = tmp_path / 'datasets'
    executable = os.environ['COLLECTOR_EXECUTABLE']
    try:
        assert Path(str(one) + '-wal').exists()
        result = subprocess.run([executable, '--output-root', str(output), str(one), str(seven)],
                                capture_output=True, text=True, timeout=15)
        assert result.returncode == 0, result.stderr
        dataset = output / 'dataset_000001'
        manifest = json.loads((dataset / 'dataset.json').read_text())
        assert manifest['status'] == 'ready'
        assert [r['robot_id'] for r in manifest['robots']] == [1, 7]
        for name in (one.name, seven.name):
            assert query(dataset / name, 'SELECT COUNT(*) FROM uwb_frames') == [(3,)]
        rejected = subprocess.run([executable, '--output-root', str(output), str(one), str(one)],
                                  capture_output=True, text=True, timeout=15)
        assert rejected.returncode != 0
        assert 'duplicate' in rejected.stderr
        failed_manifest = json.loads((output / 'dataset_000002/dataset.json').read_text())
        assert failed_manifest['status'] == 'failed'
        second.execute('UPDATE uwb_frames SET system_time=system_time+2000')
        second.commit()
        no_overlap = subprocess.run(
            [executable, '--output-root', str(output), str(one), str(seven)],
            capture_output=True, text=True, timeout=15)
        assert no_overlap.returncode != 0
        assert 'no common' in no_overlap.stderr
    finally:
        first.close()
        second.close()
