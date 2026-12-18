"""Verify live topics, disk samples and run invalidation through the real recorder."""

import json
import math
import os
from pathlib import Path
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from nlink_interfaces.msg import LinktrackNodeframe2
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.msg import (
    CurrentRelativePose, CurrentRelativePoseArray, InitialRelativeTransformArray,
    RobotDistance, RobotOdomDist,
)


def rotate(x, y, yaw):
    return (math.cos(yaw) * x - math.sin(yaw) * y,
            math.sin(yaw) * x + math.cos(yaw) * y)


def close(a, b):
    return abs(a - b) < 0.002


@pytest.mark.parametrize(
    "custom_root,algorithm",
    [
        (False, "basic_ls_v1"), (True, "two_stage_gnc_v1"),
        (False, "huber_tree_v2"), (False, "huber_bias_v3"),
    ],
    ids=["domain-root-basic", "custom-root-gnc", "domain-root-huber-v2", "domain-root-bias-v3"],
)
def test_three_robots_wrap_sampling_and_invalidation(
    tmp_path, monkeypatch, custom_root, algorithm
):
    domain_id = 51
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain_id))
    storage_root = (
        tmp_path if custom_root else
        tmp_path / 'log' / f'robot_domain_id_{domain_id}' / 'relative_localization')
    context = Context()
    rclpy.init(context=context)
    namespace = '/relative_test_' + uuid.uuid4().hex
    node = rclpy.create_node('test', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    recorder_exe = Path(get_package_prefix('data_logger')) / 'lib/data_logger'
    recorder_exe /= 'odom_dist_continuous_logger_node'
    processes = []
    env = dict(os.environ, ROS_LOG_DIR=str(tmp_path / 'ros_logs'))

    def start(executable, **settings):
        arguments = [str(executable), '--ros-args', '-r', '__ns:=' + namespace]
        if custom_root:
            arguments += ['-p', 'storage_root:=' + str(storage_root)]
        for name, value in settings.items():
            arguments += ['-p', f'{name}:={value}']
        log = tmp_path / f'node-{len(processes)}.log'
        with log.open('w') as output:
            process = subprocess.Popen(
                arguments, stdout=output, stderr=subprocess.STDOUT, env=env, cwd=tmp_path)
        processes.append((process, log))
        return process

    def logs():
        return '\n'.join(path.read_text() for _, path in processes)

    frames = node.create_publisher(LinktrackNodeframe2, 'nlink_linktrack_nodeframe2', 10)
    odom = node.create_publisher(RobotOdomDist, 'robot_odom_dist', 100)
    fixed = []
    current = []
    node.create_subscription(
        InitialRelativeTransformArray, 'initial_relative_transforms', fixed.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(
        CurrentRelativePoseArray, 'current_relative_poses', current.append, 10)

    def step():
        frame = LinktrackNodeframe2()
        frame.id = 1
        frames.publish(frame)
        executor.spin_once(timeout_sec=0.02)

    def wait(predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            step()
        assert predicate(), logs()

    truth = {1: (0.0, 0.0, 0.0), 2: (1.5, -1.2, 0.37), 7: (-1.8, 3.9, -0.58)}
    raw_origin = 2**32 - 1000

    def world(robot, k):
        t = k * 0.21
        return (robot + 4 * math.cos(0.41 * t + 0.4 * robot) + 0.3 * t,
                -0.4 * robot + 3 * math.sin(0.54 * t - robot) - 0.1 * t)

    def send(k):
        for robot in (1, 2, 7) if k >= 12 else (1, 2):
            x, y, angle = truth[robot]
            wx, wy = world(robot, k)
            px, py = rotate(wx - x, wy - y, -angle)
            msg = RobotOdomDist()
            msg.id = robot
            msg.system_time = (raw_origin + 100 * k) % (2**32)
            msg.odom.pose.pose.position.x = px
            msg.odom.pose.pose.position.y = py
            yaw = 0.013 * k - angle
            msg.odom.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.odom.pose.pose.orientation.w = math.cos(yaw / 2)
            if robot in (1, 2) and (robot == 1 or k >= 12):
                distance = RobotDistance()
                distance.id = 2 if robot == 1 else 7
                qx, qy = world(distance.id, k)
                distance.dis = math.hypot(wx - qx, wy - qy)
                msg.distances.append(distance)
            odom.publish(msg)
        step()

    try:
        recorder = start(recorder_exe, commit_period_ms=20)
        start(os.environ['ONLINE_SOLVER'], algorithm=algorithm, first_solve_delay_sec=0.5,
              solve_period_sec=0.25, sample_count_per_pair=24, min_samples_per_pair=20,
              alignment_wait_ms=100, publish_rate_hz=50.0, odom_timeout_sec=2.0)
        wait(lambda: odom.get_subscription_count() == 1 and frames.get_subscription_count() == 1
             and node.count_publishers(namespace + '/initial_relative_transforms')
             and node.count_publishers(namespace + '/current_relative_poses'))
        for k in range(80):
            send(k)
        wait(lambda: fixed and {p.id for p in fixed[-1].transforms} == {2, 7})
        answer = fixed[-1]
        assert answer.id == 1 and answer.solution_id
        for p in answer.transforms:
            x, y, angle = truth[p.id]
            assert close(p.transform.translation.x, x)
            assert close(p.transform.translation.y, y)
            assert close(2 * math.atan2(p.transform.rotation.z, p.transform.rotation.w), angle)

        for k in range(80, 86):
            send(k)
        wait(lambda: current and len(current[-1].poses) == 2 and
             all(p.status == CurrentRelativePose.VALID for p in current[-1].poses))
        live = current[-1]
        assert live.id == 1 and live.solution_id
        for p in live.poses:
            k = ((p.system_time - raw_origin) % (2**32)) // 100
            ax, ay = world(1, k)
            bx, by = world(p.id, k)
            x, y = rotate(bx - ax, by - ay, -0.013 * k)
            assert close(p.pose.position.x, x)
            assert close(p.pose.position.y, y)
            assert close(p.pose.orientation.z, 0.0)

        receiver = storage_root / 'receiver_001'
        assert (receiver / 'current').readlink() == Path('run_000001')
        result = receiver / 'current' / 'localization_attempts.jsonl'

        def read_reports():
            if not result.exists():
                return {}
            reports = map(json.loads, result.read_text().splitlines())
            return {row['solution_id']: row for row in reports}

        wait(lambda: answer.solution_id in read_reports())
        report = read_reports()[answer.solution_id]
        assert report['algorithm'] == algorithm
        assert report['status'] == 'accepted'
        rows = report['pair_statistics']
        assert {(row['a'], row['b']) for row in rows} == {(1, 2), (2, 7)}
        assert all(row['selected'] == min(24, row['available']) for row in rows)
        assert int(report['cutoff_system_time_ms']) > 2**32
        assert report['solve_ms'] >= 0

        wait(lambda: current and
             {p.status for p in current[-1].poses} == {CurrentRelativePose.STALE})
        recorder.terminate()
        assert recorder.wait(timeout=8) == 0
        wait(lambda: fixed and not fixed[-1].solution_id and
             current and not current[-1].solution_id)
        start(recorder_exe, commit_period_ms=20)
        wait(lambda: odom.get_subscription_count() == 1)
        send(90)
        wait(lambda: (receiver / 'current').readlink() == Path('run_000002'))
        assert not fixed[-1].transforms

        if not custom_root:
            archive = receiver / 'run_000001'
            archived_files = {path.name: path.read_bytes() for path in archive.iterdir()}
            replay_reports = []
            replay_poses = []
            for speed in ('0.0', '20.0'):
                output = tmp_path / ('replay-' + speed)
                arguments = [os.environ['ONLINE_SOLVER'], '--ros-args', '-r', '__ns:=/replay',
                             '-p', f'run_dir:={archive}', '-p', f'result_dir:={output}',
                             '-p', f'algorithm:={algorithm}',
                             '-p', f'speed:={speed}', '-p', 'first_solve_delay_sec:=3.5',
                             '-p', 'sample_count_per_pair:=24']
                replay = subprocess.run(arguments, env=env, cwd=tmp_path, capture_output=True,
                                        text=True, timeout=10)
                assert replay.returncode == 0, replay.stderr
                reports = (output / 'localization_attempts.jsonl').read_text().splitlines()
                entries = list(map(json.loads, reports))
                assert entries and entries[0]['status'] == 'accepted'
                for entry in entries:
                    assert entry['algorithm'] == algorithm
                    entry.pop('solve_ms')
                    entry.pop('solution_id')
                replay_reports.append(entries)
                poses = (output / 'current_relative_poses.csv').read_text().splitlines()[1:]
                replay_poses.append([row.split(',')[:1] + row.split(',')[2:] for row in poses])
            assert replay_reports[0] == replay_reports[1]
            assert replay_poses[0] and replay_poses[0] == replay_poses[1]
            assert {path.name: path.read_bytes() for path in archive.iterdir()} == archived_files
    finally:
        for process, _ in reversed(processes):
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=8)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
