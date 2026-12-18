"""Verify spatial localization on the node's shared live topics."""

import json
import math
import os
import subprocess
import time
import uuid

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.msg import (
    CurrentRelativePose, CurrentRelativePoseArray, InitialRelativeTransformArray,
    LocalizationInput, RobotDistance,
)
from std_msgs.msg import String


def _multiply(left, right):
    ax, ay, az, aw = left
    bx, by, bz, bw = right
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _inverse(quaternion):
    x, y, z, w = quaternion
    return (-x, -y, -z, w)


def _rotate(quaternion, point):
    return _multiply(_multiply(quaternion, (*point, 0.0)), _inverse(quaternion))[:3]


def _body_rotation(yaw, pitch, roll):
    rotation_x = (math.sin(roll / 2), 0.0, 0.0, math.cos(roll / 2))
    rotation_y = (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))
    rotation_z = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    return _multiply(rotation_z, _multiply(rotation_y, rotation_x))


def _xyz(vector):
    return (vector.x, vector.y, vector.z)


def _xyzw(quaternion):
    return (*_xyz(quaternion), quaternion.w)


def _assert_rotation(actual, expected, tolerance):
    assert math.hypot(*actual) == pytest.approx(1.0, abs=1e-8)
    closer = min(math.dist(actual, expected), math.dist(actual, tuple(-q for q in expected)))
    assert closer < tolerance


def _observations(step):
    time_s = step * 0.13
    positions = (
        (7.0 * math.sin(0.67 * time_s) + 0.21 * time_s,
         5.0 * math.cos(1.12 * time_s), 3.0 * math.sin(1.19 * time_s)),
        (6.0 * math.cos(0.92 * time_s) - 0.16 * time_s,
         4.0 * math.sin(0.85 * time_s + 0.4), 4.0 * math.cos(0.55 * time_s - 0.6)),
    )
    orientations = (
        _body_rotation(0.08 * time_s, -0.26, 0.18),
        _body_rotation(-0.05 * time_s, 0.31, -0.22),
    )
    return positions, orientations


@pytest.mark.parametrize(
    'algorithm,range_bias,position_tolerance,rotation_tolerance',
    [('v1_huber_graph_3d', 0.0, 0.02, 0.002), ('v2_huber_graph_3d', 0.32, 0.08, 0.006)],
    ids=['explicit_v1', 'default_v2'],
)
def test_spatial_node_publishes_full_body_pose(
        tmp_path, monkeypatch, algorithm, range_bias, position_tolerance, rotation_tolerance):
    """Recover a spatial fixed transform and publish a tilted current body pose."""
    reference, remote = 5, 49
    translation = (4.1, -2.8, 3.7)
    rotation = _body_rotation(0.58, 0.0, 0.0)
    run = uuid.uuid4()
    namespace = '/spatial_test_' + run.hex
    monkeypatch.setenv('ROS_DOMAIN_ID', '52')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('test', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    incoming = node.create_publisher(LocalizationInput, 'localization_input', 100)
    fixed, current, reports = [], [], []
    node.create_subscription(
        InitialRelativeTransformArray, 'initial_relative_transforms', fixed.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(
        CurrentRelativePoseArray, 'current_relative_poses', current.append, 10)
    node.create_subscription(String, 'localization_diagnostics', reports.append, 10)

    log_path = tmp_path / 'solver.log'
    command = [os.environ['ONLINE_SOLVER'], '--ros-args', '-r', '__ns:=' + namespace,
               '-p', 'alignment_wait_ms:=100',
               '-p', 'first_solve_delay_sec:=8.0', '-p', 'solve_period_sec:=0.2',
               '-p', 'sample_count_per_pair:=100', '-p', 'min_samples_per_pair:=25',
               '-p', 'run_timeout_sec:=8.0', '-p', 'odom_timeout_sec:=3.0']
    if algorithm == 'v1_huber_graph_3d':
        command.extend(('-p', f'algorithm:={algorithm}'))
    with log_path.open('w') as log:
        process = subprocess.Popen(command, cwd=tmp_path, stdout=log, stderr=subprocess.STDOUT)

    def wait_for(predicate, timeout=8.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline and process.poll() is None:
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), log_path.read_text()

    origin_ms = 1000

    def send(step):
        points, quaternions = _observations(step)
        aligned_peer = tuple(x + shift for x, shift in zip(_rotate(rotation, points[1]),
                                                           translation))
        for index, robot in enumerate((reference, remote)):
            message = LocalizationInput(kind=LocalizationInput.OBSERVATION, run_uuid=str(run),
                                        receiver_id=reference, receive_seq=step * 2 + index + 1,
                                        receive_steady_ns=time.monotonic_ns())
            message.observation.id = robot
            message.observation.system_time = origin_ms + step * 100
            pose = message.observation.odom.pose.pose
            pose.position.x, pose.position.y, pose.position.z = points[index]
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (
                quaternions[index])
            if robot == reference:
                message.observation.distances = [RobotDistance(
                    id=remote, dis=math.dist(points[0], aligned_peer) + range_bias)]
            incoming.publish(message)
        executor.spin_once(timeout_sec=0.01)

    try:
        wait_for(lambda: incoming.get_subscription_count() == 1 and node.count_publishers(
            namespace + '/current_relative_poses'))
        incoming.publish(LocalizationInput(kind=LocalizationInput.BEGIN, run_uuid=str(run),
                                           receiver_id=reference))
        for step in range(165):
            send(step)
        wait_for(lambda: fixed and fixed[-1].transforms and current and current[-1].poses
                 and current[-1].solution_id == fixed[-1].solution_id
                 and current[-1].poses[0].status == CurrentRelativePose.VALID)

        solution = fixed[-1]
        assert solution.id == reference and len(solution.transforms) == 1
        transform = solution.transforms[0]
        assert transform.id == remote
        assert _xyz(transform.transform.translation) == pytest.approx(
            translation, abs=position_tolerance)
        _assert_rotation(_xyzw(transform.transform.rotation), rotation, rotation_tolerance)

        update = current[-1]
        assert update.id == reference and len(update.poses) == 1
        peer = update.poses[0]
        assert peer.id == remote and (peer.system_time - origin_ms) % 100 == 0
        points, body = _observations((peer.system_time - origin_ms) // 100)
        local_from_world = _inverse(body[0])
        displacement = tuple(
            peer_axis + shift - local_axis for peer_axis, shift, local_axis in zip(
                _rotate(rotation, points[1]), translation, points[0]))
        expected_position = _rotate(local_from_world, displacement)
        expected_attitude = _multiply(local_from_world, _multiply(rotation, body[1]))
        assert abs(expected_position[2]) > 0.3
        assert math.hypot(*expected_attitude[:2]) > 0.1
        assert _xyz(peer.pose.position) == pytest.approx(
            expected_position, abs=position_tolerance)
        _assert_rotation(_xyzw(peer.pose.orientation), expected_attitude, rotation_tolerance)

        def report_for_solution():
            return next((report for report in (json.loads(entry.data) for entry in reports)
                         if report['solution_id'] == solution.solution_id), None)

        wait_for(report_for_solution)
        report = report_for_solution()
        assert report['algorithm'] == algorithm and report['status'] == 'accepted'
        if algorithm == 'v2_huber_graph_3d':
            assert report['link_bias_refinement_applied'] is True
        else:
            assert 'link_bias_refinement_applied' not in report
        stored_pose, = report['initial_transforms']
        assert stored_pose['z'] == pytest.approx(translation[2], abs=position_tolerance)
        _assert_rotation(tuple(stored_pose[key] for key in ('qx', 'qy', 'qz', 'qw')),
                         rotation, rotation_tolerance)
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
