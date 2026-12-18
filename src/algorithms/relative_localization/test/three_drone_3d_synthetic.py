"""Deterministic checks for the offline three-drone 3D solver."""

from itertools import combinations
import json

import numpy as np

from three_drone_3d_solver import fit_graph, fit_pair, predict


REFERENCE_ID = 2
TRANSFORMS = {
    1: np.array([3.6, -2.5, 1.9, np.deg2rad(110.0)]),
    2: np.zeros(4),
    3: np.array([-2.8, 3.3, -2.4, np.deg2rad(-102.0)]),
}
EDGES = tuple(combinations(TRANSFORMS, 2))
FIT_SAMPLES_PER_EDGE = 130
POSITION_TOLERANCE_M = 1e-4
YAW_TOLERANCE_RAD = 1e-4


def rotation(yaw):
    cosine, sine = np.cos(yaw), np.sin(yaw)
    return np.array([[cosine, -sine, 0], [sine, cosine, 0], [0, 0, 1]])


def apply_transform(transform, positions):
    return positions @ rotation(transform[3]).T + transform[:3]


def local_positions(robot_id, seconds):
    """Create distinct horizontal and vertical motion on each robot."""
    if robot_id == 1:
        return np.column_stack((
            5 * np.sin(0.37 * seconds) + 0.16 * seconds,
            3 * np.cos(0.61 * seconds + 0.7),
            1.8 * np.sin(0.73 * seconds - 0.3),
        ))
    if robot_id == 2:
        return np.column_stack((
            4 * np.cos(0.56 * seconds - 0.5),
            5 * np.sin(0.29 * seconds) - 0.11 * seconds,
            2.3 * np.cos(0.47 * seconds + 0.5),
        ))
    return np.column_stack((
        3 * np.sin(0.77 * seconds + 1.2) - 0.12 * seconds,
        5 * np.cos(0.43 * seconds),
        2 * np.sin(0.38 * seconds - 0.6) + np.cos(0.83 * seconds),
    ))


def range_rows(transforms, planar=False):
    samples = {}
    for edge_index, (a, b) in enumerate(EDGES):
        time_ms = np.arange(180) * 120 + 17 * edge_index
        left = local_positions(a, time_ms / 1e3)
        right = local_positions(b, time_ms / 1e3)
        if planar:
            left[:, 2] = right[:, 2] = 0.0
        difference = apply_transform(transforms[b], right) - apply_transform(transforms[a], left)
        samples[a, b] = np.column_stack((time_ms, left, right, np.linalg.norm(difference, axis=1)))
    return samples


def known_pair_transform(edge):
    """Return the exact map from the second local frame to the first."""
    first, second = (TRANSFORMS[robot_id] for robot_id in edge)
    translation = rotation(first[3]).T @ (second[:3] - first[:3])
    return np.r_[translation, second[3] - first[3]]


def transform_errors(estimated, expected):
    translation = np.linalg.norm(estimated[:3] - expected[:3])
    yaw_error = estimated[3] - expected[3]
    return float(translation), float(abs(np.arctan2(np.sin(yaw_error), np.cos(yaw_error))))


def mirror_height_check():
    """Two distinct signed heights predict exactly the same planar-track ranges."""
    original = range_rows(TRANSFORMS, planar=True)
    reflected = range_rows({
        robot_id: transform * np.array([1, 1, -1, 1])
        for robot_id, transform in TRANSFORMS.items()
    }, planar=True)
    range_gap = max(float(np.max(np.abs(original[edge][:, 7] - reflected[edge][:, 7])))
                    for edge in EDGES)
    branch_separation = 2 * max(abs(TRANSFORMS[b][2] - TRANSFORMS[a][2]) for a, b in EDGES)
    if range_gap >= 1e-12 or branch_separation <= 1.0:
        raise AssertionError("Planar mirror fixture lost its signed height ambiguity")

    edge = (1, 3)
    candidate_heights = [
        float(candidate.transforms[1][2]) for candidate in fit_pair(original[edge], 3)
        if candidate.rmse_m < POSITION_TOLERANCE_M
    ]
    true_height = known_pair_transform(edge)[2]
    for expected in (true_height, -true_height):
        if not any(abs(height - expected) < POSITION_TOLERANCE_M for height in candidate_heights):
            raise AssertionError(
                f"Pair solver missed the planar mirror branch at {expected:.3f} m")
    return {
        "max_range_difference_m": range_gap,
        "max_signed_relative_height_difference_m": float(branch_separation),
        "pair_signed_height_candidates_m": sorted(candidate_heights),
    }


def verify_solver():
    """Check 3D recovery and an exact mirror ambiguity, then return JSON metrics."""
    samples = range_rows(TRANSFORMS)
    training = {edge: rows[:FIT_SAMPLES_PER_EDGE] for edge, rows in samples.items()}
    pairs = {edge: fit_pair(rows, 3) for edge, rows in training.items()}
    if any(not candidates for candidates in pairs.values()):
        raise AssertionError("Synthetic 3D fixture did not produce a solution on every edge")

    pair_errors = [transform_errors(candidates[0].transforms[1], known_pair_transform(edge))
                   for edge, candidates in pairs.items()]
    graph = fit_graph(training, pairs, reference=REFERENCE_ID, dimensions=3)
    if not graph or set(graph[0].transforms) != set(TRANSFORMS):
        raise AssertionError("Synthetic 3D fixture did not produce a three-robot graph solution")
    solution = graph[0]
    graph_errors = [transform_errors(solution.transforms[robot_id], expected)
                    for robot_id, expected in TRANSFORMS.items()]
    pair_position, pair_yaw = map(float, np.max(pair_errors, axis=0))
    graph_position, graph_yaw = map(float, np.max(graph_errors, axis=0))
    if max(pair_position, graph_position) > POSITION_TOLERANCE_M:
        raise AssertionError(
            f"Synthetic translation errors are {pair_position:.6g}, {graph_position:.6g} m")
    if max(pair_yaw, graph_yaw) > YAW_TOLERANCE_RAD:
        raise AssertionError(f"Synthetic yaw errors are {pair_yaw:.6g}, {graph_yaw:.6g} rad")

    heldout_ranges, heldout_vectors = [], []
    for (a, b), rows in samples.items():
        future = rows[FIT_SAMPLES_PER_EDGE:]
        heldout_ranges.extend(predict(future, (a, b), solution.transforms, 3) - future[:, 7])
        left_delta = (apply_transform(solution.transforms[a], future[:, 1:4])
                      - apply_transform(TRANSFORMS[a], future[:, 1:4]))
        right_delta = (apply_transform(solution.transforms[b], future[:, 4:7])
                       - apply_transform(TRANSFORMS[b], future[:, 4:7]))
        heldout_vectors.extend(right_delta - left_delta)

    vector_error = float(np.max(np.linalg.norm(heldout_vectors, axis=1)))
    height_error = float(np.max(np.abs(np.asarray(heldout_vectors)[:, 2])))
    range_error = float(np.max(np.abs(heldout_ranges)))
    if max(vector_error, range_error) > POSITION_TOLERANCE_M:
        raise AssertionError(
            f"Synthetic held-out vector/range errors are {vector_error:.6g}, {range_error:.6g} m")
    if solution.observability_ratio <= 1e-6:
        raise AssertionError("Synthetic spatial fixture is locally degenerate")

    return {
        "training_samples": FIT_SAMPLES_PER_EDGE * len(EDGES),
        "heldout_samples": len(heldout_ranges),
        "pair_max_translation_error_m": pair_position,
        "pair_max_yaw_error_deg": float(np.rad2deg(pair_yaw)),
        "graph_max_translation_error_m": graph_position,
        "graph_max_yaw_error_deg": float(np.rad2deg(graph_yaw)),
        "graph_observability_ratio": solution.observability_ratio,
        "heldout_max_3d_relative_vector_error_m": vector_error,
        "heldout_max_relative_height_error_m": height_error,
        "heldout_max_range_error_m": range_error,
        "planar_mirror": mirror_height_check(),
    }


if __name__ == "__main__":
    print(json.dumps(verify_solver(), indent=2))
