"""
Replay the three-drone UWB/LIO archive without starting ROS or changing the node.

Run from any directory with Python 3, NumPy, SciPy and Matplotlib. The default
input and output paths are relative to the workspace, not the working directory.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from three_drone_3d_data import MAX_ODOM_BRACKET_MS, interpolate, load_replay
from three_drone_3d_solver import fit_graph, fit_pair, predict
from three_drone_3d_synthetic import verify_solver


WORKSPACE = Path(__file__).resolve().parents[4]
DEFAULT_INPUT = WORKSPACE / "log/2026_12_5"
DEFAULT_OUTPUT = WORKSPACE / "data/2026_12_05/relative_localization_3d"
REFERENCE = 2
CHECK_EDGE = (2, 3)
EDGES = ((1, 2), (1, 3), CHECK_EDGE)
GNSS_MAX_GAP_MS = 250
TRAIN_LIMIT = 500
METHOD_LABELS = {
    "pair_2d": "2D pair",
    "graph_2d": "2D graph",
    "pair_3d": "3D pair",
    "graph_3d": "3D graph",
}


def edge_key(edge):
    return f"{edge[0]}-{edge[1]}"


def yaw_matrix(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def transform_points(points, transform):
    return points @ yaw_matrix(transform[3]).T + transform[:3]


def stats(errors):
    errors = np.asarray(errors)
    if not len(errors):
        raise ValueError("Cannot score an empty interval")
    return {
        "samples": len(errors),
        "rmse_m": float(np.sqrt(np.mean(errors**2))),
        "median_abs_m": float(np.median(np.abs(errors))),
        "p95_abs_m": float(np.quantile(np.abs(errors), 0.95)),
        "max_abs_m": float(np.max(np.abs(errors))),
    }


def fit_enu_yaw(data, start_ms, end_ms):
    # Estimate a single coordinate convention from robot 2 alone. No peer GNSS
    # enters this calibration, and no GNSS enters the UWB/LIO estimator.
    track = data.tracks[REFERENCE]
    track = track[(start_ms <= track[:, 0]) & (track[:, 0] <= end_ms)]
    gnss = interpolate(data.gnss[REFERENCE], track[:, 0], GNSS_MAX_GAP_MS)
    valid = np.isfinite(gnss).all(axis=1)
    local, world = track[valid, 1:3], gnss[valid]
    if len(local) < 30 or np.linalg.norm(np.ptp(local, axis=0)) < 5:
        raise ValueError("Insufficient reference-robot motion to calibrate ENU yaw")
    local = local - local.mean(axis=0)
    world = world - world.mean(axis=0)
    cross = np.sum(local[:, 0] * world[:, 1] - local[:, 1] * world[:, 0])
    yaw = np.arctan2(cross, np.sum(local * world))
    rotation = yaw_matrix(yaw)[:2, :2]
    errors = np.linalg.norm(local @ rotation.T - world, axis=1)
    return rotation, {"yaw_deg": float(np.rad2deg(yaw)), "fit": stats(errors),
                      "start_ms": float(start_ms), "end_ms": float(end_ms)}


def gnss_holdout(data, start_ms, end_ms):
    times = np.arange(start_ms, end_ms + 1, 200.0)
    local = {r: interpolate(data.tracks[r], times, MAX_ODOM_BRACKET_MS) for r in CHECK_EDGE}
    enu = {r: interpolate(data.gnss[r], times, GNSS_MAX_GAP_MS) for r in CHECK_EDGE}
    gnss_vector = enu[3] - enu[2]
    valid = np.isfinite(gnss_vector).all(axis=1)
    for track in local.values():
        valid &= np.isfinite(track).all(axis=1)
    return times[valid], {r: p[valid] for r, p in local.items()}, gnss_vector[valid]


def fit_methods(training):
    methods = {}
    for dimensions, suffix in ((2, "2d"), (3, "3d")):
        pair_fits = {edge: fit_pair(training[edge], dimensions) for edge in EDGES}
        for edge, fits in pair_fits.items():
            if not fits:
                raise RuntimeError(f"No {suffix} solution for edge {edge}")
        direct = pair_fits[CHECK_EDGE]
        graph = fit_graph(training, pair_fits, reference=REFERENCE, dimensions=dimensions)
        if not graph:
            raise RuntimeError(f"No {suffix} graph solution")
        methods[f"pair_{suffix}"] = (dimensions, direct, {2: 0, 3: 1})
        methods[f"graph_{suffix}"] = (dimensions, graph, {r: r for r in (1, 2, 3)})
    return methods


def candidate_summary(fits, robot_keys, heldout, gnss, enu_rotation, dimensions):
    best = fits[0]
    _, positions, reference = gnss
    candidates = []
    for candidate in fits:
        transforms = {r: candidate.transforms[key] for r, key in robot_keys.items()}
        relative = transform_points(positions[3], transforms[3]) - positions[2]
        horizontal = np.linalg.norm(relative[:, :2] @ enu_rotation.T - reference, axis=1)
        ranges = heldout[CHECK_EDGE]
        slant_error = predict(ranges, CHECK_EDGE, transforms, 3) - ranges[:, -1]
        candidates.append({
            "robust_score_m": candidate.robust_rmse_m,
            "robust_score_gap_m": candidate.robust_rmse_m - best.robust_rmse_m,
            "train_range_rmse_m": candidate.rmse_m,
            "jacobian_singular_values": candidate.singular_values.tolist(),
            "observability_ratio": candidate.observability_ratio,
            "transforms_xyz_yaw_rad": {str(r): value.tolist() for r, value in transforms.items()},
            "heldout_2_3_slant": stats(slant_error),
            "heldout_2_3_gnss_horizontal": stats(horizontal),
            "heldout_2_3_relative_z_median_m": (
                float(np.median(relative[:, 2])) if dimensions == 3 else None
            ),
        })
    return {
        "count": len(candidates),
        "within_1mm_huber": sum(f.robust_rmse_m - best.robust_rmse_m <= .001 for f in fits),
        "candidates": candidates,
    }


def score_window(training, heldout, gnss, enu_rotation):
    methods = fit_methods(training)
    scores = {}
    plot_series = {}
    for name, (dimensions, fits, robot_keys) in methods.items():
        transform = {r: fits[0].transforms[key] for r, key in robot_keys.items()}
        range_errors = {
            edge: predict(samples, edge, transform, dimensions) - samples[:, -1]
            for edge, samples in heldout.items() if set(edge) <= transform.keys()
        }
        # An additional common slant score lifts the planar transforms with each
        # LIO z sample and zero inter-origin z offset, without fitting again.
        slant_errors = range_errors if dimensions == 3 else {
            edge: predict(heldout[edge], edge, transform, 3) - heldout[edge][:, -1]
            for edge in range_errors
        }
        _, positions, gnss_vector = gnss
        relative = transform_points(positions[3], transform[3]) - positions[2]
        delta_enu = relative[:, :2] @ enu_rotation.T - gnss_vector
        horizontal_error = np.linalg.norm(delta_enu, axis=1)
        height = relative[:, 2]
        scores[name] = {
            "heldout_uwb_by_edge": {edge_key(edge): stats(e) for edge, e in range_errors.items()},
            "heldout_uwb_all_evaluated_edges": stats(np.concatenate(list(range_errors.values()))),
            "heldout_slant_by_edge": {
                edge_key(edge): stats(e) for edge, e in slant_errors.items()
            },
            "heldout_slant_all_evaluated_edges": stats(
                np.concatenate(list(slant_errors.values()))),
            "heldout_gnss_2_3_horizontal": stats(horizontal_error),
            "relative_z_2_to_3_span_m": float(np.ptp(height)) if dimensions == 3 else None,
            "relative_z_2_to_3_median_m": float(np.median(height)) if dimensions == 3 else None,
            **candidate_summary(fits, robot_keys, heldout, gnss, enu_rotation, dimensions),
        }
        plot_series[name] = (horizontal_error, height, slant_errors[CHECK_EDGE])
    final_graph = methods["graph_3d"][1][0].transforms
    z = final_graph[3][2]
    alternate = next((candidate for candidate in methods["graph_3d"][1]
                      if candidate.transforms[3][2] * z < 0), None)
    alternative_height = None
    if alternate is not None:
        positions = gnss[1]
        alternative_height = positions[3][:, 2] - positions[2][:, 2] + alternate.transforms[3][2]
    return scores, plot_series, final_graph, alternative_height


def sample_attitudes(track, times):
    valid = np.isfinite(interpolate(track, times, MAX_ODOM_BRACKET_MS)).all(axis=1)
    attitudes = np.full((len(times), 4), np.nan)
    if len(track) >= 2 and valid.any():
        attitudes[valid] = Slerp(track[:, 0], Rotation.from_quat(track[:, 1:]))(
            times[valid]).as_quat()
    return attitudes


def export_poses(output, data, transforms, origin_ms, pose_start_ms, end_ms):
    times = np.arange(pose_start_ms, end_ms + 1, 200.0)
    local = {r: interpolate(data.tracks[r], times, MAX_ODOM_BRACKET_MS) for r in transforms}
    attitudes = {r: sample_attitudes(data.quaternions[r], times) for r in transforms}
    with (output / "heldout_poses.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["uwb_time_ms", "elapsed_s", "reference_id", "peer_id",
                         "lio2_dx_m", "lio2_dy_m", "lio2_dz_m",
                         "body2_dx_m", "body2_dy_m", "body2_dz_m",
                         "body2_relative_qx", "body2_relative_qy",
                         "body2_relative_qz", "body2_relative_qw"])
        rows_written = 0
        for peer in sorted(set(transforms) - {REFERENCE}):
            relative = transform_points(local[peer], transforms[peer]) - local[REFERENCE]
            position_ok = np.isfinite(relative).all(axis=1)
            quat_ref, quat_peer = attitudes[REFERENCE], attitudes[peer]
            pose_ok = (
                position_ok & np.isfinite(quat_ref).all(axis=1)
                & np.isfinite(quat_peer).all(axis=1)
            )
            body_pose = np.full((len(times), 7), np.nan)
            if pose_ok.any():
                inverse_ref = Rotation.from_quat(quat_ref[pose_ok]).inv()
                yaw = Rotation.from_euler("z", transforms[peer][3])
                peer_body = Rotation.from_quat(quat_peer[pose_ok])
                body_pose[pose_ok, :3] = inverse_ref.apply(relative[pose_ok])
                body_pose[pose_ok, 3:] = (inverse_ref * yaw * peer_body).as_quat()
            for time, position, pose in zip(
                times[position_ok], relative[position_ok], body_pose[position_ok]
            ):
                writer.writerow([f"{time:.0f}", f"{(time - origin_ms) / 1000:.3f}",
                                 REFERENCE, peer, *position,
                                 *(value if np.isfinite(value) else "" for value in pose)])
                rows_written += 1
    return rows_written


def plot_holdout(output, origin_ms, times, ranges, series, alternative_height):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = dict(zip(METHOD_LABELS, ("#a66b12", "#8559a6", "#238572", "#254d86")))
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, constrained_layout=True)
    elapsed = (times - origin_ms) / 1000
    range_elapsed = (ranges[:, 0] - origin_ms) / 1000
    for method, (horizontal, height, range_error) in series.items():
        style = {"color": colors[method], "label": METHOD_LABELS[method], "linewidth": 1.15}
        axes[0].plot(elapsed, horizontal, **style)
        if method.endswith("3d"):
            axes[1].plot(elapsed, height, **style)
        if method.startswith("graph"):
            axes[2].plot(range_elapsed, range_error, alpha=.8, **style)
    if alternative_height is not None:
        axes[1].plot(elapsed, alternative_height, "--", color="#687681",
                     linewidth=1.1, label="3D graph, alternate height offset")
    axes[0].set_ylabel("GNSS horizontal\nvector error (m)")
    axes[1].set_ylabel("Estimated relative z (m)")
    axes[2].set_ylabel("UWB slant residual (m)")
    axes[2].set_xlabel("Seconds from common replay start")
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend(loc="upper left", framealpha=.9, ncol=2)
    fig.suptitle("Robots 2 and 3 | Common chronological holdout")
    fig.savefig(output / "heldout.png", dpi=160)
    plt.close(fig)


def run_replay(root, output, train_seconds, synthetic):
    data = load_replay(root)
    empty_edges = [edge for edge in EDGES if not len(data.ranges.get(edge, ()))]
    if empty_edges:
        raise ValueError(f"No synchronized UWB and odometry observations on edges {empty_edges}")
    missing_gnss = set(CHECK_EDGE) - data.gnss.keys()
    if missing_gnss:
        raise ValueError(f"No horizontal GNSS reference for robots {sorted(missing_gnss)}")
    origin_ms = max(data.ranges[edge][0, 0] for edge in EDGES)
    end_ms = min(data.ranges[edge][-1, 0] for edge in EDGES)
    last_cutoff_ms = origin_ms + 1000 * max(train_seconds)
    holdout_start_ms = last_cutoff_ms + MAX_ODOM_BRACKET_MS
    if holdout_start_ms >= end_ms:
        raise ValueError("The training windows leave no synchronized data for evaluation")
    heldout = {edge: rows[(holdout_start_ms < rows[:, 0]) & (rows[:, 0] <= end_ms)]
               for edge, rows in data.ranges.items() if edge in EDGES}
    enu_rotation, calibration = fit_enu_yaw(data, max(origin_ms, last_cutoff_ms - 90_000),
                                            last_cutoff_ms)
    gnss = gnss_holdout(data, holdout_start_ms, end_ms)
    metadata = {
        "input": str(root),
        "data": data.metadata,
        "reference_robot": REFERENCE,
        "heldout_start_ms": float(holdout_start_ms),
        "heldout_end_ms": float(end_ms),
        "shared_start_ms": float(origin_ms),
        "enu_yaw_calibration": calibration,
        "synthetic": synthetic,
        "windows": [],
    }
    for seconds in train_seconds:
        cutoff_ms = origin_ms + seconds * 1000
        available = {edge: rows[(origin_ms <= rows[:, 0]) & (rows[:, 0] <= cutoff_ms)]
                     for edge, rows in data.ranges.items()}
        training = {}
        for edge in EDGES:
            rows = available[edge]
            if len(rows) < 20:
                raise ValueError(f"Not enough training observations on edge {edge}")
            indices = np.linspace(0, len(rows) - 1, min(TRAIN_LIMIT, len(rows)), dtype=int)
            training[edge] = rows[indices]
        scores, series, transforms, alternative_height = score_window(
            training, heldout, gnss, enu_rotation)
        metadata["windows"].append({
            "train_seconds": seconds,
            "cutoff_ms": float(cutoff_ms),
            "train_available": {edge_key(e): len(rows) for e, rows in available.items()},
            "train_sampled": {edge_key(e): len(rows) for e, rows in training.items()},
            "methods": scores,
        })
        print(f"Completed training window {seconds:g} s", flush=True)
    output.mkdir(parents=True, exist_ok=True)
    metadata["heldout_pose_rows"] = export_poses(
        output, data, transforms, origin_ms, holdout_start_ms, end_ms)
    plot_holdout(output, origin_ms, gnss[0], heldout[CHECK_EDGE], series, alternative_height)
    (output / "metrics.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--train-seconds", type=float, nargs="+", default=[60, 120, 180])
    parser.add_argument("--synthetic-only", action="store_true")
    args = parser.parse_args()
    synthetic = verify_solver()
    if args.synthetic_only:
        print(json.dumps(synthetic, indent=2, allow_nan=False))
        return
    windows = sorted(set(args.train_seconds))
    if not all(np.isfinite(windows)) or windows[0] <= 0:
        parser.error("--train-seconds requires finite, positive window durations")
    run_replay(args.input.resolve(), args.output.resolve(), windows, synthetic)
    print(f"Results written to {args.output.resolve()}")


if __name__ == "__main__":
    main()
