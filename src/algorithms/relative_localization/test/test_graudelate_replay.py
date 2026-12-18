"""
Run the actual Graudelate solvers on the same snapshots as the online baselines.

Run with python3 and the Graudelate workspace path. Requires C++17, pkg-config,
Qt5Core, SQLite, Eigen and NumPy. Inputs are read-only; outputs default to /tmp.
"""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import signal
import sqlite3
import subprocess
import tempfile
import time

import numpy as np


HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[3]
PARTIAL = "graudelate_tree_allow_partial"
METHODS = ("basic_ls_v1", "two_stage_gnc_v1", "graudelate_tree", "graudelate_joint", PARTIAL)


def build(output, vendor):
    flags = shlex.split(subprocess.check_output(
        ["pkg-config", "--cflags", "--libs", "Qt5Core", "sqlite3", "eigen3"], text=True))
    core = HERE.parent / "src"
    online = core / "online_se"
    compiler = ["g++", "-std=c++17", "-O3", "-fPIC", "-Wall", "-Wextra", "-Wpedantic"]
    vendor_obj = output / "graudelate_se2.o"
    subprocess.run([
        *compiler, "-Donline_localization=graudelate_localization",
        "-Dbasic_least_squares=graudelate_basic_least_squares",
        "-c", vendor / "online_se2.cpp", "-o", vendor_obj, *flags,
    ], check=True)
    binary = output / "benchmark"
    subprocess.run([
        *compiler, "-I", core, "-I", vendor,
        f'-DGRAUDELATE_SE2_HEADER="{vendor / "online_se2.hpp"}"',
        HERE / "graudelate_replay_benchmark.cpp", online / "localization_runtime.cpp",
        online / "factory.cpp", online / "estimator_2d.cpp", online / "pair_fit_2d.cpp",
        online / "estimator_3d.cpp", core / "io/online_storage.cpp",
        vendor_obj, "-o", binary, *flags,
    ], check=True)
    return binary


def reference_tracks(root, fix_type):
    if fix_type is None:
        return {}, {}
    samples, odometry = {}, {}
    with tempfile.TemporaryDirectory(prefix="graudelate-gnss-") as scratch:
        for original in sorted(root.glob("**/local_*/run_000001/local_data_id_*.db")):
            copy = Path(scratch) / original.name
            shutil.copy2(original, copy)
            wal = original.with_name(original.name + "-wal")
            if wal.is_file():
                shutil.copy2(wal, copy.with_name(wal.name))
            with closing(sqlite3.connect(copy.as_uri() + "?mode=ro", uri=True)) as db:
                rid = int(original.stem[-3:])
                fixes = db.execute("""
                    SELECT min(uwb_system_time),latitude_deg,longitude_deg
                    FROM rtk_samples
                    WHERE fix_type=? AND gps_time_utc_us>0
                    GROUP BY gps_time_utc_us ORDER BY 1
                """, (fix_type,)).fetchall()
                if fix_type == 6:
                    rows = np.asarray(db.execute("""
                        SELECT system_time,position_x,position_y,orientation_x,orientation_y,
                               orientation_z,orientation_w FROM uwb_frames
                        WHERE position_x IS NOT NULL AND position_y IS NOT NULL
                          AND orientation_w IS NOT NULL ORDER BY system_time
                    """).fetchall(), dtype=float)
                    finite = np.all(np.isfinite(rows), axis=1)
                    nonzero = np.linalg.norm(rows[:, 3:], axis=1) > 1e-12
                    rows = rows[finite & nonzero]
                    q = rows[:, 3:] / np.linalg.norm(rows[:, 3:], axis=1)[:, None]
                    x, y, z, w = q.T
                    yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
                    odometry[rid] = np.column_stack((rows[:, :3], yaw))
            if fixes:
                samples[rid] = np.asarray(fixes)
    latitude, longitude = samples[1][0, 1:]
    phi = math.radians(latitude)
    e2 = 6.69437999014e-3
    radius_e = 6378137 * math.cos(phi) / math.sqrt(1 - e2 * math.sin(phi)**2)
    radius_n = 6378137 * (1 - e2) / (1 - e2 * math.sin(phi)**2)**1.5
    return {
        rid: np.column_stack((rows[:, 0], np.deg2rad(rows[:, 2] - longitude) * radius_e,
                              np.deg2rad(rows[:, 1] - latitude) * radius_n))
        for rid, rows in samples.items()
    }, odometry


def interpolate(samples, time):
    index = np.searchsorted(samples[:, 0], time)
    if index < len(samples) and samples[index, 0] == time:
        return samples[index, 1:]
    if index == 0 or index == len(samples):
        return None
    before, after = samples[index - 1:index + 1]
    duration = after[0] - before[0]
    if duration > 200:
        return None
    return before[1:] + (time - before[0]) / duration * (after[1:] - before[1:])


def align_reference_yaw(gnss, odometry):
    if not odometry:
        return {}, None
    # Calibrate each receiver's heading with its own RTK/LIO prefix.
    # Score later samples only, and never use the peer trajectory to calibrate the receiver.
    end = max(data[0, 0] for data in gnss.values()) + 120_000
    calibrations = {}
    for rid, data in odometry.items():
        samples = [(pose[:2], point) for time, *point in gnss[rid][::5]
                   if time <= end and (pose := interpolate(data, time)) is not None]
        if len(samples) < 2:
            continue
        local, world = (np.asarray(v) for v in zip(*samples, strict=True))
        if np.linalg.norm(np.ptp(local, axis=0)) < 5.0:
            continue
        local, world = local - local.mean(axis=0), world - world.mean(axis=0)
        dot = np.sum(local * world)
        cross = np.sum(local[:, 0] * world[:, 1] - local[:, 1] * world[:, 0])
        angle = math.atan2(cross, dot)
        c, s = math.cos(angle), math.sin(angle)
        error = local @ np.array(((c, s), (-s, c))) - world
        calibrations[rid] = {
            "yaw_rad": angle, "samples": len(local),
            "prefix_fit_rmse_m": float(np.sqrt(np.mean(np.sum(error**2, axis=1)))),
        }
    return calibrations, end


def load_ranges(runs):
    output = {}
    for run in runs:
        receiver = int(run.parent.name[-3:])
        for db_file in sorted(run.glob("odom_dist_id_*.db")):
            source = int(db_file.stem[-3:])
            with closing(sqlite3.connect(
                    db_file.as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
                for peer in {1, 2, 3} - {source}:
                    output[receiver, source, peer] = np.asarray(db.execute("""
                        SELECT m.system_time,d.distance_m FROM messages m
                        JOIN distances d ON m.id=d.message_id
                        WHERE d.target_id=? AND d.distance_m>0 ORDER BY m.system_time
                    """, (peer,)).fetchall())
    return output


def nearest_range(rows, time):
    if not len(rows):
        return None
    index = np.searchsorted(rows[:, 0], time)
    nearest = min(rows[max(0, index - 1):index + 1], key=lambda row: abs(row[0] - time))
    return nearest[1] if abs(nearest[0] - time) <= 100 else None


def read_method(root, runs, method):
    attempts, poses = {}, {}
    for run in runs:
        directory = root / run.parent.name / method
        reports = [json.loads(line) for line in
                   (directory / "localization_attempts.jsonl").read_text().splitlines()]
        attempts[run.parent.name] = reports
        cutoff = {r["solution_id"]: int(r["cutoff_system_time_ms"]) for r in reports}
        with (directory / "current_relative_poses.csv").open() as file:
            for row in csv.DictReader(file):
                sid, time = row["solution_id"], int(row["system_time_ms"])
                # Every range admitted to scoring is later than the same snapshot cutoff.
                if row["status"] != "1" or time <= cutoff[sid] + 100:
                    continue
                key = (int(row["receiver_id"]), int(row["peer_id"]), int(sid), time)
                poses.setdefault(key, (float(row["x"]), float(row["y"]), float(row["yaw"])))
    return attempts, poses


def error_summary(errors, unit="m"):
    errors = np.asarray(errors)
    if not len(errors):
        return None
    return {
        "samples": len(errors), f"rmse_{unit}": float(np.sqrt(np.mean(np.square(errors)))),
        f"median_abs_{unit}": float(np.median(np.abs(errors))),
        f"p95_abs_{unit}": float(np.quantile(np.abs(errors), 0.95)),
    }


def metric(poses, reference):
    return error_summary([math.hypot(*poses[k][:2]) - value for k, value in reference.items()])


def vector_metric(poses, reference):
    return error_summary([math.dist(poses[k][:2], value) for k, value in reference.items()])


def reciprocal_error(attempts, common_pairs):
    by_receiver = {
        int(name[-3:]): [{t["robot_id"]: t for t in step["initial_transforms"]} for step in values]
        for name, values in attempts.items()
    }
    translations, angles = [], []
    for a, b, step in common_pairs:
        forward, backward = by_receiver[a][step][b], by_receiver[b][step][a]
        c, s = math.cos(backward["yaw"]), math.sin(backward["yaw"])
        x, y = backward["x"], backward["y"]
        translations.append(math.hypot(forward["x"] + c * x + s * y, forward["y"] - s * x + c * y))
        angles.append(abs(math.degrees(math.remainder(
            forward["yaw"] + backward["yaw"], 2 * math.pi))))
    return {
        "pairs": len(translations),
        "p95_translation_m": float(np.quantile(translations, 0.95)) if translations else None,
        "p95_yaw_deg": float(np.quantile(angles, 0.95)) if angles else None,
    }


def available_reciprocals(attempts):
    directional = {(int(receiver[-3:]), t["robot_id"], step)
                   for receiver, reports in attempts.items() for step, row in enumerate(reports)
                   for t in row["initial_transforms"]}
    return {(a, b, step) for a, b, step in directional if a < b and (b, a, step) in directional}


def compare(name, output, runs, gnss, odometry):
    results = {method: read_method(output, runs, method) for method in METHODS}
    ranges = load_ranges(runs)
    same_pose_keys = set.intersection(*(set(poses) for _, poses in results.values()))
    assert same_pose_keys, "no time-matched poses across all methods"
    same_partial_keys = set(results["basic_ls_v1"][1]) & set(results[PARTIAL][1])
    calibrations, calibration_end = align_reference_yaw(gnss, odometry)
    expected, held_out, reference_vectors = {}, {}, {}
    for key in sorted(same_pose_keys | same_partial_keys):
        receiver, peer, _, time = key
        if receiver in gnss and peer in gnss:
            a, b = interpolate(gnss[receiver], time), interpolate(gnss[peer], time)
            if a is not None and b is not None:
                delta = b - a
                expected[key] = np.linalg.norm(delta)
                if receiver in calibrations and time > calibration_end:
                    pose = interpolate(odometry[receiver], time)
                    if pose is not None:
                        heading = calibrations[receiver]["yaw_rad"] + pose[2]
                        c, s = math.cos(heading), math.sin(heading)
                        reference_vectors[key] = (c * delta[0] + s * delta[1],
                                                  -s * delta[0] + c * delta[1])
        distances = [distance for a, b in ((receiver, peer), (peer, receiver))
                     if (distance := nearest_range(ranges[receiver, a, b], time)) is not None]
        if distances:
            held_out[key] = sum(distances) / len(distances)

    common_gnss = {k: v for k, v in expected.items() if k in same_pose_keys}
    common_uwb = {k: v for k, v in held_out.items() if k in same_pose_keys}
    common_vectors = {k: v for k, v in reference_vectors.items() if k in same_pose_keys}
    common_reciprocals = set.intersection(*(available_reciprocals(a) for a, _ in results.values()))
    summary = {}
    baseline = results["basic_ls_v1"][0]
    same_fields = ("cutoff_system_time_ms", "receive_seq", "solve_inputs", "parameters")
    for method, (attempts, poses) in results.items():
        reports = []
        for receiver, reference in baseline.items():
            for a, b in zip(attempts[receiver], reference, strict=True):
                assert all(a[field] == b[field] for field in same_fields), (method, name)
                reports.append(a)
        summary[method] = {
            "attempts": len(reports),
            "full_solutions": sum(len(row["initial_transforms"]) == 2 for row in reports),
            "pair_statuses": dict(Counter(
                p["status"] for r in reports for p in r["pair_statistics"])),
            "usable_unique_poses": len(poses), "common_poses": len(same_pose_keys),
            "gnss_horizontal_distance": metric(poses, common_gnss),
            "held_out_uwb_distance": metric(poses, common_uwb),
            "rtk_relative_xy": vector_metric(poses, common_vectors),
            "reciprocal_consistency": reciprocal_error(attempts, common_reciprocals),
            "median_solve_ms": float(np.median([row["solve_ms"] for row in reports])),
            "p95_solve_ms": float(np.quantile([row["solve_ms"] for row in reports], 0.95)),
            "by_receiver_round": {
                f"{receiver:03}/{step}": {
                    "gnss_distance": metric(poses, {k: v for k, v in common_gnss.items()
                                                    if k[0] == receiver and k[2] == step}),
                    "held_out_uwb": metric(
                        poses, {
                            k: v for k, v in common_uwb.items()
                            if k[0] == receiver and k[2] == step
                        }),
                }
                for receiver, step in sorted({(k[0], k[2]) for k in same_pose_keys})
            },
        }
        if name == "2026_11_30":
            key = (1, 3, 3, 749927)
            summary[method]["end_1_to_3_m"] = math.hypot(*poses[key][:2]) if key in poses else None
    if calibrations:
        summary["rtk_reference_calibration"] = calibrations
    summary["partial_policy_comparison"] = {
        method: {
            "common_poses": len(same_partial_keys),
            "gnss_horizontal_distance": metric(
                results[method][1], {k: v for k, v in expected.items() if k in same_partial_keys}),
            "held_out_uwb_distance": metric(
                results[method][1], {k: v for k, v in held_out.items() if k in same_partial_keys}),
        }
        for method in ("basic_ls_v1", PARTIAL)
    }
    return summary


def source_checkpoints(run, manifest):
    rows = []
    for database in manifest["databases"]:
        source = database["source_id"]
        path = run / database["file"]
        with closing(sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
            rows.extend((seq, arrival, source, stamp) for seq, arrival, stamp in db.execute(
                "SELECT receive_seq,receive_steady_ns,system_time FROM messages "
                "WHERE receive_seq<=?",
                (int(database["last_committed_receive_seq"]),)))
    rows.sort()
    origin = rows[0][1]
    progress = {}
    ref_cutoff = None
    elapsed = 0
    checkpoints = []
    for seq, arrival, source, stamp in rows:
        step = max(elapsed, (arrival - origin) // 5_000_000_000)
        if step > elapsed and len(progress) == len(manifest["databases"]):
            checkpoints.append((dict(progress), ref_cutoff))
        elapsed = step
        progress[source] = seq
        if source == manifest["receiver_id"]:
            ref_cutoff = max(ref_cutoff or 0, stamp - 250)
    checkpoints.append((dict(progress), ref_cutoff))
    return checkpoints


def shadow_release(run, root, binary, domain):
    manifest = json.loads((run / "run.json").read_text())
    checkpoints = source_checkpoints(run, manifest)
    receiver = run.parent.name
    directory = root / receiver
    copy = directory / run.name
    copy.mkdir(parents=True)
    for database in manifest["databases"]:
        shutil.copy2(run / database["file"], copy / database["file"])
    (directory / "current").symlink_to(run.name)
    manifest["status"] = "recording"

    def commit(sequences):
        for database in manifest["databases"]:
            database["last_committed_receive_seq"] = str(sequences[database["source_id"]])
        temp = copy / "run.json.tmp"
        temp.write_text(json.dumps(manifest))
        temp.replace(copy / "run.json")

    events = directory / "events.jsonl"
    events.touch()
    status = directory / "status.json"
    env = dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(domain),
               ROS_LOG_DIR=str(directory / "ros_logs"))
    args = [binary, "--ros-args", "-p", f"storage_root:={root}", "-p", f"events_path:={events}",
            "-p", f"status_path:={status}", "-p", f"receiver_id:={manifest['receiver_id']}"]
    decisions, evaluations, ticks = [], [], []
    epoch, current_candidate = None, None
    with ((copy / ".active.lock").open("wb") as lock, events.open() as reader,
          (directory / "process.log").open("w") as log):
        fcntl.flock(lock, fcntl.LOCK_EX)
        commit(checkpoints[0][0])
        process = subprocess.Popen(args, env=env, stdout=log, stderr=subprocess.STDOUT)

        def wait_for(predicate):
            nonlocal epoch, current_candidate
            until = time.monotonic() + 10.0
            while time.monotonic() < until and process.poll() is None:
                position = reader.tell()
                line = reader.readline()
                if not line.endswith("\n"):
                    reader.seek(position)
                    time.sleep(0.02)
                    continue
                row = json.loads(line)
                event = row["event"]
                if event == "tick":
                    ticks.append(row)
                    if predicate(row):
                        return
                elif event == "epoch_aligned":
                    epoch = row["start_ms"]
                elif event == "evaluation":
                    evaluations.append(row)
                elif event == "candidate":
                    current_candidate = row.get("candidate_id")
                elif event == "would_publish":
                    score = (
                        "current_rmse" if row["candidate_id"] == current_candidate else "best_rmse"
                    )
                    row["holdout_rmse_m"] = evaluations[-1][score]
                    decisions.append(row)
            raise RuntimeError(f"shadow did not reach the requested frontier: {directory}")

        try:
            for progress, cutoff in checkpoints:
                commit(progress)
                wait_for(lambda tick: tick["aligned"] and (tick["cutoff_ms"] or 0) >= cutoff)
            assert epoch is not None
            last = math.floor((checkpoints[-1][1] - epoch) / 5000) * 5
            if last >= 30 and (not evaluations or evaluations[-1]["elapsed_s"] < last):
                wait_for(lambda _: evaluations and evaluations[-1]["elapsed_s"] >= last)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        if process.returncode:
            raise RuntimeError(
                f"shadow exited with {process.returncode}: {directory / 'process.log'}")
    data = [json.loads(line) for line in events.read_text().splitlines()]
    degraded = Counter(row["reason"] for row in data if row["event"] == "degraded")
    return {
        "windows": len(evaluations),
        "incomplete_windows": sum(min(row["counts"]) < 20 for row in evaluations),
        "decisions": decisions,
        "reasons": dict(Counter(row["reason"] for row in evaluations)),
        "published_degraded_windows": sum(degraded.values()),
        "degraded_reasons": dict(degraded),
        "post_first_publish_windows": sum(
            bool(decisions) and row["elapsed_s"] > decisions[0]["elapsed_s"]
            for row in evaluations),
        "max_processing_tick_ms": max(row["work_ms"] for row in ticks),
        "processing_ticks_over_200ms": sum(row["work_ms"] > 200 for row in ticks),
    }


def summarize_synthetic(path):
    buckets = {}
    for line in path.read_text().splitlines():
        row = json.loads(line)
        buckets.setdefault(row["scenario"], {}).setdefault(row["method"], []).append(row)
    for methods in buckets.values():
        for method, runs in methods.items():
            solved = [row for row in runs if row["peers"] > 0]
            methods[method] = {
                "trials": len(runs), "nonempty": len(solved),
                "both_peers": sum(row["peers"] == 2 for row in solved),
                "future_xy_m": error_summary([row["future_xy_rmse_m"] for row in solved]),
                "yaw_deg": error_summary([row["yaw_rmse_deg"] for row in solved], "deg"),
            }
    return buckets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("graudelate", type=Path, help="Graudelate-Workspace root")
    parser.add_argument("--output", type=Path, help="new directory for the build and results")
    parser.add_argument(
        "--shadow-binary", type=Path,
        help="also replay release policies using the built Graudelate shadow_solver")
    parser.add_argument("--sample-budgets", type=int, nargs="*", default=[],
                        help="additional sample caps for the 11/30 sensitivity test")
    args = parser.parse_args()
    vendor = (
        args.graudelate / "Sourcecode/vio_joint_localization/src/gate_live_shadow/vendor"
    ).resolve()
    output = (
        args.output.resolve() if args.output else Path(tempfile.mkdtemp(prefix="graudelate-ab-"))
    )
    if args.output:
        output.mkdir(parents=True, exist_ok=False)
    print(f"Output in {output}", flush=True)
    binary = build(output, vendor)
    synthetic = output / "synthetic.jsonl"
    subprocess.run([binary, "--synthetic", synthetic], check=True)
    (output / "synthetic_summary.json").write_text(
        json.dumps(summarize_synthetic(synthetic), indent=2) + "\n")
    print("Completed controlled ground-truth stress cases", flush=True)
    datasets = {
        "2026_11_23": (WORKSPACE / "data/2026_11_23/First", None, 6),
        "2026_11_24": (WORKSPACE / "data/2026_11_24", None, None),
        "2026_11_30": (WORKSPACE / "log/2026_11_30/First_recovered",
                       WORKSPACE / "log/2026_11_30/First", 3),
    }
    summary = {}
    sensitivity = {}
    release_inputs = []
    for name, (archive, original, fix_type) in datasets.items():
        runs = sorted(archive.glob("**/receiver_*/run_000001"))
        assert len(runs) == 3, f"missing receiver runs in {archive}"
        gnss, odometry = reference_tracks(original or archive, fix_type)
        for run in runs:
            subprocess.run([binary, run, output / name / run.parent.name], check=True)
        summary[name] = compare(name, output / name, runs, gnss, odometry)
        print(f"Compared {name} on {len(runs)} receiver archives", flush=True)
        if name == "2026_11_30":
            for budget in dict.fromkeys(args.sample_budgets):
                if budget == 500:
                    continue
                study = output / "sensitivity" / str(budget)
                for run in runs:
                    subprocess.run([binary, run, study / run.parent.name, str(budget)], check=True)
                sensitivity[budget] = compare(name, study, runs, gnss, odometry)
        release_inputs.extend((run, output / "release" / name) for run in runs)
    if sensitivity:
        (output / "sensitivity_summary.json").write_text(json.dumps(sensitivity, indent=2) + "\n")
    if args.shadow_binary:
        with ThreadPoolExecutor(max_workers=len(release_inputs)) as pool:
            futures = {
                (root.name, run.parent.name): pool.submit(
                    shadow_release, run, root, args.shadow_binary.resolve(), 41 + i)
                for i, (run, root) in enumerate(release_inputs)
            }
            release = {}
            for (name, receiver), future in futures.items():
                release.setdefault(name, {})[receiver] = future.result()
        (output / "release_summary.json").write_text(json.dumps(release, indent=2) + "\n")
    report = output / "summary.json"
    report.write_text(json.dumps(summary, indent=2) + "\n")
    print(report)


if __name__ == "__main__":
    main()
