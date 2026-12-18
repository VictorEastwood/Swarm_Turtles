"""Load the archived three-drone observations onto one UWB time axis."""

from collections import Counter, defaultdict
from contextlib import closing
from dataclasses import dataclass
import math
from pathlib import Path
import sqlite3

import numpy as np


MAX_ODOM_BRACKET_MS = 250


@dataclass
class ReplayData:
    tracks: dict[int, np.ndarray]  # UWB ms, x, y, z
    quaternions: dict[int, np.ndarray]  # UWB ms, qx, qy, qz, qw
    ranges: dict[tuple[int, int], np.ndarray]  # UWB ms, first xyz, second xyz, distance m
    gnss: dict[int, np.ndarray]  # UWB ms, east, north
    metadata: dict


def interpolate(track, times, max_gap_ms):
    """Interpolate a sorted, unique-time track with the runtime's bracket rule."""
    times = np.asarray(times, dtype=float)
    result = np.full((len(times), track.shape[1] - 1), np.nan)
    if not len(track):
        return result
    time = track[:, 0]
    after = np.searchsorted(time, times)
    right = np.minimum(after, len(time) - 1)
    left = np.maximum(after - 1, 0)
    exact = (after < len(time)) & (time[right] == times)
    result[exact] = track[right[exact], 1:]
    width = time[right] - time[left]
    bracket = ~exact & (after > 0) & (after < len(time)) & (width <= max_gap_ms)
    left, right = left[bracket], right[bracket]
    fraction = (times[bracket] - time[left]) / width[bracket]
    result[bracket] = track[left, 1:] + fraction[:, None] * (track[right, 1:] - track[left, 1:])
    return result


def archive_db(path):
    wal = path.with_name(path.name + "-wal")
    if wal.is_file() and wal.stat().st_size:
        raise ValueError(f"Archive requires a checkpointed SQLite file: {path}")
    return closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True))


def put_observation(table, key, value):
    if key not in table:
        table[key] = value
        return 0
    if table[key] != value:
        raise ValueError(f"Receiver archives disagree on observation {key}")
    return 1


def load_odometry(root):
    poses, directed = defaultdict(dict), defaultdict(dict)
    archive_counts, receiver_runs = {}, {}
    pose_duplicates = range_duplicates = 0
    paths = sorted(root.glob("**/receiver_*/run_*/odom_dist_id_*.db"))
    for path in paths:
        receiver = int(path.parents[1].name.split("_")[-1])
        source = int(path.stem.split("_")[-1])
        if receiver_runs.setdefault(receiver, path.parent) != path.parent:
            raise ValueError(f"Select one archived run for receiver {receiver} under {root}")

        with archive_db(path) as database:
            rows = database.execute("""
                SELECT source_id, system_time, position_x, position_y, position_z,
                       orientation_x, orientation_y, orientation_z, orientation_w
                FROM messages ORDER BY system_time, id
            """).fetchall()
            readings = database.execute("""
                SELECT target_id, system_time, distance_m
                FROM messages JOIN distances ON messages.id = distances.message_id
                WHERE distance_m > 0 AND target_id != source_id
                ORDER BY system_time, messages.id
            """).fetchall()

        valid_positions = 0
        for robot, time, *pose in rows:
            if robot != source:
                raise ValueError(f"Unexpected source {robot} in archive {path}")
            if any(value is None or not math.isfinite(value) for value in pose):
                continue
            if sum(value * value for value in pose[3:]) <= 1e-12:
                continue
            pose_duplicates += put_observation(poses[source], time, tuple(pose))
            valid_positions += 1

        for target, time, distance in readings:
            if math.isfinite(distance):
                range_duplicates += put_observation(directed[source, target], time, distance)

        archive_counts.setdefault(str(receiver), {})[str(source)] = {
            "file": str(path.relative_to(root)),
            "messages": len(rows),
            "valid_pose_rows": valid_positions,
            "positive_range_rows": len(readings),
        }

    if len(poses) != 3:
        raise ValueError(
            f"Expected three source odometry tracks under {root}, found {sorted(poses)}")
    pose_rows = {
        robot: np.array([(time, *observations[time]) for time in sorted(observations)])
        for robot, observations in sorted(poses.items())
    }
    tracks = {robot: rows[:, :4] for robot, rows in pose_rows.items()}
    quaternions = {robot: rows[:, (0, 4, 5, 6, 7)] for robot, rows in pose_rows.items()}

    by_pair_time = defaultdict(lambda: defaultdict(list))
    for (source, target), observations in directed.items():
        if source in tracks and target in tracks:
            pair = tuple(sorted((source, target)))
            for time, distance in observations.items():
                by_pair_time[pair][time].append(distance)

    ranges, range_counts = {}, {}
    for (first, second), observations in sorted(by_pair_time.items()):
        times = np.array(sorted(observations))
        a = interpolate(tracks[first], times, MAX_ODOM_BRACKET_MS)
        b = interpolate(tracks[second], times, MAX_ODOM_BRACKET_MS)
        distances = np.array([np.mean(observations[time]) for time in times])
        aligned = np.isfinite(a).all(axis=1) & np.isfinite(b).all(axis=1)
        ranges[first, second] = np.column_stack((times, a, b, distances))[aligned]
        range_counts[f"{first}-{second}"] = {
            "unique_pair_times": len(times),
            "same_time_reciprocal_averages": sum(
                len(values) == 2 for values in observations.values()),
            "aligned_rows": int(aligned.sum()),
        }

    return tracks, quaternions, ranges, {
        "replay_time_axis": "source UWB system_time (ms)",
        "max_odom_bracket_ms": MAX_ODOM_BRACKET_MS,
        "receiver_source_counts": archive_counts,
        "unique_source_odometry_rows": {str(robot): len(track) for robot, track in tracks.items()},
        "duplicate_receiver_pose_rows": pose_duplicates,
        "duplicate_receiver_directed_range_rows": range_duplicates,
        "pair_range_counts": range_counts,
    }


def load_gnss(root):
    updates, info, offsets = {}, {}, {}
    paths = sorted(root.glob("**/local_*/run_*/local_data_id_*.db"))
    for path in paths:
        robot = int(path.stem.split("_")[-1])
        if str(robot) in info:
            raise ValueError(
                f"Select one archived local GNSS database for robot {robot} under {root}")
        with archive_db(path) as database:
            rows = database.execute("""
                SELECT uwb_system_time, gps_time_utc_us, gps_timestamp_sample_us,
                       latitude_deg, longitude_deg, fix_type
                FROM rtk_samples ORDER BY uwb_system_time, id
            """).fetchall()
            columns = [row[1] for row in database.execute("PRAGMA table_info(rtk_samples)")]

        by_utc, valid_rows = {}, 0
        sample_stamps = set()
        for uwb, utc, sample, lat, lon, fix in rows:
            if fix is None or fix < 3 or lat is None or lon is None:
                continue
            if not (-90 <= lat <= 90 and -180 <= lon <= 180) or (lat == lon == 0):
                continue
            valid_rows += 1
            if sample is not None:
                sample_stamps.add(sample)
            # The first UWB row per GPS UTC limits the lag from the logger's latest-sample cache.
            if utc is not None and utc > 0:
                by_utc.setdefault(utc, (uwb, lat, lon))

        counts = Counter(str(row[-1]) if row[-1] is not None else "null" for row in rows)
        info[str(robot)] = {
            "file": str(path.relative_to(root)),
            "cached_rows": len(rows),
            "fix_type_counts": dict(counts),
            "valid_horizontal_rows": valid_rows,
            "unique_gps_sample_timestamps": len(sample_stamps),
            "unique_gps_utc_updates": len(by_utc),
            "rtk_samples_columns": columns,
        }
        if by_utc:
            utc = np.array(sorted(by_utc), dtype=np.int64)
            data = np.array([by_utc[stamp] for stamp in utc])
            offsets[robot] = utc - data[:, 0].astype(np.int64) * 1000
            updates[robot] = (utc, data[:, 1:])

    details = {"robots": info, "horizontal_frame": "WGS84 local tangent east/north (m)"}
    if not updates:
        return {}, details

    # The boards have unrelated Unix and monotonic clocks. UTC differences are evaluated
    # in integer microseconds before subtracting the shared offset for the UWB replay.
    offset_us = int(np.median(np.concatenate(list(offsets.values()))))
    origin_robot = min(updates)
    lat_0, lon_0 = updates[origin_robot][1][0]
    lat_0_rad = math.radians(lat_0)
    wgs84_radius_m, eccentricity_squared = 6378137.0, 6.69437999014e-3
    curvature = 1 - eccentricity_squared * math.sin(lat_0_rad) ** 2
    east_scale = wgs84_radius_m * math.cos(lat_0_rad) / math.sqrt(curvature)
    north_scale = wgs84_radius_m * (1 - eccentricity_squared) / curvature ** 1.5
    gnss = {}
    for robot, (utc, positions) in updates.items():
        lat, lon = positions.T
        gnss[robot] = np.column_stack((
            (utc - offset_us) / 1000,
            np.deg2rad(lon - lon_0) * east_scale,
            np.deg2rad(lat - lat_0) * north_scale,
        ))
        robot_offset_us = int(np.median(offsets[robot]))
        info[str(robot)].update({
            "gps_utc_minus_uwb_median_us": robot_offset_us,
            "gps_utc_to_uwb_p95_abs_residual_ms": float(
                np.quantile(np.abs(offsets[robot] - offset_us), 0.95) / 1000),
            "gps_utc_update_median_interval_ms": (
                float(np.median(np.diff(utc)) / 1000) if len(utc) > 1 else None),
        })
    details.update({
        "gps_utc_minus_uwb_shared_median_us": offset_us,
        "origin_latitude_deg": float(lat_0),
        "origin_longitude_deg": float(lon_0),
    })
    return gnss, details


def load_replay(root: Path) -> ReplayData:
    """Merge receivers' archived messages and align ranges and GNSS for offline scoring."""
    root = Path(root)
    tracks, quaternions, ranges, metadata = load_odometry(root)
    gnss, metadata["gnss_reference"] = load_gnss(root)
    return ReplayData(tracks, quaternions, ranges, gnss, metadata)
