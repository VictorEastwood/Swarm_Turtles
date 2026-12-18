#!/usr/bin/env python3
"""Repair legacy logger databases and create static trajectory plots."""

import csv
import math
import sqlite3
from collections import Counter
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


WORKSPACE = Path(__file__).resolve().parents[1]
TEMP_ROOT = WORKSPACE / "temp"
OUTPUT_ROOT = TEMP_ROOT / "修复数据"
EARTH_RADIUS_M = 6378137.0
DATASETS = (
    ("2026_9_28/第一次实验/一号机", 1, "2026-09-28 exp1 robot1"),
    ("2026_9_28/第一次实验/二号机", 2, "2026-09-28 exp1 robot2"),
    ("2026_9_28/第二次实验/一号机", 1, "2026-09-28 exp2 robot1"),
    ("2026_9_28/第二次实验/二号机", 2, "2026-09-28 exp2 robot2"),
    ("操场/1", 1, "playground robot1"),
    ("操场/2", 2, "playground robot2"),
    ("测试数据/一号机", 1, "test robot1"),
    ("测试数据/二号机", 2, "test robot2"),
    ("测试数据/三号机", 3, "test robot3"),
)


def table_columns(database, table):
    return {row[1] for row in database.execute(f"PRAGMA table_info({table})")}


def open_consistent_copy(source_path, destination_path):
    destination_path.parent.mkdir(parents=True, exist_ok=True)
    for path in (
        destination_path,
        Path(f"{destination_path}-wal"),
        Path(f"{destination_path}-shm"),
    ):
        if path.exists():
            path.unlink()
    source = sqlite3.connect(f"file:{source_path}?mode=ro", uri=True)
    destination = sqlite3.connect(destination_path)
    source.backup(destination)
    source.close()
    return destination


def add_sample_index(database, table):
    if "sample_index" not in table_columns(database, table):
        database.execute(f"ALTER TABLE {table} ADD COLUMN sample_index INTEGER")


def elapsed_u32(value, origin):
    return (int(value) - int(origin)) & 0xFFFFFFFF


def repair_database(source_path, destination_path, robot_id):
    source = sqlite3.connect(f"file:{source_path}?mode=ro", uri=True)
    original_odom_count = source.execute("SELECT COUNT(*) FROM uwb_frames").fetchone()[0]
    original_rtk = list(
        source.execute(
            "SELECT id, uwb_local_time, px4_timestamp, latitude_deg, longitude_deg, fix_type "
            "FROM rtk_samples ORDER BY id"
        )
    )
    source.close()

    database = open_consistent_copy(source_path, destination_path)
    database.execute("PRAGMA foreign_keys=ON")
    database.execute("DELETE FROM uwb_frames WHERE robot_id IS NULL OR robot_id != ?", (robot_id,))
    add_sample_index(database, "uwb_frames")
    add_sample_index(database, "rtk_samples")

    odom_rows = list(database.execute("SELECT id, local_time FROM uwb_frames ORDER BY id"))
    if not odom_rows:
        raise RuntimeError(f"No odometry rows for robot {robot_id}: {source_path}")
    odom_origin = odom_rows[0][1]
    database.executemany(
        "UPDATE uwb_frames SET sample_index=? WHERE id=?",
        [(elapsed_u32(local_time, odom_origin), row_id) for row_id, local_time in odom_rows],
    )

    rtk_rows = list(database.execute("SELECT id, px4_timestamp FROM rtk_samples ORDER BY id"))
    if not rtk_rows:
        raise RuntimeError(f"No RTK rows: {source_path}")
    rtk_origin = rtk_rows[0][1]
    repaired_rtk_times = [
        (max(0, (int(timestamp) - int(rtk_origin)) // 1000), robot_id, row_id)
        for row_id, timestamp in rtk_rows
    ]
    database.executemany(
        "UPDATE rtk_samples SET sample_index=?, uwb_local_time=?, reference_robot_id=? WHERE id=?",
        [
            (time_ms, time_ms, target_id, row_id)
            for time_ms, target_id, row_id in repaired_rtk_times
        ],
    )

    metadata = {
        "time_base": "elapsed_ms",
        "sample_rate_hz": "1000",
        "target_robot_id": str(robot_id),
        "repair_version": "1",
        "rtk_order": "px4_timestamp_then_id",
        "rtk_uwb_local_time_rewritten": "px4_elapsed_ms",
    }
    database.executemany(
        "INSERT OR REPLACE INTO metadata(key, value) VALUES(?, ?)", metadata.items()
    )
    database.execute(
        "CREATE INDEX IF NOT EXISTS idx_repaired_uwb_sample ON uwb_frames(sample_index)"
    )
    database.execute(
        "CREATE INDEX IF NOT EXISTS idx_repaired_rtk_sample ON rtk_samples(sample_index)"
    )
    database.commit()
    database.execute("VACUUM")
    database.execute("PRAGMA wal_checkpoint(TRUNCATE)")
    database.execute("PRAGMA journal_mode=DELETE")

    retained_odom_count = database.execute("SELECT COUNT(*) FROM uwb_frames").fetchone()[0]
    export_csv(database, destination_path.parent)
    database.close()

    return {
        "original_odom": original_odom_count,
        "retained_odom": retained_odom_count,
        "rtk": len(original_rtk),
        "fix_counts": Counter(row[5] for row in original_rtk),
        "raw_max_step_m": maximum_rtk_step(original_rtk),
        "legacy_max_step_m": maximum_rtk_step(
            sorted(original_rtk, key=lambda row: (row[1], row[0]))
        ),
    }


def export_csv(database, output_directory):
    queries = {
        "odometry.csv": (
            "SELECT sample_index, local_time, robot_id, position_x, position_y, position_z, "
            "orientation_x, orientation_y, orientation_z, orientation_w, "
            "velocity_x, velocity_y, velocity_z FROM uwb_frames ORDER BY sample_index, id",
            [
                "sample_index_ms", "original_local_time", "robot_id", "position_x", "position_y",
                "position_z", "orientation_x", "orientation_y", "orientation_z", "orientation_w",
                "velocity_x", "velocity_y", "velocity_z",
            ],
        ),
        "rtk.csv": (
            "SELECT sample_index, px4_timestamp, latitude_deg, longitude_deg, fix_type, "
            "hdop, eph, epv, satellites_used, device_id FROM rtk_samples "
            "ORDER BY sample_index, id",
            [
                "sample_index_ms", "px4_timestamp", "latitude_deg", "longitude_deg", "fix_type",
                "hdop", "eph", "epv", "satellites_used", "device_id",
            ],
        ),
    }
    for filename, (query, header) in queries.items():
        with (output_directory / filename).open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            writer.writerows(database.execute(query))


def local_xy(latitude, longitude, origin_latitude, origin_longitude):
    radians = math.pi / 180.0
    east = (
        (longitude - origin_longitude)
        * radians
        * EARTH_RADIUS_M
        * math.cos(origin_latitude * radians)
    )
    north = (latitude - origin_latitude) * radians * EARTH_RADIUS_M
    return east, north


def maximum_rtk_step(rows):
    if len(rows) < 2:
        return 0.0
    points = [(row[3], row[4]) for row in rows]
    maximum = 0.0
    for first, second in zip(points, points[1:]):
        first_xy = local_xy(first[0], first[1], first[0], first[1])
        second_xy = local_xy(second[0], second[1], first[0], first[1])
        maximum = max(
            maximum,
            math.hypot(second_xy[0] - first_xy[0], second_xy[1] - first_xy[1]),
        )
    return maximum


def load_plot_data(database_path):
    database = sqlite3.connect(f"file:{database_path}?mode=ro", uri=True)
    odometry = list(
        database.execute(
            "SELECT position_x, position_y FROM uwb_frames "
            "WHERE position_x IS NOT NULL AND position_y IS NOT NULL ORDER BY sample_index, id"
        )
    )
    rtk_rows = list(
        database.execute(
            "SELECT latitude_deg, longitude_deg, fix_type FROM rtk_samples "
            "WHERE latitude_deg IS NOT NULL AND longitude_deg IS NOT NULL "
            "ORDER BY sample_index, id"
        )
    )
    database.close()
    origin_latitude, origin_longitude = rtk_rows[0][0], rtk_rows[0][1]
    rtk = [
        (*local_xy(row[0], row[1], origin_latitude, origin_longitude), row[2])
        for row in rtk_rows
    ]
    return odometry, rtk


def font(size):
    path = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
    return ImageFont.truetype(str(path), size) if path.exists() else ImageFont.load_default()


def draw_plot(points, destination, title, colored_by_fix=False):
    width, height = 1400, 1000
    left, top, right, bottom = 110, 85, 1340, 900
    image = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(image)
    draw.text((left, 25), title, fill="#172033", font=font(32))
    if not points:
        draw.text((left, top), "No data", fill="#9b1c1c", font=font(24))
        image.save(destination)
        return

    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    x_span = max(x_max - x_min, 0.1)
    y_span = max(y_max - y_min, 0.1)
    padding = 0.06
    x_min -= x_span * padding
    x_max += x_span * padding
    y_min -= y_span * padding
    y_max += y_span * padding

    plot_width, plot_height = right - left, bottom - top
    data_ratio = (x_max - x_min) / (y_max - y_min)
    plot_ratio = plot_width / plot_height
    if data_ratio > plot_ratio:
        desired_y = (x_max - x_min) / plot_ratio
        extra = desired_y - (y_max - y_min)
        y_min -= extra / 2
        y_max += extra / 2
    else:
        desired_x = (y_max - y_min) * plot_ratio
        extra = desired_x - (x_max - x_min)
        x_min -= extra / 2
        x_max += extra / 2

    def pixel(point):
        x = left + (point[0] - x_min) * plot_width / (x_max - x_min)
        y = bottom - (point[1] - y_min) * plot_height / (y_max - y_min)
        return round(x), round(y)

    label_font = font(18)
    for index in range(6):
        fraction = index / 5
        x = left + round(fraction * plot_width)
        y = bottom - round(fraction * plot_height)
        draw.line((x, top, x, bottom), fill="#e3e7ee", width=1)
        draw.line((left, y, right, y), fill="#e3e7ee", width=1)
        x_value = x_min + fraction * (x_max - x_min)
        y_value = y_min + fraction * (y_max - y_min)
        draw.text((x - 28, bottom + 12), f"{x_value:.1f}", fill="#4d586c", font=label_font)
        draw.text((22, y - 10), f"{y_value:.1f}", fill="#4d586c", font=label_font)
    draw.rectangle((left, top, right, bottom), outline="#737f92", width=2)
    draw.text(((left + right) // 2 - 35, 940), "X / East (m)", fill="#172033", font=label_font)
    draw.text((15, 45), "Y / North (m)", fill="#172033", font=label_font)

    colors = {3: "#d64545", 4: "#9c6ade", 5: "#db8b16", 6: "#15966a"}
    default_color = "#2367c9"
    for first, second in zip(points, points[1:]):
        color = colors.get(second[2], "#7a8598") if colored_by_fix else default_color
        draw.line((*pixel(first), *pixel(second)), fill=color, width=3)
    start = pixel(points[0])
    end = pixel(points[-1])
    draw.ellipse((start[0] - 7, start[1] - 7, start[0] + 7, start[1] + 7), fill="#15966a")
    draw.ellipse((end[0] - 7, end[1] - 7, end[0] + 7, end[1] + 7), fill="#172033")
    draw.text((right - 315, 28), f"points: {len(points)}", fill="#4d586c", font=label_font)
    if colored_by_fix:
        legend_x = left + 12
        for offset, fix_type in enumerate(sorted({point[2] for point in points})):
            x = legend_x + offset * 145
            draw.line(
                (x, top + 20, x + 35, top + 20),
                fill=colors.get(fix_type, "#7a8598"),
                width=6,
            )
            draw.text((x + 43, top + 9), f"fix {fix_type}", fill="#172033", font=label_font)
    image.save(destination)


def make_contact_sheet(image_paths, labels, destination, title):
    thumb_width, thumb_height = 600, 430
    columns, rows = 3, math.ceil(len(image_paths) / 3)
    sheet = Image.new("RGB", (columns * thumb_width, 70 + rows * (thumb_height + 45)), "white")
    draw = ImageDraw.Draw(sheet)
    draw.text((25, 15), title, fill="#172033", font=font(32))
    for index, (path, label) in enumerate(zip(image_paths, labels)):
        row, column = divmod(index, columns)
        image = Image.open(path).convert("RGB")
        image.thumbnail((thumb_width - 20, thumb_height - 10))
        x = column * thumb_width + (thumb_width - image.width) // 2
        y = 70 + row * (thumb_height + 45)
        sheet.paste(image, (x, y))
        draw.text(
            (column * thumb_width + 15, y + thumb_height + 5),
            label,
            fill="#172033",
            font=font(18),
        )
    sheet.save(destination)


def write_summary(rows):
    with (OUTPUT_ROOT / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=[
                "dataset", "robot_id", "original_odom", "retained_odom", "rtk",
                "fix_counts", "raw_max_step_m", "legacy_sorted_max_step_m",
            ],
        )
        writer.writeheader()
        writer.writerows(rows)
    lines = [
        "# 修复数据说明",
        "",
        "- 原始 temp 数据未修改。",
        "- 每个 logger.db 仅保留目录所对应 robot_id 的 Odometry。",
        "- RTK sample_index 和 uwb_local_time 已改为 PX4 timestamp 的相对毫秒数。",
        "- RTK 数据按 PX4 timestamp、数据库 id 排序，不再使用混杂的 UWB 时间排序。",
        "- odometry.png 与 rtk.png 是不可拖动的静态轨迹图。",
        "- CSV 文件可用于进一步分析。",
        "",
    ]
    (OUTPUT_ROOT / "README.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    OUTPUT_ROOT.mkdir(parents=True, exist_ok=True)
    summary = []
    odometry_images = []
    rtk_images = []
    labels = []
    for relative_path, robot_id, label in DATASETS:
        source = TEMP_ROOT / relative_path / "logger.db"
        output_directory = OUTPUT_ROOT / relative_path
        destination = output_directory / "logger.db"
        stats = repair_database(source, destination, robot_id)
        odometry, rtk = load_plot_data(destination)
        odometry_path = output_directory / "odometry.png"
        rtk_path = output_directory / "rtk.png"
        draw_plot(
            [(point[0], point[1], -1) for point in odometry],
            odometry_path,
            f"Odometry - {label} - ID {robot_id}",
        )
        draw_plot(rtk, rtk_path, f"RTK - {label} - PX4 time order", colored_by_fix=True)
        odometry_images.append(odometry_path)
        rtk_images.append(rtk_path)
        labels.append(label)
        summary.append(
            {
                "dataset": relative_path,
                "robot_id": robot_id,
                "original_odom": stats["original_odom"],
                "retained_odom": stats["retained_odom"],
                "rtk": stats["rtk"],
                "fix_counts": dict(sorted(stats["fix_counts"].items())),
                "raw_max_step_m": f'{stats["raw_max_step_m"]:.6f}',
                "legacy_sorted_max_step_m": f'{stats["legacy_max_step_m"]:.6f}',
            }
        )
        print(f"repaired {relative_path}: odom={len(odometry)} rtk={len(rtk)}")
    write_summary(summary)
    make_contact_sheet(
        odometry_images, labels, OUTPUT_ROOT / "all_odometry.png", "All repaired Odometry"
    )
    make_contact_sheet(
        rtk_images, labels, OUTPUT_ROOT / "all_rtk.png", "All repaired RTK"
    )
    print(f"output: {OUTPUT_ROOT}")


if __name__ == "__main__":
    main()
