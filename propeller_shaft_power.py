# /// script
# requires-python = ">=3.10"
# dependencies = ["mcap>=1.2", "matplotlib>=3.8"]
# ///
"""Estimate propeller shaft power from PX4 JSON channels in an MCAP file."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import re
from statistics import mean
import sys

from mcap.reader import make_reader

ESC_TOPIC = "/px4/esc_status"
LOCAL_POSITION_TOPIC = "/px4/vehicle_local_position"
LAND_TOPIC = "/px4/vehicle_land_detected"
AIRSPEED_TOPICS = (
    "/px4/airspeed_validated",
    "/px4/airspeed_validated_v0",
    "/px4/airspeed",
)
MAX_SPEED_GAP_US = 1_000_000
RPM_HEADER = re.compile(r"^\s*PROP RPM\s*=\s*(\d+)\s*$")


def choose_file(title, file_type, suffix, initial_dir):
    import tkinter as tk
    from tkinter import filedialog

    window = tk.Tk()
    window.withdraw()
    try:
        selected = filedialog.askopenfilename(
            parent=window, title=title, initialdir=initial_dir,
            filetypes=[(file_type, f"*{suffix}")],
        )
        return Path(selected) if selected else None
    finally:
        window.destroy()


def read_propeller_table(path):
    curves = {}
    rpm = None
    with path.open(encoding="utf-8-sig") as source:
        for line in source:
            match = RPM_HEADER.match(line)
            if match:
                rpm = int(match[1])
                if rpm in curves:
                    raise ValueError(f"Duplicate {rpm} RPM block in {path.name}.")
                curves[rpm] = ([], [])
                continue
            if rpm is None:
                continue
            fields = line.split()
            if len(fields) != 15:
                continue
            try:
                values = [float(field) for field in fields]
            except ValueError:
                continue
            speeds, powers = curves[rpm]
            speeds.append(values[0])
            powers.append(values[8])  # Second PWR column, in watts.

    if not curves or any(
        len(speeds) < 2
        or any(right <= left for left, right in zip(speeds, speeds[1:]))
        or not all(math.isfinite(value) for value in speeds + powers)
        for speeds, powers in curves.values()
    ):
        raise ValueError(f"{path.name} does not contain usable RPM and PWR (W) data.")
    return sorted(curves), curves


def interpolate(xs, ys, x, max_gap=None):
    """Interpolate between adjacent samples. Return None outside coverage."""
    i = bisect_left(xs, x)
    if i < len(xs) and xs[i] == x:
        return ys[i]
    if i == 0 or i == len(xs):
        return None
    width = xs[i] - xs[i - 1]
    lo, hi = ys[i - 1], ys[i]
    if lo is None or hi is None or (max_gap is not None and width > max_gap):
        return None
    return lo + (hi - lo) * (x - xs[i - 1]) / width


def read_flight(path, groundspeed_only):
    topics = [ESC_TOPIC, LOCAL_POSITION_TOPIC, LAND_TOPIC, *AIRSPEED_TOPICS]
    speed_by_topic = defaultdict(dict)
    motor_rpm = defaultdict(dict)
    landed = {}
    with path.open("rb") as source:
        reader = make_reader(source)
        for _, channel, message in reader.iter_messages(topics=topics, log_time_order=False):
            if channel.message_encoding != "json":
                continue
            data = json.loads(message.data)
            timestamp = data.get("timestamp")
            if not isinstance(timestamp, int) or timestamp <= 0:
                continue
            topic = channel.topic
            if topic == ESC_TOPIC:
                for index, esc in enumerate(data["esc"][:data["esc_count"]]):
                    motor = esc.get("actuator_function")
                    rpm = esc.get("esc_rpm")
                    if not isinstance(motor, int) or not 101 <= motor <= 112:
                        continue
                    flags = data.get("esc_online_flags")
                    online = flags is None or bool(flags & (1 << index))
                    motor_rpm[motor - 100][timestamp] = rpm if online else None
            elif topic == LAND_TOPIC:
                landed[timestamp] = data["landed"]
            elif topic == LOCAL_POSITION_TOPIC:
                velocity = [data.get(axis) for axis in ("vx", "vy", "vz")]
                valid = data.get("v_xy_valid") and data.get("v_z_valid") and all(
                    isinstance(value, (int, float)) and math.isfinite(value)
                    for value in velocity
                )
                speed_by_topic[topic][timestamp] = math.hypot(*velocity) if valid else None
            elif not groundspeed_only:
                speed = data.get("true_airspeed_m_s")
                valid = (
                    isinstance(speed, (int, float)) and math.isfinite(speed) and speed >= 0
                    and data.get("airspeed_source") != -1
                    and data.get("airspeed_sensor_measurement_valid") is not False
                )
                speed_by_topic[topic][timestamp] = speed if valid else None

    if not motor_rpm:
        raise ValueError(f"No supported PX4 JSON RPM data found on {ESC_TOPIC}.")
    for topic in (*AIRSPEED_TOPICS, LOCAL_POSITION_TOPIC):
        speed = speed_by_topic[topic]
        if any(value is not None for value in speed.values()):
            return motor_rpm, landed, speed, topic
    raise ValueError("No valid speed samples found on the supported PX4 JSON channels.")


def calculate_power(propeller, rpm, speed_mph):
    if rpm is None or not math.isfinite(rpm):
        return None, "rpm_unavailable"
    if rpm == 0:
        return 0.0, "stopped"
    rpm_grid, curves = propeller
    if not rpm_grid[0] <= rpm <= rpm_grid[-1]:
        return None, "rpm_outside_table"
    if speed_mph is None:
        return None, "speed_unavailable"

    i = bisect_left(rpm_grid, rpm)
    if rpm == rpm_grid[i]:
        nearby_rpms = [rpm_grid[i]]
    else:
        nearby_rpms = rpm_grid[i - 1:i + 1]
    powers = [interpolate(*curves[table_rpm], speed_mph) for table_rpm in nearby_rpms]
    if None in powers:
        return None, "speed_outside_table"
    return interpolate(nearby_rpms, powers, rpm), "interpolated"


def estimate(flight, propeller):
    motor_rpm, landed, speed, _ = flight
    speed_times, speed_values = zip(*sorted(speed.items()))
    landed_times = sorted(landed)
    start = min(min(samples) for samples in motor_rpm.values())
    rows = defaultdict(list)
    for motor, samples in sorted(motor_rpm.items()):
        for timestamp, rpm in sorted(samples.items()):
            speed_m_s = interpolate(speed_times, speed_values, timestamp, MAX_SPEED_GAP_US)
            kmh = speed_m_s * 3.6 if speed_m_s is not None else None
            mph = kmh / 1.609344 if kmh is not None else None
            watts, status = calculate_power(propeller, rpm, mph)
            land_index = bisect_right(landed_times, timestamp) - 1
            airborne = None if land_index < 0 else not landed[landed_times[land_index]]
            rows[motor].append(((timestamp - start) / 1e6, airborne, kmh, mph, rpm, watts, status))
    return rows


def write_results(rows, topic, output, plot_motor, label, show):
    import matplotlib

    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    csv_path = output.with_name(output.name + "_shaft_power.csv")
    plot_path = output.with_name(output.name + f"_motor_{plot_motor}_shaft_power.png")
    with csv_path.open("w", encoding="utf-8", newline="") as destination:
        writer = csv.writer(destination)
        writer.writerow([
            "time_s", "motor", "airborne", "speed_kmh", "speed_mph", "speed_source",
            "rpm", "shaft_power_w", "status",
        ])
        for motor, samples in rows.items():
            for time, airborne, kmh, mph, rpm, watts, status in samples:
                writer.writerow([time, motor, airborne, kmh, mph, topic, rpm, watts, status])

    samples = rows[plot_motor]
    times = [sample[0] for sample in samples]
    watts = [sample[5] if sample[5] is not None else math.nan for sample in samples]
    figure, ax = plt.subplots(figsize=(10, 4.8), layout="constrained")
    ax.plot(times, watts, color="#14678d", linewidth=1.1)
    figure.suptitle(f"Motor {plot_motor} estimated shaft power", fontsize=15)
    ax.set_title(f"{label} · propeller-table conditions", fontsize=10, color="#46555c", pad=10)
    ax.set(xlabel="Time since first ESC sample (s)", ylabel="Shaft power (W)")
    if times[0] != times[-1]:
        ax.set_xlim(times[0], times[-1])
    ax.grid(axis="y", alpha=0.25)
    figure.savefig(plot_path, dpi=160)
    print(f"CSV   {csv_path}")
    print(f"Plot  {plot_path}")
    if show:
        plt.show()
    plt.close(figure)


def summarize(rows):
    for motor, samples in rows.items():
        airborne = [sample for sample in samples if sample[1] is True]
        has_landed_state = any(sample[1] is not None for sample in samples)
        selected = airborne if has_landed_state else samples
        scope = "airborne" if has_landed_state else "recorded"
        powers = [sample[5] for sample in selected if sample[5] is not None]
        summary = (
            f"mean {mean(powers):.1f} W, peak {max(powers):.1f} W" if powers
            else "no power estimates"
        )
        print(f"Motor {motor}: {summary} ({len(powers)}/{len(selected)} {scope} samples).")
        missing = Counter(sample[6] for sample in selected if sample[5] is None)
        if missing:
            print("  Missing: " + ", ".join(f"{status}={count}" for status, count in sorted(missing.items())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mcap", nargs="?", type=Path, help="MCAP path. Omit to open a file picker.")
    parser.add_argument("--propeller", type=Path, help="APC performance TXT path.")
    parser.add_argument("--motor", type=int, default=1, help="Motor to plot (default: 1).")
    parser.add_argument("--groundspeed", action="store_true", help="Use 3D groundspeed as the speed input.")
    parser.add_argument("--no-show", action="store_true", help="Save the plot without opening a window.")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    flight_path = args.mcap or choose_file("Choose a flight log", "MCAP logs", ".mcap", script_dir)
    if flight_path is None:
        return
    flight_path = flight_path.resolve()
    propeller_path = args.propeller
    if propeller_path is None:
        propeller_path = next(
            (folder / "PER3_6x6E.txt" for folder in (flight_path.parent, script_dir)
             if (folder / "PER3_6x6E.txt").is_file()),
            None,
        )
        if propeller_path is None:
            propeller_path = choose_file("Choose a propeller table", "APC performance tables", ".txt", flight_path.parent)
            if propeller_path is None:
                return

    propeller = read_propeller_table(propeller_path)
    flight = read_flight(flight_path, args.groundspeed)
    topic = flight[3]
    label = "3D groundspeed used as airspeed proxy" if topic == LOCAL_POSITION_TOPIC else "Logged true airspeed"
    print(f"{label} ({topic}).")
    print(f"Propeller table: {propeller_path.name}")
    rows = estimate(flight, propeller)
    if args.motor not in rows:
        raise ValueError(f"Motor {args.motor} missing. Available motors: {', '.join(map(str, rows))}.")
    summarize(rows)
    write_results(rows, topic, flight_path.with_suffix(""), args.motor, label, not args.no_show)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError) as error:
        sys.exit(f"Error: {error}")

