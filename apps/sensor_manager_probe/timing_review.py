"""Offline receive-clock coverage only; never produces control validity."""
import argparse
import csv
import json
import math
from collections import Counter, deque


def review(lines, delay_us, max_gap_us):
    if delay_us < 0 or max_gap_us <= 0:
        raise ValueError("delay must be nonnegative and max gap positive")
    rows = csv.DictReader(line for line in lines
                          if line.strip() and not line.startswith(("#", "SUMMARY")))
    required = {"now_us", "gyro_rx_us", "gyro_diag_valid", "gx_rad_s",
                "gy_rad_s", "gz_rad_s", "flow_rx_us", "flow_valid",
                "flow_delta_us", "control_gyro_valid"}
    if not required.issubset(rows.fieldnames or []):
        raise ValueError("missing required CSV columns")
    history = deque(maxlen=32)
    counts = Counter()
    last_now = last_gyro = last_flow = 0
    largest_gap = 0
    for row in rows:
        counts["rows"] += 1
        try:
            now, gyro, flow, delta = (int(row[k]) for k in
                                     ("now_us", "gyro_rx_us", "flow_rx_us", "flow_delta_us"))
            gv, fv, cv = (int(row[k]) for k in
                          ("gyro_diag_valid", "flow_valid", "control_gyro_valid"))
            if (now <= 0 or now < last_now or min(gyro, flow, delta) < 0
                    or max(gyro, flow) > now or gv not in (0, 1)
                    or fv not in (0, 1) or cv != 0):
                raise ValueError("invalid timestamp/validity or control gyro enabled")
            last_now = now
            if gv:
                rates = [float(row[k]) for k in ("gx_rad_s", "gy_rad_s", "gz_rad_s")]
                if gyro <= 0 or gyro < last_gyro or not all(math.isfinite(x) for x in rates):
                    raise ValueError("invalid gyro history")
                if gyro != last_gyro:
                    history.append(gyro)
                    last_gyro = gyro
                    counts["unique_gyro"] += 1
            if not fv:
                counts["invalid_flow_rows"] += 1
                continue
            if flow <= 0 or flow < last_flow:
                raise ValueError("invalid flow timestamp")
            if flow == last_flow:
                counts["repeated_flow_rows"] += 1
                continue
            last_flow = flow
            counts["unique_valid_flow"] += 1
            end = flow - delay_us
            start = end - delta
            if delta <= 0 or start <= 0:
                counts["invalid_window"] += 1
            elif len(history) < 2 or history[0] > start or history[-1] < end:
                counts["missing_endpoint_coverage"] += 1
            else:
                # Only intervals with positive overlap are needed for this window.
                gap = max(b - a for a, b in zip(history, list(history)[1:])
                          if a < end and b > start)
                largest_gap = max(largest_gap, gap)
                counts["excessive_gap" if gap > max_gap_us else "hypothetically_covered"] += 1
        except (ValueError, TypeError, KeyError) as exc:
            raise ValueError(f"CSV data row {counts['rows']}: {exc}") from exc
    if not counts["rows"]:
        raise ValueError("no data rows")
    return {"scope": "hypothetical receive-clock coverage; NOT physical synchronization or control admission",
            "delay_us_assumption": delay_us, "max_gap_us_assumption": max_gap_us,
            "history_capacity": 32, "counts": dict(counts),
            "largest_bracketing_gap_us": largest_gap}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file")
    parser.add_argument("--delay-us", type=int, required=True)
    parser.add_argument("--max-gap-us", type=int, required=True)
    args = parser.parse_args()
    try:
        with open(args.csv_file, newline="") as source:
            print(json.dumps(review(source, args.delay_us, args.max_gap_us), indent=2))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
