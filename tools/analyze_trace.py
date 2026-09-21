#!/usr/bin/env python3

import argparse
import csv
import io
from collections import Counter
from pathlib import Path


def load_rows(path: Path):
    raw = path.read_bytes().replace(b"\x00", b"")
    text = raw.decode("utf-8", errors="replace")
    return list(csv.DictReader(io.StringIO(text)))


def main():
    parser = argparse.ArgumentParser(description="Summarize specific_fire_2_cpp auto_aim frame traces.")
    parser.add_argument("trace_csv", type=Path, help="Path to a frame trace CSV file.")
    parser.add_argument("--top", type=int, default=10, help="How many top items to print for each counter.")
    args = parser.parse_args()

    rows = load_rows(args.trace_csv)
    if not rows:
        raise SystemExit("trace is empty")

    status_counts = Counter(row.get("status", "") for row in rows)
    tracker_state_counts = Counter(row.get("tracker_state", "") for row in rows)
    target_type_counts = Counter(row.get("target_type", "") for row in rows)
    detection_label_counts = Counter(row.get("detection_label", "") for row in rows if row.get("detection_label"))

    print(f"trace: {args.trace_csv}")
    print(f"rows: {len(rows)}")
    print("format: auto_aim")

    print("status_counts:")
    for status, count in status_counts.most_common(args.top):
        print(f"  {status}: {count}")

    print("tracker_state_counts:")
    for state, count in tracker_state_counts.most_common(args.top):
        print(f"  {state}: {count}")

    print("target_type_counts:")
    for target_type, count in target_type_counts.most_common(args.top):
        print(f"  {target_type}: {count}")

    print("detection_label_counts:")
    for label, count in detection_label_counts.most_common(args.top):
        print(f"  {label}: {count}")


if __name__ == "__main__":
    main()
