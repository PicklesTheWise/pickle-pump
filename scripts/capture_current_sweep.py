#!/usr/bin/env python3
"""Run controller CALIBRATE_BASELINE and compute per-duty current averages.

This script reuses existing controller firmware behavior:
- sends CALIBRATE_BASELINE over serial
- watches [CAL] markers for duty-step completion
- computes current stats from TEL lines over the last sampling window

Example:
    python scripts/capture_current_sweep.py --port COM15 --baud 115200
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import re
import sys
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from statistics import median

try:
    import serial  # type: ignore
except ImportError as exc:
    raise SystemExit(
        "pyserial is required. Install with: pip install pyserial"
    ) from exc


TEL_CURRENT_RE = re.compile(r"\bTEL\b.*\bi=([+-]?\d+(?:\.\d+)?)")
CAL_DUTY_DONE_RE = re.compile(r"\[CAL\]\s+samples=\d+\s+duty=(\d+)")
CAL_RPM_ROW_RE = re.compile(r"\[CAL\]\s+(\d+)\s*,\s*([+-]?\d+(?:\.\d+)?)")


@dataclass
class DutyResult:
    duty: int
    rpm_avg: float | None
    current_avg_a: float | None
    current_med_a: float | None
    current_min_a: float | None
    current_max_a: float | None
    sample_count: int


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture current stats for each CALIBRATE_BASELINE duty step"
    )
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM15")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument(
        "--window-seconds",
        type=float,
        default=10.0,
        help="Sampling window in seconds used by firmware step averaging",
    )
    parser.add_argument(
        "--timeout-seconds",
        type=float,
        default=220.0,
        help="Overall timeout waiting for baseline completion",
    )
    parser.add_argument(
        "--no-trigger",
        action="store_true",
        help="Do not send CALIBRATE_BASELINE; only observe an already-running capture",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Optional CSV output path",
    )
    return parser.parse_args()


def default_output_path() -> Path:
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    return Path("docs") / "validation" / f"current-sweep-{stamp}.csv"


def drain_startup(ser: serial.Serial, duration_s: float = 0.5) -> None:
    end = time.monotonic() + duration_s
    while time.monotonic() < end:
        _ = ser.readline()


def print_line(prefix: str, line: str) -> None:
    sys.stdout.write(f"{prefix}{line}\n")
    sys.stdout.flush()


def run_capture(args: argparse.Namespace) -> list[DutyResult]:
    currents: deque[tuple[float, float]] = deque()
    rpm_by_duty: dict[int, float] = {}
    results_by_duty: dict[int, DutyResult] = {}

    with serial.Serial(args.port, args.baud, timeout=0.25) as ser:
        drain_startup(ser)

        if not args.no_trigger:
            ser.write(b"CALIBRATE_BASELINE\n")
            print_line("[SCRIPT] ", "sent CALIBRATE_BASELINE")

        started = time.monotonic()
        completed = False

        while True:
            now = time.monotonic()
            if now - started > args.timeout_seconds:
                raise TimeoutError("Timed out waiting for baseline completion")

            raw = ser.readline()
            if not raw:
                continue

            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            if "[CAL]" in line or line.startswith("TEL"):
                print_line("[SER] ", line)

            match_current = TEL_CURRENT_RE.search(line)
            if match_current:
                current_a = float(match_current.group(1))
                currents.append((now, current_a))
                cutoff = now - max(args.window_seconds * 1.5, 20.0)
                while currents and currents[0][0] < cutoff:
                    currents.popleft()

            match_rpm = CAL_RPM_ROW_RE.search(line)
            if match_rpm:
                duty = int(match_rpm.group(1))
                rpm_by_duty[duty] = float(match_rpm.group(2))

            match_done = CAL_DUTY_DONE_RE.search(line)
            if match_done:
                duty = int(match_done.group(1))
                window_start = now - args.window_seconds
                samples = [value for ts, value in currents if ts >= window_start]

                if samples:
                    result = DutyResult(
                        duty=duty,
                        rpm_avg=rpm_by_duty.get(duty),
                        current_avg_a=sum(samples) / len(samples),
                        current_med_a=median(samples),
                        current_min_a=min(samples),
                        current_max_a=max(samples),
                        sample_count=len(samples),
                    )
                else:
                    result = DutyResult(
                        duty=duty,
                        rpm_avg=rpm_by_duty.get(duty),
                        current_avg_a=None,
                        current_med_a=None,
                        current_min_a=None,
                        current_max_a=None,
                        sample_count=0,
                    )
                results_by_duty[duty] = result

            if "[CAL] Baseline complete" in line:
                completed = True
                break

        if not completed:
            raise RuntimeError("Capture ended without baseline completion marker")

    return [results_by_duty[d] for d in sorted(results_by_duty.keys())]


def write_csv(path: Path, rows: list[DutyResult]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "duty_percent",
                "rpm_avg",
                "current_avg_a",
                "current_median_a",
                "current_min_a",
                "current_max_a",
                "sample_count",
            ]
        )
        for row in rows:
            writer.writerow(
                [
                    row.duty,
                    "" if row.rpm_avg is None else f"{row.rpm_avg:.3f}",
                    "" if row.current_avg_a is None else f"{row.current_avg_a:.6f}",
                    "" if row.current_med_a is None else f"{row.current_med_a:.6f}",
                    "" if row.current_min_a is None else f"{row.current_min_a:.6f}",
                    "" if row.current_max_a is None else f"{row.current_max_a:.6f}",
                    row.sample_count,
                ]
            )


def print_summary(rows: list[DutyResult]) -> None:
    print("\nDuty  RPM_Avg  I_Avg(A)  I_Med(A)  I_Min(A)  I_Max(A)  N")
    print("----  -------  --------  --------  --------  --------  ---")
    for row in rows:
        rpm_s = "-" if row.rpm_avg is None else f"{row.rpm_avg:7.1f}"
        i_avg_s = "-" if row.current_avg_a is None else f"{row.current_avg_a:8.3f}"
        i_med_s = "-" if row.current_med_a is None else f"{row.current_med_a:8.3f}"
        i_min_s = "-" if row.current_min_a is None else f"{row.current_min_a:8.3f}"
        i_max_s = "-" if row.current_max_a is None else f"{row.current_max_a:8.3f}"
        print(f"{row.duty:4d}  {rpm_s:>7}  {i_avg_s:>8}  {i_med_s:>8}  {i_min_s:>8}  {i_max_s:>8}  {row.sample_count:3d}")


def main() -> int:
    args = parse_args()
    out_path = args.output or default_output_path()

    try:
        rows = run_capture(args)
    except Exception as exc:
        print(f"[ERROR] {exc}")
        return 1

    if not rows:
        print("[ERROR] No duty-step results captured")
        return 1

    print_summary(rows)
    write_csv(out_path, rows)
    print(f"\n[OK] Wrote CSV: {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
