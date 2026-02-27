"""Gate-based verification runner for dual-motor controller.

Usage:
    python -m host.gate_runner --port /dev/cu.usbmodem1403
    python -m host.gate_runner --port /dev/cu.usbmodem1403 --gate 5
    python -m host.gate_runner --port /dev/cu.usbmodem1403 --start 4 --end 6
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from host.gates.base_gate import BaseGate, GateResult
from host.gates.gate_0_environment import Gate0Environment
from host.gates.gate_1_board import Gate1Board
from host.gates.gate_2_motor import Gate2Motor
from host.gates.gate_3_encoder import Gate3Encoder
from host.gates.gate_4_open_loop import Gate4OpenLoop
from host.gates.gate_5_speed import Gate5Speed
from host.gates.gate_6_position import Gate6Position
from host.gates.gate_7_autotune import Gate7Autotune
from host.gates.gate_8_dashboard import Gate8Dashboard
from host.gates.gate_9_sync import Gate9Sync
from host.gates.gate_10_integration import Gate10Integration
from host.gates.gate_11_imu import Gate11IMU

ALL_GATES: list[type[BaseGate]] = [
    Gate0Environment,
    Gate1Board,
    Gate2Motor,
    Gate3Encoder,
    Gate4OpenLoop,
    Gate5Speed,
    Gate6Position,
    Gate7Autotune,
    Gate8Dashboard,
    Gate9Sync,
    Gate10Integration,
    Gate11IMU,
]

REPORT_DIR = Path("host/reports")


def run_gates(
    port: str,
    baud: int = 115200,
    start: int = 0,
    end: int = 11,
    firmware_dir: str = "firmware",
) -> list[GateResult]:
    results: list[GateResult] = []
    total_start = time.monotonic()

    gates = [g for g in ALL_GATES if start <= g.gate_number <= end]

    print(f"\n{'='*60}")
    print(f"Gate Runner: gates {start}-{end} on {port}")
    print(f"{'='*60}\n")

    for gate_cls in gates:
        gate = gate_cls()
        num = gate.gate_number
        print(f"--- Gate {num}: {gate.name} ---")

        kwargs = {
            "port": port,
            "baud": baud,
            "firmware_dir": firmware_dir,
        }

        result = gate.run(**kwargs)
        results.append(result)

        status = "PASS" if result.passed else "FAIL"
        print(f"--- Gate {num}: {status} ({result.duration_s:.1f}s) ---\n")

        # Save report
        report_path = result.save(REPORT_DIR)
        print(f"  Report: {report_path}\n")

        if not result.passed:
            print(f"Gate {num} FAILED. Stopping.")
            break

    total_time = time.monotonic() - total_start
    print(f"\n{'='*60}")
    print(f"Results: {sum(1 for r in results if r.passed)}/{len(results)} passed "
          f"({total_time:.1f}s)")
    for r in results:
        s = "PASS" if r.passed else "FAIL"
        print(f"  Gate {r.gate_number} ({r.name}): {s}")
    print(f"{'='*60}\n")

    return results


def main() -> None:
    parser = argparse.ArgumentParser(description="Gate verification runner")
    parser.add_argument("--port", required=True, help="Serial port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--gate", type=int, help="Run single gate")
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--end", type=int, default=11)
    parser.add_argument("--firmware-dir", default="firmware")
    args = parser.parse_args()

    if args.gate is not None:
        args.start = args.gate
        args.end = args.gate

    results = run_gates(
        port=args.port,
        baud=args.baud,
        start=args.start,
        end=args.end,
        firmware_dir=args.firmware_dir,
    )

    sys.exit(0 if all(r.passed for r in results) else 1)


if __name__ == "__main__":
    main()
