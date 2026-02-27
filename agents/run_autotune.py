#!/usr/bin/env python3
"""Entry point for the auto-tune pipeline.

Usage::

    python agents/run_autotune.py --port /dev/cu.usbmodem1403
    python agents/run_autotune.py --port COM3 --baud 115200
    python agents/run_autotune.py --port /dev/ttyACM0 --max-speed 800

Run the full orchestrator pipeline (system identification, gain
computation, iterative refinement, cross-validation) and print a
summary at the end.
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

# ---------------------------------------------------------------------------
# Ensure the repository root is on sys.path so that ``host.*`` and
# ``agents.*`` imports resolve correctly regardless of the working
# directory.
# ---------------------------------------------------------------------------
_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from agents.orchestrator import Orchestrator  # noqa: E402


def _configure_logging(verbose: bool = False) -> None:
    level = logging.DEBUG if verbose else logging.INFO
    fmt = "%(asctime)s [%(levelname)-5s] %(name)s: %(message)s"
    logging.basicConfig(level=level, format=fmt, stream=sys.stdout)
    # Quiet down noisy libraries
    logging.getLogger("serial").setLevel(logging.WARNING)


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run the auto-tune pipeline for the dual motor controller.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Examples:\n"
            "  python agents/run_autotune.py --port /dev/cu.usbmodem1403\n"
            "  python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor 2\n"
            "  python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor all\n"
            "  python agents/run_autotune.py --port COM3 --baud 115200 --verbose\n"
        ),
    )
    parser.add_argument(
        "--port", required=True,
        help="Serial port for the STM32 board (e.g. /dev/cu.usbmodem1403, COM3)",
    )
    parser.add_argument(
        "--baud", type=int, default=115200,
        help="Baud rate (default: 115200)",
    )
    parser.add_argument(
        "--motor", default="1",
        help="Motor to tune: 1, 2, or all (default: 1). 'all' tunes both motors and sync.",
    )
    parser.add_argument(
        "--max-speed", type=float, default=600.0,
        help="Maximum speed in counts/sec for validation (default: 600)",
    )
    parser.add_argument(
        "--max-position", type=int, default=500,
        help="Maximum position in encoder counts for validation (default: 500)",
    )
    parser.add_argument(
        "--step-pwm", type=float, default=600.0,
        help="PWM duty for system-identification step (default: 600, must exceed motor deadzone ~450)",
    )
    parser.add_argument(
        "--step-duration", type=int, default=3000,
        help="Step duration in ms for system identification (default: 3000)",
    )
    parser.add_argument(
        "-v", "--verbose", action="store_true",
        help="Enable debug-level logging",
    )
    return parser.parse_args(argv)


def _print_summary(result: dict) -> None:
    """Print a human-readable summary of the pipeline result."""
    print()
    print("=" * 60)
    print("  AUTO-TUNE PIPELINE SUMMARY")
    print("=" * 60)

    status = result.get("status", "unknown")
    print(f"  Status:    {status.upper()}")

    if status == "error":
        print(f"  Error:     {result.get('error', 'unknown')}")
        print("=" * 60)
        return

    plant = result.get("plant", {})
    if plant.get("K") is not None:
        print(f"  Plant:     K={plant['K']:.4f}  tau={plant['tau']:.4f}  L={plant['L']:.4f}")

    gains = result.get("final_gains", {})
    if gains:
        print("  Gains:")
        for key in sorted(gains.keys()):
            print(f"    {key:12s} = {gains[key]:.6f}")

    validation = result.get("validation_pass", None)
    if validation is not None:
        label = "PASS" if validation else "FAIL"
        print(f"  Validation: {label}")

    workspace = result.get("workspace", "")
    if workspace:
        print(f"  Workspace: {workspace}")

    stages = result.get("stages", {})
    if stages:
        print()
        print("  Stage Summary:")
        for stage_name, stage_data in stages.items():
            if isinstance(stage_data, dict):
                one_liner = _stage_one_liner(stage_name, stage_data)
                print(f"    {stage_name:25s} {one_liner}")

    print("=" * 60)
    print()


def _stage_one_liner(name: str, data: dict) -> str:
    """Generate a compact summary for a pipeline stage."""
    if "error" in data:
        return f"ERROR: {data['error']}"
    if name == "system_id":
        return f"K={data.get('K', '?')}, tau={data.get('tau', '?')}, L={data.get('L', '?')}"
    if name == "initial_gains":
        method = data.get("method", "?")
        itae = data.get("simulated_itae", "?")
        return f"method={method}, simulated ITAE={itae}"
    if name in ("speed_refinement", "position_tuning"):
        n = data.get("iterations", "?")
        return f"{n} iterations"
    if name in ("speed_validation", "final_validation"):
        p = data.get("passed", data.get("overall_pass", "?"))
        t = data.get("total", "")
        s = data.get("summary", "")
        if s:
            return s
        return f"{p}/{t}" if t else str(p)
    return str(data)[:80]


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    _configure_logging(args.verbose)

    logger = logging.getLogger("autotune")
    motor_id = args.motor if args.motor == "all" else int(args.motor)
    logger.info("Starting auto-tune on port %s @ %d baud (motor=%s)",
                args.port, args.baud, motor_id)

    orchestrator = Orchestrator(
        port=args.port,
        baud=args.baud,
        motor_id=motor_id,
        max_speed_cps=args.max_speed,
        max_position_counts=args.max_position,
        step_pwm=args.step_pwm,
        step_duration_ms=args.step_duration,
    )

    result = orchestrator.run()
    _print_summary(result)

    if result.get("status") == "error":
        return 1
    if not result.get("validation_pass", False):
        logger.warning("Validation did not fully pass -- review the report")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
