"""Incremental balance test script with staged tests and pass/fail criteria."""

from __future__ import annotations

import argparse
import math
import re
import sys
import time

from host.serial_link import SerialLink


def parse_bal_line(line: str) -> dict | None:
    """Parse BAL telemetry: BAL,<ts>,<state>,<tilt_x100>,<sp_x100>,<s0_x100>,<s1_x100>"""
    if not line.startswith("BAL,"):
        return None
    parts = line.strip().split(",")
    if len(parts) < 7:
        return None
    return {
        "ts": int(parts[1]),
        "state": parts[2],
        "tilt": int(parts[3]) / 100.0,
        "setpoint": int(parts[4]) / 100.0,
        "speed0": int(parts[5]) / 100.0,
        "speed1": int(parts[6]) / 100.0,
    }


def collect_bal_data(link: SerialLink, duration_s: float) -> list[dict]:
    """Collect BAL telemetry for a given duration."""
    samples = []
    t0 = time.monotonic()
    while (time.monotonic() - t0) < duration_s:
        lines = link.poll_lines(timeout=0.1)
        for line in lines:
            d = parse_bal_line(line)
            if d:
                samples.append(d)
    return samples


def wait_for_state(link: SerialLink, target: str, timeout: float = 5.0) -> bool:
    """Wait until a BAL telemetry shows the target state."""
    t0 = time.monotonic()
    while (time.monotonic() - t0) < timeout:
        lines = link.poll_lines(timeout=0.2)
        for line in lines:
            d = parse_bal_line(line)
            if d and d["state"] == target:
                return True
    return False


def start_balance(link: SerialLink) -> None:
    link.send("STREAM START 50")
    time.sleep(0.1)
    link.send("BAL START")
    time.sleep(0.1)


def stop_balance(link: SerialLink) -> None:
    link.send("BAL STOP")
    time.sleep(0.1)
    link.send("STREAM STOP")
    time.sleep(0.1)
    # Drain remaining lines
    link.poll_lines(timeout=0.3)


def prompt_user(msg: str) -> bool:
    """Prompt user and return True if they want to continue."""
    print(f"\n>>> {msg}")
    resp = input("Press Enter to continue, or 'q' to quit: ").strip().lower()
    return resp != "q"


def stage_forward(link: SerialLink) -> bool:
    """Stage 1: Forward-only tilt correction (15s)."""
    print("\n=== Stage 1: Forward-Only Tilt Correction ===")
    if not prompt_user("Hold robot with slight FORWARD lean, then release when prompted."):
        return False

    start_balance(link)
    if not prompt_user("Release the robot NOW (slight forward lean)."):
        stop_balance(link)
        return False

    samples = collect_bal_data(link, 15.0)
    stop_balance(link)

    if not samples:
        print("FAIL: No BAL telemetry received")
        return False

    balancing = [s for s in samples if s["state"] == "BAL"]
    in_range = [s for s in samples if -2.0 <= s["tilt"] <= 25.0]
    pct_bal = len(balancing) / len(samples) * 100
    pct_range = len(in_range) / len(samples) * 100

    print(f"  Samples: {len(samples)}, Balancing: {pct_bal:.0f}%, In range [-2,+25]: {pct_range:.0f}%")

    passed = pct_range >= 80.0 and pct_bal >= 50.0
    print(f"  {'PASS' if passed else 'FAIL'}")
    return passed


def stage_backward(link: SerialLink) -> bool:
    """Stage 2: Backward-only tilt correction (15s)."""
    print("\n=== Stage 2: Backward-Only Tilt Correction ===")
    if not prompt_user("Hold robot with slight BACKWARD lean, then release when prompted."):
        return False

    start_balance(link)
    if not prompt_user("Release the robot NOW (slight backward lean)."):
        stop_balance(link)
        return False

    samples = collect_bal_data(link, 15.0)
    stop_balance(link)

    if not samples:
        print("FAIL: No BAL telemetry received")
        return False

    balancing = [s for s in samples if s["state"] == "BAL"]
    in_range = [s for s in samples if -25.0 <= s["tilt"] <= 2.0]
    pct_bal = len(balancing) / len(samples) * 100
    pct_range = len(in_range) / len(samples) * 100

    print(f"  Samples: {len(samples)}, Balancing: {pct_bal:.0f}%, In range [-25,+2]: {pct_range:.0f}%")

    passed = pct_range >= 80.0 and pct_bal >= 50.0
    print(f"  {'PASS' if passed else 'FAIL'}")
    return passed


def stage_full_balance(link: SerialLink) -> bool:
    """Stage 3: Full balance for 30+ seconds."""
    print("\n=== Stage 3: Full Balance (30s) ===")
    if not prompt_user("Hold robot upright, release when prompted."):
        return False

    start_balance(link)
    if not prompt_user("Release the robot NOW (upright)."):
        stop_balance(link)
        return False

    samples = collect_bal_data(link, 30.0)
    stop_balance(link)

    if not samples:
        print("FAIL: No BAL telemetry received")
        return False

    balancing = [s for s in samples if s["state"] == "BAL"]
    bal_duration = len(balancing) * 0.05  # ~50ms per sample at 20Hz stream

    tilts = [s["tilt"] for s in balancing]
    rms = math.sqrt(sum(t * t for t in tilts) / max(len(tilts), 1)) if tilts else 999.0

    print(f"  Samples: {len(samples)}, Balance duration: {bal_duration:.1f}s, Tilt RMS: {rms:.2f} deg")

    passed = bal_duration >= 25.0 and rms < 5.0
    print(f"  {'PASS' if passed else 'FAIL'}")
    return passed


def stage_nudge_recovery(link: SerialLink) -> bool:
    """Stage 4: Nudge recovery (3 pushes, must recover within 2s)."""
    print("\n=== Stage 4: Nudge Recovery ===")
    if not prompt_user("Hold robot upright, release when prompted. Then nudge 3 times."):
        return False

    start_balance(link)
    if not prompt_user("Release the robot NOW, let it stabilize."):
        stop_balance(link)
        return False

    # Wait for initial stabilization
    time.sleep(3.0)
    link.poll_lines(timeout=0.1)  # drain

    recoveries = 0
    for i in range(3):
        if not prompt_user(f"Push {i+1}/3: Nudge the robot 5-10 degrees, then wait."):
            stop_balance(link)
            return False

        # Collect 3 seconds of data after nudge
        samples = collect_bal_data(link, 3.0)
        if not samples:
            print(f"  Push {i+1}: No data")
            continue

        # Check if tilt returns to +/-3 degrees within 2 seconds
        # Look at the last 1 second of samples
        late_samples = samples[len(samples)//2:]
        recovered = any(abs(s["tilt"]) <= 3.0 for s in late_samples)
        still_balancing = any(s["state"] == "BAL" for s in late_samples)

        if recovered and still_balancing:
            print(f"  Push {i+1}: Recovered")
            recoveries += 1
        else:
            print(f"  Push {i+1}: Did not recover")

    stop_balance(link)
    passed = recoveries >= 2
    print(f"  Recovered {recoveries}/3 pushes. {'PASS' if passed else 'FAIL'}")
    return passed


def stage_fall_detection(link: SerialLink) -> bool:
    """Stage 5: Fall detection — push past 35 degrees."""
    print("\n=== Stage 5: Fall Detection ===")
    if not prompt_user("Hold robot upright, release, let it balance, then push hard past 35 degrees."):
        return False

    start_balance(link)
    if not prompt_user("Release the robot, let it stabilize for a few seconds."):
        stop_balance(link)
        return False

    time.sleep(3.0)
    link.poll_lines(timeout=0.1)

    if not prompt_user("Push the robot HARD past 35 degrees NOW."):
        stop_balance(link)
        return False

    # Collect 5 seconds — should see FALLEN
    samples = collect_bal_data(link, 5.0)
    stop_balance(link)

    if not samples:
        print("FAIL: No BAL telemetry received")
        return False

    fallen = [s for s in samples if s["state"] == "FLN"]
    zero_speed = [s for s in fallen if abs(s["speed0"]) < 10 and abs(s["speed1"]) < 10]

    if fallen:
        print(f"  FALLEN detected ({len(fallen)} samples), motors stopped: {len(zero_speed)}/{len(fallen)}")
        passed = len(zero_speed) > 0
    else:
        print("  FAIL: BAL FALLEN not detected")
        passed = False

    print(f"  {'PASS' if passed else 'FAIL'}")
    return passed


STAGES = {
    1: ("Forward-only", stage_forward),
    2: ("Backward-only", stage_backward),
    3: ("Full balance", stage_full_balance),
    4: ("Nudge recovery", stage_nudge_recovery),
    5: ("Fall detection", stage_fall_detection),
}


def main():
    parser = argparse.ArgumentParser(description="Incremental balance test")
    parser.add_argument("--port", required=True, help="Serial port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--stage", type=int, help="Run only this stage (1-5)")
    args = parser.parse_args()

    link = SerialLink()
    link.connect(args.port, args.baud)
    time.sleep(0.5)

    # Drain boot messages
    link.poll_lines(timeout=1.0)

    if args.stage:
        stages = [args.stage]
    else:
        stages = list(STAGES.keys())

    results = {}
    for s in stages:
        if s not in STAGES:
            print(f"Unknown stage {s}")
            continue
        name, func = STAGES[s]
        print(f"\n{'='*50}")
        print(f"Stage {s}: {name}")
        print(f"{'='*50}")
        passed = func(link)
        results[s] = passed
        if not passed and s < max(stages):
            if not prompt_user("Stage failed. Continue to next stage?"):
                break

    print(f"\n{'='*50}")
    print("RESULTS SUMMARY")
    print(f"{'='*50}")
    for s, passed in results.items():
        name = STAGES[s][0]
        status = "PASS" if passed else "FAIL"
        print(f"  Stage {s} ({name}): {status}")

    all_pass = all(results.values())
    print(f"\nOverall: {'ALL PASS' if all_pass else 'SOME FAILED'}")

    link.disconnect()
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
