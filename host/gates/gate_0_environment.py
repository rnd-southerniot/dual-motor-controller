"""Gate 0: Environment Setup - verify toolchain, venv, and build."""

from __future__ import annotations

import shutil
import subprocess
import time
from pathlib import Path

from .base_gate import BaseGate, GateResult


class Gate0Environment(BaseGate):
    gate_number = 0
    name = "environment"

    def run(self, **kwargs) -> GateResult:
        firmware_dir = kwargs.get("firmware_dir", Path("firmware"))
        start = time.monotonic()
        all_ok = True

        # Check arm-none-eabi-gcc
        gcc = shutil.which("arm-none-eabi-gcc")
        all_ok &= self.check("arm-none-eabi-gcc", gcc is not None,
                             gcc or "not found")
        if gcc:
            try:
                ver = subprocess.check_output(
                    [gcc, "--version"], text=True, timeout=5
                ).split("\n")[0]
                self.metric("gcc_version", ver)
                self.log(f"GCC: {ver}")
            except (subprocess.SubprocessError, OSError):
                pass

        # Check st-flash
        stflash = shutil.which("st-flash")
        all_ok &= self.check("st-flash", stflash is not None,
                             stflash or "not found")

        # Check Python serial module
        try:
            import serial
            self.check("pyserial", True, serial.__version__)
        except ImportError:
            all_ok &= self.check("pyserial", False, "not installed")

        # Build firmware
        firmware_path = Path(firmware_dir).resolve()
        if firmware_path.is_dir():
            self.log(f"Building firmware in {firmware_path}")
            try:
                result = subprocess.run(
                    ["make", "clean"],
                    cwd=firmware_path, capture_output=True, text=True, timeout=30,
                )
                result = subprocess.run(
                    ["make"],
                    cwd=firmware_path, capture_output=True, text=True, timeout=60,
                )
                build_ok = result.returncode == 0
                all_ok &= self.check("firmware build", build_ok,
                                     "success" if build_ok else result.stderr[-200:])
                if build_ok:
                    # Check binary exists
                    bin_path = firmware_path / "build" / "speed-position-controller.bin"
                    all_ok &= self.check("binary exists", bin_path.exists(),
                                         str(bin_path))
                    if bin_path.exists():
                        size = bin_path.stat().st_size
                        self.metric("binary_size", size)
                        self.log(f"Binary size: {size} bytes")
            except (subprocess.SubprocessError, OSError) as e:
                all_ok &= self.check("firmware build", False, str(e))
        else:
            all_ok &= self.check("firmware directory", False,
                                 f"{firmware_path} not found")

        return self._make_result(all_ok, time.monotonic() - start)
