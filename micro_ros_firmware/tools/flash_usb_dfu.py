#!/usr/bin/env python3
"""One-click USB DFU flasher for DM-MC-Board02 (STM32H723VGT6)."""

from __future__ import annotations

import argparse
import fcntl
import glob
import hashlib
import os
import re
import select
import shutil
import struct
import subprocess
import sys
import tempfile
import termios
import time

STM32_VID = "0483"
STM32_DFU_PID = "df11"
STM32_DFU_USB_ID = f"{STM32_VID}:{STM32_DFU_PID}"
FLASH_BASE_ADDR = 0x08000000
FLASH_END_ADDR = 0x08100000
FLASH_BASE_STR = f"0x{FLASH_BASE_ADDR:08x}"
MIN_BIN_SIZE = 256
MAX_FLASH_SIZE = 1024 * 1024
DEFAULT_BIN = os.path.join(".pio", "build", "stm32h723vgt6", "firmware.bin")

TIOCMGET = 0x5415
TIOCMSET = 0x5418
TIOCM_DTR = 0x002


def validate_firmware_binary(path: str) -> tuple[bool, str]:
    """Validate STM32H723 raw .bin size and initial vector table words."""
    if not os.path.isfile(path):
        return False, f"firmware binary not found: {path}"
    size = os.path.getsize(path)
    if size < MIN_BIN_SIZE or size > MAX_FLASH_SIZE:
        return False, (
            f"invalid firmware size {size} bytes "
            f"(expected {MIN_BIN_SIZE}..{MAX_FLASH_SIZE} bytes)"
        )
    with open(path, "rb") as handle:
        header = handle.read(8)
    if len(header) < 8:
        return False, "failed to read 8-byte vector table header"
    initial_sp, reset_vector = struct.unpack("<II", header)
    sp_in_dtcm = 0x20000000 < initial_sp <= 0x20020000
    sp_in_axi = 0x24000000 < initial_sp <= 0x24050000
    if (initial_sp % 4) != 0 or not (sp_in_dtcm or sp_in_axi):
        return False, f"invalid initial SP 0x{initial_sp:08x} (not aligned in DTCM/AXI SRAM)"
    reset_addr = reset_vector & ~1
    if (reset_vector & 1) == 0 or not (FLASH_BASE_ADDR <= reset_addr < FLASH_END_ADDR):
        return False, f"invalid Reset_Handler 0x{reset_vector:08x} (not Thumb in STM32H723 Flash)"
    return True, f"size={size}B sp=0x{initial_sp:08x} reset=0x{reset_vector:08x}"


def has_dfu_device(dfu_list_output: str) -> bool:
    """Return True if `dfu-util -l` output contains STM32 DFU device 0483:df11."""
    return STM32_DFU_USB_ID in dfu_list_output.lower()


def find_stm32_cdc_port() -> str | None:
    """Find the first /dev/ttyACM* whose parent USB device has STMicroelectronics VID 0483."""
    for tty_sys in sorted(glob.glob("/sys/class/tty/ttyACM*")):
        dev_name = os.path.basename(tty_sys)
        dev_link = os.path.realpath(os.path.join(tty_sys, "device"))
        cur = dev_link
        for _ in range(4):
            vid_path = os.path.join(cur, "idVendor")
            if os.path.isfile(vid_path):
                try:
                    with open(vid_path, "r", encoding="utf-8") as handle:
                        if handle.read().strip().lower() == STM32_VID:
                            return f"/dev/{dev_name}"
                except OSError:
                    pass
                break
            cur = os.path.dirname(cur)
    return None


def trigger_1200_touch(port: str) -> None:
    """Open CDC port at 1200 bps, assert DTR, then drop DTR to arm bootloader entry."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[2] |= termios.HUPCL | termios.CLOCAL
        attrs[4] = termios.B1200
        attrs[5] = termios.B1200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)

        buf = struct.pack("I", TIOCM_DTR)
        current = struct.unpack("I", fcntl.ioctl(fd, TIOCMGET, buf))[0]
        fcntl.ioctl(fd, TIOCMSET, struct.pack("I", current | TIOCM_DTR))
        time.sleep(0.05)
        fcntl.ioctl(fd, TIOCMSET, struct.pack("I", current & ~TIOCM_DTR))
        time.sleep(0.02)
    finally:
        os.close(fd)


def parse_ros_trigger_response(output: str) -> tuple[bool, str]:
    """Parse `ros2 service call /system/enter_dfu std_srvs/srv/Trigger` output."""
    success_match = re.search(r"success\s*=\s*(True|False|true|false)", output)
    msg_match = re.search(r"message\s*=\s*['\"]([^'\"]*)['\"]", output)
    message = msg_match.group(1) if msg_match else output.strip()
    if not success_match:
        return False, message or "unexpected ros2 service call output"
    ok = success_match.group(1).lower() == "true"
    return ok, message


def trigger_ros_service() -> tuple[bool, str]:
    """Call /system/enter_dfu via ros2 CLI (falling back to /opt/ros/humble if needed)."""
    ros2_bin = shutil.which("ros2")
    if ros2_bin is not None:
        cmd = [ros2_bin, "service", "call", "/system/enter_dfu", "std_srvs/srv/Trigger", "{}"]
    elif os.path.isfile("/opt/ros/humble/setup.bash"):
        cmd = [
            "bash",
            "-lc",
            'source /opt/ros/humble/setup.bash && ros2 service call /system/enter_dfu std_srvs/srv/Trigger "{}"',
        ]
    else:
        return False, "ros2 CLI not found in PATH or /opt/ros/humble"

    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
    except subprocess.TimeoutExpired:
        return False, "timed out after 10s calling /system/enter_dfu"
    except OSError as exc:
        return False, f"failed to run ros2 CLI: {exc}"

    combined = (proc.stdout or "") + "\n" + (proc.stderr or "")
    if proc.returncode != 0:
        return False, combined.strip() or f"ros2 exited with code {proc.returncode}"
    return parse_ros_trigger_response(combined)


def is_dfu_download_success(returncode: int, output: str, *, with_leave: bool = True) -> bool:
    """Validate dfu-util download exit code, handling dfu-util 0.9 `:leave` reset quirk."""
    if returncode == 0:
        return True
    if (
        with_leave
        and returncode == 74
        and "File downloaded successfully" in output
        and "Error during download get_status" in output
        and "Error downloading" not in output
        and "Invalid DFU" not in output
    ):
        return True
    return False


def is_dfu_leave_success(returncode: int, output: str) -> bool:
    """Validate dfu-util `:leave` exit code, handling immediate USB disconnect on reset."""
    if returncode == 0:
        return True
    if (
        returncode == 74
        and "Error during download get_status" in output
        and "Cannot open DFU device" not in output
        and "No DFU capable" not in output
        and "Error downloading" not in output
    ):
        return True
    return False


def _sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as handle:
        while True:
            chunk = handle.read(65536)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def _run_streaming(cmd: list[str], timeout_sec: float) -> tuple[int, str]:
    """Run command with live output streaming and a hard wall-clock timeout."""
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
    )
    assert proc.stdout is not None
    fd = proc.stdout.fileno()
    os.set_blocking(fd, False)
    chunks: list[str] = []
    deadline = time.monotonic() + max(1.0, timeout_sec)
    timed_out = False

    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            timed_out = True
            break
        ready, _, _ = select.select([fd], [], [], min(0.25, remaining))
        if ready:
            data = proc.stdout.read(4096)
            if data:
                sys.stdout.write(data)
                sys.stdout.flush()
                chunks.append(data)
            elif proc.poll() is not None:
                break
        elif proc.poll() is not None:
            rest = proc.stdout.read()
            if rest:
                sys.stdout.write(rest)
                sys.stdout.flush()
                chunks.append(rest)
            break

    if timed_out:
        proc.kill()
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            pass
        note = f"\nERROR: command timed out after {timeout_sec:.1f}s\n"
        sys.stderr.write(note)
        chunks.append(note)
        return 124, "".join(chunks)

    return proc.wait(), "".join(chunks)


def _agent_is_running() -> bool:
    proc = subprocess.run(["pgrep", "-x", "micro_ros_agent"], capture_output=True)
    return proc.returncode == 0


def _dfu_list() -> str:
    proc = subprocess.run(["dfu-util", "-l"], capture_output=True, text=True)
    return (proc.stdout or "") + "\n" + (proc.stderr or "")


def _wait_for_dfu(wait_sec: float) -> bool:
    deadline = time.monotonic() + max(0.0, wait_sec)
    while True:
        if has_dfu_device(_dfu_list()):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.25)


def _wait_for_cdc_boot(wait_sec: float) -> str | None:
    deadline = time.monotonic() + max(0.0, wait_sec)
    while True:
        if not has_dfu_device(_dfu_list()):
            port = find_stm32_cdc_port()
            if port is not None:
                return port
        if time.monotonic() >= deadline:
            return None
        time.sleep(0.25)


def _leave_dfu(timeout_sec: float) -> tuple[bool, str]:
    with tempfile.TemporaryDirectory(prefix="stm32_dfu_leave_") as tmpdir:
        probe_path = os.path.join(tmpdir, "leave_probe.bin")
        cmd = [
            "dfu-util",
            "-d",
            STM32_DFU_USB_ID,
            "-a",
            "0",
            "-s",
            f"{FLASH_BASE_STR}:4:leave",
            "-U",
            probe_path,
        ]
        print("Running:", " ".join(cmd))
        rc, out = _run_streaming(cmd, timeout_sec)
        return is_dfu_leave_success(rc, out), out


def _print_udev_hint() -> None:
    print(
        'Hint: add udev rule `SUBSYSTEM=="usb", ATTR{idVendor}=="0483", '
        'ATTR{idProduct}=="df11", MODE="0666"` (old Flash was NOT modified; '
        "board is still in DFU — fix permissions & retry, or run with --leave).",
        file=sys.stderr,
    )


def _flash_once(bin_path: str, file_size: int, timeout_sec: float, verify: bool) -> tuple[bool, bool]:
    """Return (success, fatal_permission_error)."""
    if not verify:
        cmd = [
            "dfu-util",
            "-d",
            STM32_DFU_USB_ID,
            "-a",
            "0",
            "-s",
            f"{FLASH_BASE_STR}:leave",
            "-D",
            bin_path,
        ]
        print("Running:", " ".join(cmd))
        rc, out = _run_streaming(cmd, timeout_sec)
        if "Cannot open DFU device" in out:
            return False, True
        return is_dfu_download_success(rc, out, with_leave=True), False

    dl_cmd = [
        "dfu-util",
        "-d",
        STM32_DFU_USB_ID,
        "-a",
        "0",
        "-s",
        FLASH_BASE_STR,
        "-D",
        bin_path,
    ]
    print("Running:", " ".join(dl_cmd))
    rc, out = _run_streaming(dl_cmd, timeout_sec)
    if "Cannot open DFU device" in out:
        return False, True
    if not is_dfu_download_success(rc, out, with_leave=False):
        return False, False

    expected_sha = _sha256_file(bin_path)
    with tempfile.TemporaryDirectory(prefix="stm32_dfu_verify_") as tmpdir:
        readback_path = os.path.join(tmpdir, "readback.bin")
        ul_cmd = [
            "dfu-util",
            "-d",
            STM32_DFU_USB_ID,
            "-a",
            "0",
            "-s",
            f"{FLASH_BASE_STR}:{file_size}",
            "-U",
            readback_path,
        ]
        print("Verifying Flash:", " ".join(ul_cmd))
        ul_rc, _ = _run_streaming(ul_cmd, timeout_sec)
        if ul_rc != 0 or not os.path.isfile(readback_path):
            print("ERROR: Flash read-back failed.", file=sys.stderr)
            return False, False
        actual_size = os.path.getsize(readback_path)
        actual_sha = _sha256_file(readback_path)
        if actual_size != file_size or actual_sha != expected_sha:
            print(
                f"ERROR: Flash verification mismatch (size {actual_size}/{file_size}, "
                f"sha256 {actual_sha[:12]} != {expected_sha[:12]}).",
                file=sys.stderr,
            )
            return False, False
    print(f"Flash verified (SHA-256 {expected_sha[:12]}..., {file_size} bytes).")

    ok_leave, leave_out = _leave_dfu(timeout_sec)
    if "Cannot open DFU device" in leave_out:
        return False, True
    return ok_leave, False


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Flash STM32H723 firmware over USB DFU")
    parser.add_argument("--bin", default=DEFAULT_BIN, help="Path to firmware.bin")
    parser.add_argument(
        "--trigger",
        choices=("auto", "touch", "ros", "none"),
        default="auto",
        help="How to enter DFU mode before flashing",
    )
    parser.add_argument("--port", default=None, help="Explicit /dev/ttyACM* for 1200bps touch")
    parser.add_argument("--wait-sec", type=float, default=10.0, help="Seconds to wait for DFU device")
    parser.add_argument("--retries", type=int, default=2, help="Automatic retries on DFU flash failure")
    parser.add_argument("--dfu-timeout", type=float, default=60.0, help="Timeout per dfu-util call (s)")
    parser.add_argument("--no-verify", action="store_true", help="Skip Flash read-back SHA-256 verification")
    parser.add_argument(
        "--boot-wait-sec",
        type=float,
        default=8.0,
        help="Seconds to wait for STM32 CDC re-enumeration after flash (0 to skip)",
    )
    parser.add_argument(
        "--leave",
        action="store_true",
        help="Exit DFU mode without modifying Flash and wait for normal boot",
    )
    parser.add_argument("--dry-run", action="store_true", help="Validate binary and print planned steps")
    args = parser.parse_args(argv)

    if shutil.which("dfu-util") is None:
        print("ERROR: dfu-util not found in PATH", file=sys.stderr)
        return 1

    if args.leave:
        if args.dry_run:
            print("[dry-run] mode=leave")
            return 0
        if not has_dfu_device(_dfu_list()):
            print(f"ERROR: no DFU device ({STM32_DFU_USB_ID}) attached.", file=sys.stderr)
            return 3
        ok_leave, leave_out = _leave_dfu(args.dfu_timeout)
        if "Cannot open DFU device" in leave_out:
            _print_udev_hint()
            return 1
        if not ok_leave:
            print("ERROR: failed to leave DFU mode.", file=sys.stderr)
            return 1
        if args.boot_wait_sec > 0:
            port = _wait_for_cdc_boot(args.boot_wait_sec)
            if port is None:
                print(
                    f"ERROR: MCU left DFU but did not enumerate USB CDC within {args.boot_wait_sec:.1f}s.",
                    file=sys.stderr,
                )
                return 4
            print(f"Exited DFU mode; firmware enumerated on {port}.")
        return 0

    ok_bin, bin_info = validate_firmware_binary(args.bin)
    if not ok_bin:
        print(f"ERROR: {bin_info}", file=sys.stderr)
        return 1

    if args.dry_run:
        print(
            f"[dry-run] bin={args.bin} ({bin_info}) trigger={args.trigger} "
            f"port={args.port or 'auto'} verify={not args.no_verify} retries={max(0, args.retries)}"
        )
        return 0

    if not has_dfu_device(_dfu_list()):
        mode = args.trigger
        if mode == "auto":
            mode = "ros" if _agent_is_running() else "touch"

        if mode == "ros":
            print("micro_ros_agent detected; requesting /system/enter_dfu...")
            ok, msg = trigger_ros_service()
            if not ok:
                print(f"ERROR: /system/enter_dfu rejected or failed: {msg}", file=sys.stderr)
                return 2
            print(f"DFU request accepted: {msg}")
        elif mode == "touch":
            port = args.port or find_stm32_cdc_port()
            if port is None:
                print(
                    "ERROR: no STM32 CDC port (/dev/ttyACM*) and no DFU device (0483:df11) found.\n"
                    "Hint: hold USER_KEY while pressing RESET to enter DFU manually.",
                    file=sys.stderr,
                )
                return 2
            print(f"Sending 1200 bps DFU touch to {port}...")
            try:
                trigger_1200_touch(port)
            except (PermissionError, OSError) as exc:
                print(
                    f"ERROR: failed to open {port} for 1200 bps touch ({exc}).\n"
                    "Hint: check dialout group permissions or stop processes using the port.",
                    file=sys.stderr,
                )
                return 2
        elif mode == "none":
            print(f"Waiting for DFU device ({STM32_DFU_USB_ID})...")

        if not _wait_for_dfu(args.wait_sec):
            print(
                f"ERROR: timed out after {args.wait_sec:.1f}s waiting for DFU device {STM32_DFU_USB_ID}.\n"
                "If motors are enabled, disable all motors first; otherwise hold USER_KEY + press RESET.",
                file=sys.stderr,
            )
            return 3

    file_size = os.path.getsize(args.bin)
    max_attempts = max(0, args.retries) + 1
    verify = not args.no_verify
    flashed = False

    for attempt in range(1, max_attempts + 1):
        if attempt > 1:
            print(f"Retrying USB DFU flash (attempt {attempt}/{max_attempts})...")
        ok, perm_error = _flash_once(args.bin, file_size, args.dfu_timeout, verify)
        if ok:
            flashed = True
            break
        if perm_error:
            _print_udev_hint()
            return 1
        if attempt < max_attempts:
            time.sleep(1.0)
            if not has_dfu_device(_dfu_list()):
                print(
                    f"ERROR: DFU device {STM32_DFU_USB_ID} disappeared before retry.",
                    file=sys.stderr,
                )
                return 1

    if not flashed:
        if has_dfu_device(_dfu_list()):
            print(
                "\nCRITICAL: USB DFU flash failed, but MCU is STILL in ROM DFU (0483:df11).\n"
                "DO NOT power off or press RESET! Fix the issue and recover with:\n"
                f"  python3 tools/flash_usb_dfu.py --trigger none --bin {args.bin}",
                file=sys.stderr,
            )
        else:
            print("ERROR: USB DFU flash failed.", file=sys.stderr)
        return 1

    if args.boot_wait_sec > 0:
        port = _wait_for_cdc_boot(args.boot_wait_sec)
        if port is None:
            print(
                f"ERROR: Flash succeeded, but MCU did not re-enumerate USB CDC within {args.boot_wait_sec:.1f}s.\n"
                "New firmware may have crashed during startup; hold USER_KEY + press RESET to enter DFU.",
                file=sys.stderr,
            )
            return 4
        print(f"USB DFU flash complete; new firmware enumerated on {port}.")
    else:
        print("USB DFU flash complete.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
