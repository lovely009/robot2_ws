#!/usr/bin/env python3
import os
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(
    0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "tools"))
)
import flash_usb_dfu  # noqa: E402


def _make_stm32_bin(path: str, *, sp: int = 0x20020000, reset: int = 0x08021299, size: int = 512) -> bytes:
    payload = bytearray(b"\xFF" * size)
    struct.pack_into("<II", payload, 0, sp, reset)
    with open(path, "wb") as handle:
        handle.write(payload)
    return bytes(payload)


class FlashUsbDfuTest(unittest.TestCase):
    def test_validate_firmware_binary(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            valid_dtcm = os.path.join(tmpdir, "dtcm.bin")
            _make_stm32_bin(valid_dtcm, sp=0x20020000, reset=0x08001001, size=512)
            ok, info = flash_usb_dfu.validate_firmware_binary(valid_dtcm)
            self.assertTrue(ok, info)

            valid_axi = os.path.join(tmpdir, "axi.bin")
            _make_stm32_bin(valid_axi, sp=0x24040000, reset=0x08010001, size=512)
            ok, info = flash_usb_dfu.validate_firmware_binary(valid_axi)
            self.assertTrue(ok, info)

            too_small = os.path.join(tmpdir, "small.bin")
            _make_stm32_bin(too_small, size=128)
            self.assertFalse(flash_usb_dfu.validate_firmware_binary(too_small)[0])

            too_large = os.path.join(tmpdir, "large.bin")
            _make_stm32_bin(too_large, size=flash_usb_dfu.MAX_FLASH_SIZE + 4)
            self.assertFalse(flash_usb_dfu.validate_firmware_binary(too_large)[0])

            unaligned_sp = os.path.join(tmpdir, "unaligned.bin")
            _make_stm32_bin(unaligned_sp, sp=0x20010002)
            self.assertFalse(flash_usb_dfu.validate_firmware_binary(unaligned_sp)[0])

            bad_sp = os.path.join(tmpdir, "bad_sp.bin")
            _make_stm32_bin(bad_sp, sp=0x08001000)
            self.assertFalse(flash_usb_dfu.validate_firmware_binary(bad_sp)[0])

            bad_reset = os.path.join(tmpdir, "bad_reset.bin")
            _make_stm32_bin(bad_reset, reset=0x20001001)
            self.assertFalse(flash_usb_dfu.validate_firmware_binary(bad_reset)[0])

            no_thumb = os.path.join(tmpdir, "no_thumb.bin")
            _make_stm32_bin(no_thumb, reset=0x08001000)
            self.assertFalse(flash_usb_dfu.validate_firmware_binary(no_thumb)[0])

        self.assertFalse(flash_usb_dfu.validate_firmware_binary("/nonexistent/firmware.bin")[0])

    def test_has_dfu_device(self):
        sample = (
            "Found DFU: [0483:df11] ver=0200, devnum=12, cfg=1, intf=0, "
            "alt=0, name=\"@Internal Flash   /0x08000000/08*128Kg\", serial=\"1234\""
        )
        self.assertTrue(flash_usb_dfu.has_dfu_device(sample))
        self.assertFalse(flash_usb_dfu.has_dfu_device("Found DFU: [1209:0001]"))
        self.assertFalse(flash_usb_dfu.has_dfu_device(""))

    def test_is_dfu_download_success(self):
        self.assertTrue(flash_usb_dfu.is_dfu_download_success(0, ""))
        self.assertTrue(
            flash_usb_dfu.is_dfu_download_success(
                74,
                "File downloaded successfully\ndfu-util: Error during download get_status\n",
                with_leave=True,
            )
        )
        self.assertFalse(
            flash_usb_dfu.is_dfu_download_success(
                74,
                "File downloaded successfully\ndfu-util: Error during download get_status\n",
                with_leave=False,
            )
        )
        self.assertFalse(
            flash_usb_dfu.is_dfu_download_success(
                74,
                "File downloaded successfully\nError downloading\nError during download get_status\n",
                with_leave=True,
            )
        )
        self.assertFalse(
            flash_usb_dfu.is_dfu_download_success(74, "File downloaded successfully\n", with_leave=True)
        )
        self.assertFalse(flash_usb_dfu.is_dfu_download_success(1, "File downloaded successfully"))

    def test_is_dfu_leave_success(self):
        self.assertTrue(flash_usb_dfu.is_dfu_leave_success(0, ""))
        self.assertTrue(
            flash_usb_dfu.is_dfu_leave_success(74, "dfu-util: Error during download get_status\n")
        )
        self.assertFalse(
            flash_usb_dfu.is_dfu_leave_success(74, "Cannot open DFU device 0483:df11")
        )

    def test_parse_ros_trigger_response(self):
        ok, msg = flash_usb_dfu.parse_ros_trigger_response(
            "response:\nstd_srvs.srv.Trigger_Response(success=True, message='entering USB DFU bootloader')"
        )
        self.assertTrue(ok)
        self.assertEqual(msg, "entering USB DFU bootloader")

        ok, msg = flash_usb_dfu.parse_ros_trigger_response(
            "std_srvs.srv.Trigger_Response(success=False, message='motors enabled; disable all motors first')"
        )
        self.assertFalse(ok)
        self.assertEqual(msg, "motors enabled; disable all motors first")

    def test_dry_run_valid_and_invalid(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            good_bin = os.path.join(tmpdir, "good.bin")
            _make_stm32_bin(good_bin)
            self.assertEqual(
                flash_usb_dfu.main(["--bin", good_bin, "--trigger", "none", "--dry-run"]), 0
            )

            bad_bin = os.path.join(tmpdir, "bad.bin")
            _make_stm32_bin(bad_bin, sp=0x00000000)
            self.assertEqual(
                flash_usb_dfu.main(["--bin", bad_bin, "--trigger", "none", "--dry-run"]), 1
            )

        self.assertEqual(
            flash_usb_dfu.main(["--bin", "/nonexistent/firmware.bin", "--trigger", "none", "--dry-run"]),
            1,
        )

    def test_verify_happy_path_and_retry_on_mismatch(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            good_bin = os.path.join(tmpdir, "good.bin")
            payload = _make_stm32_bin(good_bin)

            # Happy path: download (0) -> upload matching bytes (0) -> leave (74 + get_status)
            def fake_stream_ok(cmd, _timeout):
                if "-s" in cmd and ":leave" in cmd[cmd.index("-s") + 1]:
                    return 74, "Error during download get_status\n"
                if "-U" in cmd:
                    out_path = cmd[cmd.index("-U") + 1]
                    with open(out_path, "wb") as handle:
                        handle.write(payload)
                    return 0, "Upload done"
                return 0, "File downloaded successfully\n"

            with (
                mock.patch.object(flash_usb_dfu, "_dfu_list", side_effect=["Found DFU: [0483:df11]", ""]),
                mock.patch.object(flash_usb_dfu, "_run_streaming", side_effect=fake_stream_ok),
                mock.patch.object(flash_usb_dfu, "find_stm32_cdc_port", return_value="/dev/ttyACM0"),
            ):
                rc = flash_usb_dfu.main(
                    ["--bin", good_bin, "--trigger", "none", "--boot-wait-sec", "0.5"]
                )
                self.assertEqual(rc, 0)

            # Retry path: attempt 1 upload mismatches, attempt 2 matches
            upload_calls = {"n": 0}

            def fake_stream_retry(cmd, _timeout):
                if "-s" in cmd and ":leave" in cmd[cmd.index("-s") + 1]:
                    return 0, ""
                if "-U" in cmd:
                    upload_calls["n"] += 1
                    out_path = cmd[cmd.index("-U") + 1]
                    with open(out_path, "wb") as handle:
                        if upload_calls["n"] == 1:
                            handle.write(b"\x00" * len(payload))
                        else:
                            handle.write(payload)
                    return 0, "Upload done"
                return 0, "File downloaded successfully\n"

            with (
                mock.patch.object(
                    flash_usb_dfu,
                    "_dfu_list",
                    side_effect=[
                        "Found DFU: [0483:df11]",
                        "Found DFU: [0483:df11]",
                        "",
                    ],
                ),
                mock.patch.object(flash_usb_dfu, "_run_streaming", side_effect=fake_stream_retry),
                mock.patch.object(flash_usb_dfu, "find_stm32_cdc_port", return_value="/dev/ttyACM0"),
                mock.patch.object(flash_usb_dfu.time, "sleep"),
            ):
                rc = flash_usb_dfu.main(
                    ["--bin", good_bin, "--trigger", "none", "--retries", "1", "--boot-wait-sec", "0.5"]
                )
                self.assertEqual(rc, 0)
                self.assertEqual(upload_calls["n"], 2)

    def test_permission_error_fails_fast_without_retry(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            good_bin = os.path.join(tmpdir, "good.bin")
            _make_stm32_bin(good_bin)

            with (
                mock.patch.object(flash_usb_dfu, "_dfu_list", return_value="Found DFU: [0483:df11]"),
                mock.patch.object(
                    flash_usb_dfu,
                    "_run_streaming",
                    return_value=(74, "Cannot open DFU device 0483:df11\n"),
                ) as run_mock,
            ):
                rc = flash_usb_dfu.main(
                    ["--bin", good_bin, "--trigger", "none", "--retries", "2"]
                )
                self.assertEqual(rc, 1)
                self.assertEqual(run_mock.call_count, 1)

    def test_post_flash_boot_timeout_returns_4(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            good_bin = os.path.join(tmpdir, "good.bin")
            _make_stm32_bin(good_bin)

            with (
                mock.patch.object(
                    flash_usb_dfu,
                    "_dfu_list",
                    side_effect=["Found DFU: [0483:df11]", "", ""],
                ),
                mock.patch.object(
                    flash_usb_dfu,
                    "_run_streaming",
                    return_value=(0, "File downloaded successfully\n"),
                ),
                mock.patch.object(flash_usb_dfu, "find_stm32_cdc_port", return_value=None),
            ):
                rc = flash_usb_dfu.main(
                    [
                        "--bin",
                        good_bin,
                        "--trigger",
                        "none",
                        "--no-verify",
                        "--boot-wait-sec",
                        "0.1",
                    ]
                )
                self.assertEqual(rc, 4)

    def test_ros_trigger_timeout_handled_cleanly(self):
        with (
            mock.patch.object(flash_usb_dfu.shutil, "which", return_value="/usr/bin/ros2"),
            mock.patch.object(
                flash_usb_dfu.subprocess,
                "run",
                side_effect=subprocess.TimeoutExpired(cmd="ros2", timeout=10),
            ),
        ):
            ok, msg = flash_usb_dfu.trigger_ros_service()
            self.assertFalse(ok)
            self.assertIn("timed out", msg)


if __name__ == "__main__":
    unittest.main()
