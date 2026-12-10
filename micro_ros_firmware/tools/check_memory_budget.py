#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STM32H723VGT6 六大内存域真实占用报告与关键放置不变量门禁。

既可作为 PlatformIO post-build extra_script 自动运行，也可命令行独立调用：
    python3 tools/check_memory_budget.py --elf .pio/build/stm32h723vgt6/firmware.elf
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

DOMAINS = {
    "FLASH": (0x08000000, 1024 * 1024),
    "ITCMRAM": (0x00000000, 64 * 1024),
    "DTCMRAM": (0x20000000, 128 * 1024),
    "RAM_D1": (0x24000000, 320 * 1024),
    "RAM_D2": (0x30000000, 32 * 1024),
    "RAM_D3": (0x38000000, 16 * 1024),
}

MIN_RAM_D1_HEAP_BYTES = 64 * 1024
MIN_DTCM_MSP_BYTES = 8 * 1024


def _find_tool(name: str) -> str:
    hit = shutil.which(name)
    if hit:
        return hit
    pio_bin = Path.home() / ".platformio/packages/toolchain-gccarmnoneeabi/bin" / name
    if pio_bin.exists():
        return str(pio_bin)
    raise RuntimeError(f"Cannot locate {name} in PATH or ~/.platformio")


def _parse_sections(elf: Path, size_tool: str) -> dict[str, tuple[int, int]]:
    out = subprocess.check_output([size_tool, "-A", str(elf)], text=True)
    sections: dict[str, tuple[int, int]] = {}
    for line in out.splitlines():
        m = re.match(r"^(\.\S+)\s+(\d+)\s+(\d+)\s*$", line.strip())
        if m:
            sections[m.group(1)] = (int(m.group(2)), int(m.group(3)))
    return sections


def _parse_symbols(elf: Path, nm_tool: str) -> dict[str, int]:
    out = subprocess.check_output([nm_tool, "--numeric-sort", str(elf)], text=True)
    syms: dict[str, int] = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3 and re.fullmatch(r"[0-9a-fA-F]+", parts[0]):
            syms[parts[2]] = int(parts[0], 16)
    return syms


def _in_domain(addr: int, domain: str) -> bool:
    base, size = DOMAINS[domain]
    return base <= addr < (base + size)


def _parse_flash_span(elf: Path, readelf_tool: str) -> int:
    """按有文件内容的 PT_LOAD 段物理地址（LMA）计算真实 Flash 镜像跨度（含对齐间隙）。"""
    out = subprocess.check_output([readelf_tool, "-l", str(elf)], text=True)
    flash_base, flash_cap = DOMAINS["FLASH"]
    flash_end = flash_base
    for line in out.splitlines():
        m = re.match(
            r"^\s*LOAD\s+0x[0-9a-fA-F]+\s+0x[0-9a-fA-F]+\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)",
            line,
        )
        if not m:
            continue
        paddr = int(m.group(1), 16)
        filesz = int(m.group(2), 16)
        if filesz > 0 and flash_base <= paddr < (flash_base + flash_cap):
            flash_end = max(flash_end, paddr + filesz)
    return flash_end - flash_base


def audit_elf(elf: Path) -> int:
    size_tool = _find_tool("arm-none-eabi-size")
    nm_tool = _find_tool("arm-none-eabi-nm")
    readelf_tool = _find_tool("arm-none-eabi-readelf")

    sections = _parse_sections(elf, size_tool)
    syms = _parse_symbols(elf, nm_tool)

    def sec_sz(name: str) -> int:
        return sections.get(name, (0, 0))[0]

    flash_used = _parse_flash_span(elf, readelf_tool)
    itcm_used = syms.get("__itcm_text_end__", 0) - syms.get("__itcm_start__", 0)
    dtcm_static = syms.get("__dtcm_msp_reserve_start__", 0) - syms.get("__dtcm_start__", 0)
    dtcm_msp_avail = syms.get("__StackTop", 0) - syms.get("__dtcm_msp_reserve_start__", 0)
    ram_d1_static = syms.get("__ram_d1_heap_start__", 0) - syms.get("__ram_d1_start__", 0)
    ram_d1_heap = syms.get("__ram_d1_heap_end__", 0) - syms.get("__ram_d1_heap_start__", 0)
    ram_d2_used = syms.get("__dma_noinit_end__", 0) - syms.get("__ram_d2_start__", 0)
    ram_d3_used = syms.get("__bdma_noinit_end__", 0) - syms.get("__ram_d3_start__", 0)

    print("\n================ STM32H723VGT6 6-Domain Memory Budget ================")
    rows = [
        ("FLASH", flash_used, DOMAINS["FLASH"][1], "code + rodata + init images"),
        ("ITCMRAM", itcm_used, DOMAINS["ITCMRAM"][1], f"vector={sec_sz('.itcm_vector')}B text={sec_sz('.itcm_text')}B"),
        ("DTCMRAM", dtcm_static, DOMAINS["DTCMRAM"][1], f"static={dtcm_static}B, MSP avail={dtcm_msp_avail}B ({dtcm_msp_avail/1024:.2f} KiB)"),
        ("RAM_D1", ram_d1_static, DOMAINS["RAM_D1"][1], f"static={ram_d1_static}B, heap={ram_d1_heap}B ({ram_d1_heap/1024:.2f} KiB)"),
        ("RAM_D2", ram_d2_used, DOMAINS["RAM_D2"][1], ".dma_noinit (DMA1/DMA2 non-cacheable)"),
        ("RAM_D3", ram_d3_used, DOMAINS["RAM_D3"][1], ".bdma_noinit (BDMA non-cacheable)"),
    ]
    for name, used, cap, note in rows:
        pct = 100.0 * used / cap
        print(f"  {name:8s}  {used:7d} / {cap:7d} B ({pct:5.1f}%)  | {note}")
    print("======================================================================\n")

    errors: list[str] = []

    if itcm_used > DOMAINS["ITCMRAM"][1]:
        errors.append(f"ITCM overflow: {itcm_used} > {DOMAINS['ITCMRAM'][1]}")
    if dtcm_msp_avail < MIN_DTCM_MSP_BYTES:
        errors.append(f"DTCM MSP stack headroom too small: {dtcm_msp_avail} B < {MIN_DTCM_MSP_BYTES} B")
    if ram_d1_heap < MIN_RAM_D1_HEAP_BYTES:
        errors.append(f"RAM_D1 heap too small: {ram_d1_heap} B < {MIN_RAM_D1_HEAP_BYTES} B")
    if ram_d2_used > DOMAINS["RAM_D2"][1]:
        errors.append(f"RAM_D2 overflow: {ram_d2_used} > {DOMAINS['RAM_D2'][1]}")
    if ram_d3_used > DOMAINS["RAM_D3"][1]:
        errors.append(f"RAM_D3 overflow: {ram_d3_used} > {DOMAINS['RAM_D3'][1]}")

    # 1. DMA/BDMA 缓冲域硬门禁（绝不能落入 DTCM）
    expected_domains = {
        "dma_tx": "RAM_D2",
        "dma_rx": "RAM_D2",
        "g_uart7_dma_tx": "RAM_D2",
        "g_ws2812_frame": "RAM_D3",
        # ITCM 关键热代码与 ISR
        "SPI3_IRQHandler": "ITCMRAM",
        "UART7_IRQHandler": "ITCMRAM",
        "DMA1_Stream2_IRQHandler": "ITCMRAM",
        "FDCAN1_IT0_IRQHandler": "ITCMRAM",
        "xTaskIncrementTick": "ITCMRAM",
        # 必须留在 FLASH 的启动/DFU/时钟/MPU 与 Fault 核心入口（防 -O2 误裁死代码及 ITCM 异常二次故障）
        "Reset_Handler": "FLASH",
        "__wrap_SystemInit": "FLASH",
        "Board_HardFault_Handler": "FLASH",
        "MemManage_Handler": "FLASH",
        "Board_BusFault_Handler": "FLASH",
        "Board_UsageFault_Handler": "FLASH",
        "SystemClock_Config": "FLASH",
        "HAL_MPU_ConfigRegion": "FLASH",
        "HAL_RCC_ClockConfig": "FLASH",
        # DTCM 硬实时核心对象
        "g_motor_control_instance": "DTCMRAM",
        "g_tx_schedulers": "DTCMRAM",
        "g_rx_rings": "DTCMRAM",
        "g_huart7": "DTCMRAM",
        "g_rx_ring": "DTCMRAM",
        "hspi_bmi088": "DTCMRAM",
        # RAM_D1 堆边界
        "__ram_d1_heap_start__": "RAM_D1",
    }

    for sym, dom in expected_domains.items():
        if sym not in syms:
            errors.append(f"Missing expected symbol: {sym}")
            continue
        addr = syms[sym]
        if not _in_domain(addr, dom):
            errors.append(f"Symbol {sym} @ 0x{addr:08x} is NOT in expected domain {dom}")

    if syms.get("__ram_d1_heap_end__") != DOMAINS["RAM_D1"][0] + DOMAINS["RAM_D1"][1]:
        errors.append(f"Unexpected __ram_d1_heap_end__: 0x{syms.get('__ram_d1_heap_end__', 0):08x}")

    if errors:
        print("[check_memory_budget] FAILED:", file=sys.stderr)
        for e in errors:
            print(f"  - {e}", file=sys.stderr)
        return 1

    print("[check_memory_budget] PASS: all 6-domain budgets and placement invariants verified.")
    return 0


def _pio_post_action(source, target, env):  # noqa: ANN001
    elf_path = Path(env.subst("$BUILD_DIR/${PROGNAME}.elf"))
    if not elf_path.exists():
        print(f"[check_memory_budget] ELF not found: {elf_path}", file=sys.stderr)
        env.Exit(1)
    rc = audit_elf(elf_path)
    if rc != 0:
        env.Exit(rc)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--elf", default=".pio/build/stm32h723vgt6/firmware.elf")
    args = ap.parse_args()
    raise SystemExit(audit_elf(Path(args.elf)))
else:
    # Loaded by PlatformIO SCons as extra_script
    try:
        Import("env")  # type: ignore[name-defined]  # noqa: F821
        env.AddPostAction("$BUILD_DIR/${PROGNAME}.elf", _pio_post_action)  # type: ignore[name-defined]  # noqa: F821
    except NameError:
        pass
