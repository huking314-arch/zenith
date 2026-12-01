#!/usr/bin/env python3
"""Patch USB CDC buffers after CubeMX code generation.

CubeMX may regenerate USB_DEVICE/App/usbd_cdc_if.c and remove the RAM_D2
placement attributes from:
1) UserRxBufferHS
2) UserTxBufferHS

This script enforces both declarations as:
__attribute__((section(".RAM_D2"), aligned(32))) uint8_t ...[...];
"""

from __future__ import annotations

import pathlib
import re
import sys
import time


def patch_usbd_cdc_if(cdc_if_path: pathlib.Path) -> int:
    if not cdc_if_path.exists():
        print(f"[fix-usb-cdc] file not found: {cdc_if_path}", file=sys.stderr)
        return 2

    original = cdc_if_path.read_text(encoding="utf-8")
    text = original

    replacements = [
        (
            r'^\s*(?:__attribute__\(\(section\("\.RAM_D2"\),\s*aligned\(32\)\)\)\s+)?'
            r'uint8_t\s+UserRxBufferHS\s*\[\s*APP_RX_DATA_SIZE\s*\]\s*;\s*$',
            '__attribute__((section(".RAM_D2"), aligned(32))) uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];',
            "UserRxBufferHS",
        ),
        (
            r'^\s*(?:__attribute__\(\(section\("\.RAM_D2"\),\s*aligned\(32\)\)\)\s+)?'
            r'uint8_t\s+UserTxBufferHS\s*\[\s*APP_TX_DATA_SIZE\s*\]\s*;\s*$',
            '__attribute__((section(".RAM_D2"), aligned(32))) uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];',
            "UserTxBufferHS",
        ),
    ]

    for pattern, replacement, label in replacements:
        text, count = re.subn(pattern, replacement, text, count=1, flags=re.MULTILINE)
        if count != 1:
            print(f"[fix-usb-cdc] failed to locate declaration: {label}", file=sys.stderr)
            return 3

    if text != original:
        cdc_if_path.write_text(text, encoding="utf-8")
        print(f"[fix-usb-cdc] patched {cdc_if_path}")
    else:
        print(f"[fix-usb-cdc] no changes needed in {cdc_if_path}")

    return 0


def is_usbd_cdc_if_fixed(cdc_if_path: pathlib.Path) -> bool:
    if not cdc_if_path.exists():
        return False
    text = cdc_if_path.read_text(encoding="utf-8")
    required = [
        '__attribute__((section(".RAM_D2"), aligned(32))) uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];',
        '__attribute__((section(".RAM_D2"), aligned(32))) uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];',
    ]
    return all(item in text for item in required)


def log_line(message: str) -> None:
    log_path = pathlib.Path(__file__).resolve().with_name("fix_linker_memory.log")
    timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
    with log_path.open("a", encoding="utf-8") as f:
        f.write(f"[{timestamp}] {message}\n")


def main() -> int:
    project_dir = pathlib.Path(__file__).resolve().parent
    default_cdc_if_path = project_dir / "USB_DEVICE/App/usbd_cdc_if.c"
    cdc_if_path = pathlib.Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else default_cdc_if_path

    # CubeMX may still touch files briefly after launching hooks.
    deadline = time.time() + 10.0
    last_rc = 0
    while time.time() < deadline:
        rc = patch_usbd_cdc_if(cdc_if_path)
        last_rc = rc
        if rc == 0 and is_usbd_cdc_if_fixed(cdc_if_path):
            log_line(f"fixed: {cdc_if_path}")
            return 0
        time.sleep(0.5)

    log_line(f"failed (rc={last_rc}): {cdc_if_path}")
    return last_rc if last_rc != 0 else 4


if __name__ == "__main__":
    raise SystemExit(main())
