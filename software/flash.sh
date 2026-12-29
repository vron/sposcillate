#!/bin/sh
# Loads the firmware over the card's own USB socket.
# Called by `cargo run --release`, which passes the path of the built program.
set -eu

program=$1
host=$(rustc -vV | sed -n 's/^host: //p')
objcopy=$(rustc --print sysroot)/lib/rustlib/$host/bin/llvm-objcopy

command -v dfu-util >/dev/null || {
    echo "dfu-util is missing. On a Mac: brew install dfu-util" >&2
    exit 1
}

"$objcopy" -O binary "$program" "$program.bin"

cat <<'TEXT'
1. Unplug the machine from the mains.
2. Connect USB to the card.
3. On the card: hold BOOT, press and release RESET, then let go of BOOT.
Waiting for the card. Stop with Ctrl+C.
TEXT

dfu-util -w --device 0483:df11 --alt 0 --dfuse-address 0x08000000 --download "$program.bin"

echo "Loaded. Take the USB cable out."
