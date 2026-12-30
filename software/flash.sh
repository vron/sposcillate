#!/bin/sh
# Loads the firmware over the card's own USB socket. The card switches its motor off and starts
# its loader by itself. Called by `cargo run --release`, which passes the path of the built program.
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
Connect the card with a USB-C cable. Stop with Ctrl+C.
If nothing happens (a new card, or firmware that does not run): with the lid off and the mains
unplugged, hold BOOT, press and release RESET, then let go of BOOT.
TEXT

# The first pair of numbers is this firmware, the second is the loader that ST put in the chip.
dfu-util --wait --device 1209:0001,0483:df11 --alt 0 \
    --dfuse-address 0x08000000:leave --download "$program.bin"

echo "Loaded. The card starts by itself; if it does not, switch it off and on."
