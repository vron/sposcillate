#!/bin/sh
# Shows the card's messages from the USB cable. Stop with Ctrl+C.
set -eu

echo "Waiting for the card."
while true; do
    # On a Mac, and on Linux.
    for port in /dev/cu.usbmodem* /dev/serial/by-id/usb-vron_Sposcillate*; do
        [ -e "$port" ] || continue
        # Linux would otherwise send every line back.
        stty raw -echo <"$port" 2>/dev/null || true
        cat "$port" || true
        echo "The card is gone. Waiting for it."
    done
    sleep 1
done
