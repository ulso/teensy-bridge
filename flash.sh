#!/usr/bin/env bash
# Build the firmware and push it to a Teensy 4.1 over HalfKay.
#
# Usage: ./flash.sh [--debug]
#
# The Teensy bootloader lives on a separate MKL02 chip, so flashing works
# regardless of what USB identity the running firmware presents. But because
# this firmware is not a Teensy USB-serial device, teensy_loader_cli cannot
# reboot the board for you -- press the program button when prompted.
set -euo pipefail

PROFILE_DIR="release"
CARGO_ARGS=("--release")
if [[ "${1:-}" == "--debug" ]]; then
    PROFILE_DIR="debug"
    CARGO_ARGS=()
    shift
fi

# The default image drives either dongle. `--rtl-sdr` builds the slim
# RTL-SDR-only image, which faulted on boot in August and ran cleanly in one
# short test in December -- see the feature comments in firmware/Cargo.toml.
if [[ "${1:-}" == "--rtl-sdr" ]]; then
    CARGO_ARGS+=("--no-default-features" "--features" "board-t41,rtl-sdr")
    echo "building RTL-SDR only -- unproven: it faulted in August, see firmware/Cargo.toml"
else
    echo "building default image (drives either dongle)"
fi

cd "$(dirname "$0")"

ELF="target/thumbv7em-none-eabihf/${PROFILE_DIR}/teensy-bridge"
HEX="target/teensy-bridge.hex"

cargo build "${CARGO_ARGS[@]}"
arm-none-eabi-objcopy -O ihex -R .eh_frame "$ELF" "$HEX"
arm-none-eabi-size "$ELF"

if ! command -v teensy_loader_cli >/dev/null; then
    echo "teensy_loader_cli not found. Install it with: brew install teensy_loader_cli" >&2
    echo "Built hex is at: $HEX" >&2
    exit 1
fi

echo "Press the Teensy program button..."
teensy_loader_cli --mcu=TEENSY41 -w -v "$HEX"
