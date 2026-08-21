#!/bin/sh
# Restart the defmt log reader against a given ELF.
#
# defmt sends indices, not strings: the decoder must hold the exact binary that
# is running. A reader left attached across a flash keeps decoding new indices
# with the old table and prints real-looking lines that say the wrong thing --
# observed here as "enumeration failed" with an empty reason, and as an
# interface-truncation warning that no code path could have produced. Wrong
# output is worse than none, so the reader is torn down and rebuilt on every
# flash rather than left running.
#
# Reads through Python because macOS `stty` rejects the FTDI's higher rates
# outright, and a rate it accepts silently is not necessarily a rate it
# delivers: at 1 Mbaud this adapter produced two bytes in four seconds.
set -eu
elf=$1
port=${TEENSY_BRIDGE_PORT:-/dev/cu.usbserial-A600eEGJ}
baud=${TEENSY_BRIDGE_BAUD:-1000000}
log=${TEENSY_BRIDGE_LOG:-/tmp/tb.log}

pkill -f "defmt-print -e $elf" 2>/dev/null || true
pkill -f "funcube_bridge_reader" 2>/dev/null || true
sleep 0.5

nohup python3 -u -c "
# funcube_bridge_reader
import sys, serial
s = serial.Serial('$port', $baud, timeout=0.2)
out = sys.stdout.buffer
while True:
    data = s.read(4096)
    if data:
        out.write(data)
        out.flush()
" 2>/dev/null | defmt-print -e "$elf" >"$log" 2>&1 &

echo "logging $port at $baud to $log"
