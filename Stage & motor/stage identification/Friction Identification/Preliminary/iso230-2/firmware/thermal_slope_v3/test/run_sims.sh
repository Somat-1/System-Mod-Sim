#!/bin/bash
# Build the host simulation and check every scenario: bash run_sims.sh OUTDIR
cd "$(dirname "$0")"; O=${1:?output dir}; clang++ -std=c++17 -O2 -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -I stubs sim.cpp -o "$O/sim" || exit 1
t() { "$O/sim" $1 > "$O/sim_$1.log"; printf '%-11s ' $1; sed '/^# FLASH_LOG,file=/q' "$O/sim_$1.log" > "$O/usb_$1.log"; grep "^SIM" "$O/sim_$1.log" >> "$O/usb_$1.log"
  python3 check_sim.py "$O/usb_$1.log" --expect $2 ${3:+--blocknow $3} | tail -1; grep -hE "^(FLASHCHECK|DUMPCHECK)" "$O/sim_$1.log" | tr '\n' ' '; echo; }
t nominal end; t armed end; t flash_fail end; t abort_w abort; t blocknow end 3; t abort_h abort; t reset_h fault:driver_reset; t switch fault:end_switch; t ot fault:ot; t glitch end
