#!/bin/sh
# Bounded no-stall regression for the C64 Ch96 PSRAM/BRAM bridge (iverilog -g2012).
# Proves the core phase machine and enablePixel pulses keep running while a
# forced non-base PSRAM read is posted, and that BRAM/prefetch reads land at
# the fixed CPUC sample phase.

set -e
cd "$(dirname "$0")/.."
mkdir -p sim/vvp

iverilog -g2012 -o sim/vvp/tb_no_stall.vvp \
    rtl/psram_sdram.sv rtl/psram.sv rtl/psram_cal3.sv rtl/psram_dps.sv \
    sim/aps6404l_model.sv sim/tb_no_stall.sv

vvp sim/vvp/tb_no_stall.vvp
