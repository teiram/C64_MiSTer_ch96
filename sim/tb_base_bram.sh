#!/bin/sh
# Bounded regression for the C64 BRAM base-RAM path.
set -e
cd "$(dirname "$0")/.."
mkdir -p sim/vvp

iverilog -g2012 -o sim/vvp/tb_base_bram.vvp \
    rtl/psram_sdram.sv rtl/psram.sv rtl/psram_cal3.sv rtl/psram_dps.sv \
    sim/aps6404l_model.sv sim/tb_base_bram.sv

vvp sim/vvp/tb_base_bram.vvp
