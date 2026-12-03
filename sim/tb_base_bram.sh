#!/bin/sh
# Bounded regression for the C64 BRAM base-RAM path.
set -e
cd "$(dirname "$0")/.."
mkdir -p sim/vvp

iverilog -g2012 -o sim/vvp/tb_base_bram.vvp \
    rtl/psram_sdram.sv template/sys/psram/psram.sv template/sys/psram/psram_cal3.sv template/sys/psram/psram_dps.sv \
    template/sys/psram/sim/aps6404l_model.sv sim/tb_base_bram.sv

vvp sim/vvp/tb_base_bram.vvp
