#!/bin/sh
# Build and run the C64 PSRAM bridge testbench (iverilog -g2012).
#   ./sim/tb_ram_bridge.sh          # smoke run
#   VCD=1 ./sim/tb_ram_bridge.sh    # + waveform (sim/vcd/tb_psram_sdram.vcd)
#
# Reduced power-up/calibration workloads are set inside the testbench; the
# module defaults used by the synthesis build are untouched.

set -e
cd "$(dirname "$0")/.."
mkdir -p sim/vvp sim/vcd

FLAGS=""
[ -n "$VCD" ] && FLAGS="$FLAGS -DVCD"

iverilog -g2012 $FLAGS -o sim/vvp/tb_psram_sdram.vvp \
    rtl/psram_sdram.sv template/sys/psram/psram.sv template/sys/psram/psram_cal3.sv template/sys/psram/psram_dps.sv \
    template/sys/psram/sim/aps6404l_model.sv sim/tb_psram_sdram.sv

vvp sim/vvp/tb_psram_sdram.vvp
