#!/bin/sh
# Scheduling proof for the mirrored/dedicated-VIC PSRAM option.
# No synthesis files are involved.
set -e
cd "$(dirname "$0")/.."
mkdir -p sim/vvp

iverilog -g2012 -o sim/vvp/tb_vic_mirror.vvp sim/tb_vic_mirror.sv
vvp sim/vvp/tb_vic_mirror.vvp
