#!/usr/bin/env bash
# Icarus Verilog simulation of the lower board FPGA datapath + I2C slave.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
iverilog -g2012 -Wall -Wno-timescale -o build/tb_lower_top \
    tb_lower_top.v \
    ../rtl/lower_top.v ../rtl/ltc2324_if.v ../rtl/sample_proc.v \
    ../rtl/sync_fifo.v ../rtl/i2c_slave_regs.v
vvp -n build/tb_lower_top | tee build/sim.log
grep -q "TB PASS" build/sim.log
