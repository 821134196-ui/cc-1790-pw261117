#!/usr/bin/env bash
# Compile with full warnings and run the self-checking simulation.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p sim
iverilog -g2001 -Wall -o sim/sim.out rtl/side_buffer2.v rtl/seq_pair.v sim/tb_seq_pair.v
vvp sim/sim.out
