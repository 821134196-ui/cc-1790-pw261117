#!/usr/bin/env bash
# Gate-level co-simulation: run the same self-checking TB against the
# synthesized (hierarchical) netlist. White-box buffer probes are compiled out.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p sim/gate
yosys -s sim/synth_gate.ys > sim/gate/synth_gate.log 2>&1
iverilog -g2001 -Wall -DGATE_SIM \
    -o sim/gate/gate.out sim/gate/gate_netlist.v sim/tb_seq_pair.v
vvp sim/gate/gate.out
