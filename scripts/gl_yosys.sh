#!/usr/bin/env bash
# Quick pre-hardening gate-level check (Lab 4 evidence):
# synthesize with Yosys to GF180 cells and run the full cocotb regression on
# the mapped netlist using the GF180 functional cell models.
# The official post-layout GL test is run by the GitHub "gds" workflow.
#
# usage: scripts/gl_yosys.sh <merged_tt_liberty.lib> <gf180mcu_fd_sc_mcu7t5v0 repo checkout>
set -euo pipefail
LIB=$1; SC=$2
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT=$ROOT/build/gl_yosys; mkdir -p "$OUT"
yosys -q -l "$OUT/synth.log" -p "
read_verilog -sv $ROOT/src/project.v $ROOT/src/bfp_dot_core.v $ROOT/src/int8_dot_core.v $ROOT/src/fp8_dot_core.v
synth -top tt_um_lameyaaldhaheri_bfp -flatten
dfflibmap -liberty $LIB
abc -liberty $LIB
opt_clean
hilomap -singleton -hicell gf180mcu_fd_sc_mcu7t5v0__tieh Z -locell gf180mcu_fd_sc_mcu7t5v0__tiel ZN
splitnets; opt_clean
stat -liberty $LIB
write_verilog -noattr -noexpr $OUT/gate_level_netlist.v"
: > "$OUT/cells.v"
for c in $(grep -oE "gf180mcu_fd_sc_mcu7t5v0__[a-z0-9_]+" "$OUT/gate_level_netlist.v" | sort -u); do
  b=${c#gf180mcu_fd_sc_mcu7t5v0__}; cat "$SC/cells/${b%_*}/$c.functional.v" >> "$OUT/cells.v"
done
# functional models reference a legacy UDP name
sed -i 's/UDP_GF018hv5v_mcu_sc7_TT_1P8V_25C_verilog_nonpg_MGM_N_IQ_FF_UDP/gf180mcu_fd_sc_mcu7t5v0__udp_n_iq_ff/g' "$OUT/cells.v"
cat "$SC"/models/*/*.v > "$OUT/udp.v"
cd "$ROOT/test"
make -B SIM_BUILD=sim_build/gl_yosys \
  VERILOG_SOURCES="$OUT/udp.v $OUT/cells.v $OUT/gate_level_netlist.v $ROOT/test/tb.v"
