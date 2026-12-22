#!/bin/sh
# examples/jtag_probe（veryl build の SV）を、TCK 1 回遅れの GW_JTAG のモデルでシミュレーションする。
# 期待: 読むと下位 16 ビットが a55a、bit 63 付きの書き込みで 2 番目の 16 ビットが 0015、LED が 101010、印なしの書き込みは無視
set -e
here=$(cd "$(dirname "$0")" && pwd); root=$here/../..
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
(cd "$root/lib/gowin" && veryl build >/dev/null 2>&1) && (cd "$root/examples/jtag_probe" && veryl build >/dev/null 2>&1)
"$OSS/bin/yosys" -q -p "read_verilog $here/gw_jtag_bb.v; read_verilog -sv $root/examples/jtag_probe/build/sv/top.sv $root/lib/gowin/build/sv/jtag_dr.sv $root/lib/gowin/build/sv/gw_jtag.sv; hierarchy -top jtag_probe_Top; proc; flatten; opt_clean; write_verilog -noattr $T/gold.v" 2>/dev/null
iverilog -g2012 -o "$T/sim" "$here/jtag_probe_tb.v" "$T/gold.v"
vvp -n "$T/sim" | grep -v finish
