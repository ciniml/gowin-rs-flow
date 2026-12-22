#!/bin/sh
# Gowin の公式ツール（教育版）で作る。 ./build.sh dump|check → build_<名前>/impl/pnr/top.fs
# GOWIN_IDE に Gowin EDA の IDE の場所（…/IDE）を与える
set -e
n=${1:?dump か check}
here=$(cd "$(dirname "$0")" && pwd)
ide=${GOWIN_IDE:?GOWIN_IDE に Gowin EDA の IDE の場所を与えてください}
mkdir -p "$here/build_$n"
cd "$here/build_$n"
cat > run.tcl <<TCL
set_device GW1NR-LV9QN88PC6/I5 -name GW1NR-9C
add_file $here/${n}_top.v
add_file $here/${n}_top.cst
set_option -top_module top
set_option -output_base_name top
run all
TCL
QT_QPA_PLATFORM=offscreen "$ide/bin/gw_sh" run.tcl
