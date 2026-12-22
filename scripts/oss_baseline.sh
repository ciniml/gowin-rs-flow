#!/usr/bin/env bash
# 既存の OSS フロー（veryl build の SV → Yosys synth_gowin → nextpnr-himbaechel → gowin_pack）で
# 基準のビットストリームと資源数を作る。
#   使い方: scripts/oss_baseline.sh <Veryl プロジェクトのディレクトリ> [出力ディレクトリ]
set -euo pipefail
PROJ=$(realpath "${1:?Veryl project dir}")
OUT=$(realpath -m "${2:-$PROJ/build/oss}")
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
TOP=${TOP:-Top}
DEVICE=${DEVICE:-GW1NR-LV9QN88PC6/I5}
FAMILY=${FAMILY:-GW1N-9C}
CST=${CST:-$PROJ/constraints/tangnano9k.cst}
SEED=${SEED:-1}
mkdir -p "$OUT"
(cd "$PROJ" && veryl build >/dev/null 2>&1)
PREFIX=$(sed -n 's/^name *= *"\(.*\)"/\1/p' "$PROJ/Veryl.toml" | head -1)
SV=$(find "$PROJ/build/sv" -name '*.sv' | sort)
"$OSS/bin/yosys" -q -l "$OUT/yosys.log" -p "read_verilog -sv $SV; synth_gowin -top ${PREFIX}_${TOP} -json $OUT/synth.json; tee -o $OUT/stat.txt stat"
"$OSS/bin/nextpnr-himbaechel" -q -l "$OUT/nextpnr.log" --seed "$SEED" --json "$OUT/synth.json" --write "$OUT/pnr.json" \
  --device "$DEVICE" --vopt family="$FAMILY" --vopt cst="$CST"
"$OSS/bin/gowin_pack" -d "$FAMILY" -o "$OUT/out.fs" "$OUT/pnr.json"
echo "bitstream: $OUT/out.fs"
grep -E '^\s+[0-9]+ +(LUT|ALU|DFF|IBUF|OBUF|GND|VCC)' "$OUT/stat.txt" || true
grep -E 'Max frequency' "$OUT/nextpnr.log" | tail -2 || true
