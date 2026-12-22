#!/usr/bin/env bash
# veryl-gowin が出した JSON を外部ツールでビットストリームまで通す。
#   scripts/oss_backend.sh front  <front.json>  <outdir> <cst>   # Yosys synth_gowin から（交換点 A）
#   scripts/oss_backend.sh mapped <mapped.json> <outdir> <cst>   # nextpnr から（交換点 B）
# PACKER=rs で、ビットストリーム生成に gowin_pack の代わりに veryl-gowin pack を使う。
set -euo pipefail
MODE=$1; IN=$(realpath "$2"); OUT=$(realpath -m "$3"); CST=$(realpath "$4")
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
TOP=${TOP:-Top}; DEVICE=${DEVICE:-GW1NR-LV9QN88PC6/I5}; FAMILY=${FAMILY:-GW1N-9C}; SEED=${SEED:-1}
mkdir -p "$OUT"
case $MODE in
  front)
    "$OSS/bin/yosys" -q -l "$OUT/yosys.log" -p "read_json $IN; hierarchy -top $TOP; synth_gowin -top $TOP -json $OUT/mapped.json; tee -o $OUT/stat.txt stat"
    MAPPED=$OUT/mapped.json ;;
  mapped) MAPPED=$IN ;;
  *) echo "mode: front | mapped" >&2; exit 2 ;;
esac
"$OSS/bin/nextpnr-himbaechel" -q -l "$OUT/nextpnr.log" --seed "$SEED" --json "$MAPPED" --write "$OUT/pnr.json" \
  --device "$DEVICE" --vopt family="$FAMILY" --vopt cst="$CST"
if [ "${PACKER:-gowin_pack}" = rs ]; then
  "${VERYL_GOWIN:-$(dirname "$0")/../target/release/veryl-gowin}" pack -d "$FAMILY" -o "$OUT/out.fs" "$OUT/pnr.json"
else
  "$OSS/bin/gowin_pack" -d "$FAMILY" -o "$OUT/out.fs" "$OUT/pnr.json"
fi
echo "bitstream: $OUT/out.fs"
[ -f "$OUT/stat.txt" ] && grep -E '^\s+[0-9]+ +(LUT|ALU|DFF|IBUF|OBUF)' "$OUT/stat.txt" || true
grep -E 'Max frequency' "$OUT/nextpnr.log" | tail -1 || true
