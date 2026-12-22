#!/usr/bin/env bash
# 配置配線済み JSON から、gowin_pack と veryl-gowin pack の両方でビットストリームを作り、バイト単位で比べる。
#   scripts/cmp_bitgen.sh <pnr.json> [family]
set -euo pipefail
PNR=$(realpath "$1"); FAMILY=${2:-GW1N-9C}
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
B=${VERYL_GOWIN:-$(dirname "$0")/../target/release/veryl-gowin}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
"$OSS/bin/gowin_pack" -d "$FAMILY" -o "$T/ref.fs" "$PNR" 2> >(grep -v -e Warning -e 'warnings.warn' >&2)
"$B" pack -d "$FAMILY" -o "$T/rs.fs" "$PNR"
if cmp -s "$T/ref.fs" "$T/rs.fs"; then
  echo "一致: $PNR"
else
  cmp "$T/ref.fs" "$T/rs.fs" | head -3; exit 1
fi
