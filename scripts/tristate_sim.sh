#!/usr/bin/env bash
# 3 ステート（inout・'z を出す出力）の試験。scripts/test_tristate の Veryl を
#   1. フロントエンドの出力（WIR。3 ステートは $tribuf）
#   2. 合成後のネットリスト（IOBUF・TBUF・LUT）
# にして、それぞれ素の Verilog の参照（ref.v）と iverilog で、入力の全 128 通りについて z も含めて比べる。
# Yosys の Gowin のシミュレーション用モデルの IOBUF は O を駆動しない（`assign I = IO;`）ので、直してから使う。
set -euo pipefail
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
B=${VERYL_GOWIN:-$(dirname "$0")/../target/release/veryl-gowin}
D=$(realpath "$(dirname "$0")/test_tristate")
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
(cd "$D" && veryl build >/dev/null 2>&1)
"$B" front --top Top -o "$T/front.json" "$D" >/dev/null 2>&1
"$B" synth --top Top -o "$T/synth.json" "$D" >/dev/null 2>&1
sed 's/^  assign I = IO;$/  assign O = IO;/' "$OSS/share/yosys/gowin/cells_sim.v" > "$T/cells_sim.v"
rc=0
for stage in front synth; do
  "$OSS/bin/yosys" -q -p "read_verilog -lib $T/cells_sim.v; read_json $T/$stage.json; rename Top gold; write_verilog -noattr -selected $T/gold.v"
  "$OSS/bin/iverilog" -o "$T/sim" "$D/tb.v" "$T/gold.v" "$D/ref.v" "$T/cells_sim.v" 2>/dev/null
  r=$("$OSS/bin/vvp" "$T/sim" | tail -1)
  echo "$stage: $r"
  [[ $r == "不一致 0 / 128" ]] || rc=1
done
exit $rc
