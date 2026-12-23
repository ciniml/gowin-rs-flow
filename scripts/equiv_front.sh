#!/usr/bin/env bash
# veryl build の SV（gold）と、veryl-gowin が出した JSON（gate）の等価性を Yosys の equiv_* で調べる。
# 状態（FF）は名前で対応付け、equiv_induct で順序回路として証明する。
# PLL・BSRAM などのプリミティブ（rPLL、pROM、SDPB など）は中身を調べず、両側でポートを上位のポートとして切り出す（入力側は出力ポートになるので接続も比べる）。
#   使い方: scripts/equiv_front.sh <Veryl プロジェクト> <gate.json> [トップ]
set -euo pipefail
PROJ=$(realpath "$1"); GATE=$(realpath "$2"); TOP=${3:-Top}
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
(cd "$PROJ" && veryl build >/dev/null 2>&1)
PREFIX=$(sed -n 's/^name *= *"\(.*\)"/\1/p' "$PROJ/Veryl.toml" | head -1)
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
# gate の netname で x のビットを含むもの（使われずに消えた部分のある変数）は除く。
# gold では同じ名前が別の信号の別名になっていることがあり、x と比べて証明できなくなる
python3 - "$GATE" "$T/gate.json" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
for m in j['modules'].values():
    m['netnames'] = {n: v for n, v in m.get('netnames', {}).items() if 'x' not in v['bits']}
json.dump(j, open(sys.argv[2], 'w'))
PY
# Yosys は `parameter string` を読めないので型を外す
SV=""
# SV のファイルは veryl build のファイルリスト（<名前>.f。依存するライブラリの SV も含む）から取る
i=0
for f in $(grep -v '^\s*$' "$PROJ/$PREFIX.f"); do
  i=$((i+1)); o="$T/${i}_$(basename "$f")"
  sed 's/parameter string /parameter /' "$f" > "$o"; SV="$SV $o"
done
# Yosys の read_verilog が読めない構文（unpacked 配列の localparam、構造体の代入パターン '{…} など）があれば、slang（yosys-slang）で読む
READ_SV="read_verilog -sv $SV"; PLUGIN=""
if grep -qE "localparam[^=]*\[[^]=]*\] *=|'\{" $SV; then
  READ_SV="read_slang $SV"; PLUGIN="-m slang"
fi
# SV の IP（[metadata.gowin] sv_sources）は中身を調べず、プリミティブと同じく切り出す（中身は Yosys が合成する）
IPLIB=""; IPS=""
for f in $(python3 -c "import tomllib,sys; print(' '.join(tomllib.load(open(sys.argv[1],'rb')).get('metadata',{}).get('gowin',{}).get('sv_sources',[])))" "$PROJ/Veryl.toml"); do
  IPLIB="$IPLIB read_verilog -lib -sv $PROJ/$f;"
  IPS="$IPS $(sed -n 's/^[[:space:]]*module[[:space:]]\+\([A-Za-z_][A-Za-z0-9_]*\).*/\1/p' "$PROJ/$f")"
done
# 切り出すセルは両側でインスタンスの名前にそろえる（gold は flatten 後の `u_x.u_prim` から最後の段を除いたもの、
# gate はフロントエンドが付けた `u_x$c<番号>` から `$c<番号>` を除いたもの）。同じ種類のセルが 2 個以上あっても対応が取れる
TYPES="rPLL pROM pROMX9 SP SPX9 SDPB SDPX9B DPB DPX9B $IPS"
CUT=""
for P in $TYPES; do
  CUT="$CUT expose -evert t:$P;"
done
"$OSS/bin/yosys" $PLUGIN -q -l "${GATE%.json}.equiv.log" -p "
  read_verilog -lib +/gowin/cells_sim.v; read_verilog -lib +/gowin/cells_xtra_gw1n.v; $IPLIB
  $READ_SV; hierarchy -top ${PREFIX}_${TOP}; proc; flatten; memory_collect; memory_map; opt_clean; rename ${PREFIX}_${TOP} $TOP
  select $TOP; write_json -selected $T/gold_pre.json
"
python3 - "$T/gold_pre.json" "$T/gate.json" $TYPES <<'PY'
import json, re, sys
types = set(sys.argv[3:])
for path, gold in ((sys.argv[1], True), (sys.argv[2], False)):
    j = json.load(open(path))
    for m in j['modules'].values():
        cells = {}
        for n, c in m.get('cells', {}).items():
            if c['type'] in types:
                n = 'cut_' + (n.rsplit('.', 1)[0] if gold else re.sub(r'\$c\d+$', '', n))
            cells[n] = c
        m['cells'] = cells
    json.dump(j, open(path, 'w'))
PY
"$OSS/bin/yosys" -q -l "${GATE%.json}.equiv.log" -p "
  read_verilog -lib +/gowin/cells_sim.v; read_verilog -lib +/gowin/cells_xtra_gw1n.v; $IPLIB
  read_json $T/gold_pre.json; hierarchy -top $TOP; $CUT; opt_clean; rename $TOP gold; design -stash gold
  read_verilog -lib +/gowin/cells_sim.v; read_verilog -lib +/gowin/cells_xtra_gw1n.v; $IPLIB
  read_json $T/gate.json; hierarchy -top $TOP; proc; memory_collect; memory_map; $CUT; opt_clean; rename $TOP gate; design -stash gate
  design -copy-from gold -as gold gold; design -copy-from gate -as gate gate
  async2sync
  equiv_make gold gate equiv; hierarchy -top equiv
  equiv_simple -seq 5; equiv_induct -seq 5; equiv_status -assert
" && echo "等価: $GATE"
