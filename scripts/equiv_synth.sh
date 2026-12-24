#!/usr/bin/env bash
# 合成前（gold: veryl-gowin front の JSON）と合成後（gate: veryl-gowin synth の JSON）の等価性を、
# Yosys の Gowin セルのシミュレーションモデル（techlibs/gowin/cells_sim.v）で展開して調べる。
# rPLL・BSRAM（pROM、SDPB など）・IO のシリアライザ（OSER10、IDES10、IDDR など）・CLKDIV は中身を調べず、両側でポートを上位のポートとして切り出す。
# 差動の出力・入力（合成前の ELVDS_OBUF・TLVDS_OBUF・ELVDS_IBUF・TLVDS_IBUF、合成後の DIFF つきの OBUF・IBUF の組）は P 側だけを比べる。
# DSP の乗算器（MULT9X9・MULT18X18 など、GW5A の MULT12X12・MULTALU27X18・MULTADDALU12X12・MULT27X36）は scripts/sim/gowin_dsp_sim.v のモデルで展開する
# （18x18 より広いものは SAT で重いことがある）。
#   使い方: scripts/equiv_synth.sh <gold.json> <gate.json> [トップ]
set -euo pipefail
GOLD=$(realpath "$1"); GATE=$(realpath "$2"); TOP=${3:-Top}
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
DSP=$(realpath "$(dirname "$0")/sim/gowin_dsp_sim.v")
# IBUF/OBUF は Yosys の $_BUF_ にする（OBUF の I が定数だと flatten が止まる）。x を含む netname は除く
python3 - "$GATE" "$T/gate.json" "$T/split.json" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
split = set()
for m in j['modules'].values():
    cells = m.get('cells', {})
    for k, c in list(cells.items()):
        # 差動の出力の N 側（入力なし）は除く。P 側は普通の OBUF として比べる
        if c['type'] == 'OBUF' and 'I' not in c['connections']:
            del cells[k]
            continue
        if c['type'] in ('IBUF', 'OBUF'):
            c['type'] = '$_BUF_'
            c['connections'] = {'A': c['connections']['I'], 'Y': c['connections']['O']}
            c['port_directions'] = {'A': 'input', 'Y': 'output'}
            c['parameters'] = {}
    # x のビットを含む netname（一部のビットが LUT に吸収されたり使われずに消えたりした信号）は、
    # 残ったビットだけを 1 ビットずつの名前（<名前>__b<番号>）にする。合成前の側も同じ名前に分ける（下）。
    # 名前ごと捨てると、残った FF の対応が取れず帰納法で証明できなくなる（hdmi_hw の frame など）
    nn = {}
    for n, v in m.get('netnames', {}).items():
        if 'x' not in v['bits']:
            nn[n] = v
            continue
        split.add(n)
        for i, b in enumerate(v['bits']):
            if b != 'x':
                nn[f'{n}__b{i}'] = {'bits': [b], 'hide_name': 0}
    m['netnames'] = nn
json.dump(j, open(sys.argv[2], 'w'))
json.dump(sorted(split), open(sys.argv[3], 'w'))
PY
# 合成前の差動のバッファ（出力も入力も）は、P 側だけの $_BUF_ にする（合成後と同じ扱い）
python3 - "$GOLD" "$T/gold.json" "$T/split.json" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
split = set(json.load(open(sys.argv[3])))
for m in j['modules'].values():
    nn = {}
    for n, v in m.get('netnames', {}).items():
        if n in split:
            for i, b in enumerate(v['bits']):
                nn[f'{n}__b{i}'] = {'bits': [b], 'hide_name': 0}
        else:
            nn[n] = v
    m['netnames'] = nn
    for c in m.get('cells', {}).values():
        if c['type'] in ('ELVDS_OBUF', 'TLVDS_OBUF', 'ELVDS_IBUF', 'TLVDS_IBUF'):
            c['type'] = '$_BUF_'
            c['connections'] = {'A': c['connections']['I'], 'Y': c['connections']['O']}
            c['port_directions'] = {'A': 'input', 'Y': 'output'}
            c['parameters'] = {}
json.dump(j, open(sys.argv[2], 'w'))
PY
# 種類ごとに番号を付けて切り出す（同じ種類が 2 個以上あると、番号の順が両側で同じとは限らない）
CUT=""
for P in GW_JTAG OSER10 OSER8 OSER4 ODDR IDES10 IDES8 IDES4 IDDR CLKDIV rPLL pROM pROMX9 SP SPX9 SDPB SDPX9B DPB DPX9B; do
  CUT="$CUT rename -hide t:$P; rename -enumerate -pattern ${P}_% t:$P; expose -evert t:$P;"
done
"$OSS/bin/yosys" -q -l "${GATE%.json}.equiv.log" -p "
  read_verilog -lib +/gowin/cells_sim.v; read_verilog -lib +/gowin/cells_xtra_gw1n.v
  read_json $T/gold.json; hierarchy -top $TOP; proc; flatten; $CUT; rename $TOP gold; design -stash gold
  read_verilog +/gowin/cells_sim.v; read_verilog -lib +/gowin/cells_xtra_gw1n.v; read_verilog -overwrite $DSP
  read_json $T/gate.json; hierarchy -top $TOP
  proc; $CUT; flatten; opt_clean; rename $TOP gate; design -stash gate
  design -copy-from gold -as gold gold; design -copy-from gate -as gate gate
  async2sync
  equiv_make gold gate equiv; hierarchy -top equiv
  equiv_simple -seq 5; equiv_induct -seq 5; equiv_status -assert
" && echo "等価: $GATE"
