#!/usr/bin/env bash
# 合成前（gold: veryl-gowin front の JSON）と合成後（gate: veryl-gowin synth の JSON）を、両側の FF の初期値を 0 にして
# 電源投入から N サイクルのあいだ比べる（有界モデル検査）。equiv_synth.sh（equiv_make）は FF を名前で対応づけるので、
# FF を DSP の乗算器の中のレジスタに取り込むと使えない。その代わりに使う（乗算器は SAT で重いので小さな設計向け）。
# DSP の乗算器は scripts/sim/gowin_dsp_sim.v のモデルで展開する（レジスタの初期値も 0）。gold の x は比べない。
#   使い方: scripts/bmc_synth.sh <gold.json> <gate.json> [サイクル数（既定 6）] [トップ]
set -euo pipefail
GOLD=$(realpath "$1"); GATE=$(realpath "$2"); SEQ=${3:-6}; TOP=${4:-Top}
# OSS CAD Suite の場所（OSS_CAD_SUITE、なければ PATH の yosys から）
OSS=${OSS_CAD_SUITE:-$(dirname "$(dirname "$(command -v yosys || echo /nonexistent/bin/yosys)")")}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
DSP=$(realpath "$(dirname "$0")/sim/gowin_dsp_sim.v")
python3 - "$GATE" "$T/gate.json" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
for m in j['modules'].values():
    for c in m.get('cells', {}).values():
        if c['type'] in ('IBUF', 'OBUF'):
            c['type'] = '$_BUF_'
            c['connections'] = {'A': c['connections']['I'], 'Y': c['connections']['O']}
            c['port_directions'] = {'A': 'input', 'Y': 'output'}
json.dump(j, open(sys.argv[2], 'w'))
PY
"$OSS/bin/yosys" -q -l "${GATE%.json}.bmc.log" -p "
  read_json $GOLD; hierarchy -top $TOP; proc; rename $TOP gold; design -stash gold
  read_verilog +/gowin/cells_sim.v; read_verilog -overwrite $DSP
  read_json $T/gate.json; hierarchy -top $TOP; proc; flatten; opt_clean; rename $TOP gate; design -stash gate
  design -copy-from gold -as gold gold; design -copy-from gate -as gate gate
  async2sync
  miter -equiv -flatten -make_assert -ignore_gold_x gold gate miter; hierarchy -top miter
  sat -verify -seq $SEQ -set-init-zero -prove-asserts miter
" && echo "一致（$SEQ サイクル）: $GATE"
