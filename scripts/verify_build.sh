#!/bin/bash
# ビルドした設計（<dir>/build/gowin の mapped.json・pnr.json・*.fs）が合成結果と同じ回路かを、並列に調べる。
#   scripts/verify_build.sh [-j 並列数] <設計のディレクトリ...>
# - check-route:     配線が DB の PIP でつながっているか（クロックも）
# - check_pack.py:   合成結果と配置配線後のネットリストが同じか（パッキング、LUT のピンの入れ替え）
# - equiv_unpack.py: ビットストリームを読み戻したものがネットリストと等価か
# デバイスは CST か Veryl.toml の GW2A で見分ける。1 つでも通らなければ終了コード 1。
cd "$(dirname "$0")/.." || exit 1
J=6; [ "$1" = -j ] && { J=$2; shift 2; }
one() {
  d=${1%/}; b=$d/build/gowin; n=$(basename "$d"); fs=$(ls -t "$b"/*.fs 2>/dev/null | head -1)
  [ -n "$fs" ] || { echo "$n: ビットストリームがない（先に build する）"; return 1; }
  fam=GW1N-9C; grep -rqs "GW2A" "$d"/Veryl.toml "$d"/constraints && fam=GW2A-18C
  rc=0; msg=
  t() { name=$1; shift; if out=$("$@" 2>&1); then msg="$msg  $name 合格"; else rc=1; msg="$msg  $name 不合格（$(echo "$out" | tail -1 | cut -c1-120)）"; fi; }
  t check-route target/release/veryl-gowin check-route -d $fam "$b/pnr.json"
  t check_pack python3 scripts/check_pack.py "$b/mapped.json" "$b/pnr.json"
  t equiv_unpack python3 scripts/equiv_unpack.py "$b/mapped.json" "$b/pnr.json" "$fs" --family $fam
  echo "$n:$msg"; return $rc
}
export -f one
printf '%s\0' "$@" | xargs -0 -P "$J" -I{} bash -c 'one "$1"' _ {} || exit 1
