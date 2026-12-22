#!/usr/bin/env python3
"""2 つのビットストリーム（.fs）のヒューズの差を、タイルごとに出す（Apicula の Python で動かす）。

  fuse_diff.py [-d ファミリ] [--all] [--interior] a.fs b.fs [行,列 ...]

- 既定: 端のタイル（IO・バンク・設定など）の、配線以外のビットだけを比べ、ビットの意味（shortval・longval の表）を添える。
  配線の違う 2 つ（Gowin の公式ツールと本ツール）を比べるとき。
- --all: すべてのタイルの、配線も含むすべてのビットを比べる。同じネットリストを gowin_pack と本ツールで
  ビットストリームにしたものを比べるとき。--interior を付けると、端でないタイルだけを出す。
- 行,列 を並べると、そのタイルだけを比べる（配線以外のビット）。
A は a.fs だけ、B は b.fs だけで立っているビット。

例（OSS CAD Suite の Python）:
  ~/opt/oss-cad-suite-*/py3bin/python3 -I scripts/fuse_diff.py -d GW2A-18C ours.fs impl/pnr/top.fs
"""
import argparse
import os
import warnings

warnings.filterwarnings('ignore')
from apycula import bslib, chipdb as C  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-d', '--family', default='GW1N-9C')
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--interior', action='store_true')
    ap.add_argument('a')
    ap.add_argument('b')
    ap.add_argument('tiles', nargs='*')
    o = ap.parse_args()
    db = C.load_chipdb(os.path.join(os.path.dirname(C.__file__), o.family + '.msgpack.xz'))
    rows, cols = len(db.grid), len(db.grid[0])

    def tiles(fs):
        return C.tile_bitmap(db, bslib.read_bitstream(fs)[0])

    A, B = tiles(o.a), tiles(o.b)

    def bm(T, k, like):
        # 全部 0 のタイルは tile_bitmap に入らない
        return T.get(k) or [[0] * len(like[0]) for _ in like]

    def tile(k):
        return db.tiles[db.grid[k[0]][k[1]]]

    def routing_bits(k):
        t = tile(k)
        s = set()
        for table in (t.pips, getattr(t, 'clock_pips', {}), db.hclk_pips.get(k, {})):
            for srcs in table.values():
                for bits in srcs.values():
                    s |= set(bits)
        return s

    def meaning(k, bit):
        out = []
        for tn in ('shortval', 'longval'):
            for name, ent in getattr(db, tn).get(tile(k).ttyp, {}).items():
                for key, fz in ent.items():
                    if bit in fz or (-bit[0] - 1, bit[1]) in fz:
                        out.append((tn[0], name, key[:2]))
        return out[:3]

    edge = lambda k: not (0 < k[0] < rows - 1 and 0 < k[1] < cols - 1)  # noqa: E731
    keys = sorted(set(A) | set(B))
    if o.tiles:
        keys = [tuple(map(int, x.split(','))) for x in o.tiles]
    elif not o.all:
        keys = [k for k in keys if edge(k)]
    total = 0
    for k in keys:
        a = A.get(k) or B.get(k)
        if a is None:
            continue
        a, b = bm(A, k, a), bm(B, k, a)
        skip = set() if o.all else routing_bits(k)
        diff = [(r, c, 'A' if a[r][c] else 'B') for r in range(len(a)) for c in range(len(a[r]))
                if a[r][c] != b[r][c] and (r, c) not in skip]
        total += len(diff)
        if not diff or (o.interior and edge(k)):
            continue
        if o.all:
            print(k, tile(k).ttyp, diff[:12], '…' if len(diff) > 12 else '')
        else:
            for r, c, w in diff:
                print(k, (r, c), w, meaning(k, (r, c)))
    print(f'差 {total} ビット')


if __name__ == '__main__':
    main()
