#!/usr/bin/env python3
"""uart_read.py で読んだ dump_top.v の出力を解析する: 番地・バイトごとに F・G・H のどれが入ったかを期待と比べる。 ana.py ファイル"""
import sys, collections
lines = open(sys.argv[1]).read().splitlines()
rows = {}
for l in lines:
    t = l.split()
    if len(t) == 6 and len(t[0]) == 3:
        try: rows.setdefault(int(t[0], 16), [int(x, 16) for x in t[1:]])
        except ValueError: pass
print('番地数', len(rows))
rep = lambda p: p * 0x55
def word(p, a): return ((p << 14) | ((a >> 3) & 63) << 8) | ((a & 255) ^ rep(p))
def src(byte, lane, A):
    for p, n in ((1, 'F'), (2, 'G'), (3, 'H')):
        w = word(p, A)
        if (w >> (8 * lane)) & 255 == byte: return n
    # 他の番地
    for d in range(-4, 5):
        for p, n in ((1, 'F'), (2, 'G'), (3, 'H')):
            w = word(p, (A + d) % 512)
            if (w >> (8 * lane)) & 255 == byte: return f'{n}{d:+d}'
    return '?'
def be(mem, ph, a):
    if mem in (0, 2, 4): m = a & 3
    elif mem == 1: m = 1
    else: m = (a >> 4) & 3
    return m if ph == 1 else (~m) & 3
for mem in range(5):
    cnt = collections.Counter(); bad = 0; ex = []
    for a in sorted(rows):
        m1 = be(mem, 1, a)
        exp = ['G' if m1 >> l & 1 else 'H' for l in (0, 1)]
        got = [src((rows[a][mem] >> (8 * l)) & 255, l, a) for l in (0, 1)]
        key = (m1, tuple(exp), tuple(got))
        cnt[key] += 1
    print(f'== u{mem}')
    for (m1, e, g), n in sorted(cnt.items()):
        print(f'  相1の BE={m1:02b}  期待(下,上)={e}  実際={g}  {n} 番地', '' if list(e) == list(g) else '  ← 違う')
print('--- 違う番地（u1・u3）')
for mem in (1, 3):
    for a in sorted(rows):
        m1 = be(mem, 1, a)
        exp = ['G' if m1 >> l & 1 else 'H' for l in (0, 1)]
        got = [src((rows[a][mem] >> (8 * l)) & 255, l, a) for l in (0, 1)]
        if exp != got: print(f'u{mem} 番地 {a:3d} (a%16={a%16:2d}) BE1={m1:02b} 期待={exp} 実際={got} 値={rows[a][mem]:04x}')
