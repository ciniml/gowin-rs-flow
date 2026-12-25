#!/usr/bin/env python3
# scripts/nodes60.py > nodes.txt: nextpnr の create_nodes_with_empty_area と同じ手順で GW5AT-60B のノード（タイルをまたぐもの）を書く
# 1 行 1 ノード: "x y wire x y wire ..."。crates/gowin-chipdb/tests/load.rs の gw5at60_nodes が GOWIN_NODES60 から読んで比べる。
# 出元のタイルにワイヤがあるか（tt.has_wire）は PIP の表と BEL のピンで見る
import sys, warnings, itertools
warnings.filterwarnings('ignore')
import os
from apycula import chipdb
db = chipdb.load_chipdb(os.path.join(os.path.dirname(chipdb.__file__), 'GW5AT-60B.msgpack.xz'))
X, Y = db.cols, db.rows
ex, ey = db.empty_cell_col, db.empty_cell_row
wires = {}
def has(x, y, w):
    t = db.grid[y][x]
    if t not in wires:
        td = db[y, x]; s = set()
        for tab in (td.pips, td.clock_pips):
            for d, m in tab.items():
                s.add(d); s.update(m.keys())
        for b in td.bels.values():
            for v in b.portmap.values():
                if isinstance(v, (list, tuple)): s.update(x for x in v if isinstance(x, str))
                else: s.add(v)
        wires[t] = s
    return w in wires[t]
def uN(sy, dx, dy, w):
    d = 'N'; n = w[1:]
    if dy < 0: dy = -dy - 1; d = 'S'
    elif dx < ex and dy < ey: dy = 2 * ey - dy - 1; d = 'S'
    elif dx > ex and sy > ey and dy <= ey: dy -= 1
    return (dx, dy, d + n)
def uS(sy, dx, dy, w):
    d = 'S'; n = w[1:]
    if dy > Y - 1: dy = 2 * Y - dy - 1; d = 'N'
    elif dx == ex and dy >= ey: dy = 2 * ey - dy - 1; d = 'N'
    elif dx > ex and sy < ey and dy >= ey: dy += 1
    return (dx, dy, d + n)
def uW(sx, dx, dy, w):
    d = 'W'; n = w[1:]
    if dx < 0: dx = -dx - 1; d = 'E'
    elif dx < ex and dy < ey: dx = 2 * ex - dx - 1; d = 'E'
    elif dx <= ex and sx > ex and dy > ey: dx -= 1
    return (dx, dy, d + n)
def uE(sx, dx, dy, w):
    d = 'E'; n = w[1:]
    if dx > X - 1: dx = 2 * X - dx - 1; d = 'W'
    elif dx >= ex and dy == ey: dx = 2 * ex - dx - 1; d = 'W'
    elif dx >= ex and sx < ex and dy > ey: dx += 1
    return (dx, dy, d + n)
nodes = []
for x, y in itertools.product(range(X), range(Y)):
    if y == ey and x > ex: continue
    for i in [1, 2]:
        if not has(x, y, f'SN{i}0'): continue
        nodes.append([(x, y, f'SN{i}0'), uN(y, x, y - 1, f'N1{i}1'), uS(y, x, y + 1, f'S1{i}1')])
        if not has(x, y, f'EW{i}0'): continue
        nodes.append([(x, y, f'EW{i}0'), uW(x, x - 1, y, f'W1{i}1'), uE(x, x + 1, y, f'E1{i}1')])
    for d, f, sel in (('N', uN, y), ('S', uS, y), ('W', uW, x), ('E', uE, x)):
        o = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}[d]
        def hop(k, w): return f(sel, x + o[0] * k, y + o[1] * k, w)
        for i in [0, 3]:
            if has(x, y, f'{d}1{i}0'): nodes.append([(x, y, f'{d}1{i}0'), hop(1, f'{d}1{i}1')])
        for i in range(8):
            if has(x, y, f'{d}2{i}0'): nodes.append([(x, y, f'{d}2{i}0'), hop(1, f'{d}2{i}1'), hop(2, f'{d}2{i}2')])
        for i in range(4):
            if has(x, y, f'{d}8{i}0'): nodes.append([(x, y, f'{d}8{i}0'), hop(4, f'{d}8{i}4'), hop(8, f'{d}8{i}8')])
for n in nodes:
    print(' '.join(f'{a} {b} {c}' for a, b, c in n))
