#!/usr/bin/env python3
# scripts/gw5at60b_hclk.py [--ide <Gowin IDE の IDE ディレクトリ>] [--out <出力.json>]
# GW5AT-60B の HCLK と CLKDIV の補助データ（crates/gowin-chipdb/data/gw5at60b_hclk.json）を作る。Apicula の DB には
# この石の HCLK と CLKDIV がないので、DB にない部分（hclk_pips・ノード・CLKDIV・io2hclk）だけを出し、読み込みのときに足す。
#
# - HCLK のブロックの PIP は、ベンダーの GW5AT-60B.fse の wire 表 48 から。並びは GW5A-25A の HCLK の表とほぼ同じ
#   （60B は 188〜193 の線が加わる）なので、線の名前は Apicula の 25A の名前（wirenames.hclknames_5a25a）を HCLK の番号で
#   読み替える。HCLK の間の橋（線の番号 194 以上）は使わない
# - 表にない部分は、ベンダーのツールに簡単な設計（IDES4 と CLKDIV、OSER・IDES の 4/8/10）を通し、ビットストリームの差分で
#   測った: どの IO がどの HCLK を使うか、GCLK のピンから HCLK への経路、CLKDIV の端子、ヒューズのない PIP
# - fse の読み方は Apicula の fse_parser.read_fse と同じ（表の種類と行の幅は apycula.fse_formats から）。IDE 1.9.11 の
#   60B の fse を読めるように 2 点を変えた: longfuse の行の幅が 14 語のものがある、終わりの印がない
import argparse, collections, json, os, re
from apycula import chipdb, wirenames as wn, fse_parser
from apycula.fse_formats import TABLE_KINDS

DEV = 'GW5AT-60B'
ap = argparse.ArgumentParser()
ap.add_argument('--ide', default=os.environ.get('GOWIN_IDE'), help='Gowin IDE の IDE ディレクトリ（既定は GOWIN_IDE）')
ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'crates', 'gowin-chipdb', 'data', 'gw5at60b_hclk.json'))
args = ap.parse_args()
if not args.ide:
    raise SystemExit('--ide か GOWIN_IDE で Gowin IDE の IDE ディレクトリを指定する')


def read_int(f, w):
    return int.from_bytes(f.read(w), 'little', signed=True)


def read_table(f, n, w, size=2):
    return [[read_int(f, size) for _ in range(w)] for _ in range(n)]


def read_one(f, device):
    t = {'height': read_int(f, 4), 'width': read_int(f, 4)}
    tables = read_int(f, 4)
    fuse_row, wire_row, t43 = fse_parser.device_format(device)
    widths = dict(fse_parser.ROW_WIDTHS, fuse=fuse_row, wire=wire_row)
    for i in range(tables):
        typ, n = read_int(f, 4), read_int(f, 4)
        kind = t43 if typ == 0x43 else TABLE_KINDS.get(typ)
        if kind is None:
            raise SystemExit(f'fse の表の種類が分からない: {typ:#x}（位置 {f.tell():#x}）')
        if kind == 'grid':
            tab = read_table(f, n, read_int(f, 4), 4)
        elif kind == 'longfuse':
            # 行の幅は 17 語と 14 語のものがある。後ろの並び（次の表の種類か、次のタイルの種類）が合うほうを選ぶ
            pos = f.tell()
            for w in (widths[kind], 14):
                f.seek(pos + n * w * 2)
                nxt = read_int(f, 4)
                if (nxt in TABLE_KINDS or nxt == 0x43) if i < tables - 1 else (0 <= nxt < 4096 or nxt == 0x9a1d85):
                    break
            f.seek(pos)
            tab = read_table(f, n, w)
        else:
            tab = read_table(f, n, widths[kind])
        t.setdefault(kind, {})[typ] = tab
    return t


def read_fse(path, device):
    with open(path, 'rb') as f:
        read_int(f, 4)
        read_int(f, 4)
        res = {'header': read_one(f, device)}
        while True:
            ttyp = read_int(f, 4)
            if ttyp in (0x9a1d85, -1, 0):
                break
            res[ttyp] = read_one(f, device)
    return res


fse = read_fse(os.path.join(args.ide, 'share', 'device', DEV, f'{DEV}.fse'), DEV)
db = chipdb.load_chipdb(os.path.join(os.path.dirname(chipdb.__file__), f'{DEV}.msgpack.xz'))
out_path = args.out
ROWS, COLS = db.rows, db.cols

# HCLK の番号 → 辺、表 48 のあるブロックのタイル、HCLK からグローバルクロックへのゲートのタイル
HCLKS = {
    0: {'side': 'T',  'loc': (0, 109),  'gate': (0, 91)},
    1: {'side': 'B0', 'loc': (73, 36),  'gate': (73, 46)},
    2: {'side': 'L',  'loc': (46, 0),   'gate': (46, 10)},
    3: {'side': 'R',  'loc': (37, 146), 'gate': (29, 146)},
    4: {'side': 'B1', 'loc': (73, 109), 'gate': (73, 101)},
}
# 表 48 の線の番号はこれより小さい（60B は 25A の 0〜186 に 188〜193 が加わる）。これ以上は HCLK の間の橋（未対応）
NWIRES = 194


def hclk_of_io(r, c):
    """IO ロジックのあるタイル → HCLK の番号（ベンダーで、辺ごとに IO に IDES4 を置いて確かめた）"""
    if r == 0:
        return 0
    if r == ROWS - 1:
        return 1 if c < 73 else 4
    if c == 0:
        return 2
    if c == COLS - 1:
        return 3
    return None


def wname(i, h):
    """表 48 の線の番号 i → HCLK h の線の名前（25A の HCLK 0 の名前の、HCLK の番号の桁を h にする）"""
    if i == 0:
        return 'VSS'
    if i == 1:
        return 'VCC'
    if i >= 187:
        return f'HCLK{h}_X{i}'
    n = wn.hclknames_5a25a[i]
    if n.startswith('HCLK_UNK'):
        return f'HCLK{h}_UNK{i}'
    m = re.fullmatch(r'(.*\D)0(\d)', n)
    if not m or i in (86, 87):
        # CLKDIV2_I11・CLKDIV2_I32 は HCLK の番号の桁を持たない名前
        return f'HCLK{h}_W{i}'
    return f'{m.group(1)}{h}{m.group(2)}'


def fuses(ttyp, fz):
    # ヒューズの番号 → タイル内の (行, 列)（Apicula の fse_parser.fuse_lookup と同じ。GW5A 系は 200 で割る）
    return sorted(divmod(fse['header']['fuse'][1][f][ttyp], 200) for f in fz if f >= 0)


hclk_pips = collections.defaultdict(dict)   # (r, c) → dest → src → [fuses]
nodes = collections.defaultdict(set)         # ノード名 → {(r, c, wire)}


def pip(h, rc, src, dst, fz=()):
    hclk_pips[rc].setdefault(dst, {})[src] = [list(x) for x in fz]
    for w in (src, dst):
        if w not in ('VSS', 'VCC'):
            nodes[f'HCLK{h}_{w}'].add((rc[0], rc[1], w))


grid = fse['header']['grid'][61]
for h, d in HCLKS.items():
    r, c = d['loc']
    t = grid[r][c]
    for s, dd, *fz in fse[t]['wire'][48]:
        if s >= NWIRES or dd >= NWIRES:
            continue
        # HCLK_GCLK → EPSILON（偶数）は使わない。ベンダーは GCLK のピンから HCLK_GCLK → X(188+j) → EPSILON(2j) を通す
        # （ピンごとに測った）。表にはあるが、使うとベンダーと違うビットになる。奇数の EPSILON へは使う（ベンダーは
        # CLKDIV2 などで HCLK_GCLK → EPSILON(奇数) → GAMMA の線に入る）
        if s in range(123, 131) and dd in range(131, 139) and (dd - 131) % 2 == 0:
            continue
        pip(h, (r, c), wname(s, h), wname(dd, h), fuses(t, fz))
    # 表にない、ヒューズのない PIP（Apicula の gw5_make_hclk_pips の既定の PIP と同じ）
    for j in range(4):
        pip(h, (r, c), f'HCLK_MUX_ALPHA{h}{j}', f'HCLK{h}{j}')
        for b in 'AB':
            pip(h, (r, c), f'HCLK_BUF_{b}I{h}{j}', f'HCLK_BUF_{b}O{h}{j}')
    for j in range(4):
        pip(h, (r, c), f'HCLK_MUX_EPSILON{h}{2 * j}', f'HCLK_BUF_AI{h}{j}')
    # HCLK → グローバルクロックのゲート（CLKDIV の出力 104〜107 と、ハブ・GAMMA の 25・27・28・29）
    gr, gc = d['gate']
    t = grid[gr][gc]
    for s, dd, *fz in fse[t]['wire'][48]:
        if s >= NWIRES or dd < NWIRES or dd >= 1000:
            continue
        src = wname(s, h)
        dst = wn.clknames_60b[dd]
        hclk_pips[(gr, gc)].setdefault(dst, {})[src] = [list(x) for x in fuses(t, fz)]
        nodes[f'HCLK{h}_{src}'].add((gr, gc, src))
        nodes[dst].add((gr, gc, dst))
    # ロジックから HCLK へ（L2HCLK{h}0〜3）: HCLK のブロックのタイルの CLK0・CLK1・CLK2・LSR2 と同じノード（25A と同じ形。
    # ベンダーで、ロジックの FF の出力を辺ごとに 4 つの OSER4 の FCLK に入れて測った。CLK は GB から、LSR2 は X07 から入る）
    for j, w in enumerate(['CLK0', 'CLK1', 'CLK2', 'LSR2']):
        nodes[f'HCLK{h}_L2HCLK{h}{j}'].add((r, c, w))

# グローバルクロックのゲートの線を、それを源とするクロックの PIP のあるタイルにつなぐ
gate_wires = {n for n in nodes if not n.startswith('HCLK')}
for r in range(ROWS):
    for c in range(COLS):
        for dst, srcs in db.tiles[db.grid[r][c]].clock_pips.items():
            for s in srcs:
                if s in gate_wires:
                    nodes[s].add((r, c, s))

# IO ロジック: FCLK は HCLK の 4 本のどれかから（Apicula と同じく、ヒューズのない PIP HCLK{h}{j} → FCLKA/B を作る）
io2hclk = {}
for r in range(ROWS):
    for c in range(COLS):
        # 左下の角（IOB1A・IOB1B のタイル）は Apicula に IO ロジックの BEL がないが、ヒューズの表はある（本ツールが BEL を足す。
        # ベンダーで DDR3 の DQ の形を置いて確かめた）。ほかの角（右上は JTAG のピン）は確かめていないので入れない
        t = db.grid[r][c]
        if not any(b.startswith('IOLOGIC') for b in db.tiles[t].bels) and (r, c) != (ROWS - 1, 0):
            continue
        h = hclk_of_io(r, c)
        if h is None:
            continue
        io2hclk[(r, c)] = h
        for ab in 'AB':
            for j in range(4):
                pip(h, (r, c), f'HCLK{h}{j}', f'FCLK{ab}')
        # FCLKA/B は IO ロジックの BEL の中の線で、ノードには入れない
        for ab in 'AB':
            nodes[f'HCLK{h}_FCLK{ab}'].discard((r, c, f'FCLK{ab}'))

# CLKDIV: HCLK のブロックのタイルに 4 個。端子は 25A と同じ（RESETN = C4〜C7、CALIB = B6・B7・C0・C1。HCLK_T の CLKDIV 1 で確かめた）
clkdiv = []
for h, d in HCLKS.items():
    r, c = d['loc']
    for i in range(4):
        pins = {'HCLKIN': f'CLKDIV_I{h}{i}', 'RESETN': f'C{i + 4}', 'CALIB': ['B6', 'B7', 'C0', 'C1'][i],
                'CLKOUT': f'CLKDIV_O{h}{i}'}
        pip(h, (r, c), f'HCLK_MUX_ALPHA{h}{i}', f'CLKDIV_I{h}{i}')
        nodes[f'HCLK{h}_CLKDIV_O{h}{i}'].add((r, c, f'CLKDIV_O{h}{i}'))
        clkdiv.append({'row': r, 'col': c, 'hclk': h, 'idx': i, 'pins': pins})

# CLKDIV2: HCLK の線ごとに 1 個（Apicula の GW5A-25A と同じ形）。入力は線 i の HCLK_BUF_BO、出力 CLKDIV2_O から
# HCLK_MUX_ALPHA i へはヒューズのない PIP（BUF_BO → ALPHA などの迂回のヒューズを立てないと、線は CLKDIV2 を通る）、
# CLKDIV_I i へは表 48 の PIP。CLKDIV2 自身の設定のヒューズはない。RESETN は B2〜B5
# （ベンダーで、辺ごとに GCLK のピン → CLKDIV2 → OSER4 の FCLK と CLKDIV、1 つの辺に CLKDIV2 4 個で測った）
clkdiv2 = []
for h, d in HCLKS.items():
    r, c = d['loc']
    for i in range(4):
        pins = {'HCLKIN': f'HCLK_BUF_BO{h}{i}', 'RESETN': f'B{i + 2}', 'CLKOUT': f'CLKDIV2_O{h}{i}'}
        pip(h, (r, c), f'CLKDIV2_O{h}{i}', f'HCLK_MUX_ALPHA{h}{i}')
        clkdiv2.append({'row': r, 'col': c, 'hclk': h, 'idx': i, 'pins': pins})

# GCLK のピン → HCLK（ベンダーで、ピンごとにクロックにして同じ辺の IDES4 と CLKDIV を置いて測った）。
# 2 本ずつが HCLK の線 j を分け合う。片方（via なし）はヒューズなしで X(188+j) に入り、もう片方は HCLK_GCLK{via} から
# X(188+j) への PIP（表 48 にある）を通る。X(188+j) は EPSILON(2j) にヒューズなしでつながる（BUF_AI{j} → BUF_AO{j} → ALPHA{j}）
PINS = [
    # ピン, IO, HCLK, j, via
    ('D17', 'IOT106A', 0, 1, None), ('E19', 'IOT120A', 0, 1, 3), ('B17', 'IOT104A', 0, 3, None), ('C18', 'IOT115A', 0, 3, 7),
    ('T5', 'IOB40A', 1, 0, None), ('Y4', 'IOB31A', 1, 0, 1), ('R4', 'IOB38A', 1, 2, None), ('V4', 'IOB33A', 1, 2, 5),
    ('L3', 'IOL50A', 2, 0, None), ('H4', 'IOL45A', 2, 0, 1), ('K4', 'IOL48A', 2, 2, None), ('H3', 'IOL43A', 2, 2, 5),
    ('L19', 'IOR61A', 3, 1, None), ('K18', 'IOR57A', 3, 1, 3), ('J20', 'IOR54A', 3, 3, None), ('J19', 'IOR41A', 3, 3, 7),
    ('U20', 'IOB95A', 4, 0, None), ('Y18', 'IOB87A', 4, 0, 1), ('W19', 'IOB93A', 4, 2, None), ('V18', 'IOB81A', 4, 2, 5),
]


def io_loc(io):
    m = re.fullmatch(r'IO([TBLR])(\d+)[AB]', io)
    side, n = m.group(1), int(m.group(2)) - 1
    return {'T': (0, n), 'B': (ROWS - 1, n), 'L': (n, 0), 'R': (n, COLS - 1)}[side]


pinout = db.pinout[DEV]['PBGA484A']
for pin, io, h, j, via in PINS:
    assert pinout[pin][0] == io, (pin, pinout[pin])
    pr, pc = io_loc(io)
    assert db.tiles[db.grid[pr][pc]].bels['IOBA'].portmap['O'] == 'F5'
    hr, hc = HCLKS[h]['loc']
    x = wname(188 + j, h)
    pip(h, (hr, hc), x, f'HCLK_MUX_EPSILON{h}{2 * j}')
    w = x if via is None else wname(123 + via, h)
    nodes[f'HCLK{h}_{w}'].add((pr, pc, 'F5'))

# HCLK の間の橋（ベンダーで、GCLK のピン 10 本 × ほかの辺の IO の 40 通りを測った）。一方向の鎖が 2 つある:
#   A: HCLK 0 → 3 → 4 → 1 → 2。TO_IHCLK{h}0 → 次の FROM_IHCLK1、TO_IHCLK{h}2 → 次の FROM_IHCLK3
#   B: HCLK 2 → 1 → 4 → 3 → 0。TO_IHCLK{h}1 → 次の FROM_IHCLK0、TO_IHCLK{h}3 → 次の FROM_IHCLK2
# 送る側の HCLK のブロックのタイルには、鎖ごとに 1 つのヒューズ（shortval 50 の 77・78 が A、79・80 が B）が要る。
# 鎖の端から先（A の 2 → 0、B の 0 → 2）は測れなかったので作らない。
# ヒューズのない PIP（25A と同じ）: GCLK_MUX{[0,2,1,3][j]} → TO_IHCLK j、FROM_IHCLK j → DELTA j（j = 1・3。0・2 は表にある）、
# GAMMA j → BUF_BI j（j = 1・3）
CHAINS = [([0, 3, 4, 1, 2], {0: 1, 2: 3}, 2469), ([2, 1, 4, 3, 0], {1: 0, 3: 2}, 2384)]
for h, d in HCLKS.items():
    r, c = d['loc']
    t = grid[r][c]
    for j in (1, 3):
        pip(h, (r, c), f'HCLK_FROM_IHCLK{h}{j}', f'HCLK_MUX_DELTA{h}{j}')
        pip(h, (r, c), f'HCLK_MUX_GAMMA{h}{j}', f'HCLK_BUF_BI{h}{j}')
    for j in range(4):
        en = next(fuses(t, [f]) for _, links, f in CHAINS if j in links)
        dst = f'HCLK_TO_IHCLK{h}{j}'
        pip(h, (r, c), f'HCLK_GCLK_MUX{h}{[0, 2, 1, 3][j]}', dst)
        for src, fz in hclk_pips[(r, c)][dst].items():
            hclk_pips[(r, c)][dst][src] = sorted({tuple(x) for x in fz} | set(en))
            hclk_pips[(r, c)][dst][src] = [list(x) for x in hclk_pips[(r, c)][dst][src]]
for order, links, _ in CHAINS:
    for a, b in zip(order, order[1:]):
        for j, k in links.items():
            nodes[f'HCLK{a}_HCLK_TO_IHCLK{a}{j}'] |= nodes.pop(f'HCLK{b}_HCLK_FROM_IHCLK{b}{k}')

nodes = {k: sorted(v) for k, v in nodes.items() if len(v) > 1 or k.startswith('HCLK')}
out = {
    'hclk_pips': [[r, c, {d: s for d, s in m.items()}] for (r, c), m in sorted(hclk_pips.items())],
    'nodes': {k: [list(w) for w in v] for k, v in sorted(nodes.items()) if v},
    'clkdiv': clkdiv,
    'clkdiv2': clkdiv2,
    'io2hclk': [[r, c, h] for (r, c), h in sorted(io2hclk.items())],
}
json.dump(out, open(out_path, 'w'), separators=(',', ':'))
print('hclk_pips のタイル', len(out['hclk_pips']), 'PIP', sum(sum(len(s) for s in m.values()) for _, _, m in out['hclk_pips']),
      'ノード', len(out['nodes']), 'CLKDIV', len(clkdiv), 'IO', len(io2hclk))
