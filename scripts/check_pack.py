#!/usr/bin/env python3
"""合成結果（mapped.json）と配置配線後のネットリスト（pnr.json）が同じ回路かを、セルごとに調べる。

  scripts/check_pack.py <mapped.json> <pnr.json> [--top Top]

equiv_unpack.py は BSRAM・SSRAM・DSP・JTAG などがあると pnr.json をビットストリームと比べるので、パッキングと
LUT のピンの入れ替えの誤りは見つけられない。ここでその分を調べる。セルは名前で対応させ、次を比べる。

- LUT: 入力の駆動元の関数として（ピンの入れ替え、定数の入力、配置配線で足した素通しの LUT は許す）
- FF: 種類と、D・CE・クロック・セット／リセットの駆動元
- ALU・MUX2: 種類・モードと、各ピンの駆動元
- IO バッファ: 入力（I・OEN）の駆動元（IO の中に入れた FF は、配置された場所の IO のバッファを駆動するとみなす）
- BSRAM・DSP などの出力: ピンの名前がパッキングで変わるので、両側の使われ方が 1 対 1 に対応していることと、
  番号の順が変わっていないことを調べる。パッキングが出力の後ろに論理を足したもの（BSRAM の BLKSEL の手当てなど）は、数だけ表示する。
BSRAM・DSP の入力側のピンと設定は調べない（cmp_bsram_pack.py・cmp_bitgen.sh の範囲）。
"""
import argparse, json, re, sys
import io_ff
from itertools import product

ap = argparse.ArgumentParser()
ap.add_argument('mapped'); ap.add_argument('pnr'); ap.add_argument('--top', default=None)
a = ap.parse_args()

def top(path):
    mods = json.load(open(path))['modules']
    if a.top:
        return mods[a.top] if a.top in mods else next(iter(mods.values()))
    return next((m for m in mods.values() if int(str(m.get('attributes', {}).get('top', '0')), 2)), None) or mods.get('Top') or next(iter(mods.values()))

M, P = top(a.mapped), top(a.pnr)
io_ff.restore(P)
LUT = re.compile(r'LUT\d$')
EXACT = re.compile(r'(LUT\d|DFF\w*|ALU|MUX2\w*)$')   # 出力の名前がパッキングで変わらないセル
errs, added = [], set()

def drivers(m):
    d = {}
    for n, c in m['cells'].items():
        for p, bits in c['connections'].items():
            if c['port_directions'][p] == 'output':
                for i, b in enumerate(bits):
                    d[b] = (n, p, i)
    for n, p in m['ports'].items():
        for i, b in enumerate(p['bits']):
            d.setdefault(b, ('port', n, i))
    return d
DM, DP = drivers(M), drivers(P)

def init(c):
    v = c['parameters'].get('INIT', '0')
    return int(v, 2) if isinstance(v, str) else int(v)

def lut(c, src):
    """LUT → (定数でない入力の駆動元の列, それらの値から出力を出す表)。値に効かない入力は除く"""
    pins = [src(c['connections'][f'I{i}'][0]) if c['connections'].get(f'I{i}') else None
            for i in range(int(c['type'][3]))]
    v, vs = init(c), sorted({str(p): p for p in pins if p not in (None, '0', '1')}.items())
    vs = [p for _, p in vs]
    def f(env):
        # つながっていない入力は 0 とみなす（INIT がそれに依存するなら合成の誤り）
        return v >> sum((1 if p == '1' else 0 if p in (None, '0') else env[str(p)]) << i for i, p in enumerate(pins)) & 1
    return vs, f

def pass_through(c):
    vs, f = lut(c, lambda b: b)
    if not vs:
        return str(f({}))
    used = [p for p in vs if any(f({**e, str(p): 0}) != f({**e, str(p): 1})
            for e in ({str(q): x for q, x in zip(vs, xs)} for xs in product((0, 1), repeat=len(vs))))]
    if not used:
        return str(f({str(p): 0 for p in vs}))
    if len(used) == 1:
        z = {str(p): 0 for p in vs}
        if f({**z, str(used[0]): 1}) and not f(z):
            return used[0]
    return None

def src_m(b):
    d = b if isinstance(b, str) else DM.get(b)
    t = M['cells'].get(d[0], {}).get('type') if isinstance(d, tuple) else None
    return {'VCC': '1', 'GND': '0'}.get(t, d)

def src_p(b):
    """pnr の駆動元。定数のセルと、配置配線で足した素通し・定数の LUT はたどる"""
    while True:
        if isinstance(b, str):
            return b
        d = DP.get(b)
        if d is None or d[0] == 'port':
            return d
        c = P['cells'][d[0]]
        if c['type'] in ('GOWIN_VCC', 'GOWIN_GND'):
            return '1' if c['type'] == 'GOWIN_VCC' else '0'
        if LUT.match(c['type']) and d[0] not in M['cells']:
            t = pass_through(c)
            if t is not None:
                b = t
                continue
        if c['type'] == 'ALU' and d[0] not in M['cells']:
            # キャリーの先頭（COUT = 0 / 1）・末尾（SUM = CIN）
            mode = c['parameters'].get('ALU_MODE')
            if d[1] == 'COUT' and mode in ('C2L', 'ONE2C'):
                return '1' if mode == 'ONE2C' else '0'
            if d[1] == 'SUM' and c['connections'].get('CIN') and mode in ('C2L', 'ONE2C'):
                b = c['connections']['CIN'][0]
                continue
        return d

fwd, rev = {}, {}
def same(m, p):
    """駆動元が同じか（BSRAM・DSP などの出力は、対応を覚えて 1 対 1 かを調べる）"""
    if m in ('x', 'z', None) or isinstance(m, str) or p is None or isinstance(p, str):
        return m == p or m in ('x', 'z', None) and p is None
    if m[0] == 'port' or p[0] == 'port':
        return m[0] == p[0] and m[2] == p[2] and m[1] == p[1]
    c = M['cells'][m[0]]
    if EXACT.match(c['type']) or p[0] in M['cells'] and EXACT.match(M['cells'][p[0]]['type']):
        return m[0] == p[0] and m[1] == p[1]
    if p[0] not in M['cells']:
        added.add(p)     # パッキングが足した論理
    elif m[0] != p[0]:
        return False
    else:
        # DOUT[3] と DOUT3 のように番号まで分かるもの
        g = re.fullmatch(re.escape(m[1]) + r'\[?(\d+)\]?', p[1])
        if g and len(c['connections'][m[1]]) > 1 and len(P['cells'][p[0]]['connections'][p[1]]) == 1 and int(g[1]) != m[2] \
                and not c['type'].startswith(('SDP', 'SP', 'DP', 'pROM', 'ROM')):
            return False
    if fwd.setdefault(m, p) != p or rev.setdefault(p, m) != m:
        return False
    return True

def num(d):
    """出力の番号。パッキングが足したセル（…_cache_dff$3 など。最初のものは番号なし）は、名前の最後の番号。
    GW5A で 32/36 ビットの SDP を 2 個に分けた上の半分（…_AUX）は、元のセルと同じくピンの番号。GW5A の MULT27X36 を
    2 個の MULTALU27X18 に分けたもの（…_aux$1 が下位、…_aux$2 が上位）は、その番号とピンの番号"""
    if d[0] in M['cells'] or d[0].endswith('_AUX'):
        return [int(x) for x in re.findall(r'\d+', d[1])] + [d[2]]
    g = re.fullmatch(r'(.*)_aux\$(\d+)', d[0])
    if g and M['cells'].get(g[1], {}).get('type') == 'MULT27X36':
        return [int(g[2])] + [int(x) for x in re.findall(r'\d+', d[1])] + [d[2]]
    return [int(re.search(r'(\d*)$', d[0])[1] or 0)]

def show(d):
    return d if d is None or isinstance(d, str) else f'{d[0]}.{d[1]}[{d[2]}]'

SR = ('SET', 'RESET', 'PRESET', 'CLEAR')
n = {'LUT': 0, 'FF': 0, 'ALU・MUX2': 0, 'IO': 0}
absorbed = []
for name, c in M['cells'].items():
    t = c['type']
    q = P['cells'].get(name)
    kind = 'LUT' if LUT.match(t) else 'FF' if t.startswith('DFF') else 'ALU・MUX2' if t == 'ALU' or t.startswith('MUX2') \
        else 'IO' if t.endswith('BUF') and t != 'BUFG' else None
    if kind is None:
        continue
    if q is None:
        absorbed.append(name)
        continue
    n[kind] += 1
    cm, cp = c['connections'], q['connections']
    if kind == 'LUT':
        vm, fm = lut(c, src_m)
        vp, fp = lut(q, src_p)
        # pnr の駆動元を mapped の駆動元に対応させる（同じ変数に付ける値を決める）
        pair, rest = {}, []
        for p in vp:
            if p in rev and rev[p] in vm:
                pair[str(p)] = str(rev[p])
            elif p[0] in M['cells'] and EXACT.match(M['cells'][p[0]]['type']) or p[0] == 'port':
                pair.update({str(p): str(m) for m in vm if same(m, p)})
            else:
                rest.append(p)
        # 初めて出てきた BSRAM・DSP などの出力は、番号の順に対応させる（パッキングは順番を変えない。違っていれば、
        # ほかで使うところと合わなくなって見つかる）
        left = [m for m in vm if str(m) not in pair.values() and not (m[0] in M['cells'] and EXACT.match(M['cells'][m[0]]['type'])) and m[0] != 'port']
        if len(left) == len(rest):
            key = lambda d: (max((k for k in hosts if d[0].startswith(k)), key=len, default=d[0]), num(d))
            hosts = {m[0] for m in left}
            for m, p in zip(sorted(left, key=key), sorted(rest, key=key)):
                if same(m, p):
                    pair[str(p)] = str(m)
        free = [str(p) for p in vp if str(p) not in pair]
        keys = [str(m) for m in vm] + ['?' + p for p in free]
        ok = all(fm(e) == fp({str(p): e[pair.get(str(p), '?' + str(p))] for p in vp})
                 for e in (dict(zip(keys, xs)) for xs in product((0, 1), repeat=len(keys))))
        if not ok:
            errs.append(f'LUT {name}: 関数が違う（{[show(v) for v in vm]} → {[show(v) for v in vp]}）')
        continue
    if kind == 'FF':
        def norm(c, src):
            cn = c['connections']
            sr = next((p for p in SR if cn.get(p)), None)
            s = src(cn[sr][0]) if sr else '0'
            ce = src(cn['CE'][0]) if cn.get('CE') else '1'
            ty = re.sub('E$', '', c['type'])
            return ty, {'D': src(cn['D'][0]) if cn.get('D') else None, 'CE': ce, 'SR': s, 'CLK': src(cn['CLK'][0])}
        (tm, pm), (tp, pp) = norm(c, src_m), norm(q, src_p)
        if tm != tp:
            errs.append(f'FF {name}: 種類 {tm} → {tp}')
        pairs = [(k, pm[k], pp[k]) for k in pm]
    else:
        if kind == 'ALU・MUX2':
            if t != q['type'] and not (t.startswith('MUX2') and q['type'].startswith('MUX2')):
                errs.append(f'{name}: 種類 {t} → {q["type"]}')
            if t == 'ALU':
                g = lambda v: int(v, 2) if isinstance(v, str) and set(v.strip()) <= set('01') else v
                if g(c['parameters']['ALU_MODE']) != g(q['parameters']['ALU_MODE']):
                    errs.append(f'ALU {name}: モード {c["parameters"]["ALU_MODE"]} → {q["parameters"]["ALU_MODE"]}')
        elif t != q['type']:
            errs.append(f'IO {name}: 種類 {t} → {q["type"]}')
        ports = {'IBUF': [], 'OBUF': ['I'], 'TBUF': ['I', 'OEN'], 'IOBUF': ['I', 'OEN']}.get(t) if kind == 'IO' else \
            [p for p in cm if c['port_directions'][p] == 'input' and not (t == 'ALU' and p == 'I2')]
        pairs = [(p, src_m(cm[p][0]), src_p(cp[p][0]) if cp.get(p) else None) for p in ports or [] if cm.get(p)]
        # GW5A のチェーンの先頭は CIN をつながず、スライス 0 の CIN のマルチプレクサで 0 か 1 を入れる（CIN_NETTYPE）
        cin_type = q.get('parameters', {}).get('CIN_NETTYPE') if t == 'ALU' else None
        if cin_type in ('VCC', 'GND') and not cp.get('CIN'):
            pairs = [(k, m, ('1' if cin_type == 'VCC' else '0') if k == 'CIN' else p) for k, m, p in pairs]
    for k, m, p in pairs:
        # シリアライザ（OSER10 など）の出力は、パッドまで専用の経路なのでネットがなくなる
        if kind == 'IO' and p is None and isinstance(m, tuple) and re.match(r'[OI](SER|DES|DDR|VIDEO|DDR)', M['cells'].get(m[0], {'type': ''})['type']):
            continue
        if not same(m, p):
            errs.append(f'{kind} {name}.{k}: {show(m)} → {show(p)}')

# BSRAM・DSP などの出力の番号の順番が変わっていないか（両側で一斉に入れ替わった誤りは、使われ方の対応だけでは見えない）
bus = {}
for m, p in fwd.items():
    bus.setdefault((m[0], m[1], p[0] if p[0] in M['cells'] else re.sub(r'\d*$', '', p[0])), []).append((m, p))
for k, v in bus.items():
    v.sort(key=lambda t: t[0][2])
    for (m0, p0), (m1, p1) in zip(v, v[1:]):
        if not num(p0) < num(p1):
            errs.append(f'出力の順番が違う: {show(m0)}・{show(m1)} → {show(p0)}・{show(p1)}')
# GW5A の DSP の鎖（CASO → CASI、SOA → SIA）は専用の線なので、つないだ DSP の組が同じ行の続いたタイル（3 列右、
# 中央をまたぐなら 9 列右）にあるかを調べる。MULT27X36 は配置で 2 個に分けるので、鎖の端のセルの名前で引く
def bel_xy(cname):
    c = P['cells'].get(cname)
    g = c and re.match(r'X(\d+)Y(\d+)/', c['attributes'].get('NEXTPNR_BEL', ''))
    return (int(g[1]), int(g[2])) if g else None
chains = 0
dsp_out = {}
for cname, c in M['cells'].items():
    for port, bits in c['connections'].items():
        if c['port_directions'].get(port) == 'output' and port in ('CASO', 'SOA'):
            for i, b in enumerate(bits):
                dsp_out[b] = (cname, port, i)
for cname, c in M['cells'].items():
    for port, out in (('CASI', 'CASO'), ('SIA', 'SOA')):
        srcs = {dsp_out.get(b) for b in c['connections'].get(port, []) if b not in ('0', '1')}
        if not srcs:
            continue
        good = {x for x in srcs if x and x[1] == out}
        if len(good) != 1 and len({x[0] for x in good}) != 1 or None in srcs:
            errs.append(f'鎖 {cname}.{port}: 前の DSP がひとつでない（{sorted(map(str, srcs))[:3]}）')
            continue
        src = next(iter(good))[0]
        bad = [i for i, b in enumerate(c['connections'][port]) if b not in ('0', '1') and dsp_out[b][2] != i]
        if bad:
            errs.append(f'鎖 {cname}.{port}: ビットの番号が前の DSP の {out} と合わない（{bad[:3]}）')
        # MULT27X36 の分けた 2 個は、名前に _aux$1（下位）・_aux$2（上位）が付く: 鎖の入り口は下位、出口は上位
        a_, b_ = bel_xy(src) or bel_xy(f'{src}_aux$2'), bel_xy(cname) or bel_xy(f'{cname}_aux$1')
        if a_ is None or b_ is None:
            errs.append(f'鎖 {src} → {cname}: 配置の場所がない')
        elif a_[1] != b_[1] or b_[0] - a_[0] not in (3, 9):
            errs.append(f'鎖 {src} → {cname}（{port}）: 続いたタイルでない（X{a_[0]}Y{a_[1]} → X{b_[0]}Y{b_[1]}）')
        chains += 1
if chains:
    print(f'DSP の鎖 {chains} 組（続いたタイル）')
for e in errs[:20]:
    print(e)
extra = [x for x, c in P['cells'].items() if x not in M['cells'] and EXACT.match(c['type'])]
print(', '.join(f'{k} {v}' for k, v in n.items()) + f'、BSRAM・DSP などの出力 {len(fwd)}、pnr だけにあるセル {len(extra)}、'
      f'足した論理の出力 {len(added)}、pnr にないセル {len(absorbed)}{" " + str(absorbed[:5]) if absorbed else ""}')
if errs or absorbed:
    sys.exit(f'違いがある: {len(errs)} 件（pnr にないセル {len(absorbed)}）')
print('同じ回路')
