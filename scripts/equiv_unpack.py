#!/usr/bin/env python3
"""ビットストリームを gowin_unpack で Verilog に戻し、配置配線前のネットリストと等価か Yosys で調べる。

  scripts/equiv_unpack.py <mapped.json> <pnr.json> <out.fs> [--family GW1N-9C] [--top Top]

- mapped.json: nextpnr（または veryl-gowin の配置配線）に渡した、Gowin のセルからなるネットリスト（gold）
- pnr.json: 配置配線済みネットリスト（IO と FF の位置を知るために使う）
- out.fs: 調べるビットストリーム（gate）

gate の IO ピン（R{行}C{列}_I/O{A,B}）を gold のポートの名前にする。FF と LUT は両側で位置が 1 対 1 に対応しているので、
その出力で切って（同じ名前の入力ポート ffq_*・lutq_* にして）、入力側の組合せ論理だけを equiv_make / equiv_simple で
比べる。gate で駆動元のないワイヤは任意の値とみなす（そうしないと 0 として扱われ、定数 0 の配線が切れていても見えない）。
FF は D・CE・セット／リセットの論理と種類を比べる。FF のクロックの配線は比べない（check-route の範囲）。

BSRAM・SSRAM・DSP・JTAG・シリアライザ・双方向の IO があるときは、gold に pnr.json（パッキング後のネットリスト）を使う
（合成結果と pnr.json が同じ回路かは check_pack.py で調べる。BSRAM の出力レジスタ・BLKSEL の手当てで
パッキングが論理を変えるため）。BSRAM の中身は調べず、両側で出力（DO*）を同じ名前の入力ポート bsram_R{行}C{列}_{ピン}、
gold でつながっている入力ピンを出力ポート bsrami_R{行}C{列}_{ピン} として切り出し、入力側の配線も比べる。
SSRAM（RAM16SDP4）も同じく ssram_*・ssrami_* で切り出す。読み出しの番地は記憶の LUT ごと（LUT0 は RAM のピン RAD、
LUT1〜3 は配置で作った LUT のセルの I0〜I3）に、ビットストリームの A{k}〜D{k} と比べる。初期値（INIT_0〜3）も比べる。
DSP・GW_JTAG・CLKDIV・OSCA も dsp_*・dspi_* で切り出す
（gowin_unpack はこれらを読み戻さないので、gate ではピンのワイヤを Apicula の portmap と nodes で探す。中のレジスタや
モードの設定は調べない。共有のクロック入力 CLK0〜3 は FF のクロックと同じく比べない。DSP どうしの専用線
（CASI・SIA など）もワイヤがないので比べない）。IO のシリアライザ（OSER10 など）も同じ名前で切り出す（こちらは
gowin_unpack のインスタンスのピンを使うので、種類も比べることになる）。
双方向・トライステートの IO は、パッドの値・出す値・OEN に分けて比べる（TBUF はパッドの値 = 出す値とみなす）。
IO の中に入れた FF（OREG_*・IREG_*）は gowin_unpack が読み戻さないので、ヒューズから種類を決めて gate に足し（io_ff.py）、普通の FF と同じく
比べる。差動の出力は P 側を値、N 側をその反転として比べる。差動の入力は、gowin_unpack が普通の IBUF 2 個として読み戻すので、
P 側のパッドの値として比べる。差動かどうかは、差動の受信回路（入力の P・N）と ELVDS の出力の N 側のヒューズで別に調べる
（差動でない IO で立っていないことも）。IO 規格・バンクの電圧・終端・プルアップの設定は調べない。
"""
import argparse, functools, json, os, re, shutil, subprocess, sys, tempfile
import io_ff

ap = argparse.ArgumentParser()
ap.add_argument('mapped'); ap.add_argument('pnr'); ap.add_argument('fs')
ap.add_argument('--family', default='GW1N-9C'); ap.add_argument('--top', default='Top')
ap.add_argument('--keep', help='中間ファイル（unpacked.v、run.ys など）を残すディレクトリ（調べるとき用）')
ap.add_argument('--induct', type=int, default=5,
                help='使わない（FF で切って比べるので帰納法は要らない。以前の呼び出しのために残してある）')
a = ap.parse_args()
oss = os.environ.get('OSS_CAD_SUITE') or os.path.dirname(os.path.dirname(shutil.which('yosys') or '/nonexistent/bin/yosys'))

def top_module(d):
    return next(iter(d['modules'].values()))

pnr = top_module(json.load(open(a.pnr)))
io_ffs = {n for n, c in pnr['cells'].items() if c['type'][:5] in ('OREG_', 'IREG_')}
io_ff.restore(pnr)
BSRAM_TYPES = ('SP', 'SDP', 'DP', 'ROM')
SSRAM_TYPES = ('RAM16SDP4', 'RAM16SDP2', 'RAM16SDP1')
DSP_TYPES = ('MULT9X9', 'MULT18X18', 'MULT36X36', 'MULTALU18X18', 'MULTALU36X18', 'MULTADDALU18X18',
             'PADD9', 'PADD18', 'ALU54D', 'MULT12X12', 'MULTALU27X18', 'MULTADDALU12X12')
CUT_TYPES = DSP_TYPES + ('GW_JTAG', 'CLKDIV', 'CLKDIV2', 'OSCA')
IOLOGIC_TYPES = ('ODDR', 'ODDRC', 'OSER4', 'OVIDEO', 'OSER8', 'OSER10',
                 'IDDR', 'IDDRC', 'IDES4', 'IVIDEO', 'IDES8', 'IDES10')
TRI_TYPES = ('TBUF', 'IOBUF')
# GW_JTAG のピンのワイヤ（Apicula の DB にない GW1N-9C の分。crates/gowin-chipdb の builtin_jtag と同じ）
JTAG_9C = {'tdo_er1_i': 'C1', 'tdo_er2_i': 'C2', 'enable_er1_o': 'Q0', 'enable_er2_o': 'Q1',
           'run_test_idle_er1_o': 'Q4', 'run_test_idle_er2_o': 'F0', 'shift_dr_capture_dr_o': 'Q7', 'tck_o': 'Q6',
           'tdi_o': 'Q5', 'test_logic_reset_o': 'Q3', 'update_dr_o': 'Q2'}
gold_pnr = any(c['type'] in BSRAM_TYPES + SSRAM_TYPES + CUT_TYPES + IOLOGIC_TYPES + TRI_TYPES + ('rPLL',) for c in pnr['cells'].values())
if gold_pnr:
    gold_d = json.load(open(a.pnr))
    gold = top_module(gold_d)
    io_ff.restore(gold)
else:
    gold_d = json.load(open(a.mapped))
    gold = gold_d['modules'][a.top]
# Yosys の出力にはセルの定義（blackbox）も入っているので、トップだけにする
gold_d['modules'] = {a.top: gold}
# どのセルにもつながらない入力ポート（gate には IO がない。下でセルを外す前に調べる）
gold_used = set(b for c in gold['cells'].values() for v in c['connections'].values() for b in v)
unused_inputs = [n for n, p in gold['ports'].items() if p['direction'] == 'input' and not set(p['bits']) & gold_used]

if gold_pnr:
    # pnr.json のセルを Yosys の cells_sim で読める形にする
    const = {}
    # GSR は機能を持たない（gate にも出てこない）
    # DUMMY_CELL は nextpnr が DSP の前置加算器の場所取りに置くもの
    for cname in [n for n, c in gold['cells'].items() if c['type'] in ('GSR', 'DUMMY_CELL', 'IOLOGIC_DUMMY')]:
        del gold['cells'][cname]
    for cname in [n for n, c in gold['cells'].items() if c['type'] in ('GOWIN_VCC', 'GOWIN_GND')]:
        c = gold['cells'].pop(cname)
        for bits in c['connections'].values():
            for b in bits:
                const[b] = '1' if c['type'] == 'GOWIN_VCC' else '0'
    for c in gold['cells'].values():
        for k, bits in c['connections'].items():
            c['connections'][k] = [const.get(b, b) for b in bits]
    for c in gold['cells'].values():
        # nextpnr が ALU に付ける（cells_sim にない）パラメータ
        c['parameters'].pop('RAW_ALU_LUT', None)
        # GW5A のチェーンの先頭は CIN をつながず、スライス 0 の CIN のマルチプレクサで 0 か 1 を入れる
        cin = c['parameters'].pop('CIN_NETTYPE', None)
        if c['type'] == 'ALU' and cin in ('VCC', 'GND') and not c['connections'].get('CIN'):
            c['connections']['CIN'] = ['1' if cin == 'VCC' else '0']
            c.setdefault('port_directions', {})['CIN'] = 'input'
    for cname in list(gold['cells']):
        c = gold['cells'][cname]
        mode = c['parameters'].get('ALU_MODE')
        if c['type'] != 'ALU' or mode not in ('C2L', 'ONE2C'):
            continue
        # キャリーの先頭（COUT = 0 / 1）・末尾（SUM = CIN）・詰め物
        conn = c['connections']
        if 'CIN' in conn and 'SUM' in conn:
            gold['cells'][cname] = {'type': '$_BUF_', 'connections': {'A': conn['CIN'], 'Y': conn['SUM']},
                                    'port_directions': {'A': 'input', 'Y': 'output'}}
        elif 'COUT' in conn and 'CIN' not in conn:
            del gold['cells'][cname]
            v = '1' if mode == 'ONE2C' else '0'
            for c2 in gold['cells'].values():
                for k, bits in c2['connections'].items():
                    c2['connections'][k] = [v if b == conn['COUT'][0] else b for b in bits]
        elif 'CIN' not in conn and 'SUM' not in conn and 'COUT' not in conn:
            del gold['cells'][cname]
        else:
            sys.exit(f'ALU {cname}（{mode}）の形が想定外')
    # 配線の情報は要らない。ネットの名前はセルやポートのビット（led[0] など）と重ならないように付け替える
    gold['netnames'] = {f'pnr${name}': {'hide_name': 1, 'bits': n['bits'], 'attributes': {}}
                        for name, n in gold['netnames'].items()}

# 上位ポートのビット → 名前（ビットごと）
bitname = {}
for pname, p in pnr['ports'].items():
    for i, b in enumerate(p['bits']):
        bitname[b] = pname if len(p['bits']) == 1 else f'{pname}[{i}]'

def xy(cell):
    m = re.match(r'X(\d+)Y(\d+)/(\w+)', cell['attributes']['NEXTPNR_BEL'])
    return int(m[1]), int(m[2]), m[3]

renames = []   # (gate のワイヤ, 名前)
ffnames = {}   # gold の FF セル名 → 名前
gate_ffs = {}  # (R{行}C{列}, 番号) → 名前
for cname, c in pnr['cells'].items():
    if 'NEXTPNR_BEL' not in c['attributes']:
        continue
    t = c['type']
    if t == 'IBUF' or t == 'OBUF' and 'DIFF' not in c['parameters']:
        x, y, bel = xy(c)
        # nextpnr は入力ポートの名前を IBUF の出力側に付け替えることがあるので、ポートのビットになっている方を使う
        pads = [b for port in ('I', 'O') for b in c['connections'].get(port, []) if b in bitname]
        if not pads:
            sys.exit(f'{cname} がポートにつながっていない')
        pad = pads[0]
        pin = f'R{y+1}C{x+1}_{"I" if t == "IBUF" else "O"}{bel[-1]}'
        renames.append((pin, bitname[pad]))
    elif t.startswith('DFF'):
        x, y, bel = xy(c)
        n = f'ffq_{len(ffnames)}'
        ffnames[cname] = n
        gate_ffs[(f'R{y+1}C{x+1}', bel[3:])] = n

def buf(a, y, t='$_BUF_'):
    return {'type': t, 'parameters': {}, 'connections': {'A': a, 'Y': y},
            'port_directions': {'A': 'input', 'Y': 'output'}}

# IO のシリアライザ: 出力ピンは両側で入力ポート、入力ピンは出力ポートにする。パッドへの出力 Q（pnr.json では専用の
# 経路なのでネットがない）は、同じ IO の OBUF の I につなぐ
newbit = max([b for c in gold['cells'].values() for bs in c['connections'].values() for b in bs if isinstance(b, int)]
             + [b for p in gold['ports'].values() for b in p['bits'] if isinstance(b, int)] + [1]) + 1
iol_cells = {}  # (接頭辞, A/B) → (種類, [(ピン, 向き)])
iol_q = {}      # (x, y, A/B) → パッドへ出す値のビット
CLOCK_PINS = re.compile(r'(CLK\d*|PCLK|FCLK|HCLKIN)$')
if gold_pnr:
    for cname, c in pnr['cells'].items():
        if c['type'] not in IOLOGIC_TYPES:
            continue
        x, y, bel = xy(c)
        ab = bel[len('IOLOGIC')]
        # 同じ IO に出力（OSER など）と入力（IDES など）があるので、BEL の末尾の O・I も名前に入れる
        pre = f'R{y+1}C{x+1}_IOL{ab}{bel[len("IOLOGIC") + 1:]}'
        g = gold['cells'].pop(cname)
        pins = []
        for pin, bits in g['connections'].items():
            if not bits or CLOCK_PINS.match(pin):
                continue
            if g['port_directions'][pin] == 'output':
                if pin in ('Q', 'Q0') and c['type'][0] == 'O':
                    iol_q[(x, y, ab)] = bits[0]
                gold['ports'][f'dsp_{pre}_{pin}'] = {'direction': 'input', 'bits': bits}
                pins.append((pin, 'output'))
            else:
                gold['ports'][f'dspi_{pre}_{pin}'] = {'direction': 'output', 'bits': bits}
                pins.append((pin, 'input'))
        if c['type'][0] == 'O' and (x, y, ab) not in iol_q:
            pin = 'Q' if c['type'] in ('OSER10', 'OVIDEO') else 'Q0'
            iol_q[(x, y, ab)] = newbit
            gold['ports'][f'dsp_{pre}_{pin}'] = {'direction': 'input', 'bits': [newbit]}
            pins.append((pin, 'output'))
            newbit += 1
        if c['type'][0] == 'I':  # パッドからの D も専用の経路でネットがない。同じ IO の IBUF の入力（パッドの値）と比べる
            pads = [n for n, e in pnr['cells'].items() if e['type'] in ('IBUF', 'IOBUF') and xy(e) == (x, y, f'IOB{ab}')]
            if len(pads) != 1 or (pnr['cells'][pads[0]]['type'] == 'IBUF' and pnr['cells'][pads[0]]['connections'].get('O')):
                sys.exit(f'{cname} の D につながる IBUF が分からない')
            if pnr['cells'][pads[0]]['type'] == 'IBUF':
                gold['ports'][f'dspi_{pre}_D'] = {'direction': 'output', 'bits': gold['cells'].pop(pads[0])['connections']['I']}
                pins.append(('D', 'input'))
            # 双方向のピン（DDR3 の DQ など）の IOBUF は、パッドだけにつながる（I・OEN も IO ロジックから）。下の pad_only で
            # gold と gate の両方から外し、IO ロジックのピンを境に比べる
        iol_cells[(pre, f'R{y+1}C{x+1}', ab)] = (c['type'], pins)

# IO ロジックとパッドだけにつながる IOBUF（DDR3 の DQ・DQS）と、その差動の N 側: 両方から外す
pad_only = set()  # (x, y, IOBA/IOBB)
pad_only_bits = set()
for cname, c in list(pnr['cells'].items()):
    used = set(k for k, v in c['connections'].items() if v)
    # 擬似差動（SSTL15D など、DIFF_TYPE なし）の OBUF も、I を IO ロジックから受けるならパッドだけ
    pseudo = c['type'] == 'OBUF' and 'DIFF' in c['parameters'] and 'DIFF_TYPE' not in c['parameters'] and used <= {'O'}
    if (c['type'] == 'IOBUF' and used <= {'IO'}) or pseudo:
        x, y, bel = xy(c)
        if not any(xy(e)[:2] == (x, y) and e['type'] in IOLOGIC_TYPES for e in pnr['cells'].values()):
            sys.exit(f'{cname}: パッドだけにつながる IOBUF に IO ロジックがない')
        g = gold['cells'].pop(cname, None)
        pnr['cells'].pop(cname)
        pad_only.add((x, y, bel))
        if g:
            pad_only_bits.update(b for k in ('IO', 'O') for b in g['connections'].get(k, []))
# パッドの値はどこからも読まないので、そのポートも外す（gate では IO ごと消える）
for pname in [n for n, p in gold['ports'].items() if p['bits'] and set(p['bits']) <= pad_only_bits]:
    gold['ports'].pop(pname)
# どのセルにもつながらない入力ポート（使われない入力。gate には IO がない）も外す
for pname in unused_inputs:
    gold['ports'].pop(pname, None)
for pname, p in gold['ports'].items():
    if set(p['bits']) & pad_only_bits:
        sys.exit(f'ポート {pname} の一部のビットだけがパッドだけの IO につながる')

# 差動・トライステートの IO
tris = {}   # R{行}C{列}_IO{A/B} → (種類, ポートのビットの名前)
diffs = {}  # R{行}C{列} → (種類, P のポートのビットの名前, N の)
diff_io = {}
diff_in = {}  # (x, y) → {P, N}
diff_in_iol = set()  # そのうち、シリアライザにつながるもの
in_bufs = []  # (セル, x, y, IOBA/IOBB, 差動か)
plain_outs = []  # IOBB の差動でない出力 (セル, x, y, False)
for cname, c in pnr['cells'].items():
    if c['type'] == 'OBUF' and 'DIFF' in c['parameters']:
        x, y, bel = xy(c)
        diff_io.setdefault((x, y), {})[c['parameters']['DIFF'].strip()] = cname
    elif c['type'] == 'OBUF' and 'NEXTPNR_BEL' in c['attributes']:
        x, y, bel = xy(c)
        if bel == 'IOBB' and not c['attributes'].get('IO_TYPE', '').startswith(('SSTL', 'HSTL')):
            plain_outs.append((cname, x, y, False))
    elif c['type'] == 'IBUF':
        x, y, bel = xy(c)
        d = c['parameters'].get('DIFF', '').strip()
        if d:
            if bel != {'P': 'IOBA', 'N': 'IOBB'}[d]:
                sys.exit(f'{cname}: 差動の {d} 側の位置が想定外')
            diff_in.setdefault((x, y), set()).add(d)
            # IO の中の FF（io_ff.restore で BEL を DFFI* にしてある）は数えない
            if d == 'P' and any(e['attributes'].get('NEXTPNR_BEL', '').startswith(f'X{x}Y{y}/IOLOGICA') for e in pnr['cells'].values()):
                diff_in_iol.add((x, y))
            # N 側の値は使えない（受信回路の出力は P 側だけ）
            o = c['connections'].get('O', [])
            if d == 'N' and any(b in bs for n, e in pnr['cells'].items() if n != cname
                                for bs in e['connections'].values() for b in o):
                sys.exit(f'{cname}: 差動の入力の N 側の出力が使われている')
        if d or not c['attributes'].get('IO_TYPE', '').startswith(('SSTL', 'HSTL')):  # SSTL・HSTL は片側だけでも同じヒューズ
            in_bufs.append((cname, x, y, bel, bool(d)))
    elif c['type'] in TRI_TYPES and 'DIFF' in c['parameters']:
        sys.exit(f'{cname}: 差動の {c["type"]} には対応していない')
for (x, y), d in diff_in.items():
    if d != {'P', 'N'}:
        sys.exit(f'X{x}Y{y}: 差動の入力の片側しかない')
for (x, y), pn in diff_io.items():
    p, n = gold['cells'].pop(pn['P']), gold['cells'].pop(pn['N'])
    i = p['connections'].get('I') or [iol_q[(x, y, 'A')]]
    gold['cells'][pn['P']] = buf(i, p['connections']['O'])
    gold['cells'][pn['N']] = buf(i, n['connections']['O'], '$_NOT_')
    for k, cell in pn.items():
        if xy(pnr['cells'][cell])[2] != {'P': 'IOBA', 'N': 'IOBB'}[k]:
            sys.exit(f'{cell}: 差動の {k} 側の位置が想定外')
    diffs[f'R{y+1}C{x+1}'] = (p['parameters']['DIFF_TYPE'], *(bitname[pnr['cells'][pn[k]]['connections']['O'][0]] for k in 'PN'))
for cname, c in pnr['cells'].items():
    if c['type'] in TRI_TYPES:
        x, y, bel = xy(c)
        g = gold['cells'].pop(cname)
        conn = g['connections']
        pad = conn['IO' if c['type'] == 'IOBUF' else 'O']
        pre = f'R{y+1}C{x+1}_{bel}'
        tris[pre] = (c['type'], bitname[pad[0]])
        gold['ports'][f'iobo_{pre}_OEN'] = {'direction': 'output', 'bits': conn['OEN']}
        if c['type'] == 'IOBUF':
            gold['ports'][f'iobo_{pre}_I'] = {'direction': 'output', 'bits': conn['I']}
            if conn.get('O'):
                gold['cells'][cname] = buf(pad, conn['O'])
        else:
            gold['cells'][cname] = buf(conn['I'], pad)
for p in gold['ports'].values():
    if p['direction'] == 'inout':
        p['direction'] = 'input'
for cname, c in pnr['cells'].items():  # シリアライザにつながる片側だけの OBUF
    if c['type'] == 'OBUF' and 'DIFF' not in c['parameters'] and not c['connections'].get('I'):
        x, y, bel = xy(c)
        if (x, y, bel[-1]) not in iol_q:
            sys.exit(f'{cname} の I がつながっていない')
        gold['cells'][cname]['connections']['I'] = [iol_q[(x, y, bel[-1])]]

# gold: IO バッファは Yosys の $_BUF_ にする（OBUF の I が定数だと、flatten が「出力ポートが定数を駆動する」で止まる）
for c in gold['cells'].values():
    if c['type'] in ('IBUF', 'OBUF'):
        c['type'] = '$_BUF_'
        c['parameters'] = {}  # nextpnr の出力では IO のパラメータが付いている
        c['connections'] = {'A': c['connections']['I'], 'Y': c['connections']['O']}
        c['port_directions'] = {'A': 'input', 'Y': 'output'}

# PLL: 中身は検査できないので、出力を gold と gate の両方で同じ名前の入力ポート、クロック以外の入力を出力ポートとして切り出す。
# 名前は pll_R{行}C{列}_{ポート}（gowin_unpack のワイヤ名の付け方）。
PLL_OUTS = ('CLKOUT', 'LOCK', 'CLKOUTP', 'CLKOUTD', 'CLKOUTD3')
pll_params = {}  # 接頭辞 → gold のパラメータ
pll_ins = {}     # 接頭辞 → gold でつながっている入力ピン（クロック以外）
for cname, c in pnr['cells'].items():
    if c['type'] != 'rPLL':
        continue
    x, y, _ = xy(c)
    pre = f'R{y+1}C{x+1}'
    g = gold['cells'].pop(cname, None)
    if g is None:
        sys.exit(f'PLL {cname} が gold にない')
    pll_params[pre] = g['parameters']
    pll_ins[pre] = set()
    for port, bits in g['connections'].items():
        if port in PLL_OUTS and bits:
            gold['ports'][f'pll_{pre}_{port}'] = {'direction': 'input', 'bits': bits}
        elif bits and g['port_directions'][port] == 'input' and port not in ('CLKIN', 'CLKFB'):
            gold['ports'][f'plli_{pre}_{port}'] = {'direction': 'output', 'bits': bits}
            pll_ins[pre].add(port)

# GW5A の PLLA: gowin_unpack はインスタンスを出さない。出力は両側で同じ名前の入力ポート、入力（クロック以外）は
# 両側で同じ名前の出力ポートにする。gate ではピンのワイヤ（DB の extra_func の pll）で切る。設定は cmp_bitgen で比べる
plla_sites = {}  # 接頭辞 → (row, col, gold の入力ピン, gold の出力ピン)
for cname, c in pnr['cells'].items():
    if c['type'] != 'PLLA':
        continue
    x, y, _ = xy(c)
    pre = f'R{y+1}C{x+1}'
    g = gold['cells'].pop(cname, None)
    if g is None:
        sys.exit(f'PLLA {cname} が gold にない')
    ins, outs = set(), set()
    for port, bits in g['connections'].items():
        if not bits:
            continue
        if g['port_directions'][port] == 'output':
            for i, b in enumerate(bits):
                pn = port if len(bits) == 1 else f'{port}{i}'
                gold['ports'][f'pll_{pre}_{pn}'] = {'direction': 'input', 'bits': [b]}
                outs.add(pn)
        elif port not in ('CLKIN', 'CLKFB'):
            for i, b in enumerate(bits):
                pn = port if len(bits) == 1 else f'{port}{i}'
                gold['ports'][f'plli_{pre}_{pn}'] = {'direction': 'output', 'bits': [b]}
                ins.add(pn)
    plla_sites[pre] = (y, x, ins, outs)

def cut_pllas(path):
    """gate: PLLA の出力のワイヤ（と同じノードのワイヤ）を pll_* から駆動し、入力のワイヤを plli_* に出す。"""
    if not plla_sites:
        return
    db = load_db()
    al = node_aliases()
    src = open(path).read()
    driven = set(re.findall(r'^assign\s+(\S+)\s*=', src, re.M))
    wires = set(re.findall(r'^wire\s+(\S+);', src, re.M))
    used = set(re.findall(r'\bR\d+C\d+_\w+', src))
    out = []
    for pre, (y, x, ins, outs) in plla_sites.items():
        p = next((p for p in db_plla(db) if (p[0], p[1]) == (y, x)), None)
        if p is None:
            sys.exit(f'{pre} に PLLA がない')
        _, _, pins_in, pins_out = p
        for pn in sorted(outs):
            w = f'{pre}_{pins_out[pn]}'
            out.append(f'wire pll_{pre}_{pn};')
            for n in al.get(w, [w]):
                if n in used and n not in driven:
                    if n not in wires:
                        out.append(f'wire {n};')
                    out.append(f'assign {n} = pll_{pre}_{pn};')
        for pn in sorted(ins):
            w = f'{pre}_{pins_in[pn]}'
            src_w = next((n for n in al.get(w, [w]) if n in driven), w)
            out.append(f'wire plli_{pre}_{pn};\nassign plli_{pre}_{pn} = {src_w};')
    i = src.rindex('endmodule')
    open(path, 'w').write(src[:i] + '\n'.join(out) + '\n' + src[i:])

def db_plla(db):
    """DB の PLLA: [(row, col, 入力ピン → ワイヤ, 出力ピン → ワイヤ)]"""
    return [(r, c, f['pll']['inputs'], f['pll']['outputs']) for (r, c), f in db.extra_func.items() if 'pll' in f]

# ALU の I2（C のワイヤ）: cells_sim の ALU では使わないが、ハードウェアでは決まった定数が要るので、値を直接比べる
alu_i2 = {}  # gate のワイヤ → 名前
if gold_pnr:
    for cname, c in pnr['cells'].items():
        if c['type'] == 'ALU' and cname in gold['cells'] and gold['cells'][cname]['connections'].get('I2'):
            x, y, bel = xy(c)
            n = alu_i2[f'R{y+1}C{x+1}_C{bel[3:]}'] = f'alui_{len(alu_i2)}'
            gold['ports'][n] = {'direction': 'output', 'bits': gold['cells'][cname]['connections']['I2']}

# BSRAM: 出力ピンは両側で同じ名前の入力ポート、gold でつながっている入力ピンは両側で同じ名前の出力ポートにする
bsram_ins = {}  # 接頭辞 → gold でつながっている入力ピン
bsram_outs = {}  # 接頭辞 → gold でつながっている出力ピン
for cname, c in pnr['cells'].items():
    if c['type'] not in BSRAM_TYPES:
        continue
    x, y, _ = xy(c)
    pre = f'R{y+1}C{x+1}'
    g = gold['cells'].pop(cname)
    bsram_ins[pre] = set()
    bsram_outs[pre] = set()
    for pin, bits in g['connections'].items():
        if g['port_directions'][pin] == 'output':
            gold['ports'][f'bsram_{pre}_{pin}'] = {'direction': 'input', 'bits': bits}
            bsram_outs[pre].add(pin)
        elif not pin.startswith('CLK'):
            # クロックは比べない（gowin_unpack はグローバル網のクロックを読み戻さない。FF のクロックも同じく比べていない）
            gold['ports'][f'bsrami_{pre}_{pin}'] = {'direction': 'output', 'bits': bits}
            bsram_ins[pre].add(pin)

# SSRAM: ビットごとの名前（DI[2] や、バスの DI の 2 ビット目 → DI2）で切り出す。
# gold の記憶の LUT（同じタイルの LUT0〜3 で出力のないもの）の入力は、LUT ごとの読み出しの番地 RAD{j}_L{k} にする
# DSP の乗算器: BSRAM と同じく、出力ピンは両側で入力ポート dsp_R{行}C{列}_{BEL}_{ピン}、gold でつながっている入力ピンは
# 出力ポート dspi_* にする。gowin_unpack は DSP を読み戻さないので、gate ではピンのワイヤ（Apicula の portmap と nodes）で切る
dsp_pins = {}  # (接頭辞, x, y, BEL) → [(ピン, 向き)]
for cname, c in pnr['cells'].items():
    if c['type'] not in CUT_TYPES:
        continue
    x, y, bel = xy(c)
    pre = f'R{y+1}C{x+1}_{bel}'
    g = gold['cells'].pop(cname)
    pins = []
    for pin, bits in g['connections'].items():
        # CLK<番号>（レジスタを使うときの共有のクロック入力）は比べない: FF のクロックと同じく equiv_make は
        # クロックを比べず、gowin_unpack の出力では DSP の列のクロックの縦の配線（GT00 など）に駆動元がない
        if not bits or pin in ('CE', 'CLK', 'RESET') or CLOCK_PINS.match(pin) or re.fullmatch(r'CLK\d\d', pin):
            continue
        # ワイヤのないピン（DSP どうしの専用線など）
        if pin[:3] in ('SIA', 'SIB', 'SOA', 'SOB') or pin[:4] in ('CASI', 'CASO'):
            continue
        if g['port_directions'][pin] == 'output':
            gold['ports'][f'dsp_{pre}_{pin}'] = {'direction': 'input', 'bits': bits}
            pins.append((pin, 'output'))
        else:
            gold['ports'][f'dspi_{pre}_{pin}'] = {'direction': 'output', 'bits': bits}
            pins.append((pin, 'input'))
            # GW5A の ACCSEL は BEL の ACCSEL0・ACCSEL1 の両方に入る（両方を比べる）
            if pin == 'ACCSEL' and c['type'] in ('MULTALU27X18', 'MULTADDALU12X12'):
                gold['ports'][f'dspi_{pre}_ACCSEL1'] = {'direction': 'output', 'bits': bits}
                pins.append(('ACCSEL1', 'input'))
    if c['type'] == 'CLKDIV2' and not pins:
        continue
    dsp_pins[(pre, x, y, bel)] = pins

ssram_ins = {}   # 接頭辞 → gold でつながっている入力ピン（ビットごとの名前）
ssram_outs = {}
ssram_init = {}  # 接頭辞 → [INIT_0..3]
def bitpins(conns):
    for pin, bits in conns.items():
        for i, b in enumerate(bits):
            yield (re.sub(r'\[(\d+)\]$', r'\1', pin) if len(bits) == 1 else f'{pin}{i}'), [b]
ssram_tiles = {}
for cname, c in pnr['cells'].items():
    if c['type'] in SSRAM_TYPES:
        x, y, _ = xy(c)
        ssram_tiles[(x, y)] = cname
for cname, c in pnr['cells'].items():
    if c['type'] in SSRAM_TYPES:
        x, y, _ = xy(c)
        pre = f'R{y+1}C{x+1}'
        g = gold['cells'].pop(cname)
        ssram_ins.setdefault(pre, set())  # 記憶の LUT が先に来ていることがある
        ssram_outs[pre] = set()
        ssram_init[pre] = [g['parameters'].get(f'INIT_{i}', '0' * 16) for i in range(4)]
        for pin, bits in bitpins(g['connections']):
            if pin.startswith('DO'):
                gold['ports'][f'ssram_{pre}_{pin}'] = {'direction': 'input', 'bits': bits}
                ssram_outs[pre].add(pin)
            elif pin.startswith('RAD'):
                name = f'{pin}_L0'
                gold['ports'][f'ssrami_{pre}_{name}'] = {'direction': 'output', 'bits': bits}
                ssram_ins[pre].add(name)
            elif not pin.startswith(('CLK', 'CE')):
                gold['ports'][f'ssrami_{pre}_{pin}'] = {'direction': 'output', 'bits': bits}
                ssram_ins[pre].add(pin)
    elif c['type'].startswith('LUT') and 'F' not in c['connections']:
        x, y, bel = xy(c)
        if (x, y) not in ssram_tiles or bel not in ('LUT0', 'LUT1', 'LUT2', 'LUT3'):
            continue
        pre = f'R{y+1}C{x+1}'
        g = gold['cells'].pop(cname)
        k = int(bel[3:])
        for j in range(4):
            bits = g['connections'].get(f'I{j}')
            if bits and k > 0:
                name = f'RAD{j}_L{k}'
                gold['ports'][f'ssrami_{pre}_{name}'] = {'direction': 'output', 'bits': bits}
                ssram_ins.setdefault(pre, set()).add(name)

def cut_ssrams(path):
    """gate: RAM16SDP4 のインスタンスを消し、出力のワイヤを ssram_* から駆動し、入力のワイヤを ssrami_* に出す。
    読み出しの番地は LUT ごとのワイヤ（A{k}〜D{k}）を出す。初期値も比べる。"""
    src = open(path).read()
    driven = set(re.findall(r'^assign\s+(\S+)\s*=', src, re.M))
    found = set()
    def repl(m):
        conns = {}
        for pin, ws in re.findall(r'\.(\w+)\((\{[^}]*\}|\S+?)\)', m[2]):
            ws = [w.strip() for w in ws.strip('{}').split(',')][::-1]  # LSB から
            for i, w in enumerate(ws):
                conns[f'{pin}{i}' if pin in ('DI', 'WAD', 'RAD', 'DO') else pin] = w
        pre = m[1].split('_')[0]
        found.add(pre)
        out = []
        for pin, w in conns.items():
            if pin.startswith('DO'):
                if pin in ssram_outs.get(pre, ()):
                    out.append(f'wire ssram_{pre}_{pin};\nassign {w} = ssram_{pre}_{pin};')
            elif pin.startswith('RAD'):
                j = int(pin[3:])
                for k in range(4):
                    name = f'RAD{j}_L{k}'
                    if name in ssram_ins.get(pre, ()):
                        wk = f'{pre}_{"ABCD"[j]}{k}'
                        out.append(f'wire ssrami_{pre}_{name};\nassign ssrami_{pre}_{name} = {wk};')
            elif pin in ssram_ins.get(pre, ()):
                out.append(f'wire ssrami_{pre}_{pin};\nassign ssrami_{pre}_{pin} = {w};')
        return '\n'.join(out) + '\n'
    src = re.sub(r'^RAM16SDP4\s+(\S+)\s*\((.*?)\);', repl, src, flags=re.M | re.S)
    inits = {}
    for pre, i, v in re.findall(r'^defparam\s+(R\d+C\d+)_RAM16\.INIT_(\d)\s*=\s*16\'b([01]+);', src, re.M):
        inits.setdefault(pre, {})[int(i)] = v
    src = re.sub(r'^defparam\s+R\d+C\d+_RAM16\..*$', '', src, flags=re.M)
    for pre, want in ssram_init.items():
        if pre not in found:
            sys.exit(f'gate に SSRAM {pre} がない')
        for i, v in enumerate(want):
            v = v[-16:].rjust(16, '0') if isinstance(v, str) else format(int(v), '016b')
            if inits.get(pre, {}).get(i) != v:
                sys.exit(f'SSRAM {pre} の INIT_{i}: gold {v}、ビットストリーム {inits.get(pre, {}).get(i)}')
    open(path, 'w').write(src)

_db = None
def load_db():
    global _db
    if _db is None:
        sys.path.insert(0, f'{oss}/lib/python3.11/site-packages')
        import warnings
        warnings.simplefilter('ignore')
        from apycula import chipdb
        _db = chipdb.load_chipdb(f'{oss}/lib/python3.11/site-packages/apycula/{a.family}.msgpack.xz')
    return _db

def drop_pad_only(path):
    """gate: pad_only の位置の IOBUF（差動のものも）を消す。"""
    if not pad_only:
        return
    src = open(path).read()
    for x, y, bel in sorted(pad_only):
        rc, ab = f'R{y+1}C{x+1}', bel[-1]
        src, n = re.subn(r'^(?:[ET]LVDS_)?(?:IOBUF|OBUF)\s+%s_\w+_%s\s*\((.*?)\);\n?' % (rc, ab), '', src, flags=re.M | re.S)
        if not n and ab == 'A':
            # 差動の IOBUF は A の名前で 1 つ
            src, n = re.subn(r'^(?:[ET]LVDS_)?(?:IOBUF|OBUF)\s+%s_\w+\s*\((.*?)\);\n?' % rc, '', src, flags=re.M | re.S)
        if not n and ab == 'A':
            sys.exit(f'gate に IO {rc}_{bel} がない')
    open(path, 'w').write(src)

def fix_defines(path):
    """gowin_unpack は GW5A の IOB のピンのワイヤの別名を `define R1C68_IOBB_C2 R1C69_C2` と書くが、使う側に ` を
    付けないので展開されず、IOBB の入力が駆動元なしになる。別名を元の名前に置き換える。"""
    src = open(path).read()
    defs = dict(re.findall(r'^`define\s+(\S+)\s+(\S+)\s*$', src, re.M))
    # rPLL のピンの名前は残す（cut_plls が名前の接頭辞から PLL の位置を知り、`define も自分で扱う）
    for m in re.finditer(r'^(?:rPLL|PLLVR)\s+\w+\s*\((.*?)\);', src, re.M | re.S):
        for w in re.findall(r'\.\w+\((\S+?)\)', m[1]):
            defs.pop(w, None)
    if not defs:
        return
    src = re.sub(r'^`define\s+(\S+)\s+\S+\s*\n', lambda m: m[0] if m[1] not in defs else '', src, flags=re.M)
    src = re.sub(r'^wire\s+(\S+);\n', lambda m: '' if m[1] in defs else m[0], src, flags=re.M)
    src = re.sub(r'`?\b(R\d+C\d+_\w+)\b', lambda m: defs.get(m[1], m[0]), src)
    open(path, 'w').write(src)

def fix_dff67(path):
    """GW5A のスライス 3 の FF（DFF6・DFF7）は、スライス 2 の CLK2・LSR2・CE2 で動く（nextpnr の HAS_DFF67）。
    gowin_unpack は DB の portmap どおり CLK3・LSR3・CE3（PIP のないワイヤ）につなぎ、CE・セット／リセットを定数にするので、
    スライス 2 のワイヤにつなぎ直す。"""
    if not a.family.startswith('GW5A'):
        return
    src = open(path).read()
    def repl(m):
        rc, body = m[3], m[5]
        body = re.sub(r'\.CLK\([^)]*\)', f'.CLK({rc}_CLK2)', body)
        body = re.sub(r'\.CE\([^)]*\)', f'.CE({rc}_CE2)', body)
        body = re.sub(r'\.(SET|RESET|PRESET|CLEAR)\([^)]*\)', lambda p: f'.{p[1]}({rc}_LSR2)', body)
        return f'{m[1]} {m[2]} ({body});'
    src = re.sub(r'^(DFF\w*)\s+((R\d+C\d+)_DFF\w*_([67]))\s*\((.*?)\);', repl, src, flags=re.M | re.S)
    open(path, 'w').write(src)

def fix_gw5a_iol_outs(path):
    """gate（GW5A）: gowin_unpack は出力の IO ロジックの Q0（Q）を IOLOGIC の D0 のワイヤ、Q1 を TX0 のワイヤの名前に
    `_IOL` を付けて出し、IOB の I・OEN は IOB のワイヤの名前に `_IOL` を付けて出す。GW1N では同じ名前になるが、GW5A では
    違うので、IOB の側の名前を IO ロジックの側にそろえる。"""
    src = open(path).read()
    oser = ('ODDR', 'ODDRC', 'OSER4', 'OVIDEO', 'OSER8', 'OSER10', 'OSER16')
    for m in re.finditer(r'^(%s)\s+(R\d+C\d+)_\w+_([AB])\s*\((.*?)\);' % '|'.join(oser), src, re.M | re.S):
        rc, ab = m[2], m[3]
        cn = dict(re.findall(r'\.(\w+)\((\S+?)\)', m[4]))
        r, c = map(int, re.fullmatch(r'R(\d+)C(\d+)', rc).groups())
        pm = load_db()[r - 1, c - 1].bels[f'IOB{ab}'].portmap
        for iol_pin, iob_pin in (('Q0', 'I'), ('Q', 'I'), ('Q1', 'OE')):
            if iol_pin in cn and iob_pin in pm:
                old_w, new_w = f'{rc}_{pm[iob_pin]}_IOL', cn[iol_pin]
                if old_w != new_w:
                    src = re.sub(r'\b%s\b' % re.escape(old_w), new_w, src)
    open(path, 'w').write(src)

def fix_gw5a_alus(path):
    """gowin_unpack は GW5A の ALU（スライスの属性 MODE_5A_0・MODE_5A_1 = ALU）を見分けず、LUT4 として出す。
    ALU の関数は LUT のビットにあるので、gowin_unpack が RAW の ALU に使う形（doc/alu.md: P = LUT4(D,C,B,A)、
    G = 下位 4 ビットの LUT2(B,A)、SUM = P ^ CIN、COUT = P ? CIN : G）に置き換える。スライス 0 の CIN は
    ALU_CIN_MUX（VCC・GND、既定は左のタイルの COUT）。"""
    if not a.family.startswith('GW5A'):
        return
    db = load_db()
    from apycula import attrids, chipdb
    from apycula.bslib import read_bitstream
    from apycula.gowin_unpack import parse_attrvals
    tiles = chipdb.tile_bitmap(db, read_bitstream(a.fs)[0], empty=True)
    info = db.rev_logicinfo('SLICE')
    alu = attrids.cls_attrvals['ALU']
    cin_const = {attrids.cls_attrvals['ALU_5A_CIN_VCC']: "1'b1", attrids.cls_attrvals['ALU_5A_CIN_GND']: "1'b0"}
    src = open(path).read()
    wires = set(re.findall(r'^wire\s+(\S+);', src, re.M))
    out = []
    def wire(w):
        if w not in wires:
            wires.add(w)
            out.append(f'wire {w};')
        return w
    for (y, x), tile in sorted(tiles.items()):
        sv = db.shortval.get(db[y, x].ttyp, {})
        if 'CLS0' not in sv:
            continue
        rc = f'R{y+1}C{x+1}'
        for sl in range(3):
            av = parse_attrvals(tile, info, sv[f'CLS{sl}'], attrids.cls_attrids, 'CLS')
            idxs = [2 * sl + k for k in range(2) if av.get(f'MODE_5A_{k}') == alu]
            if sl == 0 and idxs:
                v = av.get('ALU_CIN_MUX')
                if v in cin_const:
                    out.append(f'assign {wire(rc + "_CIN0")} = {cin_const[v]};')
                elif v not in (None, attrids.cls_attrvals['ALU_5A_CIN_COUT']):
                    sys.exit(f'{rc}: ALU_CIN_MUX {v} は未対応')
            for i in idxs:
                inst = re.compile(r"^LUT4\s+%s_LUT4_%d\s*\((.*?)\);\ndefparam\s+%s_LUT4_%d\.INIT\s*=\s*16'h(\w+);\n" % (rc, i, rc, i), re.M | re.S)
                m = inst.search(src)
                init = int(m[2], 16) if m else 0xffff  # ヒューズが 1 つもない LUT は INIT 16'hffff で、gowin_unpack は出さない
                if m:
                    src = src[:m.start()] + src[m.end():]
                p, g = wire(f'{rc}_ALU{i}_P'), wire(f'{rc}_ALU{i}_G')
                pins = {k: wire(f'{rc}_{k}{i}') for k in 'ABCD'}
                cin = wire(f'{rc}_CIN{i}')
                cout = wire(f'{rc}_CIN{i + 1}' if i != 5 else f'R{y+1}C{x+2}_CIN0')
                out.append(f"LUT4 {rc}_ALU_{i}_P (.F({p}), .I0({pins['A']}), .I1({pins['B']}), .I2({pins['C']}), .I3({pins['D']}));\n"
                           f"defparam {rc}_ALU_{i}_P.INIT = 16'h{init:04x};\n"
                           f"LUT2 {rc}_ALU_{i}_G (.F({g}), .I0({pins['A']}), .I1({pins['B']}));\n"
                           f"defparam {rc}_ALU_{i}_G.INIT = 4'h{init & 0xf:x};\n"
                           f"assign {wire(f'{rc}_F{i}')} = {p} ^ {cin};\n"
                           f"assign {cout} = {p} ? {cin} : {g};")
    if out:
        i = src.rindex('endmodule')
        src = src[:i] + '\n'.join(out) + '\n' + src[i:]
    open(path, 'w').write(src)

def fix_diff_ios(path):
    """差動の IO かどうかをヒューズで調べてから、gate の差動の IO の形をそろえる。
    gowin_unpack は差動の設定を経験則で見分けるので、規格によっては、差動の入力が普通の IBUF 2 個や差動の出力に、
    ELVDS の出力が普通の IOBUF 2 個に見える。ヒューズの場所は DB の属性の組の行から求める。"""
    if not (in_bufs or diffs or plain_outs):
        return
    db = load_db()
    from apycula import attrids, chipdb
    from apycula.bslib import read_bitstream
    tiles = chipdb.tile_bitmap(db, read_bitstream(a.fs)[0], empty=True)
    info = db.rev_logicinfo('IOB')
    def fuses_on(name, x, y, bel, attrs):
        want = {(attrids.iob_attrids[k], attrids.iob_attrvals[v]) for k, v in attrs.items()}
        # GW5A 系は IOB のヒューズが別のタイルにある（gowin_pack の get_iob_fuses）
        off = getattr(db[y, x].bels.get(bel), 'fuse_cell_offset', None)
        if off:
            x, y = x + off[1], y + off[0]
        if a.family == 'GW5A-25A' and (x, y, bel) == (91, 2, 'IOBB'):
            bel = 'IOBA'
        rows = [f for k, f in db.longval[db[y, x].ttyp][bel].items()
                if all(i >= 0 for i in k) and {tuple(info[i]) for i in k if i} == want]
        if len(rows) != 1 or not rows[0]:
            sys.exit(f'{name}: 差動の設定のヒューズが DB で決まらない')
        return {bool(tiles[y, x][r][c]) for r, c in rows[0]}
    receiver = {'IO_TYPE': 'LVDS25', 'PADDI': 'PADDI'}   # 差動の受信回路（P・N の両方）
    driver = {'IO_TYPE': 'LVCMOS_D', 'ODMUX': 'TRIMUX'}  # ELVDS の出力の N 側（P 側の反転を出す）
    for name, x, y, bel, diff in in_bufs:
        if fuses_on(name, x, y, bel, receiver) != {diff}:
            sys.exit(f'{name}（X{x}Y{y}/{bel}）: 差動の入力{"なのに" if diff else "でないのに"}、受信回路のヒューズが'
                     f'{"立っていない" if diff else "立っている"}')
        if diff and bel == 'IOBB' and fuses_on(name, x, y, bel, driver) != {False}:
            sys.exit(f'{name}（X{x}Y{y}/{bel}）: 入力なのに、差動の出力のヒューズが立っている')
    outs = [(f'R{y+1}C{x+1}', x, y, True) for (x, y) in diff_io if diffs[f'R{y+1}C{x+1}'][0].startswith('ELVDS')]
    if a.family.startswith('GW5A'):
        # GW5A の DB には ELVDS の N 側の設定（LVCMOS_D）がない。GW5A の差動出力はまだ確かめていない
        if outs:
            sys.exit('GW5A の差動出力の検査は未対応')
    checked = [] if a.family.startswith('GW5A') else plain_outs
    for name, x, y, diff in outs + checked:
        if fuses_on(name, x, y, 'IOBB', driver) != {diff}:
            sys.exit(f'{name}（X{x}Y{y}/IOBB）: ELVDS の出力{"なのに" if diff else "でないのに"}、N 側の差動の出力のヒューズが'
                     f'{"立っていない" if diff else "立っている"}')
    src = open(path).read()
    inst = r'^(?:[ET]LVDS_)?(?:IBUF|OBUF|TBUF|IOBUF)\s+%s_\w+_%s\s*\((.*?)\);\n?'
    for x, y in diff_in:
        rc = f'R{y+1}C{x+1}'
        src, n = re.subn(inst % (rc, '[AB]'), '', src, flags=re.M | re.S)
        if not n:
            sys.exit(f'gate に IO {rc} がない')
        src = re.sub(rf'\b{rc}_(?:IB|OB|IOB)A\b|\b{rc}_(?:O|IO)B\b', f'{rc}_IB', src)
        src = re.sub(rf'\b{rc}_(?:O|IO)A\b', f'{rc}_IA', src)
        src = re.sub(rf'^(?:inout|output)\s+({rc}_I[AB]);', r'input \1;', src, flags=re.M)
        w = f'{rc}_{db[y, x].bels["IOBA"].portmap["O"]}' + ('_IOL' if (x, y) in diff_in_iol else '')
        i = src.rindex('endmodule')
        src = src[:i] + f'assign {w} = {rc}_IA;\n' + src[i:]
    for rc, x, y, _ in outs:
        ms = [re.search(r'^(?:OBUF|IOBUF)\s+%s_\w+_%s\s*\((.*?)\);' % (rc, ab), src, re.M | re.S) for ab in 'AB']
        if all(ms):
            p, n = (dict(re.findall(r'\.(\w+)\((\S+?)\)', m[1])) for m in ms)
            new = f'ELVDS_OBUF {rc}_ELVDS_OBUF_A (\n.I({p["I"]}),\n.O({p.get("IO") or p["O"]}),\n.OB({n.get("IO") or n["O"]})\n);'
            src = src.replace(ms[1][0], '').replace(ms[0][0], new)
    open(path, 'w').write(src)

def add_io_ffs(path):
    """IO の中の FF（出力レジスタ）を、ヒューズから読み取って gate に足す。"""
    db = load_db()
    from apycula import chipdb
    from apycula.bslib import read_bitstream
    src = open(path).read()
    open(path, 'w').write(io_ff.insert_gate(src, db, chipdb.tile_bitmap(db, read_bitstream(a.fs)[0], empty=True)))

def fix_default_pips(path):
    """ヒューズがすべて 0 のとき定数につながるワイヤ（W270 と VCC など）を、gowin_unpack は駆動元なしのままにする。
    使われているワイヤについて、ビットストリームのヒューズが本当にすべて 0 であることを確かめて、定数から駆動する。"""
    src = open(path).read()
    driven = set(re.findall(r'^assign\s+`?(\S+)\s*=', src, re.M))
    used = set(re.findall(r'\bR\d+C\d+_\w+', src))
    db = load_db()
    from apycula import chipdb
    from apycula.bslib import read_bitstream
    tiles = chipdb.tile_bitmap(db, read_bitstream(a.fs)[0], empty=True)
    out = []
    for (r, c), tile in tiles.items():
        for dest, srcs in db[r, c].pips.items():
            const = [k for k, bits in srcs.items() if not bits and k in ('VCC', 'VSS')]
            if not const:
                continue
            w = chipdb.wire2global(r + 1, c + 1, db, dest)
            if w in used and w not in driven and not any(tile[y][x] for y, x in set().union(*srcs.values())):
                out.append(f'assign {w} = 1\'b{int(const[0] == "VCC")};')
    i = src.rindex('endmodule')
    open(path, 'w').write(src[:i] + '\n'.join(out) + '\n' + src[i:])

def fix_alonenode_pips(path):
    """PIP のヒューズに alonenode のヒューズ（行き先がほかの入力につながっていないときに立てるもの）が重なると、立っている
    ビットがどの入力の表とも一致しなくなり、gowin_unpack はその行き先を駆動元なしのままにする（GW2A の SEL7 と W242 など）。
    駆動されていない行き先について、入力ごとに「PIP のヒューズ + その入力で立つ alonenode のヒューズ」を作り、ビットストリームと
    ちょうど 1 つが一致すれば、その入力から駆動する。"""
    src = open(path).read()
    driven = set(re.findall(r'^assign\s+`?(\S+)\s*=', src, re.M))
    used = set(re.findall(r'\bR\d+C\d+_\w+', src))
    db = load_db()
    from apycula import chipdb
    from apycula.bslib import read_bitstream
    tiles = chipdb.tile_bitmap(db, read_bitstream(a.fs)[0], empty=True)
    out = []
    for (r, c), tile in tiles.items():
        td = db[r, c]
        for dest, alone in td.alonenode.items():
            srcs = td.pips.get(dest)
            if not srcs:
                continue
            w = chipdb.wire2global(r + 1, c + 1, db, dest)
            if w not in used or w in driven:
                continue
            allbits = set().union(*srcs.values(), *(b for _, b in alone))
            on = {(y, x) for y, x in allbits if tile[y][x]}
            hits = [k for k, bits in srcs.items()
                    if bits | set().union(*(b for ks, b in alone if k not in ks)) == on]
            if len(hits) == 1 and hits[0] not in ('VCC', 'VSS'):
                out.append(f'assign {w} = {chipdb.wire2global(r + 1, c + 1, db, hits[0])};')
    i = src.rindex('endmodule')
    open(path, 'w').write(src[:i] + '\n'.join(out) + '\n' + src[i:])

@functools.cache
def node_aliases():
    """Apicula の nodes（タイルをまたいでつながっているワイヤ）: gowin_unpack のワイヤ名 → 同じノードのワイヤ名。
    BSRAM のピンのワイヤ（R10C5_BSRAMDO6F0 など）は隣のタイルのワイヤ（R10C6_F0）と同じノードだが、
    gowin_unpack はそれらをつながない。"""
    db = load_db()
    al = {}
    for _, (_, mem) in db.nodes.items():
        names = [f'R{r+1}C{c+1}_{w}' for r, c, w in sorted(mem)]
        for n in names:
            al[n] = names
    return al

def cut_bsrams(path):
    """gate: BSRAM のインスタンスを消し、出力のワイヤ（と同じノードのワイヤ）を bsram_* から駆動し、
    入力のワイヤ（同じノードのうち駆動されているもの）を bsrami_* に出す。"""
    src = open(path).read()
    al = node_aliases()
    driven = set(re.findall(r'^assign\s+(\S+)\s*=', src, re.M))
    found = set()
    def repl(m):
        conns = dict(re.findall(r'\.(\w+)\((\S+?)\)', m[2]))
        pre = next(iter(conns.values())).split('_')[0]
        found.add(pre)
        out = []
        for pin, w in conns.items():
            names = al.get(w, [w])
            if pin.startswith('DO') and pin in bsram_outs.get(pre, ()):
                out.append(f'wire bsram_{pre}_{pin};')
                out += [f'assign {n} = bsram_{pre}_{pin};' for n in names]
            elif pin in bsram_ins.get(pre, ()):
                src_w = next((n for n in names if n in driven), w)
                out.append(f'wire bsrami_{pre}_{pin};\nassign bsrami_{pre}_{pin} = {src_w};')
        return '\n'.join(out) + '\n'
    src = re.sub(r'^BSRAM\s+(\S+)\s*\((.*?)\);', repl, src, flags=re.M | re.S)
    src = re.sub(r'^defparam\s+BSRAM_\d+\..*$', '', src, flags=re.M)
    for pre in bsram_ins:
        if pre not in found:
            sys.exit(f'gate に BSRAM {pre} がない')
    open(path, 'w').write(src)

def cut_dsps(path):
    """gate: DSP の出力ピンのワイヤ（と同じノードのワイヤ）を dsp_* から駆動し、入力ピンのワイヤ（同じノードのうち
    駆動されているもの）を dspi_* に出す。gowin_unpack は DSP のインスタンスを出さない。"""
    if not dsp_pins:
        return
    src = open(path).read()
    al = node_aliases()
    db = load_db()
    driven = set(re.findall(r'^assign\s+(\S+)\s*=', src, re.M))
    out = []
    for (pre, x, y, bel), pins in dsp_pins.items():
        if bel == 'GW_JTAG':
            j = next((v['jtag'] for v in db.extra_func.values() if 'jtag' in v), None)
            pm = {**j['inputs'], **j['outputs']} if j else JTAG_9C
        elif re.fullmatch(r'CLKDIV_\d', bel):
            # GW5A 系の CLKDIV（extra_func の 'clkdiv'）
            b = db.extra_func[(y, x)]['clkdiv']['bels'][int(bel[-1])]
            pm = {**b['inputs'], **b['outputs']}
        else:
            bels = db[y, x].bels
            pm = dict(bels[bel].portmap)
            # GW5A の ACCSEL は BEL の ACCSEL0・ACCSEL1 の両方（同じネット）。ACCSEL0 で比べる
            if 'ACCSEL0' in pm:
                pm['ACCSEL'] = pm['ACCSEL0']
            # 本ツールの BEL のピン（crates/gowin-chipdb の arch.rs と同じ）: 前置加算器と乗算器を 1 つにした BEL の、
            # 乗算器の側のピンと、MULT36X36 の下位の乗算器の符号
            if bel.startswith('PADD'):
                mul = bels[bel.replace('PADD', 'MULT').replace('T9', 'T9X9').replace('T18', 'T18X18')].portmap
                pm = {**mul, **{k: w for k, w in pm.items() if re.fullmatch(r'[ABC]\d+|ADDSUB', k)}}
            elif bel == 'MULT36X36':
                for pin, b, port in (('ZERO_ASIGN0', 'MULT18X1800', 'ASIGN'), ('ZERO_BSIGN0', 'MULT18X1800', 'BSIGN'),
                                     ('ZERO_BSIGN1', 'MULT18X1801', 'BSIGN'), ('ZERO_ASIGN1', 'MULT18X1810', 'ASIGN')):
                    pm[pin] = bels[b].portmap[port]
        for pin, d in pins:
            if pin not in pm:
                sys.exit(f'{pre} のピン {pin} のワイヤが分からない')
            w = f'R{y+1}C{x+1}_{pm[pin]}'
            names = al.get(w, [w])
            if d == 'output':
                out.append(f'wire dsp_{pre}_{pin};')
                out += [f'assign {n} = dsp_{pre}_{pin};' for n in names]
            else:
                src_w = next((n for n in names if n in driven), w)
                out.append(f'wire dspi_{pre}_{pin};\nassign dspi_{pre}_{pin} = {src_w};')
    i = src.rindex('endmodule')
    src = src[:i] + '\n'.join(out) + '\n' + src[i:]
    open(path, 'w').write(src)

def iol_inmode(row, col, ab):
    """ビットストリームで、IO ロジック ab の入力のモード（INMODE=IDDRX* など）のヒューズが立っているか。"""
    db = load_db()
    from apycula import attrids, chipdb
    from apycula.bslib import read_bitstream
    global _tiles
    if '_tiles' not in globals():
        _tiles = chipdb.tile_bitmap(db, read_bitstream(a.fs)[0], empty=True)
    t = _tiles[row, col]
    info = db.rev_logicinfo('IOLOGIC')
    an, vn = {v: k for k, v in attrids.iologic_attrids.items()}, attrids.iologic_num2val
    for k, f in db.shortval.get(db[row, col].ttyp, {}).get(f'IOLOGIC{ab}', {}).items():
        names = [f'{an.get(info[abs(i)][0])}={vn.get(info[abs(i)][1])}' for i in k if i > 0]
        if f and names and all(n.startswith('INMODE=') and n != 'INMODE=DDRENABLE' for n in names) \
                and all(t[y][x] for y, x in f):
            return True
    return False

def cut_ios(path):
    """gate: IO のシリアライザを消して、出力のワイヤを dsp_* から駆動し、入力のワイヤを dspi_* に出す。
    双方向・トライステート・差動の IO のインスタンスも消して、パッドの値・出す値・OEN に分ける。"""
    src = open(path).read()
    driven = set(re.findall(r'^assign\s+(\S+)\s*=', src, re.M))
    defs = dict(re.findall(r'^`define\s+(\S+)\s+(\S+)', src, re.M))
    found = set()
    inst = r'^%s\s+(R\d+C\d+)_\w+_([AB])\s*\((.*?)\);'
    conns = lambda body: dict(re.findall(r'\.(\w+)\((\S+?)\)', body))
    for (pre, rc, ab), (t, pins) in iol_cells.items():
        # gowin_unpack は IDDR・ODDR を IDDRC・ODDRC（CLEAR を使わない）として読み戻すことがある（公式ツールの出力でも）
        for t in [t, t + 'C'] if t in ('IDDR', 'ODDR') else [t]:
            m = re.search(r'^%s\s+%s_%s_%s\s*\((.*?)\);' % (t, rc, t, ab), src, re.M | re.S)
            if m:
                break
        r, c = map(int, re.fullmatch(r'R(\d+)C(\d+)', rc).groups())
        pm = load_db()[r - 1, c - 1].bels[f'IOLOGIC{ab}'].portmap
        if not m and t[0] == 'I' and iol_inmode(r - 1, c - 1, ab):
            # gowin_unpack は IODELAY を吸収した IDES（DDR3 の DQ など）を読み戻さない。ヒューズで入力のモードが立っているのを
            # 確かめたうえで、ピンのワイヤ（Apicula の portmap）で切る
            cn = {pin: f'{rc}_{pm[pin]}' for pin, d in pins if d == 'input' and pin in pm}
            used = None
        elif not m:
            sys.exit(f'gate に {t} {rc} {ab} がない')
        else:
            cn = conns(m[1])
            used = set(cn.values())
        if t[0] == 'I':  # 出力の番号はサイトのピンの番号で、gowin_unpack のピンの名前とは違うので、ワイヤで対応を取る
            for pin, d in pins:
                w = f'{rc}_{pm[pin]}' if pin in pm else None
                if d == 'output' and used is not None and w not in used:
                    sys.exit(f'{t} {rc} {ab} の {pin} のワイヤ {w} が gate にない')
                if d == 'output':
                    cn[f'#{pin}'] = w
        # gowin_unpack は OSER4・OSER8 の TX0 を TX90 という名前で出す
        if 'TX90' in cn and 'TX0' not in cn:
            cn['TX0'] = cn.pop('TX90')
        out = []
        for pin, d in pins:
            if t[0] == 'I' and d == 'output':
                out.append(f'wire dsp_{pre}_{pin};\nassign {cn["#" + pin]} = dsp_{pre}_{pin};')
            elif d == 'output':
                out.append(f'wire dsp_{pre}_{pin};\nassign {cn[pin]} = dsp_{pre}_{pin};')
            else:
                # 入力のワイヤが隣のタイルのワイヤと同じノードのとき（GW5A の OSER10 の D8・D9 など）、駆動されている名前を使う
                w = cn[pin]
                if w not in driven:
                    w = next((n for n in node_aliases().get(w, []) if n in driven), w)
                out.append(f'wire dspi_{pre}_{pin};\nassign dspi_{pre}_{pin} = {w};')
        if m:
            src = src[:m.start()] + '\n'.join(out) + src[m.end():]
        else:
            i = src.rindex('endmodule')
            src = src[:i] + '\n'.join(out) + '\n' + src[i:]
        src = re.sub(r'^defparam\s+%s_%s_%s\..*$' % (rc, t, ab), '', src, flags=re.M)
    def tri(m):
        pre = f'{m[1]}_IOB{m[2]}'
        if pre not in tris:
            return m[0]
        found.add(pre)
        cn = conns(m[3])
        out = [f'wire iobo_{pre}_OEN;\nassign iobo_{pre}_OEN = {cn["OEN"]};']
        if tris[pre][0] == 'IOBUF':
            out.append(f'wire iobo_{pre}_I;\nassign iobo_{pre}_I = {cn["I"]};\nassign {cn["O"]} = {cn["IO"]};')
        else:
            out.append(f'assign {cn.get("IO") or cn["O"]} = {cn["I"]};')
        renames.append(((cn.get('IO') or cn['O']), tris[pre][1]))
        return '\n'.join(out)
    src = re.sub(inst % r'(?:IOBUF|TBUF)', tri, src, flags=re.M | re.S)
    def diff(m):
        kind, rc = m[1], m[2]
        if rc not in diffs or kind[:5] != diffs[rc][0][:5]:
            return m[0]
        found.add(rc)
        cn = conns(m[4])
        p, n = cn.get('IO') or cn['O'], cn.get('IOB') or cn['OB']
        renames.append((p, diffs[rc][1])); renames.append((n, diffs[rc][2]))
        return f'assign {p} = {cn["I"]};\nassign {n} = ~{cn["I"]};'
    src = re.sub(r'^((?:ELVDS|TLVDS)_(?:OBUF|TBUF|IOBUF))\s+(R\d+C\d+)_\w+_([AB])\s*\((.*?)\);', diff, src, flags=re.M | re.S)
    for pre in [*tris, *diffs]:
        if pre not in found:
            sys.exit(f'gate に IO {pre} がない')
    dirs = {w: ('input' if n in [v[1] for v in tris.values() if v[0] == 'IOBUF'] else 'output') for w, n in renames}
    src = re.sub(r'^inout\s+(\S+);', lambda m: f'{dirs.get(m[1], "inout")} {m[1]};', src, flags=re.M)
    open(path, 'w').write(src)

def cut_plls(path):
    """gate: rPLL のインスタンスを消し、出力のワイヤを pll_* から駆動する。分周比が gold と同じかも調べる。"""
    src = open(path).read()
    defs = dict(re.findall(r'^`define\s+(\S+)\s+(\S+)', src, re.M))
    used = set(re.findall(r'\bR\d+C\d+_\w+', src))
    driven = set(re.findall(r'^assign\s+`?(\S+)\s*=', src, re.M))
    found = set()
    pinless = []
    def from_db(pre):
        """gold の位置の BEL のピンを Apicula の DB から補う。"""
        r, c = map(int, re.fullmatch(r'R(\d+)C(\d+)', pre).groups())
        out = []
        for p, w in load_db()[r - 1, c - 1].bels['RPLLA'].portmap.items():
            # 同じノードのワイヤのうち、使われているもの
            names = sorted(n for n in {f'{pre}_{w}', *node_aliases().get(f'{pre}_{w}', [])} if n in used)
            if p in PLL_OUTS:  # `define の別名は元のワイヤに任せる
                out.append(f'wire pll_{pre}_{p};')
                out += [f'assign {n} = pll_{pre}_{p};' for n in names if n not in defs]
            elif p in pll_ins[pre]:
                w = next((n for n in names if n in driven), f'{pre}_{w}')
                out.append(f'wire plli_{pre}_{p};\nassign plli_{pre}_{p} = {"`" + w if w in defs else w};')
        return '\n'.join(out) + '\n'
    def repl(m):
        body = m[2]
        conns = dict(re.findall(r'\.(\w+)\((\S+?)\)', body))
        if not conns:
            # GW2A などで主セルのヒューズがすべて 0 だと、gowin_unpack はピンのない rPLL を出す（名前から位置は分からない）。
            # ピンのある PLL で見つからなかった gold の PLL に、同じ数だけ割り当てる（分周比のうち読み戻せないものは調べない）
            pinless.append(m[1])
            return ''
        pre = next((w.split('_')[0] for w in conns.values()), None)
        found.add(pre)
        out = []
        for port in PLL_OUTS:
            if port in conns:
                w = conns[port]
                out.append(f'wire pll_{pre}_{port};\nassign {"`" + w if w in defs else w} = pll_{pre}_{port};')
        for port in sorted(pll_ins.get(pre, ())):
            # 使っていない機能のピンは、gowin_unpack がインスタンスから外すことがある
            r, c = map(int, re.fullmatch(r'R(\d+)C(\d+)', pre).groups())
            w = conns.get(port) or f'{pre}_{load_db()[r - 1, c - 1].bels["RPLLA"].portmap[port]}'
            w = next((n for n in node_aliases().get(w, [w]) if n in driven), w)
            out.append(f'wire plli_{pre}_{port};\nassign plli_{pre}_{port} = {"`" + w if w in defs else w};')
        return '\n'.join(out) + '\n'
    src = re.sub(r'^rPLL\s+(\S+)\s*\((.*?)\);', repl, src, flags=re.M | re.S)
    rest = [pre for pre in pll_params if pre not in found]
    if len(rest) != len(pinless):
        sys.exit(f'gate に PLL {", ".join(rest)} がない（ピンのない rPLL {len(pinless)} 個）')
    i = src.rindex('endmodule')
    src = src[:i] + ''.join(from_db(pre) for pre in rest) + src[i:]
    found.update(rest)
    # 分周比（gowin_unpack が読み戻した値）
    dp = {k: v for k, v in re.findall(r'^defparam\s+PLL_\d+\.(\w+)\s*=\s*(\S+?);', src, re.M)}
    for pre, gp in pll_params.items():
        for k, d in (('IDIV_SEL', 0), ('FBDIV_SEL', 0), ('ODIV_SEL', 8)):
            v = gp.get(k, d)
            v = int(v, 2) if isinstance(v, str) else int(v)
            if len(pll_params) == 1 and k in dp and int(dp[k]) != v:
                sys.exit(f'PLL {pre} の {k}: gold {v}、ビットストリーム {dp[k]}')
    src = re.sub(r'^defparam\s+PLL_\d+\..*$', '', src, flags=re.M)
    open(path, 'w').write(src)

# FF: 両側で 1 対 1 に対応しているので、FF で切って組合せ論理だけを比べる。出力 Q は入力ポート ffq_{番号}、
# 入力 D・CE（ないときは 1）・セット／リセット（ないときは 0）は出力ポート ffi_{番号}_* にする。種類も比べる
SR_PINS = ('SET', 'RESET', 'PRESET', 'CLEAR')
ff_types = {}  # 名前 → E を除いた種類
ff_init = {}   # IO の中に入れた FF の名前 → 初期値（セット・プリセットの種類なら 1）
gnd_bits = {'0'} | {b for c in gold['cells'].values() if c['type'] in ('GND', 'GOWIN_GND') for bs in c['connections'].values() for b in bs}
def ff_pins(conn):
    sr = next((conn[p] for p in SR_PINS if p in conn), None)
    return {'D': conn.get('D'), 'CE': conn.get('CE'), 'SR': sr}
for cname, n in ffnames.items():
    c = gold['cells'].pop(cname, None)
    if c is None:
        sys.exit(f'FF {cname} が gold にない')
    conn = {k: v for k, v in c['connections'].items() if v}
    ff_types[n] = re.sub('E$', '', c['type'])
    if cname in io_ffs:
        ff_init[n] = ff_types[n][-1] in 'SP'
        if any(conn.get(p, [None])[0] in gnd_bits for p in SR_PINS):
            # 効かないセット／リセットは、IO の中に入れるときに外している（初期値は ff_init で比べる）
            ff_types[n] = re.sub('[SRPC]$', '', ff_types[n])
    if 'Q' in conn:
        gold['ports'][n] = {'direction': 'input', 'bits': conn['Q']}
    for k, v in ff_pins(conn).items():
        gold['ports'][f'ffi_{n}_{k}'] = {'direction': 'output', 'bits': v or ['1' if k == 'CE' else '0']}
extra = [n for n, c in gold['cells'].items() if c['type'].startswith('DFF')]
if extra:
    sys.exit(f'配置されていない FF がある: {extra[:5]}')

def cut_ffs(path):
    """gate: FF を消して、Q のワイヤを ffq_* から駆動し、D・CE・セット／リセットを ffi_* に出す。"""
    src = open(path).read()
    found = set()
    def repl(m):
        n = gate_ffs.get((m[2], m[3]))
        if n is None:
            return ''  # 対応する FF がない（出力を使うところがあれば、駆動元のないワイヤになって等価にならない）
        found.add(n)
        cn = dict(re.findall(r'\.(\w+)\(([^)]*)\)', m[4]))
        t, want = re.sub('E$', '', m[1]), ff_types[n]
        if n in ff_init and ff_init[n] != (t[-1] in 'SP'):
            sys.exit(f'IO の中の FF {m[2]} {m[3]} の初期値が違う: ビットストリーム {m[1]}')
        # セット／リセットを使わない FF は、gate ではセット／リセットが無効の DFFS・DFFR になっていることがある
        unused = lambda t, v: re.sub('[SRPC]$', '', t) if v in (None, "1'b0") else t
        if unused(t, ff_pins(cn)['SR']) != unused(want, None if want in ('DFF', 'DFFN') else ''):
            sys.exit(f'FF {m[2]} の {m[3]} 番の種類: gold {want}、ビットストリーム {m[1]}')
        out = [f'wire {n};\nassign {cn["Q"]} = {n};']
        for k, v in ff_pins(cn).items():
            out.append(f'wire ffi_{n}_{k};\nassign ffi_{n}_{k} = {v or ("1" if k == "CE" else "0")};')
        return '\n'.join(out)
    src = re.sub(r'^(DFF\w*)\s+(R\d+C\d+)_\w+_(\d+|I[OI][AB])\s*\((.*?)\);', repl, src, flags=re.M | re.S)
    miss = [k for k, n in gate_ffs.items() if n not in found]
    if miss:
        sys.exit(f'gate に FF がない: {miss[:5]}')
    open(path, 'w').write(src)

def cut_luts(path):
    """LUT の出力でも切る（深い組合せ回路を SAT で解かずに済むように）。LUT の出力 F を、両側で同じ名前の入力ポート lutq_*
    から駆動し、LUT の計算した値を出力ポート lutf_* に出す。両側にある LUT だけを切る（定数の LUT は、gowin_unpack が
    LUT にせず定数を代入するので切らない）。切った点の値が自由でも両側の関数が同じことを示すので、切らないときより厳しい。"""
    src = open(path).read()
    newbit = max([b for c in gold['cells'].values() for bs in c['connections'].values() for b in bs if isinstance(b, int)]
                 + [b for p in gold['ports'].values() for b in p['bits'] if isinstance(b, int)] + [1]) + 1
    names = {}
    insts = set(re.findall(r'^LUT4\s+(R\d+C\d+_LUT4_\d+)\s*\(', src, re.M))
    for cname, c in pnr['cells'].items():
        # 配置で IO ロジックに吸収した反転の LUT（io_ff.restore で戻したもの。IO の外の FF のために残ったものも）は切らない
        # （gate では IO ロジックの中の反転なので、切ると IO の中の FF の側が合わない）
        if not re.fullmatch(r'LUT\d', c['type']) or cname not in gold['cells'] or cname in io_ff.ABSORBED:
            continue
        x, y, bel = xy(c)
        inst = f'R{y+1}C{x+1}_LUT4_{bel[3:]}'
        conn = gold['cells'][cname]['connections']
        if inst not in insts or not conn.get('F'):
            continue
        n = names[inst] = f'{len(names)}'
        gold['ports'][f'lutq_{n}'] = {'direction': 'input', 'bits': conn['F']}
        gold['ports'][f'lutf_{n}'] = {'direction': 'output', 'bits': [newbit]}
        conn['F'] = [newbit]
        newbit += 1
    def repl(m):
        n = names.get(m[1])
        if n is None:
            return m[0]
        f = re.search(r'\.F\((\S+?)\)', m[2])[1]
        return (f'wire lutq_{n}, lutf_{n};\nassign {f} = lutq_{n};\n'
                f'LUT4 {m[1]} ({m[2].replace(f".F({f})", f".F(lutf_{n})")});')
    src = re.sub(r'^LUT4\s+(\S+)\s*\((.*?)\);', repl, src, flags=re.M | re.S)
    open(path, 'w').write(src)
    return bool(names)

# 長配線（LW。crates/gowin-chipdb/src/lw.rs）: 入口の CLK2 → 中心のコード（1 から数えた (行, 列) → コード）
LW_ENTRIES = [(19, 30, 154), (28, 30, 155), (19, 27, 156), (28, 27, 157), (37, 30, 158), (37, 27, 159), (46, 30, 160),
              (46, 27, 161), (1, 31, 162), (26, 56, 163), (26, 1, 164), (1, 26, 165), (55, 31, 166), (33, 56, 167),
              (55, 26, 168), (33, 1, 169)]

def lw_spines():
    """(トラック, 区間の上の端の行, 左か, タイルの (行, 列), 先, 元)。0 から数える。"""
    out = []
    for k in range(8):
        for row, y, src, left, right in [(0, 0, 'LWT', f'LWSPINETR{k}', f'LWSPINEBL{k}'),
                                        (18, 17, 'LWT', f'LWSPINEB1R{k}', f'UNK{1049 + k}'),
                                        (36, 36, 'LWB', f'UNK{1073 + k}', f'UNK{1081 + k}')]:
            for l, dest in ((True, left), (False, right)):
                out.append((k, row, l, (y, 27), dest, f'{src}{k}'))
    return out

def lw_segments(db):
    """分割長配線の区間（Apicula の segments と、Apicula が消した GW2A-18 の下の帯。msgpack.rs の add_missing_segments）。
    (上の端の行, 列, 番号) → (min_x, min_y, max_x, max_y, top_wire)"""
    segs = {k: (v['min_x'], v['min_y'], v['max_x'], v['max_y'], v['top_wire']) for k, v in db.segments.items()}
    if a.family in ('GW2A-18', 'GW2A-18C'):
        tap_start = [3, 2, 1, 0]
        for x in range(db.cols):
            min_x, max_x = (x - 1 if x > 3 else 0), min(x + 2, db.cols - 1)
            if db.cols - 1 - max_x == 1:
                max_x = db.cols - 1
            for i, top in ((tap_start[x % 4], 'LT00'), (tap_start[x % 4] + 4, 'LT10')):
                segs.setdefault((36, x, i), (min_x, 37, max_x, 54, top))
    return segs

def fix_lw(path):
    """gowin_unpack は LW の網と分割長配線の区間のつながりを出さず、LW のスパインのビット（0 でつながる）を逆に読む。
    スパインの PIP をヒューズから読み直し、入口 → 中心、中心 → スパインのタイル、スパイン → 区間の上の端のタップ、
    区間の上の端 → 各行の LT01・LT04、各行の LBO → 列ごとの LB をつなぐ（使われていて、駆動元のないワイヤだけ）。"""
    if a.family not in ('GW2A-18', 'GW2A-18C'):
        return
    src = open(path).read()
    db = load_db()
    from apycula import chipdb
    from apycula.bslib import read_bitstream
    tiles = chipdb.tile_bitmap(db, read_bitstream(a.fs)[0], empty=True)
    used_sp = []
    for sp in lw_spines():
        k, row, left, (y, x), dest, s = sp
        t = db[y, x]
        bits = (t.clock_pips.get(dest) or t.pips.get(dest) or {}).get(s)
        if bits is None:
            sys.exit(f'LW のスパイン R{y+1}C{x+1} {dest} ← {s} が DB にない')
        src = src.replace(f'assign R{y+1}C{x+1}_{dest} = R{y+1}C{x+1}_{s};\n', '')
        if not any(tiles[(y, x)][r][c] for r, c in bits):
            used_sp.append(sp)
    driven = set(re.findall(r'^assign\s+`?(\S+)\s*=', src, re.M))
    used = set(re.findall(r'\bR\d+C\d+_\w+', src))
    out = []
    def group(names):
        """同じノードのワイヤ: 駆動されているもの 1 本から、使われている残りを駆動する。"""
        d = [n for n in names if n in driven]
        if len(d) != 1:
            return
        for n in names:
            if n != d[0] and n in used and n not in driven:
                out.append(f'assign {n} = {d[0]};')
                driven.add(n)
    for r, c, code in LW_ENTRIES:
        group([f'R{r}C{c}_CLK2'] + [f'R28C{cc}_UNK{code}' for cc in range(27, 31)])
    # スパインの PIP（使うもの）を先に足す。その元（スパインのタイルの LWTk・LWBk）も使われているワイヤに数える
    for k, row, left, (y, x), dest, s in used_sp:
        d = f'R{y+1}C{x+1}_{dest}'
        out.append(f'assign {d} = R{y+1}C{x+1}_{s};')
        driven.add(d)
        used.update([d, f'R{y+1}C{x+1}_{s}'])
    for k in range(8):
        group([f'R28C{27 if k == 7 else 28}_LWT{k}', f'R1C28_LWT{k}', f'R18C28_LWT{k}'])
        group([f'R28C{30 if k == 7 else 29}_LWB{k}', f'R37C28_LWB{k}'])
    segs = lw_segments(db)
    for k, row, left, (y, x), dest, s in used_sp:
        d = f'R{y+1}C{x+1}_{dest}'
        tap = 'SS00' if k < 4 else 'SS40'
        group([d] + [f'R{row+1}C{sx+1}_{tap}' for (tr, sx, i) in segs if i == k and tr == row and (sx <= 27) == left])
    for (tr, sx, i), (min_x, min_y, max_x, max_y, top) in segs.items():
        lt = f'LT0{1 + (i // 4) * 3}'
        group([f'R{tr+1}C{sx+1}_{top}'] + [f'R{yy+1}C{sx+1}_{lt}' for yy in range(min_y, max_y + 1)])
        for yy in range(min_y, max_y + 1):
            group([f'R{yy+1}C{sx+1}_LBO{i // 4}'] + [f'R{yy+1}C{xx+1}_LB{i}1' for xx in range(min_x, max_x + 1)])
    i = src.rindex('endmodule')
    open(path, 'w').write(src[:i] + '\n'.join(out) + '\n' + src[i:])


def fix_undriven(path):
    """gowin_unpack は、使っていない CE・LSR のワイヤ（ヒューズで常に有効・無効になっている）も FF につなぐ。
    どこからも駆動されないそれらのワイヤを、CE は 1、SET/RESET/CLEAR/PRESET は 0 に置き換える。"""
    src = open(path).read()
    driven = set(re.findall(r'^assign\s+(\S+)\s*=', src, re.M))
    driven |= set(re.findall(r'\.(?:F|Q|O|SUM|COUT|OF)\((\S+?)\)', src))
    driven |= set(re.findall(r'^input\s+(\S+);', src, re.M))
    al = node_aliases()
    def repl(m):
        port, net = m[1], m[2]
        if net in driven:
            return m[0]
        # 隣のタイルのワイヤと同じノード（GW5A の IO ロジックの B の側の RESET = IOLOGICLSR0 など）で、そちらが駆動されている
        alias = next((n for n in al.get(net, []) if n in driven), None)
        if alias:
            return f'.{port}({alias})'
        return f'.{port}({"1\'b1" if port == "CE" else "1\'b0"})'
    src = re.sub(r'\.(CE|SET|RESET|CLEAR|PRESET)\((\S+?)\)', repl, src)
    open(path, 'w').write(src)

with tempfile.TemporaryDirectory() as td:
    if a.keep:
        os.makedirs(a.keep, exist_ok=True)
        td = a.keep
    uv = os.path.join(td, 'unpacked.v')
    subprocess.run([f'{oss}/bin/gowin_unpack', '-d', a.family, '-o', uv, a.fs], check=True,
                   stderr=subprocess.DEVNULL)
    fix_defines(uv)
    fix_dff67(uv)
    fix_gw5a_alus(uv)
    if a.family.startswith('GW5A'):
        fix_gw5a_iol_outs(uv)
    drop_pad_only(uv)
    fix_diff_ios(uv)
    add_io_ffs(uv)
    fix_default_pips(uv)
    fix_alonenode_pips(uv)
    fix_lw(uv)
    fix_undriven(uv)
    cut_ffs(uv)
    cut_plls(uv)
    cut_pllas(uv)
    cut_bsrams(uv)
    cut_ssrams(uv)
    cut_dsps(uv)
    cut_ios(uv)
    luts = cut_luts(uv)
    with open(uv) as f:
        v = f.read()
    i = v.rindex('endmodule')
    with open(uv, 'w') as f:
        f.write(v[:i] + ''.join(f'wire {n};\nassign {n} = {w};\n' for w, n in alu_i2.items()) + v[i:])
    gj = os.path.join(td, 'gold.json'); json.dump(gold_d, open(gj, 'w'))
    ren = '\n'.join(f'rename {w} {n}' for w, n in renames)
    script = f'''
read_json {gj}; hierarchy -top {a.top}; proc; splitnets -ports; rename {a.top} gold; design -stash gold
read_verilog -lib +/gowin/cells_sim.v
read_verilog {uv}; hierarchy -top top
cd top
{ren}
{'expose -input w:ffq_*; expose w:ffi_*' if ffnames else ''}
{'expose -input w:lutq_*; expose w:lutf_*' if luts else ''}
{'expose -input w:pll_*' if pll_params or any(v[3] for v in plla_sites.values()) else ''}
{'expose w:plli_*' if any(pll_ins.values()) or any(v[2] for v in plla_sites.values()) else ''}
{'expose w:alui_*' if alu_i2 else ''}
{'expose -input w:bsram_*; expose w:bsrami_*' if bsram_ins else ''}
{'expose -input w:ssram_*; expose w:ssrami_*' if ssram_ins else ''}
{'expose -input w:dsp_*; expose w:dspi_*' if dsp_pins or iol_cells else ''}
{'expose w:iobo_*' if tris else ''}
cd ..
delete -port top/w:R*C*_*
read_verilog +/gowin/cells_sim.v
hierarchy -top top; proc; flatten; opt_clean; setundef -undriven -anyseq; rename top gate; design -stash gate
read_verilog +/gowin/cells_sim.v; read_json {gj}; hierarchy -top {a.top}; proc; flatten; splitnets -ports; opt_clean; rename {a.top} gold
design -copy-from gate -as gate gate
equiv_make gold gate equiv; hierarchy -top equiv
equiv_simple -seq 1; equiv_status -assert
'''
    ys = os.path.join(td, 'run.ys'); open(ys, 'w').write(script)
    log = os.path.splitext(a.fs)[0] + '.unpack_equiv.log'
    r = subprocess.run([f'{oss}/bin/yosys', '-q', '-l', log, ys])
    if r.returncode != 0:
        sys.exit(f'等価でない（または検査に失敗）: {log}')
    print(f'等価: {a.fs}')
