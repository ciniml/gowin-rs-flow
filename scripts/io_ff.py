"""IO の中に入れた FF（pnr.json の種別 OREG_DFF*・IREG_DFF*、BEL は IOLOGIC{A,B}O・IOLOGIC{A,B}I）を、等価性の検査で
普通の FF として扱うための関数。"""
import re

PINS = {'A': ('CLK0', 'CE0', 'LSR0'), 'B': ('CLK1', 'CE1', 'LSR1')}
ABSORBED = set()

def restore(m):
    """pnr.json のモジュールの OREG_*・IREG_* を DFF* に戻し、パッキングで外した Q からパッドのバッファの I へ（出力）、
    パッドのバッファの O から D へ（入力）のネットを、配置された場所（同じ IO のバッファ）に従ってつなぐ。
    BEL は出力なら DFFIO{A,B}、入力なら DFFII{A,B} とする。"""
    new = max([b for c in m['cells'].values() for bs in c['connections'].values() for b in bs if isinstance(b, int)] + [1]) + 1
    new = restore_inv(m, new)
    at = {c['attributes'].get('NEXTPNR_BEL'): n for n, c in m['cells'].items() if c['type'] in ('IBUF', 'OBUF', 'TBUF', 'IOBUF')}
    for n, c in m['cells'].items():
        out = c['type'].startswith('OREG_')
        if not out and not c['type'].startswith('IREG_'):
            continue
        g = re.fullmatch(r'(X\d+Y\d+)/IOLOGIC([AB])([OI])', c['attributes']['NEXTPNR_BEL'])
        buf = m['cells'].get(at.get(g and f'{g[1]}/IOB{g[2]}'))
        c['type'] = c['type'][5:]
        c['attributes']['NEXTPNR_BEL'] = f'{g[1]}/DFFI{g[3]}{g[2]}'
        if out:
            if buf is None or buf['type'] == 'IBUF' or buf['connections'].get('I') or c['connections'].get('Q'):
                raise SystemExit(f'{n}: IO の中の FF と同じ場所に、入力の空いた出力バッファがない')
            c['connections']['Q'] = buf['connections']['I'] = [new]
            c['port_directions']['Q'], buf['port_directions']['I'] = 'output', 'input'
            new += 1
        else:
            if buf is None or buf['type'] not in ('IBUF', 'IOBUF') or c['connections'].get('D'):
                raise SystemExit(f'{n}: IO の中の入力の FF と同じ場所に、入力のバッファがない')
            if not buf['connections'].get('O'):
                buf['connections']['O'], buf['port_directions']['O'] = [new], 'output'
                new += 1
            c['connections']['D'], c['port_directions']['D'] = buf['connections']['O'], 'input'

def restore_inv(m, new):
    """配置で IO ロジックに吸収した反転の LUT（パラメータ <ポート>_INV に LUT の名前）を戻す。消えていれば同じ名前の LUT1 を
    作り直し、残っていれば（IO の外の FF も使う）その出力につなぐ。吸収した LUT の名前は ABSORBED に入れる（gate では IO ロジックの
    中の反転なので、等価性の検査でこの LUT の出力は切らない）。戻り値は次の空きのネットの番号。"""
    for n, c in list(m['cells'].items()):
        for k in [k for k in c['parameters'] if k.endswith('_INV')]:
            p, lut = k[:-4], c['parameters'].pop(k)
            if not c['connections'].get(p):
                raise SystemExit(f'{n}: 反転を吸収した {p} がつながっていない')
            ABSORBED.add(lut)
            if lut not in m['cells']:
                m['cells'][lut] = {'hide_name': 0, 'type': 'LUT1', 'parameters': {'INIT': '01'}, 'attributes': {},
                                   'port_directions': {'I0': 'input', 'F': 'output'},
                                   'connections': {'I0': c['connections'][p], 'F': [new]}}
                new += 1
            c['connections'][p] = m['cells'][lut]['connections']['F']
        if c['type'] in ('TBUF', 'IOBUF') and c['parameters'].get('NET_OEN') == 'INV':
            c['parameters']['NET_OEN'] = 'NET'
    return new

def insert_gate(src, db, tiles):
    """gowin_unpack は IO の中の FF を読み戻さないので、ヒューズから種類を決めて FF のインスタンスを足す（pnr.json は見ない）。
    インスタンスの名前は R{行}C{列}_{種類}_I{O|I}{A|B}（出力・入力）。"""
    from apycula import attrids
    info = db.rev_logicinfo('IOLOGIC')
    an, vn = {v: k for k, v in attrids.iologic_attrids.items()}, attrids.iologic_num2val
    name = lambda i: ('!' if i < 0 else '') + f'{an.get(info[abs(i)][0])}={vn.get(info[abs(i)][1])}'
    tables = {}
    # GW5A 系: B の IOB の IO ロジックの設定は、IOB の fuse_cell_offset のタイル（隣）の IOLOGICB の表にあり、FF の
    # クロック・CE・セット／リセット・入力の FF の Q も、そのタイルの CLK0・CE0・LSR0・F0（ヒューズのタイル → IOB のタイル）
    b_io = {}
    for r in range(db.rows):
        for c in range(db.cols):
            off = getattr(db[r, c].bels.get('IOBB'), 'fuse_cell_offset', None)
            if off:
                b_io[(r + off[0], c + off[1])] = (r, c)
    # gowin_unpack と同じく、ノードでつながったワイヤは名前のいちばん短いものにする（GW5A の B の IOBB_C2 など）
    alias = {}
    for _, ws in db.nodes.values():
        ws = sorted(ws, key=lambda w: len(w[2]))
        for w in ws[1:]:
            alias[f'R{w[0]+1}C{w[1]+1}_{w[2]}'] = f'R{ws[0][0]+1}C{ws[0][1]+1}_{ws[0][2]}'
    wn = lambda n: alias.get(n, n)
    for (r, c), t in tiles.items():
        for ab in 'AB':
            table = db.shortval.get(db[r, c].ttyp, {}).get(f'IOLOGIC{ab}')
            if not table:
                continue
            gw5 = bool(b_io)
            if gw5 and ab == 'B' and (r, c) not in b_io:
                continue
            ir, ic = b_io[(r, c)] if gw5 and ab == 'B' else (r, c)
            rci = f'R{ir+1}C{ic+1}'  # IOB のタイル
            key = (db[r, c].ttyp, ab)
            if key not in tables:
                tables[key] = {frozenset(name(i) for i in k if i): v for k, v in table.items()}
            rows = tables[key]
            on = lambda *a: bool(rows.get(frozenset(a))) and all(t[y][x] for y, x in rows[frozenset(a)])
            any_on = lambda pre: any(all(x.startswith(pre) for x in k) and all(t[y][x] for y, x in v) for k, v in rows.items() if k and v)
            rc = f'R{r+1}C{c+1}'
            clk, ce, lsr = PINS['A' if gw5 else ab]
            bad = [a for a in ('OREG_OUTREGMODE=LATCH', 'IREG_INREGMODE=LATCH', 'GSR=DISGSR') if on(a)]
            def inv(w, what):
                # IO ロジックの中の反転（配置が反転の LUT を吸収したもの）
                nonlocal src
                v = f'inv_{rc}_{ab}_{what}'
                if f'wire {v};' not in src:
                    i = src.rindex('endmodule')
                    src = src[:i] + f'wire {v};\nassign {v} = ~{w};\n' + src[i:]
                return v
            if on('TSMUX_TS=INV'):
                # トライステートの OEN の反転（IOB の TRIMUX_PADDT=INV と同じヒューズ。gowin_unpack は読まない）
                mt = re.search(r'^(?:TBUF|IOBUF)\s+%s_\w+_%s\s*\(([^;]*?)\.OEN\((\S+?)\)' % (rci, ab), src, re.M)
                if not mt:
                    raise SystemExit(f'{rc} IO{ab} で OEN を反転しているのに、トライステートのバッファがない')
                v = inv(mt[2], 'OEN')
                src = src[:mt.start(2)] + v + src[mt.end(2):]
            out = on('OUTMODE=OREG') and not on('OUTMODE=DDRENABLE')  # DDRENABLE: ODDR・OSER など
            inp = on('CLKIMUX=ENABLE') and not any_on('INMODE=')     # INMODE: IDDR・IDES など
            if ab == 'B':
                # 4 倍以上の IDES・OSER（DDR3 の DQ など）は A 側のものが B 側も使う
                ta = db.shortval.get(db[ir, ic].ttyp, {}).get('IOLOGICA')
                ka = (db[ir, ic].ttyp, 'A')
                if ta and ka not in tables:
                    tables[ka] = {frozenset(name(i) for i in k if i): v for k, v in ta.items()}
                ra = tables.get(ka, {})
                ti = tiles[(ir, ic)]  # A 側の表は IOB のタイルのビット
                wide = any(all(x.startswith(('INMODE=IDDRX', 'OUTMODE=ODDRX', 'INMODE=MIDDRX', 'OUTMODE=MODDRX')) and not x.endswith('X1') for x in k)
                           and all(ti[y][x] for y, x in v) for k, v in ra.items() if k and v)
                if wide:
                    out = inp = False
            if (out or inp) and bad:
                raise SystemExit(f'{rc} IO{ab} の中の FF に、想定していない設定がある: {bad}')
            for io in ('O' if out else '') + ('I' if inp else ''):
                p = 'O' if io == 'O' else 'I'
                if io == 'O' and not on('CLKOMUX=ENABLE'):
                    raise SystemExit(f'{rc} IO{ab} の中の出力の FF の CLKOMUX が無効')
                neg = on('CLKOMUX_CLK=INV', 'OREG_OUTREGMODE=FF') if io == 'O' else on('CLKIMUX_1=0', 'IREG_INREGMODE=FF')
                kind = 'DFF' + ('N' if neg else '')
                regset = on('OREG_REGSET=SET') if io == 'O' else on('IREG_REGSET=SET')
                pins = {'CLK': wn(f'{rc}_{clk}')}
                lsr_w = inv(wn(f'{rc}_{lsr}'), 'LSR') if on('LSRMUX_LSR=INV') else wn(f'{rc}_{lsr}')
                ce_w = inv(wn(f'{rc}_{ce}'), 'CE') if on('CEIOMUX_CE=INV') else wn(f'{rc}_{ce}')
                if on(f'!LSR{p}MUX_0=0'):
                    s_ = {(1, 1): 'S', (0, 1): 'R', (1, 0): 'P', (0, 0): 'C'}[regset, on('SRMODE=LSR_OVER_CE')]
                    kind += s_
                    pins[{'S': 'SET', 'R': 'RESET', 'P': 'PRESET', 'C': 'CLEAR'}[s_]] = lsr_w
                elif regset:
                    kind += 'S'  # セットは使わないが、初期値は 1
                    pins['SET'] = None
                if not on(f'CE{p}MUX_1=1'):
                    kind += 'E'
                    pins['CE'] = ce_w
                iob = db[ir, ic].bels[f'IOB{ab}'].portmap
                if io == 'O':
                    q = f'oreg_q_{rc}_{ab}'
                    pins['D'] = wn(f'{rci}_{iob["I"]}')
                    src, n = re.subn(r'^((?:[ET]LVDS_)?(?:OBUF|TBUF|IOBUF)\s+%s_\w+_%s\s*\([^;]*?\.I\()(\S+?)\)' % (rci, ab),
                                     lambda g: f'{g[1]}{q})' if g[2] == pins['D'] else g[0], src, flags=re.M)
                    if n != 1:
                        raise SystemExit(f'{rc} IO{ab} の中に FF があるのに、出力バッファがない')
                    qn = q
                    src = src[:src.rindex('endmodule')] + f'wire {q};\n' + src[src.rindex('endmodule'):]
                else:
                    # D はパッドの値（入力のバッファの O のワイヤ）、Q は A なら F0、B なら Q0（GW5A 系は B もヒューズのタイルの F0）
                    # 差動の入力は、equiv_unpack の fix_diff_ios がバッファを代入に置き換えている
                    if not (re.search(r'^(?:[ET]LVDS_)?(?:IBUF|IOBUF)\s+%s_\w+_%s\s*\(' % (rci, ab), src, re.M)
                            or re.search(r'^assign\s+%s\s*=' % wn(f'{rci}_{iob["O"]}'), src, re.M)):
                        raise SystemExit(f'{rc} IO{ab} の中に入力の FF があるのに、入力のバッファがない')
                    pins['D'] = wn(f'{rci}_{iob["O"]}')
                    qn = wn(f'{rc}_{"F0" if ab == "A" or gw5 else "Q0"}')
                body = ''.join(f'.{k}({w}),\n' if w else f".{k}(1'b0),\n" for k, w in pins.items())
                i = src.rindex('endmodule')
                src = src[:i] + f'{kind} {rci}_{kind}_I{io}{ab} (\n{body}.Q({qn})\n);\n' + src[i:]
    return src
