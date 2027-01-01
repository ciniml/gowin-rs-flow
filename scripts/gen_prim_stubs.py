#!/usr/bin/env python3
"""lib/gowin のラッパー（veryl build が出した SV）から、Gowin のプリミティブの宣言（中身のないモジュール）を作る。

SV のプロジェクト（gowin.toml、estimate --sv）を Yosys（slang）で読むときに、プリミティブのパラメータとポートの向きを
知らせるために使う（Yosys の cells_sim.v の宣言にはパラメータの欠けたものや、GW_JTAG のようにないものがある）。
ラッパーは「本体がプリミティブのインスタンス 1 個だけ」で、パラメータとポートを同じ名前でそのままつなぐので、
つないでいるパラメータとポートの宣言をラッパーから写す。

宣言は Verilog-2005 の形（型を外す）にして、Yosys の read_verilog -lib でも slang でも読めるようにする。

  使い方: (cd lib/gowin && veryl build) && scripts/gen_prim_stubs.py lib/gowin/build/sv > crates/veryl-gowin/src/gowin_prims.v
"""
import glob
import os
import re
import sys


def split_top(s):
    """括弧の外のカンマで分ける。"""
    out, depth, cur = [], 0, ''
    for ch in s:
        if ch in '([{':
            depth += 1
        elif ch in ')]}':
            depth -= 1
        if ch == ',' and depth == 0:
            out.append(cur)
            cur = ''
        else:
            cur += ch
    if cur.strip():
        out.append(cur)
    return [x.strip() for x in out if x.strip()]


def matching(s, i):
    """s[i] の開き括弧に対応する閉じ括弧の位置。"""
    depth = 0
    for j in range(i, len(s)):
        if s[j] == '(':
            depth += 1
        elif s[j] == ')':
            depth -= 1
            if depth == 0:
                return j
    raise ValueError('括弧が閉じていない')


def strip_comments(s):
    s = re.sub(r'/\*.*?\*/', '', s, flags=re.S)
    return re.sub(r'//[^\n]*', '', s)


def decl_name(d):
    return re.findall(r'(\w+)\s*(?:=.*)?$', d.split('=')[0].strip())[-1]


# ラッパーが定数につなぐか開けておくポート（鎖の CASI・CASO など）の宣言（Yosys の cells_xtra_gw1n.v と同じ幅）
EXTRA_PORTS = {
    'CASI': 'input var logic [55-1:0] CASI',
    'CASO': 'output var logic [55-1:0] CASO',
    'ASEL': 'input var logic [2-1:0] ASEL',
    'BSEL': 'input var logic [2-1:0] BSEL',
    'SIA': 'input var logic [18-1:0] SIA',
    'SIB': 'input var logic [18-1:0] SIB',
    'SOA': 'output var logic [18-1:0] SOA',
    'SOB': 'output var logic [18-1:0] SOB',
}


def verilog_param(p):
    """SV のパラメータの宣言を Verilog-2005 の形にする（型を外す。ビット列は幅を残す）。"""
    p = re.sub(r'\s+', ' ', p.strip())
    m = re.fullmatch(r'parameter (?:string|int unsigned|int|bit|logic)\s*(\[[^\]]*\])?\s*(\w+)\s*=\s*(.*)', p)
    if not m:
        sys.exit(f'パラメータの宣言を読めない: {p}')
    rng = (m.group(1) + ' ') if m.group(1) else ''
    return f'parameter {rng}{m.group(2)} = {m.group(3)}'


def verilog_port(p):
    """SV のポートの宣言を Verilog-2005 の形にする。"""
    p = re.sub(r'\s+', ' ', p.strip())
    m = re.fullmatch(r'(input|output|inout) (?:var )?(?:logic|wire)?\s*(\[[^\]]*\])?\s*(\w+)', p)
    if not m:
        sys.exit(f'ポートの宣言を読めない: {p}')
    rng = (m.group(2) + ' ') if m.group(2) else ''
    return f'{m.group(1)} {rng}{m.group(3)}'


# ファミリーでポートの違うプリミティブ（GW5A の IODELAY は SETN がなく DLYSTEP[7:0] がある）。宣言を作らず、
# ファミリーごとに分けてある Yosys のセルのライブラリの宣言（gowin_prims_yosys.v）を使う
PER_FAMILY = {'IODELAY'}


def main():
    src = sys.argv[1]
    stubs = {}
    for f in sorted(glob.glob(os.path.join(src, '*.sv'))):
        text = strip_comments(open(f).read())
        for m in re.finditer(r'\bmodule\s+(\w+)\s*', text):
            pos = m.end()
            params = []
            if text[pos] == '#':
                i = text.index('(', pos)
                j = matching(text, i)
                params = split_top(text[i + 1:j])
                pos = j + 1
            i = text.index('(', pos)
            j = matching(text, i)
            ports = split_top(text[i + 1:j])
            body = text[j + 1:text.index('endmodule', j)]
            # 本体のプリミティブのインスタンス（gowin_ で始まるものは別のラッパー）
            inst = re.search(r'\b(\w+)\s*(#\s*\(|\w+\s*\()', body)
            if not inst or inst.group(1).startswith('gowin_') or inst.group(1) in ('assign', 'always_comb', 'always_ff'):
                continue
            prim = inst.group(1)
            k = inst.start(2)
            pmap = []
            if body[k] == '#':
                a = body.index('(', k)
                b = matching(body, a)
                pmap = split_top(body[a + 1:b])
                k = b + 1
            a = body.index('(', k)
            b = matching(body, a)
            cmap = split_top(body[a + 1:b])
            pdecl = {decl_name(p): p for p in params}
            portdecl = {decl_name(p): p for p in ports}
            out_p, out_c = [], []
            for x in pmap:
                mm = re.fullmatch(r'\.(\w+)\s*\(\s*(\w+)\s*\)', x)
                if not mm or mm.group(1) != mm.group(2) or mm.group(1) not in pdecl:
                    sys.exit(f'{f}: {prim} のパラメータ {x} はそのままつないでいない')
                out_p.append(pdecl[mm.group(1)])
            for x in cmap:
                mm = re.fullmatch(r'\.(\w+)\s*\(\s*(\w*)\s*\)', x)
                if mm and mm.group(1) != mm.group(2) and mm.group(1) in EXTRA_PORTS:
                    out_c.append(EXTRA_PORTS[mm.group(1)])
                    continue
                if not mm or mm.group(1) != mm.group(2) or mm.group(1) not in portdecl:
                    sys.exit(f'{f}: {prim} のポート {x} はそのままつないでいない')
                out_c.append(portdecl[mm.group(1)])
            if prim in stubs or prim in PER_FAMILY:
                continue
            out_p = [verilog_param(p) for p in out_p]
            out_c = [verilog_port(p) for p in out_c]
            s = f'module {prim}'
            if out_p:
                s += ' #(\n' + ',\n'.join('    ' + re.sub(r'\s+', ' ', p) for p in out_p) + '\n)'
            s += ' (\n' + ',\n'.join('    ' + re.sub(r'\s+', ' ', p) for p in out_c) + '\n);\nendmodule\n'
            stubs[prim] = s
    print('// Gowin のプリミティブの宣言（中身なし）。scripts/gen_prim_stubs.py で lib/gowin のラッパーから作った。手で直さない。')
    print('// SV のプロジェクトを Yosys で読むときに、パラメータとポートの向きを知らせるために使う（crates/veryl-gowin/src/svfront.rs）。')
    for p in sorted(stubs):
        print()
        print(stubs[p], end='')


if __name__ == '__main__':
    main()
