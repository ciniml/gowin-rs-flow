#!/usr/bin/env python3
"""veryl build の SV（gold）と、合成後のネットリスト（gate、Yosys 形式の JSON）を、ランダムな入力でシミュレーションして比べる。

  scripts/sim_compare.py <Veryl プロジェクト> <gate.json> [--top Top] [--cycles 20000] [--seed 1]
                         [--clk i_clk] [--rst i_rst_n] [--reset-once]

メモリ（BSRAM）を含む設計は Yosys の equiv_* では比べられない（BSRAM の中身の状態が gold のメモリと対応しない）ので、
この方法で調べる。BSRAM（SDPB・SP・pROM）は scripts/sim/gowin_bsram_sim.v のモデル（UG285 に合わせたもの。
同じ番地への読み書きが同時に起きると x を出す）、DSP の乗算器（MULT9X9・MULT18X18 など、GW5A の MULT12X12・MULTALU27X18・MULTADDALU12X12・MULT27X36）は scripts/sim/gowin_dsp_sim.v、
ほかのセルは Yosys の cells_sim.v を使う。シミュレータは Icarus Verilog。

- クロック（--clk）は周期 10、リセット（--rst、名前が _n で終われば負論理）は最初の 3 サイクルだけかける
  （その後もまれに 1 サイクルかける。--reset-once なら最初だけ。長い時間かけて調べる自己検査の LED を --show で見るとき）
- ほかの入力はクロックの立ち下がりで変える。半分の確率で 0〜3 の値にする（同じ番地への読み書きなどが起きやすいように）
- 出力はクロックの立ち上がりの直前に比べる。gold が x のビットは比べない。gate が x、または値が違えば不一致
"""
import argparse, atexit, json, os, re, shutil, subprocess, sys, tempfile

OSS = os.environ.get('OSS_CAD_SUITE') or os.path.dirname(os.path.dirname(shutil.which('yosys') or '/nonexistent/bin/yosys'))
HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.environ.get('GOWIN_BSRAM_MODEL') or os.path.join(HERE, 'sim', 'gowin_bsram_sim.v')  # 仮説を試すときは差し替える
DSP_MODEL = os.path.join(HERE, 'sim', 'gowin_dsp_sim.v')
JTAG_MODEL = os.path.join(HERE, 'sim', 'gowin_jtag_sim.v')  # GW_JTAG（出力は tb.jtag、入力は tb.tdo_g・tb.tdo_t へ）
RPLL_MODEL = os.path.join(HERE, 'sim', 'gowin_rpll_sim.v')  # rPLL（クロックの素通し）
JTAG_BB = os.path.join(HERE, 'sim', 'gw_jtag_bb.v')  # Yosys で読む GW_JTAG の箱（JTAG_MODEL は Yosys が読めない SV を使う）


def sh(cmd, **kw):
    r = subprocess.run(cmd, capture_output=True, text=True, **kw)
    if r.returncode != 0:
        sys.stderr.write(r.stdout[-4000:] + r.stderr[-4000:])
        sys.exit(f'失敗: {" ".join(cmd[:3])} ...')
    return r.stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('proj')
    ap.add_argument('gate')
    ap.add_argument('--top', default='Top')
    ap.add_argument('--cycles', type=int, default=20000)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--clk', default='i_clk')
    ap.add_argument('--rst', default='i_rst_n')
    ap.add_argument('--fix', action='append', default=[], help='入力を定数にする（名前=値、何回でも）')
    ap.add_argument('--show', action='store_true', help='最後のサイクルの出力を表示する')
    ap.add_argument('--reset-once', action='store_true', help='リセットは最初の 3 サイクルだけかける')
    a = ap.parse_args()
    proj = os.path.abspath(a.proj)
    sh(['veryl', 'build'], cwd=proj)
    prefix = re.search(r'^name\s*=\s*"(.*)"', open(os.path.join(proj, 'Veryl.toml')).read(), re.M).group(1)
    T = tempfile.mkdtemp()
    if not os.environ.get("SIM_COMPARE_KEEP"):
        atexit.register(shutil.rmtree, T, True)
    else:
        print(f"作業ディレクトリ: {T}", file=sys.stderr)
    sv = []
    # SV のファイルは veryl build のファイルリスト（<名前>.f。依存するライブラリの SV も含む）から取る
    for i, line in enumerate(open(os.path.join(proj, f'{prefix}.f')).read().split()):
        src = line if os.path.isabs(line) else os.path.join(proj, line)
        txt = open(src).read().replace('parameter string ', 'parameter ')
        p = os.path.join(T, f'{i}_{os.path.basename(src)}')
        open(p, 'w').write(txt)
        sv.append(p)
    # SV の IP（[metadata.gowin] sv_sources）は gold では中身ごと読む（gate は Yosys が合成して取り込んだもの）
    import tomllib
    meta = tomllib.load(open(os.path.join(proj, 'Veryl.toml'), 'rb')).get('metadata', {}).get('gowin', {})
    sv += [os.path.join(proj, f) for f in meta.get('sv_sources', [])]
    sv.append(RPLL_MODEL)  # gold では rPLL を普通のソースとして読んで展開する（下の lib の説明）
    alltxt = ''.join(open(p).read() for p in sv)
    # 配列の localparam・break（for の）・function・構造体の代入パターン '{…} は Yosys の read_verilog が読めないので slang で読む
    use_slang = re.search(r'localparam[^=]*\[[^]=]*\] *=', alltxt) is not None or re.search(r"\bbreak\s*;|\bfunction\b|'\{", alltxt) is not None
    # slang はトップを指定しないと、つながっていないインターフェースのポートを持つモジュールをトップにしようとして止まる
    read_sv = (f'read_slang --top {prefix}_{a.top} ' if use_slang else 'read_verilog -sv ') + ' '.join(sv)
    # Yosys の cells_sim.v から、モデルと同じ名前のモジュールを除く
    cells = open(os.path.join(OSS, 'share', 'yosys', 'gowin', 'cells_sim.v')).read()
    ours = set(re.findall(r'^module\s+(\w+)', open(MODEL).read() + open(DSP_MODEL).read() + open(JTAG_MODEL).read() + open(RPLL_MODEL).read(), re.M))
    cells = re.sub(r'^module\s+(\w+)\b.*?^endmodule\s*$',
                   lambda m: '' if m.group(1) in ours else m.group(0), cells, flags=re.M | re.S)
    cells_v = os.path.join(T, 'cells_sim.v')
    open(cells_v, 'w').write(cells)

    # GW_JTAG は gold・gate とも箱のまま残し、シミュレーションで JTAG_MODEL を使う。
    # rPLL は gold では普通のソースとして読んで展開する（-lib で読むとパラメータが消え、slang が上書きできない）
    lib = (f'read_verilog -lib {cells_v}; read_verilog -lib +/gowin/cells_xtra_gw1n.v; '
           f'read_verilog -lib {MODEL}; read_verilog -lib {DSP_MODEL}; read_verilog -lib {JTAG_BB}')
    gold_v, gate_v = os.path.join(T, 'gold.v'), os.path.join(T, 'gate.v')
    # veryl-gowin の合成結果では、ポートと同じ名前の netname が IBUF の出力・OBUF の入力を指している。
    # Yosys はそれを同じ配線にしてしまう（write_verilog で IBUF の入出力がつながる）ので、その netname を除く
    gj = json.load(open(a.gate))
    for mod in gj['modules'].values():
        for n, p in mod['ports'].items():
            nn = mod.get('netnames', {}).get(n)
            if nn is not None and nn['bits'] != p['bits']:
                del mod['netnames'][n]
    gate_json = os.path.join(T, 'gate.json')
    json.dump(gj, open(gate_json, 'w'))
    yosys = [os.path.join(OSS, 'bin', 'yosys')] + (['-m', 'slang'] if use_slang else []) + ['-q', '-p']
    # 初期値のない FF（リセットのないレジスタ）は、実機（電源投入時は INIT = 0）と同じく 0 から始める（setundef -zero -init）。
    # x のままだと、gold だけ if (x) が else に進むなど、合成と関係のない違いが出る
    sh(yosys + [f'{lib}; {read_sv}; hierarchy -top {prefix}_{a.top}; proc; flatten; memory -nomap; opt_clean; bwmuxmap; setundef -zero -init; '
                f'rename {prefix}_{a.top} gold; write_verilog -noattr {gold_v}'])
    # 初期値のないメモリ（レジスタファイルなど）も、実機（BSRAM・SSRAM の INIT が 0）と同じく 0 から始める
    gv = open(gold_v).read()
    for m in re.finditer(r'^\s*reg\s*(\[[^]]*\])?\s*(\\\S+|\w+)\s*\[(\d+):(\d+)\]\s*;', gv, re.M):
        name = m.group(2)
        # 初期値の代入（定数の番地への =）がある（ROM など）。書き込み（[番地の信号] <=）とは別
        if re.search(r'^\s*' + re.escape(name) + r'\s*\[\d+\]\s*=[^=]', gv, re.M):
            continue
        lo, hi = sorted((int(m.group(3)), int(m.group(4))))
        gv = gv.replace(m.group(0), m.group(0) + f'\n  initial begin : zi_{len(gv)} integer i; for (i = {lo}; i <= {hi}; i = i + 1) {name} [i] = 0; end', 1)
    open(gold_v, 'w').write(gv)
    sh([os.path.join(OSS, 'bin', 'yosys'), '-q', '-p',
        f'{lib}; read_verilog -lib {RPLL_MODEL}; read_json {gate_json}; hierarchy -top {a.top}; rename {a.top} gate; write_verilog -noattr {gate_v}'])

    m = next(iter(json.load(open(a.gate))['modules'].values()))
    ins = [(n, len(p['bits'])) for n, p in m['ports'].items() if p['direction'] == 'input']
    outs = [(n, len(p['bits'])) for n, p in m['ports'].items() if p['direction'] == 'output']
    names = {n for n, _ in ins}
    if a.clk not in names:
        sys.exit(f'クロック {a.clk} が入力にない')
    rst = a.rst if a.rst in names else None
    rst_active = '0' if rst and rst.endswith('_n') else '1'
    rst_idle = '1' if rst_active == '0' else '0'

    L = ['`timescale 1ns/1ps', 'module tb;']
    for n, w in ins:
        L.append(f'  reg [{w-1}:0] {n};')
    for n, w in outs:
        L.append(f'  wire [{w-1}:0] g_{n}, t_{n};')
    conn = lambda p: ', '.join([f'.{n}({n})' for n, _ in ins] + [f'.{n}({p}_{n})' for n, _ in outs])
    L.append(f'  gold u_gold({conn("g")});')
    L.append(f'  gate u_gate({conn("t")});')
    L.append('  integer cyc, errs, seed, k, nchk; reg [31:0] r;')
    L.append('  reg [8:0] jtag = 0;  // GW_JTAG のモデルの出力（JTAG_MODEL）')
    L.append('  reg [1:0] tdo_g, tdo_t;  // GW_JTAG のモデルへの入力（gold 側・gate 側）')
    L.append(f'  initial begin seed = {a.seed}; errs = 0; nchk = 0; {a.clk} = 0;')
    for n, w in ins:
        if n != a.clk:
            L.append(f'    {n} = 0;')
    if rst:
        L.append(f'    {rst} = {rst_active};')
    L.append(f'    for (cyc = 0; cyc < {a.cycles}; cyc = cyc + 1) begin')
    L.append(f'      #5 {a.clk} = 0;')
    fixed = dict(x.split('=', 1) for x in a.fix)
    for n, w in ins:
        if n in (a.clk, rst):
            continue
        if n in fixed:
            L.append(f'      {n} = {fixed[n]};')
            continue
        L.append(f'      r = $random(seed);')
        L.append(f'      if (r[0]) {n} = $random(seed) & 3; else begin')
        L.append(f'        for (k = 0; k < {w}; k = k + 32) {n} = ({n} << 32) | $random(seed); end')
    L.append('      jtag = $random(seed);')
    if rst:
        L.append(f'      r = $random(seed);')
        again = '' if a.reset_once else ' || r[9:0] == 0'
        L.append(f'      {rst} = (cyc < 3{again}) ? {rst_active} : {rst_idle};')
    L.append('      #4;')
    # 最初のリセットが効くまでは比べない（電源投入時の値は、合成後は INIT = リセットの値、gold は 0 で、違ってよい）
    L.append(f'      if (cyc >= {3 if rst else 0}) begin')
    for n, w in outs:
        L.append(f'      for (k = 0; k < {w}; k = k + 1) begin')
        L.append(f'        if (g_{n}[k] !== 1\'bx) nchk = nchk + 1;')
        L.append(f'        if (g_{n}[k] !== 1\'bx && g_{n}[k] !== t_{n}[k]) begin')
        L.append(f'          errs = errs + 1;')
        L.append(f'          if (errs <= 10) $display("不一致: サイクル %0d {n}[%0d] gold=%b gate=%b（gold %h gate %h）", cyc, k, g_{n}[k], t_{n}[k], g_{n}, t_{n});')
        L.append('        end')
        L.append('      end')
    L.append('      for (k = 0; k < 2; k = k + 1) begin')
    L.append("        if (tdo_g[k] !== 1'bx) nchk = nchk + 1;")
    L.append("        if (tdo_g[k] !== 1'bx && tdo_g[k] !== tdo_t[k]) begin")
    L.append('          errs = errs + 1;')
    L.append('          if (errs <= 10) $display("不一致: サイクル %0d GW_JTAG.tdo[%0d] gold=%b gate=%b", cyc, k, tdo_g[k], tdo_t[k]);')
    L.append('        end')
    L.append('      end')
    L.append('      end')
    L.append(f'      #1 {a.clk} = 1;')
    L.append('    end')
    if a.show:
        for n, w in outs:
            L.append(f'    $display("{n}: gold %b gate %b", g_{n}, t_{n});')
    L.append(f'    if (errs == 0) $display("一致: {a.cycles} サイクル（比べた出力ビット %0d 個）", nchk); else $display("不一致: %0d ビット", errs);')
    L.append('    $finish;')
    L.append('  end')
    L.append('endmodule')
    tb = os.path.join(T, 'tb.v')
    open(tb, 'w').write('\n'.join(L) + '\n')
    exe = os.path.join(T, 'sim')
    sh(['iverilog', '-g2012', '-o', exe, tb, gold_v, gate_v, cells_v, MODEL, DSP_MODEL, JTAG_MODEL, RPLL_MODEL])
    out = sh(['vvp', '-n', exe])
    print('\n'.join(l for l in out.splitlines() if '$finish' not in l))
    ok = any(l.startswith('一致:') for l in out.splitlines()) and '不一致' not in out
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
