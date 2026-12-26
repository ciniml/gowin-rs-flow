#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Measure where the ports of the GW5AT-60B SerDes blocks (GTR12_QUADA, GTR12_UPARA) meet the fabric, and write
crates/gowin-chipdb/data/gw5at60b_gtr.json.

Apicula's database has no SerDes. The port positions are measured with the vendor tools, on plain test designs only:

  1. probes: write small designs that use GTR12_QUADA + GTR12_UPARA.
     - in<k> (k = 0..9): every input bit i is tied to the constant bit k of i.
     - k<k> / n<k>: output bit i is captured by an FF when bit k of i+1 is 1 (k) / 0 (n).
     - base (no SerDes) and zero (all inputs 0) for reference.
  2. run: put each design through Gowin EDA (gw_sh, a saved project with an empty CSR file, which is the only way to
     give the SerDes its CSR) and keep the bitstream.
  3. decode: read each bitstream with Apicula, decode the PIPs that are on and follow every wire back to its driver.
     An input wire driven from VSS reads 0, anything else 1, so the 10 runs give each input wire its bit number.
     An output wire that drives something is captured in exactly one run of each k / n pair, which gives its number
     and catches runs where a route could not be followed.

usage:
  gw5at60b_gtr.py probes <work> [--ide <Gowin IDE dir>]
  gw5at60b_gtr.py run <work> [--ide <dir>] [-j 4]
  gw5at60b_gtr.py decode <work> [--ide <dir>] [--out crates/gowin-chipdb/data/gw5at60b_gtr.json]
Apicula (apycula) must be importable; GOWIN_IDE can stand for --ide.
"""
import argparse, json, os, re, subprocess, sys, itertools, warnings
from concurrent.futures import ThreadPoolExecutor

warnings.filterwarnings('ignore')
DEVICE = 'GW5AT-LV60PG484AC1/I0'
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---- ports ---------------------------------------------------------------------------------------------------------
# Connections the vendor requires (PR1112): the quad's AHB clock is the life clock it outputs, and three pairs of pins
# between the quad and UPAR share a net. AHB_RSTN and TEST_DEC_EN never show up in the routing (wired inside).
FIXED_Q = {'CK_AHB_I': 'life', 'AHB_RSTN': 'ahb_rstn', 'TEST_DEC_EN': 'tde', 'FABRIC_CM_LIFE_CLK_O': 'life'}
FIXED_U = {'UPAR_CLK': 'life', 'AHB_RSTN_O': 'ahb_rstn', 'QUAD_CFG_TEST_DEC_EN': 'tde'}
ANALOG = re.compile(r'^(LN\d_(RX|TX)[MP]_[IO]|REFCLK[MP]\d_I)$')
# Inputs that cannot be measured this way: CLK_VIQ_I must be a constant or a buffer (PR1155); the other four were
# not traced to a fabric wire. They can only be tied to a constant.
CONST_ONLY = ['CLK_VIQ_I', 'QUAD_PCIE_CLK', 'PCIE_DIV2_REG', 'PCIE_DIV4_REG', 'PMAC_LN_RSTN']


def ports(ide, m):
    """(direction, name, width) of a primitive, from the vendor's simulation library."""
    t = open(os.path.join(ide, 'simlib/gw5a/prim_sim.v')).read()
    s = re.search(rf'^module {m}\s*\(', t, re.M).start()
    body = t[s:t.index('endmodule', s)]
    out = []
    for mm in re.finditer(r'^\s*(input|output)\s*(\[(\d+):(\d+)\])?\s*(\w+)', body, re.M):
        w = abs(int(mm.group(3)) - int(mm.group(4))) + 1 if mm.group(2) else 1
        out.append((mm.group(1), mm.group(5), w))
    return out


def bit_lists(ide):
    ins, outs = [], []
    for m, fixed in (('GTR12_QUADA', FIXED_Q), ('GTR12_UPARA', FIXED_U)):
        for d, n, w in ports(ide, m):
            if n in fixed or ANALOG.match(n):
                continue
            for b in range(w):
                (ins if d == 'input' else outs).append((m, n, b, w))
    return ins, outs


def pin_name(n, b, w):
    # the names the placer gives bus bits (nextpnr's FBDSEL0, FBDSEL1, ...)
    return n if w == 1 else f'{n}{b}'


# ---- step 1: probe designs -----------------------------------------------------------------------------------------
def design(ide, kind, k):
    ins, outs = bit_lists(ide)
    spec = [x for x in ins if x[1] in CONST_ONLY and x[1] != 'CLK_VIQ_I']
    conn = {'GTR12_QUADA': dict(FIXED_Q), 'GTR12_UPARA': dict(FIXED_U)}
    decl = ['wire life, ahb_rstn, tde;']
    regs = []
    if kind in ('in', 'zero'):
        vals = {}
        for i, (m, n, b, w) in enumerate(ins):
            vals.setdefault((m, n, w), {})[b] = 0 if kind == 'zero' else (i >> k) & 1
        for (m, n, w), bv in vals.items():
            conn[m][n] = '{' + ','.join(f"1'b{bv[b]}" for b in reversed(range(w))) + '}'
    elif kind in ('k', 'n'):
        want = 1 if kind == 'k' else 0
        for i, (m, n, b, w) in enumerate(outs):
            sig = f'o_{m[6:]}_{n}'
            if b == 0:
                decl.append(f'wire [{w - 1}:0] {sig};')
                conn[m][n] = sig
            if ((i + 1) >> k) & 1 == want:
                regs.append(f'{sig}[{b}]')
        decl.append('reg s;')
        vals = {}
        for j, (m, n, b, w) in enumerate(spec):
            vals.setdefault((m, n, w), {})[b] = 's' if ((j + 1) >> k) & 1 == want else "1'b0"
        for (m, n, w), bv in vals.items():
            conn[m][n] = '{' + ','.join(bv[b] for b in reversed(range(w))) + '}'
        regs.append('s')
    v = ['module top (input clk, output reg led, output reg led2, output x);']
    v += ['  ' + d for d in decl]
    if kind != 'base':
        for m, inst in (('GTR12_QUADA', 'q'), ('GTR12_UPARA', 'u')):
            v.append(f'  {m} {inst} (' + ', '.join(f'.{p}({s})' for p, s in conn[m].items()) + ');')
    if regs:
        v.append(f'  (* keep *) reg [{len(regs) - 1}:0] r;')
        v.append('  always @(posedge clk) r <= {' + ', '.join(reversed(regs)) + '};')
        v.append('  always @(posedge clk) s <= ~s;')
        v.append('  assign x = ^r;')
    else:
        v.append("  assign x = 1'b0;")
    v.append('  reg [23:0] c, d;')
    v.append('  always @(posedge clk) begin c <= c + 1; led <= c[23]; end')
    if kind != 'base':
        v.append('  always @(posedge life) begin d <= d + 1; led2 <= d[23]; end')
    else:
        v.append("  always @(posedge clk) led2 <= 1'b0;")
    v.append('endmodule')
    return '\n'.join(v) + '\n'


CST = ''.join(f'IO_LOC "{n}" {p};\nIO_PORT "{n}" IO_TYPE=LVCMOS33;\n' for n, p in (('clk', 'V22'), ('led', 'E13'), ('led2', 'E14'), ('x', 'F13')))
RUNS = ['base', 'zero'] + [f'{t}{k}' for t in ('in', 'k', 'n') for k in range(10)]


def cmd_probes(a):
    for r in RUNS:
        d = os.path.join(a.work, r)
        os.makedirs(d, exist_ok=True)
        kind, k = (r, 0) if r in ('base', 'zero') else (r.rstrip('0123456789'), int(r.lstrip('ink')))
        open(os.path.join(d, 'top.v'), 'w').write(design(a.ide, kind, k))
        open(os.path.join(d, 'top.cst'), 'w').write(CST)
        open(os.path.join(d, 'serdes.csr'), 'w').write('')
    print(f'{len(RUNS)} designs in {a.work}')


# ---- step 2: vendor runs -------------------------------------------------------------------------------------------
def vendor(ide, d, extra=()):
    """A saved project whose .gprj.user gives the CSR file (gw_sh passes the CSR to PnR only this way).
    `extra`: more Verilog files (such as the IDE's declaration of GW_JTAG)."""
    gw_sh = os.path.join(ide, 'bin/gw_sh')
    env = dict(os.environ, QT_QPA_PLATFORM='offscreen')
    opts = ''.join(f'set_option -{o} 1\n' for o in ('use_cpu_as_gpio', 'use_sspi_as_gpio', 'use_mspi_as_gpio', 'use_ready_as_gpio', 'use_done_as_gpio', 'use_i2c_as_gpio'))
    open(os.path.join(d, 'mk.tcl'), 'w').write(
        f'create_project -name top -dir {d}/gprj -pn {DEVICE} -device_version B -force\n'
        'set_option -output_base_name top\nset_option -top_module top\n' + opts +
        f'add_file -type verilog {d}/top.v\nadd_file -type cst {d}/top.cst\n' +
        ''.join(f'add_file -type verilog {f}\n' for f in extra))
    subprocess.run([gw_sh, 'mk.tcl'], cwd=d, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    gp = os.path.join(d, 'gprj/top/top.gprj')
    open(gp + '.user', 'w').write(
        '<?xml version="1" encoding="UTF-8"?>\n<!DOCTYPE ProjectUserData>\n<UserConfig>\n    <Version>1.0</Version>\n'
        f'    <ResultFileList>\n        <ResultFile ResultFileType="RES.serdes.csr" ResultFilePath="{d}/serdes.csr"/>\n'
        '    </ResultFileList>\n</UserConfig>\n')
    open(os.path.join(d, 'run.tcl'), 'w').write(f'open_project {gp}\nrun all\n')
    with open(os.path.join(d, 'gw_sh.log'), 'w') as log:
        subprocess.run([gw_sh, 'run.tcl'], cwd=d, env=env, stdout=log, stderr=subprocess.STDOUT)
    fs = os.path.join(d, 'gprj/top/impl/pnr/top.fs')
    return os.path.basename(d), os.path.exists(fs)


def cmd_run(a):
    with ThreadPoolExecutor(a.jobs) as ex:
        for name, ok in ex.map(lambda r: vendor(a.ide, os.path.abspath(os.path.join(a.work, r))), RUNS):
            print(name, 'ok' if ok else 'FAILED (see gw_sh.log)')


# ---- step 3: decode ------------------------------------------------------------------------------------------------
class Chip:
    """Apicula's GW5AT-60B database, the bit position of each tile, and the wires that span tiles."""

    def __init__(self):
        from apycula import chipdb, bslib
        # GW5AT-60B frames start with 2 padding bits; Apicula's bslib assumes 3 and drops the last bitmap row
        orig = bslib.bitarr
        bslib.bitarr = lambda frame, pad: orig(frame, 2 if pad == 3 else pad)
        self.bslib = bslib
        path = os.path.join(os.path.dirname(chipdb.__file__), 'GW5AT-60B.msgpack.xz')
        db = self.db = chipdb.load_chipdb(path)
        R, C, ex = db.rows, db.cols, db.empty_cell_col

        def size(y, x):
            td = db[y, x]
            if td.width and td.height:
                return td.width, td.height
            if x == ex or x == ex - 1:
                return 0, db[y, C - 1].height
            if y == 0:
                return 0, 0
            return db[R - 1, x].width, 0
        self.origin = {}
        yy = 0
        for r in range(R):
            xx = 0
            for c in range(C):
                w, _ = size(r, c)
                self.origin[(r, c)] = (yy, xx)
                xx += w
            yy += size(r, C - 1)[1]
        self.parent = {}
        for n in self.hop_nodes():
            self.union_all([(y, x, w) for x, y, w in n])
        for _, (_, ws) in db.nodes.items():
            self.union_all([tuple(w) for w in ws])

    def find(self, x):
        p = self.parent
        while p.get(x, x) != x:
            p[x] = p.get(p[x], p[x])
            x = p[x]
        return x

    def union_all(self, ws):
        a = self.find(ws[0])
        for w in ws[1:]:
            b = self.find(w)
            if a != b:
                self.parent[b] = a

    def hop_nodes(self):
        """The wires that span tiles, as nextpnr's create_nodes_with_empty_area makes them ((x, y, wire) lists)."""
        db = self.db
        X, Y, ex, ey = db.cols, db.rows, db.empty_cell_col, db.empty_cell_row
        wires = {}

        def has(x, y, w):
            t = db.grid[y][x]
            if t not in wires:
                td = db[y, x]
                s = set()
                for tab in (td.pips, td.clock_pips):
                    for d, m in tab.items():
                        s.add(d)
                        s.update(m.keys())
                for b in td.bels.values():
                    for v in b.portmap.values():
                        s.update(x for x in v if isinstance(x, str)) if isinstance(v, (list, tuple)) else s.add(v)
                wires[t] = s
            return w in wires[t]

        def uN(sy, dx, dy, w):
            d = 'N'
            if dy < 0: dy = -dy - 1; d = 'S'
            elif dx < ex and dy < ey: dy = 2 * ey - dy - 1; d = 'S'
            elif dx > ex and sy > ey and dy <= ey: dy -= 1
            return (dx, dy, d + w[1:])

        def uS(sy, dx, dy, w):
            d = 'S'
            if dy > Y - 1: dy = 2 * Y - dy - 1; d = 'N'
            elif dx == ex and dy >= ey: dy = 2 * ey - dy - 1; d = 'N'
            elif dx > ex and sy < ey and dy >= ey: dy += 1
            return (dx, dy, d + w[1:])

        def uW(sx, dx, dy, w):
            d = 'W'
            if dx < 0: dx = -dx - 1; d = 'E'
            elif dx < ex and dy < ey: dx = 2 * ex - dx - 1; d = 'E'
            elif dx <= ex and sx > ex and dy > ey: dx -= 1
            return (dx, dy, d + w[1:])

        def uE(sx, dx, dy, w):
            d = 'E'
            if dx > X - 1: dx = 2 * X - dx - 1; d = 'W'
            elif dx >= ex and dy == ey: dx = 2 * ex - dx - 1; d = 'W'
            elif dx >= ex and sx < ex and dy > ey: dx += 1
            return (dx, dy, d + w[1:])
        for x, y in itertools.product(range(X), range(Y)):
            if y == ey and x > ex:
                continue
            for i in [1, 2]:
                if not has(x, y, f'SN{i}0'):
                    continue
                yield [(x, y, f'SN{i}0'), uN(y, x, y - 1, f'N1{i}1'), uS(y, x, y + 1, f'S1{i}1')]
                if not has(x, y, f'EW{i}0'):
                    continue
                yield [(x, y, f'EW{i}0'), uW(x, x - 1, y, f'W1{i}1'), uE(x, x + 1, y, f'E1{i}1')]
            for d, f, sel in (('N', uN, y), ('S', uS, y), ('W', uW, x), ('E', uE, x)):
                o = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}[d]

                def hop(k, w, f=f, sel=sel, o=o):
                    return f(sel, x + o[0] * k, y + o[1] * k, w)
                for i in [0, 3]:
                    if has(x, y, f'{d}1{i}0'):
                        yield [(x, y, f'{d}1{i}0'), hop(1, f'{d}1{i}1')]
                for i in range(8):
                    if has(x, y, f'{d}2{i}0'):
                        yield [(x, y, f'{d}2{i}0'), hop(1, f'{d}2{i}1'), hop(2, f'{d}2{i}2')]
                for i in range(4):
                    if has(x, y, f'{d}8{i}0'):
                        yield [(x, y, f'{d}8{i}0'), hop(4, f'{d}8{i}4'), hop(8, f'{d}8{i}8')]

    def is_logic(self, r, c):
        return 'LUT0' in self.db.tiles[self.db.grid[r][c]].bels


class Trace:
    """The PIPs that are on in a vendor bitstream, and the driver of each wire. A PIP counts only if one of its bits
    is not set in `base` (the vendor also sets bits on unused wires). A wire with no PIP on takes its tile's default
    (the one source with no fuses), as the hardware does."""

    def __init__(self, chip, fs, base):
        A = chip.bslib.read_bitstream(fs)[0]
        B = chip.bslib.read_bitstream(base)[0]
        db, f = chip.db, chip.find
        self.f = f
        self.drv, self.dflt, self.pips = {}, {}, []
        for (r, c), (oy, ox) in chip.origin.items():
            td = db.tiles[db.grid[r][c]]
            h = min(td.height, len(A) - oy)
            on = {(i, j) for i in range(h) for j in range(td.width) if A[oy + i][ox + j]}
            new = {(i, j) for (i, j) in on if not B[oy + i][ox + j]}
            for table in (td.pips, td.clock_pips):
                for dst, srcs in table.items():
                    act = [(sw, set(fz)) for sw, fz in srcs.items() if fz and set(fz) <= on] if on else []
                    act = [(sw, fz) for sw, fz in act if not any(fz < g for _, g in act)]
                    if not act:
                        dfl = [sw for sw, fz in srcs.items() if not fz]
                        if len(dfl) == 1:
                            self.dflt[f((r, c, dst))] = f((r, c, dfl[0]))
                    for sw, fz in act:
                        if fz & new:
                            self.drv.setdefault(f((r, c, dst)), f((r, c, sw)))
                            self.pips.append((r, c, sw, dst))

    def root(self, w):
        w = self.f(w)
        seen = set()
        while w not in seen:
            seen.add(w)
            nxt = self.drv.get(w) or self.dflt.get(w)
            if nxt is None:
                break
            w = nxt
        return w

    def sinks(self):
        srcs = {self.f((r, c, sw)) for r, c, sw, _ in self.pips}
        return [(r, c, d) for r, c, _, d in self.pips if self.f((r, c, d)) not in srcs]


def cmd_decode(a):
    ins, outs = bit_lists(a.ide)
    chip = Chip()
    fs = lambda r: os.path.join(a.work, r, 'gprj/top/impl/pnr/top.fs')
    base = fs('base')
    belout = re.compile(r'^(F|Q|OF)\d+$')
    # inputs: driven from VSS or not, in each of the 10 runs. Only the quad's interface tiles (no LUTs; the constant
    # inputs of the LED pins' IO tiles are left out).
    runs = []
    for k in range(10):
        T = Trace(chip, fs(f'in{k}'), base)
        runs.append({s: T.root(s)[2] for s in T.sinks() if not chip.is_logic(s[0], s[1]) and s[0] != 0})
    T = Trace(chip, fs('zero'), base)
    cand = {s for s in T.sinks() if not chip.is_logic(s[0], s[1]) and s[0] != 0 and T.root(s)[2] == 'VSS'}
    for R in runs:
        cand |= {s for s, r in R.items() if r == 'VSS'}
    by_idx = {}
    for s in cand:
        i = sum((0 if runs[k].get(s) == 'VSS' else 1) << k for k in range(10))
        by_idx.setdefault(i, []).append(s)
    # outputs: the driving wire (a BEL output of an interface tile) is seen in exactly one run of each pair
    seen = {}
    for t in ('k', 'n'):
        for k in range(10):
            T = Trace(chip, fs(f'{t}{k}'), base)
            for s in T.sinks():
                rt = T.root(s)
                if not chip.is_logic(rt[0], rt[1]) and belout.match(rt[2]):
                    seen.setdefault(rt, set()).add((t, k))
    oidx, amb = {}, 0
    for w, runs_seen in seen.items():
        v, ok = 0, True
        for k in range(10):
            a1, b1 = ('k', k) in runs_seen, ('n', k) in runs_seen
            if a1 == b1:
                ok = False
            v |= int(a1) << k
        if ok:
            oidx.setdefault(v - 1, []).append(w)
        else:
            amb += 1
    cells = {m: {'inputs': {}, 'outputs': {}} for m in ('GTR12_QUADA', 'GTR12_UPARA')}
    for i, ss in by_idx.items():
        if i < len(ins) and len(ss) == 1:
            m, n, b, w = ins[i]
            cells[m]['inputs'][pin_name(n, b, w)] = list(ss[0])
    for i, ws in oidx.items():
        if 0 <= i < len(outs) and len(ws) == 1:
            m, n, b, w = outs[i]
            cells[m]['outputs'][pin_name(n, b, w)] = list(ws[0])
    # The life clock is connected in every run, so the pairs do not give it. It is the interface wire that is on in
    # every run and drives the CK_AHB_I / UPAR_CLK clock pins.
    T = Trace(chip, fs('zero'), base)
    life = {T.root(s) for s in T.sinks() if s[2].startswith('CLK') and not chip.is_logic(s[0], s[1]) and s[0] != 0}
    life = [w for w in life if belout.match(w[2]) and not chip.is_logic(w[0], w[1])]
    if len(life) != 1:
        sys.exit(f'the life clock is not one wire: {life}')
    cells['GTR12_QUADA']['outputs']['FABRIC_CM_LIFE_CLK_O'] = list(life[0])
    clk = sorted(s for s in T.sinks() if T.root(s) == life[0] and s[2].startswith('CLK') and not chip.is_logic(s[0], s[1]))
    # CK_AHB_I and UPAR_CLK: the quad's pins are left of UPAR's (UPAR's inputs are at columns 46-54)
    ucol = min((c for r, c, _w in cells['GTR12_UPARA']['inputs'].values() if r == 28), default=46)
    for s in clk:
        if s[0] == 28:
            cells['GTR12_UPARA' if s[1] >= ucol else 'GTR12_QUADA']['inputs']['UPAR_CLK' if s[1] >= ucol else 'CK_AHB_I'] = list(s)
    srt = lambda d: {k: d[k] for k in sorted(d)}
    out = {
        'cells': [
            {'type': 'GTR12_QUADA', 'row': 28, 'col': 35, 'inputs': srt(cells['GTR12_QUADA']['inputs']),
             'outputs': srt(cells['GTR12_QUADA']['outputs']), 'internal': ['AHB_RSTN', 'TEST_DEC_EN']},
            {'type': 'GTR12_UPARA', 'row': 28, 'col': 49, 'inputs': srt(cells['GTR12_UPARA']['inputs']),
             'outputs': srt(cells['GTR12_UPARA']['outputs']), 'internal': ['AHB_RSTN_O', 'QUAD_CFG_TEST_DEC_EN']},
        ],
        'same_net': [['CK_AHB_I', 'UPAR_CLK'], ['AHB_RSTN', 'AHB_RSTN_O'], ['TEST_DEC_EN', 'QUAD_CFG_TEST_DEC_EN']],
        'const_only': CONST_ONLY,
    }
    with open(a.out, 'w') as fo:
        json.dump(out, fo, separators=(',', ':'))
    for c in out['cells']:
        print(c['type'], 'inputs', len(c['inputs']), 'outputs', len(c['outputs']))
    print('outputs not settled by the pairs:', amb)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['probes', 'run', 'decode'])
    ap.add_argument('work')
    ap.add_argument('--ide', default=os.environ.get('GOWIN_IDE'))
    ap.add_argument('-j', '--jobs', type=int, default=4)
    ap.add_argument('--out', default=os.path.join(ROOT, 'crates/gowin-chipdb/data/gw5at60b_gtr.json'))
    a = ap.parse_args()
    if not a.ide:
        sys.exit('give the Gowin IDE directory with --ide or GOWIN_IDE')
    {'probes': cmd_probes, 'run': cmd_run, 'decode': cmd_decode}[a.step](a)


if __name__ == '__main__':
    main()
