#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Measure GW_JTAG on GW5AT-60B and write crates/gowin-chipdb/data/gw5at60b_jtag.json.

Apicula's database has no GW_JTAG for this chip. The wires of the ports are in the vendor's .dat (JtagIns, JtagOuts,
read with Apicula's dat_parser, in GW_JTAG port order; the pad ports and pause_dr_o have none). Which tiles they are
in, and what else the vendor sets, is measured on plain test designs:

  base   no GW_JTAG.
  all    every output captured by an FF, tdo_er1_i / tdo_er2_i from FFs, the pads through IBUF / OBUF.
  nopad  the same without the pad ports.
  k0..k3 output i captured when bit k of i+1 is set (gives each output wire its port).
  tck    tck_o drives an output pin, kept on ordinary routing (CLOCK_LOC LOCAL_CLOCK; the vendor otherwise takes it
         onto the global clocks, through a path not in Apicula's database).
  tap    as `all`, with the TCK, TMS and TDI pads also sampled by FFs (the pins go to the fabric as well).
  tap0, tap1  pad i of TCK, TMS, TDI sampled when bit k of i+1 is set.

usage:
  gw5at60b_jtag.py probes <work> [--ide <Gowin IDE dir>]
  gw5at60b_jtag.py run <work> [--ide <dir>] [-j 4]
  gw5at60b_jtag.py decode <work> [--ide <dir>] [--out crates/gowin-chipdb/data/gw5at60b_jtag.json]
Apicula (apycula) must be importable; GOWIN_IDE can stand for --ide.
"""
import argparse, json, os, pathlib, re, sys
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gw5at60b_gtr as gtr  # noqa: E402  (the vendor runner and the bitstream tracer)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INS = ['tck_pad_i', 'tms_pad_i', 'tdi_pad_i', 'tdo_er1_i', 'tdo_er2_i']
OUTS = ['tdo_pad_o', 'tck_o', 'tdi_o', 'test_logic_reset_o', 'run_test_idle_er1_o', 'run_test_idle_er2_o',
        'shift_dr_capture_dr_o', 'pause_dr_o', 'update_dr_o', 'enable_er1_o', 'enable_er2_o']
FAB = [o for o in OUTS if not o.endswith('_pad_o')]  # the outputs to the fabric, in port order
CST = ''.join(f'IO_LOC "{n}" {p};\nIO_PORT "{n}" IO_TYPE=LVCMOS33;\n' for n, p in (('clk', 'V22'), ('led', 'E13'), ('x', 'F13')))
RUNS = ['base', 'all', 'nopad', 'k0', 'k1', 'k2', 'k3', 'tck', 'tap', 'tap0', 'tap1']
TAPS = ['tck_pad_i', 'tms_pad_i', 'tdi_pad_i']  # the pads that `tap` also samples, coded 1, 2, 3 in tap0 / tap1


def design(run):
    pads = run != 'nopad'
    v = ['module top (input clk, output reg led, output x' + (', input tck_pad_i, input tms_pad_i, input tdi_pad_i, output tdo_pad_o' if pads and run != 'base' else '') + ');']
    v.append('  reg [23:0] c; always @(posedge clk) begin c <= c + 1; led <= c[23]; end')
    if run == 'base':
        v.append('  reg r; always @(posedge clk) r <= ~r ^ c[3];\n  assign x = r;\nendmodule')
        return '\n'.join(v) + '\n'
    v.append('  wire ' + ', '.join(f'w_{o}' for o in FAB) + ';')
    v.append('  reg a, b;')
    pc = ''
    if pads:
        v.append('  wire tck_c, tms_c, tdi_c, tdo_c;')
        v.append('  IBUF u_tck (.I(tck_pad_i), .O(tck_c)); IBUF u_tms (.I(tms_pad_i), .O(tms_c)); IBUF u_tdi (.I(tdi_pad_i), .O(tdi_c)); OBUF u_tdo (.I(tdo_c), .O(tdo_pad_o));')
        pc = '.tck_pad_i(tck_c), .tms_pad_i(tms_c), .tdi_pad_i(tdi_c), .tdo_pad_o(tdo_c), '
    v.append('  GW_JTAG u_j (' + pc + ', '.join(f'.{o}(w_{o})' for o in FAB) + ', .tdo_er1_i(a), .tdo_er2_i(b));')
    if run == 'tck':
        caps = [f'w_{o}' for o in FAB if o != 'tck_o']
    elif run.startswith('k'):
        k = int(run[1:])
        caps = [f'w_{o}' for i, o in enumerate(FAB) if ((i + 1) >> k) & 1]
    else:
        caps = [f'w_{o}' for o in FAB]
    v.append(f'  (* keep *) reg [{len(caps) - 1}:0] r;')
    if run == 'tap':
        caps += ['tck_c', 'tms_c', 'tdi_c']
    elif run.startswith('tap'):
        k = int(run[3:])
        caps += [f'{p[:3]}_c' for i, p in enumerate(TAPS) if ((i + 1) >> k) & 1]
    v.append('  always @(posedge clk) begin r <= {' + ', '.join(caps) + '}; a <= ~a; b <= a ^ r[0]; end')
    v.append('  assign x = ' + ('w_tck_o' if run == 'tck' else '^r') + ';')
    v.append('endmodule')
    return '\n'.join(v) + '\n'


def cmd_probes(a):
    for r in RUNS:
        d = os.path.join(a.work, r)
        os.makedirs(d, exist_ok=True)
        open(os.path.join(d, 'top.v'), 'w').write(design(r))
        open(os.path.join(d, 'top.cst'), 'w').write(CST + ('CLOCK_LOC "x_d" LOCAL_CLOCK;\n' if r == 'tck' else ''))
        open(os.path.join(d, 'serdes.csr'), 'w').write('')
    print(f'{len(RUNS)} designs in {a.work}')


def cmd_run(a):
    extra = [os.path.join(a.ide, 'data/ipcores/gw_jtag.v')]  # the IDE's declaration of GW_JTAG
    with ThreadPoolExecutor(a.jobs) as ex:
        for name, ok in ex.map(lambda r: gtr.vendor(a.ide, os.path.abspath(os.path.join(a.work, r)), extra), RUNS):
            print(name, 'ok' if ok else 'FAILED (see gw_sh.log)')


def routing_bits(td):
    s = set()
    for t in (td.pips, td.clock_pips):
        for _, m in t.items():
            for _, f in m.items():
                s |= set(f)
    for t in (td.alonenode, td.alonenode_6):
        for _, v in t.items():
            for _, f in v:
                s |= set(f)
    return s


def cmd_decode(a):
    from apycula import dat_parser, wirenames
    dat = dat_parser.Datfile(pathlib.Path(a.ide) / 'share/device/GW5AT-60B/GW5AT-60B.dat')
    names = lambda ports, table: {p: wirenames.wirenames_5a25a[w] for p, w in zip(ports, dat.compat_dict[table]) if w != -1}
    win, wout = names(INS, 'JtagIns'), names(OUTS, 'JtagOuts')
    chip = gtr.Chip()
    db = chip.db
    fs = lambda r: os.path.join(a.work, r, 'gprj/top/impl/pnr/top.fs')
    base = fs('base')
    # outputs: the interface wire (no LUTs in its tile) that feeds the routing in exactly the runs whose code has it
    seen = {}
    for r in ['all', 'k0', 'k1', 'k2', 'k3']:
        T = gtr.Trace(chip, fs(r), base)
        for s in T.sinks():
            rt = T.root(s)
            if not chip.is_logic(rt[0], rt[1]) and rt[2] in wout.values():
                seen.setdefault(rt, set()).add(r)
    outputs = {}
    for rt, rs in seen.items():
        code = sum(1 << k for k in range(4) if f'k{k}' in rs)
        if 'all' in rs and 1 <= code <= len(FAB):
            p = FAB[code - 1]
            if wout.get(p) != rt[2]:
                sys.exit(f'{rt}: run code says {p}, the .dat says {wout.get(p)}')
            outputs[p] = list(rt)
    # tck_o: on ordinary routing in the run `tck`
    T = gtr.Trace(chip, fs('tck'), base)
    tck = {T.root(s) for s in T.sinks()}
    tck = [rt for rt in tck if rt[2] == wout['tck_o'] and not chip.is_logic(rt[0], rt[1])]
    if len(tck) != 1:
        sys.exit(f'tck_o is not one wire: {tck}')
    outputs['tck_o'] = list(tck[0])
    # inputs: the interface wires in the run `all` driven from the logic
    T = gtr.Trace(chip, fs('all'), base)
    inputs = {}
    for s in T.sinks():
        for p, w in win.items():
            if s[2] == w and not chip.is_logic(s[0], s[1]) and s[0] != 0 and chip.is_logic(*T.root(s)[:2]):
                if p in inputs and inputs[p] != list(s):
                    sys.exit(f'{p}: two wires {inputs[p]} {s}')
                inputs[p] = list(s)
    missing = [p for p in list(win) + [o for o in FAB if o in wout] if p not in inputs and p not in outputs]
    if missing:
        sys.exit(f'not found: {missing}')
    # the pads to the fabric: interface wires (outside the logic) that are roots only when the pads are sampled
    T = gtr.Trace(chip, fs('all'), base)
    plain = {T.root(s) for s in T.sinks()}
    taps_seen = {}
    for r in ['tap0', 'tap1']:
        T = gtr.Trace(chip, fs(r), base)
        for rt in {T.root(s) for s in T.sinks()} - plain:
            if not chip.is_logic(rt[0], rt[1]) and rt[0] != 64 and re.match(r'^(F|Q|OF)\d+$', rt[2]):
                taps_seen.setdefault(rt, set()).add(r)
    taps = {}
    for rt, rs in taps_seen.items():
        code = sum(1 << k for k in range(2) if f'tap{k}' in rs)
        if 1 <= code <= len(TAPS):
            if TAPS[code - 1] in taps:
                sys.exit(f'{TAPS[code - 1]}: two wires {taps[TAPS[code - 1]]} {rt}')
            taps[TAPS[code - 1]] = list(rt)
    if len(taps) != len(TAPS):
        sys.exit(f'pads to the fabric: {taps}')
    tiles = {(r, c) for r, c, _ in list(inputs.values()) + list(outputs.values())}
    # the cell is the tile of the OF wires (the left of the two)
    row, col = min(tiles, key=lambda t: t[1])
    # bits other than routing: `nopad` against `base` gives GW_JTAG's own (the CFG tile), `all` against `nopad` the pads
    A, B, N = (chip.bslib.read_bitstream(fs(r))[0] for r in ('all', 'base', 'nopad'))

    def diff(X, Y):
        out = []
        for (r, c), (oy, ox) in sorted(chip.origin.items()):
            td = db.tiles[db.grid[r][c]]
            rb = routing_bits(td)
            h = min(td.height, len(X) - oy)
            for i in range(h):
                for j in range(td.width):
                    if X[oy + i][ox + j] != Y[oy + i][ox + j] and (i, j) not in rb and not chip.is_logic(r, c):
                        out.append((r, c, i, j, X[oy + i][ox + j]))
        return out
    own = diff(N, B)
    cfg = sorted({(r, c) for r, c, *_ in own if 'CFG' in db.shortval.get(db.grid[r][c], {})})
    if len(cfg) != 1:
        sys.exit(f'the CFG tile is not one: {cfg} ({own})')
    pad_bits = diff(A, N)
    out = {'row': row, 'col': col, 'inputs': dict(sorted(inputs.items())), 'outputs': dict(sorted(outputs.items())),
           'taps': dict(sorted(taps.items())), 'cfg': list(cfg[0]), 'pad_bits': [list(b) for b in pad_bits]}
    with open(a.out, 'w') as fo:
        json.dump(out, fo, indent=1)
        fo.write('\n')
    print(f'cell ({row}, {col}), {len(inputs)} inputs, {len(outputs)} outputs, CFG {cfg[0]}, {len(pad_bits)} pad bits')
    print('GW_JTAG bits other than CFG (from the global clock of tck_o in some runs):', [b for b in own if (b[0], b[1]) != cfg[0]])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['probes', 'run', 'decode'])
    ap.add_argument('work')
    ap.add_argument('--ide', default=os.environ.get('GOWIN_IDE'))
    ap.add_argument('-j', '--jobs', type=int, default=4)
    ap.add_argument('--out', default=os.path.join(ROOT, 'crates/gowin-chipdb/data/gw5at60b_jtag.json'))
    a = ap.parse_args()
    if not a.ide:
        sys.exit('give the Gowin IDE directory with --ide or GOWIN_IDE')
    {'probes': cmd_probes, 'run': cmd_run, 'decode': cmd_decode}[a.step](a)


if __name__ == '__main__':
    main()
