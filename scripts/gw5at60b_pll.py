#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Write the PLLA sites of GW5AT-60B that Apicula lacks to crates/gowin-chipdb/data/gw5at60b_pll.json.

The chip has eight PLLA (Gowin EDA's PLL_T[0..1], PLL_B[0..1], PLL_L[0..1], PLL_R[0..1]). Apicula's database has three
(PLL_R[0], PLL_R[1], PLL_B[1]). Their configuration slots and which .dat table gives each one's wires were measured
with Gowin EDA: one PLLA placed with INS_LOC on each site, the slot read from the bitstream, the tile of its inputs
found from the routing.

  site      slot  .dat table   the PLL's cell
  PLL_T[0]    5   PllLTIns     (1, 73)
  PLL_T[1]    4   PllRTIns     (2, 146)
  PLL_L[0]   15   PllIn + Dlt  (37, 0)   (the same offsets as PLL_R[0] at (37, 144), the "old style" of Apicula)
  PLL_L[1]   16   PllIn + Dlt  (64, 0)
  PLL_B[0]   17   PllLBIns     (73, 0)   (its wires are in (64, 2) and (73, 0))

The wires of each port are read the way Apicula's chipdb.fse_create_slot_plls does. Every port is written as the
tile wire it lands on (row, col, wire); the reader makes an alias wire in the PLL's cell joined to it.

usage: gw5at60b_pll.py [--ide <Gowin IDE dir>] [--out <json>]   (GOWIN_IDE can stand for --ide)
"""
import argparse, json, os, pathlib

from apycula import chipdb, dat_parser, wirenames

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROWS, COLS = 74, 147
SITES = [
    ('PLL_T[0]', 1, 73, 5, 'PllLT'),
    ('PLL_T[1]', 2, 146, 4, 'PllRT'),
    ('PLL_L[0]', 37, 0, 15, 'old_style'),
    ('PLL_L[1]', 64, 0, 16, 'old_style'),
    ('PLL_B[0]', 73, 0, 17, 'PllLB'),
]
# the sites Apicula has, only for their names (INS_LOC) and as a check of the reading
KNOWN = [('PLL_R[0]', 37, 144, 3, 'old_style'), ('PLL_R[1]', 64, 144, 2, 'old_style'), ('PLL_B[1]', 73, 72, 18, 'PllRB')]


def wires(dat, row, col, table, ports, kind):
    g = dat.gw5aStuff
    out = {}
    for idx, nam in ports:
        if table == 'old_style':
            w = g[f'Pll{kind}'][idx]
            if w < 0:
                continue
            wrow, wcol = row, col + g[f'Pll{kind}Dlt'][idx]
        else:
            w, wrow, wcol = g[f'{table}{kind}s'][idx]
            if w == 65535:
                continue
            wrow, wcol = wrow - 1, wcol - 1
        if 0 <= wrow < ROWS and 0 <= wcol < COLS:
            out[nam] = [wrow, wcol, wirenames.wirenames_5a25a[w]]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ide', default=os.environ.get('GOWIN_IDE'))
    ap.add_argument('--out', default=os.path.join(ROOT, 'crates/gowin-chipdb/data/gw5at60b_pll.json'))
    a = ap.parse_args()
    if not a.ide:
        raise SystemExit('--ide or GOWIN_IDE: the IDE directory of Gowin EDA')
    dat = dat_parser.Datfile(pathlib.Path(a.ide) / 'share/device/GW5AT-60B/GW5AT-60B.dat')
    # check: the known sites read this way land on the wires Apicula gives them
    db = chipdb.load_chipdb(os.path.join(os.path.dirname(chipdb.__file__), 'GW5AT-60B.msgpack.xz'))
    for _, row, col, slot, table in KNOWN:
        p = db.extra_func[(row, col)]['pll']
        assert p['slot_idx'] == slot
        for nam, (wr, wc, w) in wires(dat, row, col, table, chipdb._plla_inputs, 'In').items():
            got = p['inputs'][nam]
            assert got == w if (wr, wc) == (row, col) else got == f'PLLA{nam}{w}', (row, col, nam, got, w)
    sites = []
    for name, row, col, slot, table in SITES:
        assert (row, col) not in db.extra_func or 'pll' not in db.extra_func[(row, col)]
        sites.append({'name': name, 'row': row, 'col': col, 'slot': slot,
                      'inputs': wires(dat, row, col, table, chipdb._plla_inputs, 'In'),
                      'outputs': wires(dat, row, col, table, chipdb._plla_outputs, 'Out')})
    out = {'sites': sites, 'names': {n: [r, c] for n, r, c, _, _ in SITES + KNOWN}}
    with open(a.out, 'w') as f:
        json.dump(out, f, indent=1, sort_keys=True)
        f.write('\n')
    print(a.out, len(sites), 'sites')


if __name__ == '__main__':
    main()
