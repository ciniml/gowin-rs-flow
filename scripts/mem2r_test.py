#!/usr/bin/env python3
"""examples/mem2r_hw（読み出しポートが 3 個のメモリ = BSRAM の複製）を実機で確かめる。JTAG（ER1）で乱数の番地に書き、
3 つの読み出しポートで読んで、Python で持つメモリの写しと比べる。

  scripts/mem2r_test.py [-n 回数] [--seed 種]

電源投入時のメモリの中身は決まっていないので、書いた番地だけを比べる。
"""
import argparse, random, sys  # noqa: E401

import jtag_dr
from dsp_alu_test import Dut

WA, WD, RA, RB, RC = 1, 2, 3, 4, 5
QA, QB, QC = 0x10, 0x11, 0x12


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=300)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--khz', type=int, default=1000)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        dut = Dut(t, 0x5D)
        mem = {}
        # 番地を狭い範囲に寄せて、同じ番地の読み書きも起きるようにする
        addrs = [rng.randrange(512) for _ in range(40)] + [0, 511]
        for i in range(a.n):
            if rng.random() < 0.6 or not mem:
                wa, wd = rng.choice(addrs), rng.getrandbits(16)
                dut.write(WA, wa)
                dut.write(WD, wd)
                mem[wa] = wd
            ports = [(RA, QA, 'a'), (RB, QB, 'b'), (RC, QC, 'c')]
            sel = {}
            for ra, _, _ in ports:
                sel[ra] = rng.choice(list(mem))
                dut.write(ra, sel[ra])
            for ra, q, name in ports:
                got = dut.read(q)
                exp = mem[sel[ra]]
                if got != exp:
                    bad += 1
                    print(f'違う: ポート {name} 試行 {i} 番地 {sel[ra]}: {got:#06x} 期待 {exp:#06x}')
        print(f'{a.n} 回 × 3 ポートを比べた（書いた番地 {len(mem)} 個）')
    finally:
        jtag_dr.close_target(m)
    print('すべて一致' if bad == 0 else f'{bad} 個違う')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
