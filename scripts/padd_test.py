#!/usr/bin/env python3
"""examples/padd_hw（DSP の前置加算器 PADD9・PADD18 を使う (a ± b) * c）を実機で確かめる。JTAG（ER1）でオペランドを書き、
「1 歩」を進め、r0〜r4 を読んで、Veryl のコードどおりに Python で計算した値と比べる。

  scripts/padd_test.py [-n 回数] [--seed 種]
"""
import argparse, random, sys  # noqa: E401

import jtag_dr
from dsp_alu_test import STEP, Dut

ADDR = {'a0': 1, 'b0': 2, 'a1': 3, 'b1': 4, 'c': 5}


def sx(v, w):
    v &= (1 << w) - 1
    return v - (1 << w) if v >> (w - 1) else v


def bits(v, hi, lo):
    return (v >> lo) & ((1 << (hi - lo + 1)) - 1)


class Model:
    def __init__(self):
        self.o = {k: 0 for k in ADDR}
        self.r3 = 0

    def s3c3(self):
        o = self.o
        return (sx(bits(o['a0'], 16, 0), 17) + sx(bits(o['b1'], 16, 0), 17)) * sx(bits(o['c'], 35, 18), 18)

    def step(self):
        self.r3 = self.s3c3() & ((1 << 54) - 1)

    def results(self):
        o = self.o
        m = lambda w: (1 << w) - 1  # noqa: E731
        return {
            0x10: ((bits(o['a0'], 7, 0) + bits(o['b0'], 7, 0)) * bits(o['c'], 8, 0)) & m(18),
            0x11: ((bits(o['a0'], 16, 0) + bits(o['b0'], 16, 0)) * bits(o['c'], 17, 0)) & m(36),
            0x12: ((bits(o['a1'], 16, 0) - bits(o['b1'], 16, 0)) * sx(bits(o['c'], 17, 0), 18)) & m(54),
            0x13: self.r3,
            0x14: ((bits(o['a1'], 7, 0) - bits(o['b1'], 7, 0)) * bits(o['c'], 26, 18)) & m(18),
        }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=100)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--khz', type=int, default=1000)
    a = ap.parse_args()
    rng = random.Random(a.seed)

    def r18():
        return rng.choice([0, 1, 0xFF, 0x100, 0xFFFF, 0x10000, 0x1FFFF, 0x20000, 0x3FFFF,
                           rng.getrandbits(18), rng.getrandbits(18), rng.getrandbits(18)])

    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        dut = Dut(t, 0x5F)
        model = Model()
        for k in model.o:
            dut.write(ADDR[k], 0)
        dut.write(STEP, 0)
        model.step()
        for i in range(a.n):
            o = {k: r18() for k in ('a0', 'b0', 'a1', 'b1')}
            o['c'] = rng.choice([0, (1 << 54) - 1, rng.getrandbits(54), rng.getrandbits(54)])
            for k, v in o.items():
                if rng.random() < 0.7:
                    dut.write(ADDR[k], v)
                    model.o[k] = v
            for _ in range(rng.choice([0, 1, 1, 2])):
                dut.write(STEP, 0)
                model.step()
            for addr, e in model.results().items():
                got = dut.read(addr)
                if got != e:
                    bad += 1
                    print(f'違う: r{addr - 0x10} 試行 {i} {model.o}: {got:#016x} 期待 {e:#016x}')
        print(f'{a.n} 回 × 5 個を比べた')
    finally:
        jtag_dr.close_target(m)
    print('すべて一致' if bad == 0 else f'{bad} 個違う')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
