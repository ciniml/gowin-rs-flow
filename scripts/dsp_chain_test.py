#!/usr/bin/env python3
"""examples/dsp_chain（演算子の鎖 CASO → CASI でつないだ積和）を実機で確かめる。JTAG（ER1）でオペランドを書き、「1 歩」を進め、
r0〜r3 を読んで、Veryl のコードどおりに Python で計算した値と比べる。

  scripts/dsp_chain_test.py [-n 回数] [--seed 種]
"""
import argparse, random, sys  # noqa: E401

import jtag_dr
from dsp_alu_test import STEP, M54, Dut

ADDR = {'a0': 1, 'b0': 2, 'a1': 3, 'b1': 4, 'c': 5, 'ctrl': 7, 'a2': 9, 'b2': 10}


def sx(v, w):
    v &= (1 << w) - 1
    return v - (1 << w) if v >> (w - 1) else v


class Model:
    def __init__(self):
        self.o = {k: 0 for k in ADDR}
        self.r3 = 0

    def step(self):
        o = self.o
        acl = o['ctrl'] >> 2 & 1
        s = lambda k: sx(o[k], 18)  # noqa: E731
        self.r3 = ((self.r3 if acl else 0) + s('a0') * s('b0') + o['a1'] * o['b1'] - o['a2'] * o['b2']) & M54

    def results(self):
        o = self.o
        s = lambda k: sx(o[k], 18)  # noqa: E731
        return {
            0x10: (o['a0'] * o['b0'] + o['a1'] * o['b1'] + o['a2'] * o['b2']) & M54,
            0x11: (s('a0') * s('b0') - s('a1') * s('b1') + s('a2') * s('b2') - o['a0'] * o['b2'] + o['c']) & M54,
            0x12: (o['c'] - o['a0'] * o['b0'] - s('a1') * o['b1'] - o['a2'] * s('b2')) & M54,
            0x13: self.r3,
        }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=100)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--khz', type=int, default=1000)
    a = ap.parse_args()
    rng = random.Random(a.seed)

    def r18():
        return rng.choice([0, 1, 0x1FFFF, 0x20000, 0x3FFFF, rng.getrandbits(18), rng.getrandbits(18), rng.getrandbits(18)])

    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        dut = Dut(t, 0x5E)
        model = Model()
        for k in model.o:
            dut.write(ADDR[k], 0)
        dut.write(STEP, 0)
        model.step()
        for i in range(a.n):
            o = {k: r18() for k in ('a0', 'b0', 'a1', 'b1', 'a2', 'b2')}
            o['c'] = rng.choice([0, M54, rng.getrandbits(54), rng.getrandbits(54)])
            o['ctrl'] = 4 if rng.random() < 0.8 else 0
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
        print(f'{a.n} 回 × 4 個を比べた')
    finally:
        jtag_dr.close_target(m)
    print('すべて一致' if bad == 0 else f'{bad} 個違う')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
