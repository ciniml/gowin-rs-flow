#!/usr/bin/env python3
"""examples/mul36_hw（DSP の 36 ビットの乗算器 MULT36X36・MULTALU36X18）を実機で確かめる。JTAG（ER1）で x・y を書き、
「1 歩」を進め、結果を読んで、Veryl のコードどおりに Python で計算した値と比べる。

  scripts/mul36_test.py [-n 回数] [--seed 種]
"""
import argparse, random, sys  # noqa: E401

import jtag_dr
from dsp_alu_test import STEP, Dut


def sx(v, w):
    v &= (1 << w) - 1
    return v - (1 << w) if v >> (w - 1) else v


def bits(v, hi, lo):
    return (v >> lo) & ((1 << (hi - lo + 1)) - 1)


class Model:
    def __init__(self):
        self.x = self.y = 0
        self.r4 = self.r5 = self.r6 = self.r6a = 0

    def step(self):
        self.r4 = (bits(self.x, 19, 0) * sx(bits(self.y, 35, 18), 18)) & ((1 << 38) - 1)
        self.r5 = (sx(self.x, 36) * sx(self.y, 36)) & ((1 << 72) - 1)
        self.r6 = self.r6a
        self.r6a = self.y * bits(self.x, 35, 18)

    def results(self):
        x, y = self.x, self.y
        m = lambda w: (1 << w) - 1  # noqa: E731
        r0 = x * y
        r1 = (sx(x, 36) * sx(y, 36)) & m(72)
        return {
            0x10: r0 & m(64), 0x11: r0 >> 64,
            0x12: r1 & m(64), 0x13: r1 >> 64,
            0x14: (x * bits(y, 17, 0)) & m(54),
            0x15: (sx(bits(x, 29, 0), 30) * sx(bits(y, 11, 0), 12)) & m(42),
            0x16: self.r4,
            0x17: self.r5 & m(64), 0x18: self.r5 >> 64,
            0x19: self.r6,
        }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=100)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--khz', type=int, default=1000)
    a = ap.parse_args()
    rng = random.Random(a.seed)

    def r36():
        return rng.choice([0, 1, (1 << 36) - 1, 1 << 35, (1 << 35) - 1, 1 << 17, 1 << 18, (1 << 18) - 1, 0x3FFFF << 18,
                           rng.getrandbits(36), rng.getrandbits(36), rng.getrandbits(36), rng.getrandbits(36)])

    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        dut = Dut(t, 0x36)
        model = Model()
        dut.write(1, 0)
        dut.write(2, 0)
        dut.write(STEP, 0)
        model.step()
        for i in range(a.n):
            if rng.random() < 0.8:
                model.x = r36()
                dut.write(1, model.x)
            if rng.random() < 0.8:
                model.y = r36()
                dut.write(2, model.y)
            for _ in range(rng.choice([0, 1, 1, 2])):
                dut.write(STEP, 0)
                model.step()
            for addr, e in model.results().items():
                got = dut.read(addr)
                if got != e:
                    bad += 1
                    print(f'違う: {addr:#x} 試行 {i} x={model.x:#x} y={model.y:#x}: {got:#x} 期待 {e:#x}')
        print(f'{a.n} 回 × 10 個を比べた')
    finally:
        jtag_dr.close_target(m)
    print('すべて一致' if bad == 0 else f'{bad} 個違う')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
