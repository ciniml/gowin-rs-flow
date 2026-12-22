#!/usr/bin/env python3
"""examples/dsp_infer（合成で推論した DSP の積和）を実機で確かめる。JTAG（ER1）でオペランドを書き、「1 歩」を進め、
r0〜r8 を読んで、Veryl のコードどおりに Python で計算した値と比べる。

  scripts/dsp_infer_test.py [-n 回数] [--seed 種]

DR の形は examples/dsp_alu と同じ（読むと {8'h5c, 値 64 ビット}）。
"""
import argparse, random, sys  # noqa: E401

import jtag_dr
from dsp_alu_test import ADDR, STEP, M54, Dut, rand_ops


def sx(v, w):
    v &= (1 << w) - 1
    return v - (1 << w) if v >> (w - 1) else v


class Model:
    """examples/dsp_infer/src/top.veryl の振る舞い（54 ビットで折り返す）。"""

    def __init__(self):
        self.o = {'a0': 0, 'b0': 0, 'a1': 0, 'b1': 0, 'c': 0, 'd': 0, 'ctrl': 0}
        self.r5 = self.r6 = self.r7 = self.r8 = 0
        self.ra = self.rb = self.rc = 0

    def comb(self):
        o = self.o
        a0, b0, a1, b1, c = o['a0'], o['b0'], o['a1'], o['b1'], o['c']
        return {
            0x10: a0 * b0 + c,
            0x11: sx(a0, 18) * sx(b0, 18) - c,
            0x12: c - a0 * sx(b0, 18),
            0x13: a0 * b0 + a1 * b1,
            0x14: sx(a0, 18) * sx(b0, 18) - sx(a1, 18) * sx(b1, 18) + c,
        }

    def step(self):
        o = self.o
        a0, b0, a1, b1, c = o['a0'], o['b0'], o['a1'], o['b1'], o['c']
        acl, clr = o['ctrl'] >> 2 & 1, o['ctrl'] >> 5 & 1
        self.r5 = ((self.r5 if acl else 0) + sx(a0, 18) * b0) & M54
        self.r6 = 0 if clr else (self.r6 - a0 * b0) & M54
        self.r7 = (sx(a0, 18) * sx(b0, 18) + a1 * b1 + (self.r7 if acl else 0)) & M54
        self.r8 = (self.ra * sx(self.rb, 18) + self.rc) & M54
        self.ra, self.rb, self.rc = a0, b0, c

    def results(self):
        r = {k: v & M54 for k, v in self.comb().items()}
        r.update({0x15: self.r5, 0x16: self.r6, 0x17: self.r7, 0x18: self.r8})
        return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=100)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--khz', type=int, default=1000)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        dut = Dut(t, 0x5C)
        model = Model()
        # 電源投入時の値（すべて 0）から合わせるため、最初に全部を書いて clr で r6 を、acl = 0 で r5・r7 を始め直す
        for k in model.o:
            dut.write(ADDR[k], 0)
        dut.write(ADDR['ctrl'], 0x20)
        for _ in range(2):
            dut.write(STEP, 0)
            model.o['ctrl'] = 0x20
            model.step()
        for i in range(a.n):
            o = rand_ops(rng)
            o['ctrl'] = (4 if rng.random() < 0.8 else 0) | (0x20 if rng.random() < 0.1 else 0)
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
        print(f'{a.n} 回 × 9 個を比べた')
    finally:
        jtag_dr.close_target(m)
    print('すべて一致' if bad == 0 else f'{bad} 個違う')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
