#!/usr/bin/env python3
"""examples/dsp_alu（MULTALU18X18・MULTADDALU18X18）を実機で確かめる。JTAG（ER1）でオペランドを書き、DSP の結果を読んで、
Python で計算した値と比べる。1 回の接続ですべて行う（Tang Nano 9K の USB-JTAG は開け閉めが多いと固まる）。

  scripts/dsp_alu_test.py [-n 回数] [--seed 種] [--log 記録.json]

--log で、書いた値・歩・読んだ値をすべて記録する（scripts/sim/dsp_alu_replay.py で動作モデルと比べる）。

DR（72 ビット）は書くとき {1, 番地 7 ビット, データ 64 ビット}、読むと {8'h5a, 前のスキャンで選んだ番地の値 64 ビット}。
"""
import argparse, random, sys  # noqa: E401

import jtag_dr

M54 = (1 << 54) - 1
W = 72


class Dut:
    def __init__(self, tap, mark=0x5A):
        self.mark = mark
        self.t = tap
        self.sel = None
        self.log = []

    def scan(self, addr, data=0, write=False):
        v = self.t.dr((int(write) << 71) | (addr << 64) | data, W)
        if v >> 64 != self.mark:
            sys.exit(f'DR の印が違う: {v:#020x}（ビットストリームが dsp_alu でない？）')
        self.sel = addr
        return v & ((1 << 64) - 1)

    def write(self, addr, data):
        self.scan(addr, data, True)
        self.log.append(['w', addr, data])

    def read(self, addr):
        if self.sel != addr:
            self.scan(addr)
        v = self.scan(addr)
        self.log.append(['r', addr, v])
        return v


def sx(v, w, signed):
    v &= (1 << w) - 1
    return v - (1 << w) if signed and v >> (w - 1) else v


def expect(o):
    asg, bsg = o['ctrl'] & 1, (o['ctrl'] >> 1) & 1
    p0 = sx(o['a0'], 18, asg) * sx(o['b0'], 18, bsg)
    p1 = sx(o['a1'], 18, asg) * sx(o['b1'], 18, bsg)
    c, d = o['c'], o['d']
    return {
        0x10: p0 + c,
        0x11: p0 - c,
        0x12: p0 + d,
        0x13: p0 + p1,
        0x14: p0 - p1,
        0x15: p0 + p1 + c,
    }, p0, p1


def rand_ops(rng):
    def r18():
        return rng.choice([0, 1, 0x1FFFF, 0x20000, 0x3FFFF, rng.getrandbits(18), rng.getrandbits(18), rng.getrandbits(18)])

    return {
        'a0': r18(), 'b0': r18(), 'a1': r18(), 'b1': r18(),
        'c': rng.choice([0, M54, rng.getrandbits(54), rng.getrandbits(54)]),
        'd': rng.choice([0, M54, rng.getrandbits(54), rng.getrandbits(54)]),
        'ctrl': rng.getrandbits(2),
    }


ADDR = {'a0': 1, 'b0': 2, 'a1': 3, 'b1': 4, 'c': 5, 'd': 6, 'ctrl': 7}
STEP = 8


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=50, help='組合せの結果（r0〜r5）を試す回数')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--khz', type=int, default=1000)
    ap.add_argument('--log', help='やり取りを JSON で書き出す')
    ap.add_argument('--variant2', action='store_true',
                    help='examples/dsp_alu2 用: 乱数で書き込み・歩・読み出しを並べて記録するだけ（期待値は dsp_alu_replay.py --variant2 のモデル）')
    a = ap.parse_args()
    rng = random.Random(a.seed)
    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        dut = Dut(t, 0x5B if a.variant2 else 0x5A)
        if a.variant2:
            for i in range(a.n):
                o = rand_ops(rng)
                o['ctrl'] = rng.getrandbits(5) | (32 if rng.random() < 0.1 else 0)
                for k, v in o.items():
                    if rng.random() < 0.7:
                        dut.write(ADDR[k], v)
                for _ in range(rng.choice([0, 1, 1, 2])):
                    dut.write(STEP, 0)
                for addr in range(0x10, 0x19):
                    dut.read(addr)
            print(f'{a.n} 回を記録した（scripts/sim/dsp_alu_replay.py --variant2 で比べる）')
            return

        def load(o):
            for k, v in o.items():
                dut.write(ADDR[k], v)
            for k, v in o.items():
                got = dut.read(ADDR[k])
                if got != v:
                    sys.exit(f'書いた {k} が読めない: {got:#x} != {v:#x}')

        # 組合せ（r0〜r5）
        for i in range(a.n):
            o = rand_ops(rng)
            load(o)
            exp, _, _ = expect(o)
            for addr, e in exp.items():
                got = dut.read(addr)
                if got != e & M54:
                    bad += 1
                    print(f'違う: r{addr - 0x10} 試行 {i} {o}: {got:#016x} 期待 {e & M54:#016x}')
        print(f'組合せ: {a.n} 回 × 6 個を比べた')

        # 累算（r6 = MULTALU18X18 モード 1、r7 = MULTADDALU18X18 モード 1）と、レジスタを通した r8
        acc6 = acc7 = None
        hist = []  # r8: 入力のレジスタ → 出力のレジスタ
        for i in range(max(8, a.n // 2)):
            o = rand_ops(rng)
            o['ctrl'] |= (0 if i % 5 == 0 else 4)  # ときどき ACCLOAD = 0（積から始め直す）
            load(o)
            _, p0, p1 = expect(o)
            dut.write(STEP, 0)
            acl = (o['ctrl'] >> 2) & 1
            acc6 = (acc6 if acl else 0) + p0
            acc7 = (acc7 if acl else 0) + p0 + p1
            hist.append(o)
            for addr, e, name in [(0x16, acc6, 'r6（ACC + A*B）'), (0x17, acc7, 'r7（ACC + A0*B0 + A1*B1）')]:
                got = dut.read(addr)
                if got != e & M54:
                    bad += 1
                    print(f'違う: {name} 歩 {i} ACCLOAD={acl}: {got:#016x} 期待 {e & M54:#016x}')
            # r8: A・B・C は 1 歩目で入力のレジスタに入り、2 歩目で出力のレジスタに出る（今の値は 1 歩前の入力のもの）。
            # 符号（ASIGN・BSIGN）はレジスタに通していないので、今の ctrl で決まる
            if len(hist) >= 2:
                e8, _, _ = expect({**hist[-2], 'ctrl': hist[-1]['ctrl']})
                got = dut.read(0x18)
                if got != e8[0x10] & M54:
                    bad += 1
                    # どの歩の積と C の組合せなら合うか（パイプラインの段数の確かめ）
                    hit = []
                    for pa in range(1, min(4, len(hist)) + 1):
                        for sa in range(1, min(4, len(hist)) + 1):
                            for ca in range(0, min(4, len(hist)) + 1):
                                ctl = hist[-sa]['ctrl']
                                pv = sx(hist[-pa]['a0'], 18, ctl & 1) * sx(hist[-pa]['b0'], 18, ctl >> 1 & 1)
                                cv = hist[-ca]['c'] if ca else 0
                                if (pv + cv) & M54 == got:
                                    hit.append(f'A・B は {pa - 1} 歩前・符号は {sa - 1} 歩前・C は {"なし" if ca == 0 else f"{ca - 1} 歩前"}')
                    print(f'違う: r8（レジスタ付き A*B + C） 歩 {i}: {got:#016x} 期待 {e8[0x10] & M54:#016x} 合う組: {hit}')
        print(f'累算・レジスタ: {max(8, a.n // 2)} 歩')
    finally:
        jtag_dr.close_target(m)
        if a.log:
            import json
            json.dump(dut.log, open(a.log, 'w'))
    print('すべて一致' if bad == 0 else f'{bad} 個違う')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
