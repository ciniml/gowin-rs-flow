#!/usr/bin/env python3
"""examples/bsram_x9_hw（X9 の BSRAM と、読み書きのクロックが違う BSRAM）を実機で確かめる。JTAG（ER1）で状態を 2 回読み、
M1〜M4 の誤りが 0 で、検査の回数・周回が進んでいることを確かめる。

  scripts/bsram_x9_test.py [--wait 秒]
"""
import argparse, sys, time  # noqa: E401

import jtag_dr

NAMES = ['M1（9×2048、2 クロック）', 'M2（18×1024、同じクロック）', 'M3（36×512 の ROM）', 'M4（18×1024 の SP）']


def read(t):
    v = t.dr(0, 64)
    return [((v >> (16 * i)) & 0xFF, (v >> (16 * i + 8)) & 0xFF) for i in range(4)]  # (回数, 誤り)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--khz', type=int, default=1000)
    ap.add_argument('--wait', type=float, default=0.3)
    a = ap.parse_args()
    m = jtag_dr.open_target(a.khz)
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        s0 = read(t)
        time.sleep(a.wait)
        s1 = read(t)
    finally:
        jtag_dr.close_target(m)
    ok = True
    for name, (n0, e0), (n1, e1) in zip(NAMES, s0, s1):
        good = e1 == 0 and n0 != n1
        ok &= good
        print(f'{name}: 回数 {n0} → {n1}、誤り {e1}  {"OK" if good else "NG"}')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
