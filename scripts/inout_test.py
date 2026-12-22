#!/usr/bin/env python3
"""examples/inout_hw（双方向のポート）を実機で確かめる。JTAG（ER1）で io_p[3:0] に出す値と出力の許可の 256 通りを書き、
ピンから読んだ値を読み戻して比べる。出さないピンはプルアップ（io_p[1:0]）・プルダウン（io_p[3:2]）の値になるはず。
io_p はピン 25〜28（下側のピンヘッダ）。何もつながないこと。

  scripts/inout_test.py [--led5-off]   最後に LED5（TBUF）の出力の許可を 0 にする（'z。プルアップで消える）
"""
import argparse, sys  # noqa: E401

import jtag_dr

PULL = 0b0011  # 1: プルアップ、0: プルダウン


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--khz', type=int, default=1000)
    ap.add_argument('--led5-off', action='store_true')
    a = ap.parse_args()
    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        for c in range(256):
            t.dr((1 << 31) | (1 << 8) | c, 32)
            r = t.dr(0, 32)  # bit 31 が 0 なので書かない
            out, oe = c & 15, c >> 4
            exp = (oe & out) | (~oe & PULL & 15)
            rd = (r >> 8) & 15
            if r >> 16 != 0xC0DE or r & 0xFF != c or rd != exp:
                bad += 1
                print(f'NG: 出す値 {out:04b} 許可 {oe:04b} → 読んだ {rd:04b}（期待 {exp:04b}）DR {r:08x}')
        if a.led5_off:
            t.dr(1 << 31, 32)
    finally:
        jtag_dr.close_target(m)
    print(f'不一致 {bad} / 256')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
