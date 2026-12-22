#!/usr/bin/env python3
"""examples/oreg_tp20k（IO の中に入れた出力と入力の FF）を Tang Primer 20K で確かめる。JTAG（ER1）で D・CE・セット／リセットを
ランダムに書き、パッドの値と、それを IO の中の FF で読んだ値（rd）を、FF の振る舞いのモデルと比べる。起動直後の値（初期値）と、
交互モードでのクロックの向き（立ち上がり・立ち下がり）も確かめる。LED の 4 本を使う（点滅するだけ）。

  JTAG_BUSDEV=<バス:番号> JTAG_IDCODE=0x81b scripts/oreg_test.py [-n 回数]
"""
import argparse, random, sys  # noqa: E401

import jtag_dr

INIT = [0, 1, 1, 0]   # セット／リセットの値と、起動直後の値
HAS_CE = [1, 1, 1, 0]
# rd の起動直後の値: パッドの値を読み続けるが、rd[2] は CE（起動直後は 0）なので初期値の 0 のまま
INIT_RD = [0, 1, 0, 0]
W = 1 << 47


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--khz', type=int, default=1000)
    ap.add_argument('-n', type=int, default=500)
    a = ap.parse_args()
    m = jtag_dr.open_target(a.khz)
    bad = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        r = t.dr(0, 48)  # bit 47 が 0 なので書かない
        if r >> 32 != 0x0E6E:
            sys.exit(f'DR の目印が違う: {r:08x}（書き込んだ設計が違う？）')
        rd = [(r >> 16 + i) & 1 for i in range(4)]
        q = INIT[:]
        if r & 0xFF == 0:
            print(f'起動直後の rd: {"".join(map(str, rd[::-1]))}（期待 {"".join(map(str, INIT_RD[::-1]))}）')
            bad += rd != INIT_RD
        else:
            print('起動直後の値は調べない（書き込んでから、すでに試験した）。モデルは最初の書き込みから合わせる')
            q = None
        rnd = random.Random(1)
        for k in range(a.n):
            d, ce, sr = rnd.getrandbits(4), rnd.getrandbits(4), rnd.getrandbits(4) & rnd.getrandbits(4)
            t.dr(W | 1 << 12 | sr << 8 | ce << 4 | d, 48)
            if q is None:  # 前の試験の続き: 出力の FF の値はわからないので、最初は CE・セット／リセットを全部有効にする
                q, rd = INIT[:], INIT_RD[:]
                ce, sr = 0b1111, 0b1111
                t.dr(W | 1 << 12 | sr << 8 | ce << 4 | d, 48)
            for i in range(4):
                if sr >> i & 1:
                    q[i] = INIT[i]
                elif ce >> i & 1 or not HAS_CE[i]:
                    q[i] = d >> i & 1
            # rd[2] は CE、rd[3] は同期リセットを出力の FF と共有する
            for i in range(4):
                if i == 3 and sr >> 3 & 1:
                    rd[i] = 0
                elif i != 2 or ce >> 2 & 1:
                    rd[i] = q[i]
            r = t.dr(0, 48)
            got = [(r >> 16 + i) & 1 for i in range(4)]
            if got != rd:
                bad += 1
                if bad < 10:
                    print(f'NG {k}: D {d:04b} CE {ce:04b} SR {sr:04b} → 読んだ {"".join(map(str, got[::-1]))}（期待 {"".join(map(str, rd[::-1]))}）')
        # 出力の許可（OEN。配置が反転の LUT を IO ロジックに吸収する）: 0 を出してから許可を外すと、プルアップで 1 に戻る
        for oe, want in ((1, [0, 0, 0, 0]), (0, [1, 1, 1, 1]), (1, [0, 0, 0, 0])):
            for _ in range(2):
                r = t.dr(W | oe << 12 | 0b1111 << 4, 48)  # D 0、CE 全部
            r = t.dr(0, 48)
            got = [(r >> 16 + i) & 1 for i in range(4)]
            print(f'出力の許可 {oe}: rd {"".join(map(str, got[::-1]))}（期待 {"".join(map(str, want[::-1]))}）')
            bad += got != want
        # 交互モード: 立ち上がりの FF は前のクロックの値、立ち下がりの FF は同じクロックの値を出す
        # 切り替えた直後のクロックは、FF がまだ前の値なので、モードに入れてから記録を消す
        t.dr(W | 1 << 13 | 1 << 12, 48)
        t.dr(W | 1 << 14 | 1 << 13 | 1 << 12, 48)
        for _ in range(20):
            r = t.dr(W | 1 << 13 | 1 << 12, 48)
        flag, iflag = (r >> 20) & 15, (r >> 24) & 15
        print(f'交互モードの不一致: パッド {flag:04b}、rd {iflag:04b}（期待 0000・0000）')
        bad += flag != 0 or iflag != 0
        t.dr(W | 1 << 12 | 0xF, 48)  # 試験した印（CE は 0 なので FF は変わらない）
    finally:
        jtag_dr.close_target(m)
    print(f'不一致 {bad}（{a.n} 回）')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
