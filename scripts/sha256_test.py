#!/usr/bin/env python3
"""examples/sha256_tp20k（SHA-256 の圧縮関数）を実機で確かめる。乱数の長さ・中身のメッセージを
パディングしてブロックに分け、JTAG（ER1）でブロックを書いて圧縮させ、ハッシュ値を hashlib と比べる。

  JTAG_BUSDEV=3:23 JTAG_IDCODE=0x81b scripts/sha256_test.py [-n 個数] [--seed 種] [--burst 回数 --reps 繰り返し]

設計のクロック（PLL の出力）の周波数も実測して表示する。--burst は、同じブロックを続けて圧縮させる試験
（参照は下の純 Python の圧縮関数）。遅い経路を何度も使うので、高い周波数での誤りが出やすい。
"""
import argparse, hashlib, random, struct, sys, time  # noqa: E401

import jtag_dr

W = 64
MARK = 0xA5
OP_WORD, OP_START, OP_SEL = 1, 2, 3
BLOCK_CYCLES = 65  # 64 ラウンド ＋ H に足す 1 サイクル


def pad(msg):
    n = len(msg) * 8
    m = msg + b'\x80' + b'\x00' * ((55 - len(msg)) % 64) + struct.pack('>Q', n)
    assert len(m) % 64 == 0
    return [m[i:i + 64] for i in range(0, len(m), 64)]


def primes(n):
    ps, k = [], 2
    while len(ps) < n:
        if all(k % p for p in ps):
            ps.append(k)
        k += 1
    return ps


def iroot(n, k):
    lo, hi = 0, 1 << (n.bit_length() // k + 1)
    while lo < hi:
        m = (lo + hi + 1) // 2
        lo, hi = (m, hi) if m**k <= n else (lo, m - 1)
    return lo


M32 = 0xFFFFFFFF
K = [iroot(p << 96, 3) & M32 for p in primes(64)]
H0 = [iroot(p << 64, 2) & M32 for p in primes(8)]


def rotr(x, n):
    return (x >> n | x << (32 - n)) & M32


def schedule(block):
    w = list(struct.unpack('>16I', block))
    for i in range(16, 64):
        a, b = w[i - 15], w[i - 2]
        w.append((w[i - 16] + w[i - 7] + (rotr(a, 7) ^ rotr(a, 18) ^ a >> 3) + (rotr(b, 17) ^ rotr(b, 19) ^ b >> 10)) & M32)
    return [x + k for x, k in zip(w, K)]


def compress(hs, wk):
    a, b, c, d, e, f, g, h = hs
    for x in wk:
        t = h + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + (e & f ^ ~e & g) + x
        u = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + (a & b ^ a & c ^ b & c)
        a, b, c, d, e, f, g, h = (t + u) & M32, a, b, c, (d + t) & M32, e, f, g
    return [(x + y) & M32 for x, y in zip(hs, (a, b, c, d, e, f, g, h))]


class Dut:
    def __init__(self, tap):
        self.t = tap

    def scan(self, v=0):
        r = self.t.dr(v, W)
        if r >> 56 != MARK:
            sys.exit(f'DR の印が違う: {r:#018x}（ビットストリームが sha256_tp20k でない？）')
        return r

    def cmd(self, op, addr=0, data=0):
        return self.scan(1 << 63 | op << 60 | addr << 32 | data)

    def status(self):
        r = self.scan()
        return (r >> 55) & 1, (r >> 48) & 0x7F, (r >> 32) & 0xFFFF, r & 0xFFFFFFFF

    def hash_blocks(self, blocks):
        cycles = []
        for k, b in enumerate(blocks):
            for i, w in enumerate(struct.unpack('>16I', b)):
                self.cmd(OP_WORD, i, w)
            self.cmd(OP_START, 0, int(k == 0))
            # JTAG の 1 回の走査は 65 サイクルよりずっと長いので、次の読みでは終わっている
            busy, _, cyc, _ = self.status()
            if busy:
                sys.exit('圧縮が終わらない')
            cycles.append(cyc)
        return self.digest(), cycles

    def digest(self):
        words = []
        for i in range(8):
            self.cmd(OP_SEL, i)
            words.append(self.status()[3])
        return struct.pack('>8I', *words)

    def mhz(self):
        """設計のクロックの周波数（27 MHz の 65536 サイクルの間に数えた数から）。"""
        self.cmd(OP_SEL, 8)
        return self.status()[3] * 27 / 65536

    def burst(self, block, reps):
        for i, w in enumerate(struct.unpack('>16I', block)):
            self.cmd(OP_WORD, i, w)
        self.cmd(OP_START, 0, (reps - 1) << 8 | 1)
        end = time.time() + 10
        while self.status()[0]:
            if time.time() > end:
                sys.exit('圧縮が終わらない')
        return self.digest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=200)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--burst', type=int, default=0)
    ap.add_argument('--reps', type=int, default=2000)
    ap.add_argument('--khz', type=int, default=1000)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    msgs = [b'', b'abc', b'abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq', b'a' * 55, b'a' * 56, b'a' * 64]
    msgs = msgs[:a.n]
    while len(msgs) < a.n:
        msgs.append(rng.randbytes(rng.choice([rng.randrange(0, 64), rng.randrange(64, 300)])))

    m = jtag_dr.open_target(a.khz, idcode=jtag_dr.IDCODE_GW2A18)
    bad = nblocks = 0
    try:
        t = jtag_dr.Tap(m)
        t.ir(jtag_dr.IR_ER1)
        dut = Dut(t)
        print(f'設計のクロック: {dut.mhz():.2f} MHz')
        for i, msg in enumerate(msgs):
            blocks = pad(msg)
            got, cycles = dut.hash_blocks(blocks)
            nblocks += len(blocks)
            exp = hashlib.sha256(msg).digest()
            if got != exp or any(c != BLOCK_CYCLES for c in cycles):
                bad += 1
                print(f'違う: {i} 番目（{len(msg)} バイト）: {got.hex()} 期待 {exp.hex()}、サイクル {cycles}')
        print(f'メッセージ {len(msgs)} 個（ブロック {nblocks} 個）を比べた')
        bb = 0
        for _ in range(a.burst):
            block = rng.randbytes(64)
            got = dut.burst(block, a.reps)
            hs, wk = H0, schedule(block)
            for _ in range(a.reps):
                hs = compress(hs, wk)
            bb += got != struct.pack('>8I', *hs)
        if a.burst:
            print(f'連続圧縮 {a.burst} 回 × {a.reps} ブロック: {bb} 回違う')
            bad += bb
    finally:
        jtag_dr.close_target(m)
    print('すべて一致' if bad == 0 else f'{bad} 個違う')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
