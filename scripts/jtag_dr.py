#!/usr/bin/env python3
"""Tang Nano 9K のオンボード USB-JTAG（FT2232 互換、A 側の MPSSE）で、GW_JTAG のユーザー DR を読み書きする。

  scripts/jtag_dr.py idcode                 IDCODE を読む（JTAG がつながっているかの確認）
  scripts/jtag_dr.py read  <W> [--er2]      IR を ER1（0x42。--er2 なら ER2 = 0x43）にして W ビットの DR を読む
  scripts/jtag_dr.py write <W> <値> [--er2]  W ビットの DR に値を書き（同時に読み）、読んだ値を出す

値は LSB から送る（DR の bit 0 が最初）。TAP は読むだけでも Update-DR を通る（read は 0 を書く）ので、
書くかどうかは回路の側で DR のビットを見て決めること（例 jtag_probe は bit 63）。送る命令は TAP のリセット・IDCODE（0x11）・ER1・ER2 だけで、
コンフィグにかかわる命令（消去・書き込みなど）は送らない。
openFPGALoader と同じく libftdi で 0403:6010 の A 側を開く（openFPGALoader と同時には使えない）。
"""
import argparse, ctypes, os, sys

IR_LEN = 8
# GW1N(R)-9C（上位 4 ビットの版番号は比べない）。IDCODE がこれと違う機器（ほかの基板）には ER1・ER2 を送らない
IDCODE_GW1N9C = 0x0100481B  # openFPGALoader の part.hpp の GW1N(R)-9C
IDCODE_GW2A18 = 0x0000081B  # GW2A(R)-18(C)（Tang Primer 20K・Tang Nano 20K）
IR_IDCODE, IR_ER1, IR_ER2 = 0x11, 0x42, 0x43
ALLOWED_IR = {IR_IDCODE, IR_ER1, IR_ER2}

lib = ctypes.CDLL('libftdi1.so.2')
lib.ftdi_new.restype = ctypes.c_void_p
lib.ftdi_get_error_string.restype = ctypes.c_char_p
for f in ('ftdi_set_interface', 'ftdi_usb_open', 'ftdi_usb_reset', 'ftdi_set_bitmode', 'ftdi_set_latency_timer',
          'ftdi_write_data', 'ftdi_read_data', 'ftdi_usb_close', 'ftdi_tcioflush', 'ftdi_get_error_string', 'ftdi_free',
          'ftdi_usb_open_desc_index', 'ftdi_usb_open_bus_addr'):
    getattr(lib, f).argtypes = None


class Mpsse:
    def __init__(self, khz, index=None, busdev=None):
        """index: 0403:6010 の何台目か。busdev: (バス, デバイス番号) で 1 台だけを開く（ほかの機器に触れない）。"""
        self.ctx = ctypes.c_void_p(lib.ftdi_new())
        self.chk(lib.ftdi_set_interface(self.ctx, 1), 'set_interface')  # INTERFACE_A
        if busdev is not None:
            r = lib.ftdi_usb_open_bus_addr(self.ctx, busdev[0], busdev[1])
        else:
            r = lib.ftdi_usb_open_desc_index(self.ctx, 0x0403, 0x6010, None, None, index)
        if r < 0:
            lib.ftdi_free(self.ctx)
            raise OSError(f'usb_open {busdev or index}: {r}')
        lib.ftdi_usb_reset(self.ctx)
        self.chk(lib.ftdi_set_latency_timer(self.ctx, 2), 'latency')
        self.chk(lib.ftdi_set_bitmode(self.ctx, 0, 0x00), 'bitmode reset')
        self.chk(lib.ftdi_set_bitmode(self.ctx, 0, 0x02), 'bitmode mpsse')
        lib.ftdi_tcioflush(self.ctx)
        div = max(0, 30000 // khz // 2 - 1)  # 60 MHz / ((1 + div) * 2)、/5 なし
        # /5 なし、適応クロックなし、3 相なし、下位バイト: TCK=0 TDI=1 TDO=2(入力) TMS=3（値 0x08、向き 0x0B）
        self.write(bytes([0x8A, 0x97, 0x8D, 0x80, 0x08, 0x0B, 0x86, div & 0xFF, div >> 8, 0x85]))
        self.out = bytearray()
        self.nread = 0

    def chk(self, r, what):
        if r < 0:
            sys.exit(f'{what}: {r} {lib.ftdi_get_error_string(self.ctx).decode()}')

    def write(self, b):
        self.chk(lib.ftdi_write_data(self.ctx, bytes(b), len(b)), 'write')

    def read(self, n):
        buf = ctypes.create_string_buffer(n)
        got = bytearray()
        for _ in range(1000):
            r = lib.ftdi_read_data(self.ctx, ctypes.byref(buf, 0), n - len(got))
            self.chk(r, 'read')
            got += buf.raw[:r]
            if len(got) == n:
                return bytes(got)
        sys.exit(f'read: {len(got)}/{n} バイトしか来ない')

    def close(self):
        lib.ftdi_set_bitmode(self.ctx, 0, 0x00)  # MPSSE をやめてから閉じる（openFPGALoader と同じ）
        lib.ftdi_usb_close(self.ctx)
        lib.ftdi_free(self.ctx)

    # TMS を n ビット（LSB から）。TDI は tdi に保つ。read なら最後の TDO を返す
    def tms(self, bits, n, tdi=0, read=False):
        self.out += bytes([0x6B if read else 0x4B, n - 1, (bits & 0x7F) | (tdi << 7)])
        if read:
            self.nread += 1

    def flush(self):
        self.out += bytes([0x87])
        self.write(self.out)
        self.out = bytearray()
        n, self.nread = self.nread, 0
        return self.read(n) if n else b''

    def shift(self, value, w, tms_last):
        """Shift 状態で w ビットを出し入れする（最後のビットで TMS=1 にして Exit1 へ）。読んだ値を返す。"""
        assert w >= 1
        nb = w - 1
        start = self.nread
        full, rest = divmod(nb, 8)
        if full:
            data = (value & ((1 << (full * 8)) - 1)).to_bytes(full, 'little')
            self.out += bytes([0x39, (full - 1) & 0xFF, (full - 1) >> 8]) + data
            self.nread += full
        if rest:
            self.out += bytes([0x3B, rest - 1, (value >> (full * 8)) & ((1 << rest) - 1)])
            self.nread += 1
        self.tms(1 if tms_last else 0, 1, tdi=(value >> nb) & 1, read=True)
        rx = self.flush()[start:]
        v = int.from_bytes(rx[:full], 'little') if full else 0
        i = full
        if rest:
            v |= (rx[i] >> (8 - rest)) << (full * 8)
            i += 1
        v |= ((rx[i] >> 7) & 1) << nb
        return v


class Tap:
    def __init__(self, m):
        self.m = m
        m.tms(0b011111, 6)  # Test-Logic-Reset → Run-Test/Idle
        m.flush()

    def ir(self, code):
        if code not in ALLOWED_IR:
            raise ValueError(f'IR {code:#x} は送らない')
        self.m.tms(0b0011, 4)  # RTI → Select-DR → Select-IR → Capture-IR → Shift-IR
        self.m.shift(code, IR_LEN, True)  # → Exit1-IR
        self.m.tms(0b01, 2)  # → Update-IR → RTI
        self.m.flush()

    def dr(self, value, w):
        self.m.tms(0b001, 3)  # RTI → Select-DR → Capture-DR → Shift-DR
        v = self.m.shift(value, w, True)  # → Exit1-DR
        # → Update-DR → RTI。GW_JTAG の出力は TCK 1 回分遅れるので、Update-DR を回路に見せるため RTI で 3 回送る
        self.m.tms(0b00001, 5)
        self.m.flush()
        return v


def parse_busdev(s):
    """`3:23` → (3, 23)。"""
    b, d = s.split(':')
    return int(b), int(d)


def open_target(khz=1000, idcode=None, busdev=None):
    """目的の FPGA の Mpsse を返す。

    busdev（引数か環境変数 JTAG_BUSDEV の `バス:番号`）があれば、その 1 台だけを開いて IDCODE を確かめる。
    なければ 0403:6010 を順に開いて IDCODE を読む（ほかの基板も開くので、使用中の基板があるときは busdev を指定する）。
    idcode を省くと JTAG_IDCODE（なければ GW1N(R)-9C）。
    """
    if idcode is None:
        idcode = int(os.environ.get('JTAG_IDCODE', hex(IDCODE_GW1N9C)), 0)
    busdev = busdev or (parse_busdev(os.environ['JTAG_BUSDEV']) if os.environ.get('JTAG_BUSDEV') else None)
    if busdev is not None:
        c = Mpsse(khz, busdev=busdev)
        t = Tap(c)
        t.ir(IR_IDCODE)
        idc = t.dr(0, 32)
        print(f'機器 {busdev[0]}:{busdev[1]}: IDCODE {idc:#010x}', file=sys.stderr)
        if (idc ^ idcode) & 0x0FFFFFFF != 0:
            c.close()
            sys.exit(f'{busdev[0]}:{busdev[1]} の IDCODE が {idcode:#010x} でない')
        return c
    m = None
    for index in range(8):
        try:
            c = Mpsse(khz, index)
        except OSError as e:
            print(e, file=sys.stderr)
            break
        t = Tap(c)
        t.ir(IR_IDCODE)
        idc = t.dr(0, 32)
        print(f'機器 {index}: IDCODE {idc:#010x}', file=sys.stderr)
        if (idc ^ idcode) & 0x0FFFFFFF == 0 and m is None:  # 上位 4 ビットは版番号なので比べない
            m = c
        else:
            c.close()
    if m is None:
        sys.exit(f'IDCODE {idcode:#010x} の機器がない')
    return m


def close_target(m):
    """IR を IDCODE に戻してから閉じる（ER1 のままにしない）。"""
    try:
        Tap(m).ir(IR_IDCODE)
    except SystemExit:
        pass
    m.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['idcode', 'read', 'write', 'seq'])
    ap.add_argument('width', nargs='?', type=int, default=32)
    ap.add_argument('value', nargs='*', help='write: 書く値。seq: r（読む）か書く値を並べ、1 回の接続で順に行う')
    ap.add_argument('--er2', action='store_true')
    ap.add_argument('--khz', type=int, default=1000, help='TCK（kHz、既定 1000）')
    ap.add_argument('-n', type=int, default=1, help='繰り返す回数')
    ap.add_argument('--idcode', type=lambda s: int(s, 0), default=None, help='使う FPGA の IDCODE（既定は JTAG_IDCODE か GW1N(R)-9C）')
    ap.add_argument('--busdev', type=parse_busdev, default=None, help='開く機器 `バス:番号`（既定は JTAG_BUSDEV。ほかの機器に触れない）')
    a = ap.parse_args()
    m = open_target(a.khz, a.idcode, a.busdev)
    if a.cmd == 'idcode':
        m.close()
        return
    try:
        t = Tap(m)
        t.ir(IR_ER2 if a.er2 else IR_ER1)
        hexw = (a.width + 3) // 4
        if a.cmd == 'seq':
            ops = a.value
        elif a.cmd == 'write':
            ops = [a.value[0] if a.value else '0'] * a.n
        else:
            ops = ['r'] * a.n
        for op in ops:
            w = 0 if op == 'r' else int(op, 0)
            v = t.dr(w, a.width)
            print(f'{op}: {v:#0{hexw + 2}x}' if a.cmd == 'seq' else f'{v:#0{hexw + 2}x}')
    finally:
        close_target(m)


if __name__ == '__main__':
    main()
