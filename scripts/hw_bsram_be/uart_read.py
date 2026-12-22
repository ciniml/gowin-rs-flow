#!/usr/bin/env python3
"""FT2232 の B 側（Tang Nano 9K の UART）を libftdi で読む。 uart_read.py 秒数 出力ファイル"""
import ctypes, sys, time
lib = ctypes.CDLL('libftdi1.so.2')
lib.ftdi_new.restype = ctypes.c_void_p
for f in ('ftdi_set_interface', 'ftdi_usb_open', 'ftdi_set_baudrate', 'ftdi_set_line_property', 'ftdi_read_data',
          'ftdi_usb_close', 'ftdi_usb_purge_rx_buffer', 'ftdi_set_latency_timer'):
    getattr(lib, f).argtypes = None
ctx = ctypes.c_void_p(lib.ftdi_new())
lib.ftdi_get_error_string.restype = ctypes.c_char_p
def chk(r, what):
    if r < 0:
        sys.exit(f'{what}: {r} {lib.ftdi_get_error_string(ctx)}')
chk(lib.ftdi_set_interface(ctx, 2), 'set_interface')  # INTERFACE_B
chk(lib.ftdi_usb_open(ctx, 0x0403, 0x6010), 'usb_open')
chk(lib.ftdi_set_baudrate(ctx, 115200), 'baudrate')
chk(lib.ftdi_set_line_property(ctx, 8, 0, 0), 'line')  # 8 bit, 1 stop, no parity
lib.ftdi_set_latency_timer(ctx, 2)
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 5
out = bytearray(); buf = ctypes.create_string_buffer(4096); t0 = time.time()
while time.time() - t0 < secs:
    n = lib.ftdi_read_data(ctx, buf, 4096)
    if n < 0: sys.exit(f'read: {n}')
    out += buf.raw[:n]
    if n == 0: time.sleep(0.01)
lib.ftdi_usb_close(ctx)
if len(sys.argv) > 2: open(sys.argv[2], 'wb').write(out)
print(len(out), 'bytes')
