#!/usr/bin/env python3
"""Tang Nano 9K の例（ポートが i_clk・i_rst_n・o_led<6> の Top。hdmi_hw のように o_tmds_* があればドックの HDMI につなぐ）を、Tang Primer 20K（GW2A-18C）向けの Veryl の
プロジェクトにして出力先に作る。Top を包む Wrap を足す（リセットは起動時に内部で作り、LED は下位 4 本だけ出す）。
ピンは examples/blink_tp20k の制約を使う。JTAG の試験は JTAG_BUSDEV・JTAG_IDCODE を指定して scripts/*_test.py で行う。

  scripts/tp20k_retarget.py <例の名前> <出力先のディレクトリ>
  target/release/veryl-gowin build <出力先>/<例の名前>       # → build/gowin/Wrap.fs
"""
import os, shutil, subprocess, sys  # noqa: E401

R = os.path.realpath(os.path.join(os.path.dirname(__file__), '..'))
ex = sys.argv[1]
src = f'{R}/examples/{ex}'
dst = os.path.join(os.path.realpath(sys.argv[2]), ex)
shutil.rmtree(dst, ignore_errors=True); os.makedirs(dst+'/constraints')
shutil.copytree(src+'/src', dst+'/src'); shutil.copy(src+'/Veryl.lock', dst)
t=open(src+'/Veryl.toml').read()
t=t.replace('GW1NR-LV9QN88PC6/I5','GW2A-LV18PG256C8/I7').replace('"GW1N-9C"','"GW2A-18C"').replace('tangnano9k','tangprimer20k')
t=t.replace('path = "../../lib/gowin"', f'path = "{R}/lib/gowin"').replace('top = "Top"','top = "Wrap"')
open(dst+'/Veryl.toml','w').write(t)
shutil.copy(f'{R}/examples/blink_tp20k/constraints/tangprimer20k.cst', dst+'/constraints/')
shutil.copy(src+'/constraints/tangnano9k.sdc', dst+'/constraints/tangprimer20k.sdc')
hdmi = 'o_tmds_clk_p' in open(src + '/src/top.veryl').read()
tmds_ports = """
    o_tmds_clk_p: output 'a logic   ,
    o_tmds_clk_n: output 'a logic   ,
    o_tmds_d_p  : output 'a logic<3>,
    o_tmds_d_n  : output 'a logic<3>,""" if hdmi else ''
tmds_conn = """
            o_tmds_clk_p          ,
            o_tmds_clk_n          ,
            o_tmds_d_p            ,
            o_tmds_d_n            ,""" if hdmi else ''
open(dst + '/src/wrap.veryl', 'w').write(f'''/// Tang Primer 20K 用の包み: リセットは起動時に内部で作り、LED は下位 4 本だけ出す。
module Wrap (
    i_clk: input  'a clock   ,
    o_led: output 'a logic<4>,{tmds_ports}
) {{
    var por : 'a logic<4>      ;
    var rstn: 'a reset_async_low;
    var led : 'a logic<6>      ;
    always_ff (i_clk) {{
        if por != 4'hf {{
            por += 1;
        }}
    }}
    assign rstn = por == 4'hf;
    unsafe (cdc) {{
        inst u_top: Top (
            i_clk                 ,
            i_rst_n: rstn         ,
            o_led  : led          ,{tmds_conn}
        );
    }}
    assign o_led = led[3:0];
}}
''')
if hdmi:
    # ドックの HDMI（P 側。N 側は同じタイルの B 側）
    with open(dst + '/constraints/tangprimer20k.cst', 'a') as f:
        for port, pin in [('o_tmds_clk_p', 'G16'), ('o_tmds_d_p[0]', 'H14'), ('o_tmds_d_p[1]', 'J15'), ('o_tmds_d_p[2]', 'K14')]:
            f.write(f'IO_LOC  "{port}" {pin};\nIO_PORT "{port}" IO_TYPE=LVCMOS33D PULL_MODE=NONE DRIVE=8;\n')
r=subprocess.run(['veryl','build'],cwd=dst,capture_output=True,text=True)
if r.returncode: print(r.stdout[-2000:], r.stderr[-2000:]); sys.exit(1)
print(dst)
