#!/usr/bin/env python3
"""実機（examples/dsp_alu）で記録したやり取り（scripts/dsp_alu_test.py --log）を、scripts/sim/gowin_dsp_sim.v の動作モデルに
流して、読んだ値が実機と同じかを比べる（モデルが実機と同じ振る舞いかの確かめ）。

  scripts/sim/dsp_alu_replay.py <記録.json> [--variant2]

テストベンチの 9 個のセルは examples/dsp_alu/src/top.veryl（--variant2 なら examples/dsp_alu2）と同じパラメータにしておくこと。
書き込み（番地 1〜7）はオペランドのレジスタに入れ、番地 8 は「1 歩」（CE を 1 周期 1）、読み出しは結果をそのとき比べる。
"""
import json, os, subprocess, sys, tempfile

CELLS = '''
  MULTALU18X18 #(.MULTALU18X18_MODE(0)) m0 (.A(a0), .B(b0), .C(c), .D(54'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[0]), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(0), .C_ADD_SUB(1)) m1 (.A(a0), .B(b0), .C(c), .D(54'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[1]), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(2)) m2 (.A(a0), .B(b0), .C(54'd0), .D(d), .CASI(55'd0), .ACCLOAD(1'b0), .ASIGN(asg), .BSIGN(bsg), .DSIGN(bsg), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[2]), .CASO());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(2)) m3 (.A0(a0), .B0(b0), .A1(a1), .B1(b1), .C(54'd0), .SIA(18'd0), .SIB(18'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASEL(2'd0), .BSEL(2'd0), .ASIGN({asg, asg}), .BSIGN({bsg, bsg}), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[3]), .CASO(), .SOA(), .SOB());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(2), .B_ADD_SUB(1)) m4 (.A0(a0), .B0(b0), .A1(a1), .B1(b1), .C(54'd0), .SIA(18'd0), .SIB(18'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASEL(2'd0), .BSEL(2'd0), .ASIGN({asg, asg}), .BSIGN({bsg, bsg}), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[4]), .CASO(), .SOA(), .SOB());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(0)) m5 (.A0(a0), .B0(b0), .A1(a1), .B1(b1), .C(c), .SIA(18'd0), .SIB(18'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASEL(2'd0), .BSEL(2'd0), .ASIGN({asg, asg}), .BSIGN({bsg, bsg}), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[5]), .CASO(), .SOA(), .SOB());
  MULTALU18X18 #(.MULTALU18X18_MODE(1), .OUT_REG(1)) m6 (.A(a0), .B(b0), .C(54'd0), .D(54'd0), .CASI(55'd0), .ACCLOAD(acl), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[6]), .CASO());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(1), .OUT_REG(1)) m7 (.A0(a0), .B0(b0), .A1(a1), .B1(b1), .C(54'd0), .SIA(18'd0), .SIB(18'd0), .CASI(55'd0), .ACCLOAD(acl), .ASEL(2'd0), .BSEL(2'd0), .ASIGN({asg, asg}), .BSIGN({bsg, bsg}), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[7]), .CASO(), .SOA(), .SOB());
  MULTALU18X18 #(.MULTALU18X18_MODE(0), .AREG(1), .BREG(1), .CREG(1), .OUT_REG(1)) m8 (.A(a0), .B(b0), .C(c), .D(54'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[8]), .CASO());
'''

CELLS2 = '''
  wire asg1 = ctrl[3], bsg1 = ctrl[4], rst = ctrl[5];
  MULTALU18X18 #(.MULTALU18X18_MODE(0), .B_ADD_SUB(1), .C_ADD_SUB(1), .OUT_REG(1)) m0 (.A(a0), .B(b0), .C(c), .D(54'd0), .CASI(55'd0), .ACCLOAD(acl), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[0]), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(1), .B_ADD_SUB(1), .OUT_REG(1)) m1 (.A(a0), .B(b0), .C(54'd0), .D(54'd0), .CASI(55'd0), .ACCLOAD(acl), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[1]), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(2), .B_ADD_SUB(1)) m2 (.A(a0), .B(b0), .C(54'd0), .D(d), .CASI(55'd0), .ACCLOAD(1'b0), .ASIGN(asg), .BSIGN(bsg), .DSIGN(bsg), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[2]), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(0), .PIPE_REG(1)) m3 (.A(a0), .B(b0), .C(c), .D(54'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[3]), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(1), .OUT_REG(1), .ACCLOAD_REG0(1), .ACCLOAD_REG1(1), .ASIGN_REG(1), .BSIGN_REG(1)) m4 (.A(a0), .B(b0), .C(54'd0), .D(54'd0), .CASI(55'd0), .ACCLOAD(acl), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[4]), .CASO());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(0), .B_ADD_SUB(1), .C_ADD_SUB(1)) m5 (.A0(a0), .B0(b0), .A1(a1), .B1(b1), .C(c), .SIA(18'd0), .SIB(18'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASEL(2'd0), .BSEL(2'd0), .ASIGN({asg1, asg}), .BSIGN({bsg1, bsg}), .CLK(clk), .CE(1'b0), .RESET(1'b0), .DOUT(r[5]), .CASO(), .SOA(), .SOB());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(1), .B_ADD_SUB(1), .A0REG(1), .B1REG(1), .PIPE0_REG(1), .PIPE1_REG(1), .OUT_REG(1)) m6 (.A0(a0), .B0(b0), .A1(a1), .B1(b1), .C(54'd0), .SIA(18'd0), .SIB(18'd0), .CASI(55'd0), .ACCLOAD(acl), .ASEL(2'd0), .BSEL(2'd0), .ASIGN({asg1, asg}), .BSIGN({bsg1, bsg}), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[6]), .CASO(), .SOA(), .SOB());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(0), .CREG(1), .A1REG(1), .B0REG(1), .ASIGN0_REG(1), .OUT_REG(1)) m7 (.A0(a0), .B0(b0), .A1(a1), .B1(b1), .C(c), .SIA(18'd0), .SIB(18'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASEL(2'd0), .BSEL(2'd0), .ASIGN({asg1, asg}), .BSIGN({bsg1, bsg}), .CLK(clk), .CE(stp), .RESET(1'b0), .DOUT(r[7]), .CASO(), .SOA(), .SOB());
  MULTALU18X18 #(.MULTALU18X18_MODE(0), .AREG(1), .BREG(1), .OUT_REG(1)) m8 (.A(a0), .B(b0), .C(c), .D(54'd0), .CASI(55'd0), .ACCLOAD(1'b0), .ASIGN(asg), .BSIGN(bsg), .DSIGN(1'b0), .CLK(clk), .CE(stp), .RESET(rst), .DOUT(r[8]), .CASO());
'''


def main():
    log = json.load(open(sys.argv[1]))
    cells = CELLS2 if '--variant2' in sys.argv else CELLS
    here = os.path.dirname(os.path.abspath(__file__))
    lines = []
    names = {1: 'a0', 2: 'b0', 3: 'a1', 4: 'b1', 5: 'c', 6: 'd', 7: 'ctrl'}
    nread = 0
    for op, addr, v in log:
        if op == 'w' and addr in names:
            # 実機のクロックは止まらないので、書き込みのたびに CE = 0 で 1 回クロックを入れる（同期リセットなど）
            lines.append(f"    {names[addr]} = 'h{v:x}; #1 clk = 1; #1 clk = 0; #1;")
        elif op == 'w' and addr == 8:
            lines.append('    stp = 1; #4 clk = 1; #1 clk = 0; stp = 0; #1;')
        elif op == 'r':
            nread += 1
            # 番地 1〜7 は書いた値を読み返しただけなので比べない（モデルの外）
            if 0x10 <= addr <= 0x18:
                i = addr - 0x10
                lines.append(f"    if (r[{i}] !== 54'h{v:x}) begin bad = bad + 1; "
                             f"$display(\"違う: r{i} モデル %h 実機 {v:014x}\", r[{i}]); end n = n + 1;")
    tb = f'''`timescale 1ns/1ps
module tb;
  reg clk = 0, stp = 0;
  reg [17:0] a0 = 0, b0 = 0, a1 = 0, b1 = 0;
  reg [53:0] c = 0, d = 0;
  reg [7:0] ctrl = 0;
  wire asg = ctrl[0], bsg = ctrl[1], acl = ctrl[2];
  wire [53:0] r [0:8];
  integer bad = 0, n = 0;
{cells}
  initial begin
    #1;
{chr(10).join(lines)}
    $display("比べた %0d 個、違う %0d 個", n, bad);
    $finish;
  end
endmodule
'''
    with tempfile.TemporaryDirectory() as t:
        open(os.path.join(t, 'tb.v'), 'w').write(tb)
        exe = os.path.join(t, 'sim')
        subprocess.run(['iverilog', '-g2012', '-o', exe, os.path.join(t, 'tb.v'), os.path.join(here, 'gowin_dsp_sim.v')], check=True)
        out = subprocess.run(['vvp', '-n', exe], capture_output=True, text=True, check=True).stdout
    print('\n'.join(l for l in out.splitlines() if 'finish' not in l))
    sys.exit(0 if '違う 0 個' in out else 1)


if __name__ == '__main__':
    main()
