// examples/jtag_probe のテストベンチ。GW_JTAG は TAP の DR 側のモデルで、状態の出力が TCK 1 回分遅れる（実機で見た挙動）。
// scripts/sim/jtag_probe_sim.sh で動かす。
`timescale 1ns/1ps
// GW_JTAG のモデル: DR 側の TAP。状態の出力は TCK 1 回分遅れる（実機で見た挙動）
module GW_JTAG(output tck_o, output tdi_o, output test_logic_reset_o, output run_test_idle_er1_o,
  output run_test_idle_er2_o, output reg shift_dr_capture_dr_o, output reg update_dr_o,
  output enable_er1_o, output enable_er2_o, input tdo_er1_i, input tdo_er2_i);
  assign tck_o = tb.tck;
  // tdi_o は状態の出力よりさらに 1 回遅れる（実機: 書いた bit i が、遅れ 1 回のつもりの回路では bit i+2 に入った）
  reg tdi_r1 = 0, tdi_r2 = 0; always @(posedge tb.tck) begin tdi_r1 <= tb.tdi; tdi_r2 <= tdi_r1; end
  assign tdi_o = tdi_r2; assign enable_er1_o = 1; assign enable_er2_o = 0;
  assign test_logic_reset_o = 0; assign run_test_idle_er1_o = 0; assign run_test_idle_er2_o = 0;
  localparam RTI=0, SEL=1, CAP=2, SH=3, EX1=4, UPD=5;
  reg [2:0] st = RTI;
  initial begin shift_dr_capture_dr_o = 0; update_dr_o = 0; end
  always @(posedge tb.tck) begin
    shift_dr_capture_dr_o <= (st == CAP || st == SH);
    update_dr_o <= (st == UPD);
    case (st)
      RTI: st <= tb.tms ? SEL : RTI;
      SEL: st <= tb.tms ? RTI : CAP; // 簡略（IR 側は使わない）
      CAP: st <= tb.tms ? EX1 : SH;
      SH:  st <= tb.tms ? EX1 : SH;
      EX1: st <= tb.tms ? UPD : SH;
      UPD: st <= tb.tms ? SEL : RTI;
    endcase
  end
  reg tdo_r; always @(negedge tb.tck) tdo_r <= tdo_er1_i;
  always @* tb.tdo = tdo_r;
endmodule

module tb;
  reg tck = 0, tms = 0, tdi = 0, tdo; reg clk = 0, rst_n = 0;
  wire [5:0] led;
  jtag_probe_Top dut(.i_clk(clk), .i_rst_n(rst_n), .o_led(led));
  always #18.5 clk = ~clk;
  task clk1(input t, input d, output reg o); begin tms = t; tdi = d; #500 o = tdo; tck = 1; #500 tck = 0; end endtask
  reg o; integer i; reg [63:0] r;
  task dr(input [63:0] v, output [63:0] res); begin
    clk1(1,0,o); clk1(0,0,o); clk1(0,0,o);
    for (i = 0; i < 64; i = i + 1) begin clk1(i == 63, v[i], o); res[i] = o; end
    clk1(1,0,o); clk1(0,0,o); clk1(0,0,o); clk1(0,0,o); clk1(0,0,o);
  end endtask
  initial begin
    #100 rst_n = 1; #1000;
    repeat (3) clk1(0,0,o);
    dr(0, r); $display("read  %h", r);
    dr(64'h8000000000000015, r); $display("write %h", r);
    dr(0, r); $display("read  %h", r);
    #2000 $display("led %b", led);
    dr(64'h0000000000000003, r); $display("write(no flag) %h", r);
    dr(0, r); $display("read  %h", r);
    $finish;
  end
endmodule
