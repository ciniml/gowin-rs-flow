// MULTALU18X18・MULTADDALU18X18（モード 0〜2）を直接置いた設計。Yosys の synth_gowin と nextpnr で配置配線し、
// scripts/cmp_bitgen.sh で gowin_pack と veryl-gowin pack のビットストリームを比べる。
// MULTALU18X18 のモード 2 の PIPE_REG は gowin_pack が属性名 CLK_BSIGN12 で止まるので使わない。
// u0（モード 0、AREG = 1）だけは一致しない: gowin_pack はモード 0・1 でも DREG = 0 で IREG1（A・B の入力のレジスタ）の
// バイパスを立てて AREG を効かなくする。veryl-gowin はモード 2 のときだけ立てる（Gowin EDA と同じ。実機で確かめた）。
// MULTALU18X18 のモード 1・2（u1・u2）も一致しない: gowin_pack は C を使わないモードでも RCISEL_1・RCISEL_3・CIR_BYP* を
// 立てる。veryl-gowin は Gowin EDA と同じくモード 0 だけ（RCISEL_3 はモード 2 も）にする（立てるとモード 1 の結果に
// 前のマクロの出力が足された。実機）。
module Top(input clk, input [5:0] sw, output [5:0] led);
  reg [53:0] sh;
  always @(posedge clk) sh <= {sh[52:0], sw[0] ^ sh[53] ^ sh[40]};
  wire [53:0] d0, d1, d2, d3, d4, d5;
`ifndef PARAM_M0
`define PARAM_M0 0
`endif
  MULTALU18X18 #(.MULTALU18X18_MODE(0), .C_ADD_SUB(1'b1), .AREG(1'b1), .OUT_REG(1'b1), .MULT_RESET_MODE("SYNC")) u0 (
    .A(sh[17:0]), .B(sh[35:18]), .C(sh[53:0]), .D(54'd0), .ASIGN(sw[1]), .BSIGN(1'b0), .DSIGN(1'b0), .ACCLOAD(1'b0),
    .CE(1'b1), .CLK(clk), .RESET(sw[2]), .CASI(55'd0), .DOUT(d0), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(1), .B_ADD_SUB(1'b0), .OUT_REG(1'b1), .ACCLOAD_REG0(1'b1), .ACCLOAD_REG1(1'b1), .MULT_RESET_MODE("ASYNC")) u1 (
    .A(sh[20:3]), .B(sh[50:33]), .C(54'd0), .D(54'd0), .ASIGN(1'b0), .BSIGN(1'b1), .DSIGN(1'b0), .ACCLOAD(sw[3]),
    .CE(sw[4]), .CLK(clk), .RESET(1'b0), .CASI(55'd0), .DOUT(d1), .CASO());
  MULTALU18X18 #(.MULTALU18X18_MODE(2), .BREG(1'b1), .DREG(1'b1)) u2 (
    .A(sh[22:5]), .B(sh[40:23]), .C(54'd0), .D(sh[53:0]), .ASIGN(1'b0), .BSIGN(1'b0), .DSIGN(1'b0), .ACCLOAD(1'b0),
    .CE(1'b1), .CLK(clk), .RESET(1'b0), .CASI(55'd0), .DOUT(d2), .CASO());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(0), .CREG(1'b1), .A0REG(1'b1), .B1REG(1'b1), .OUT_REG(1'b0), .C_ADD_SUB(1'b0), .B_ADD_SUB(1'b1)) u3 (
    .A0(sh[17:0]), .B0(sh[35:18]), .A1(sh[53:36]), .B1(sh[18:1]), .C(sh[53:0]), .ASIGN({1'b0,sw[5]}), .BSIGN(2'b00),
    .ASEL(2'b00), .BSEL(2'b00), .SIA(18'd0), .SIB(18'd0), .ACCLOAD(1'b0), .CE(1'b1), .CLK(clk), .RESET(1'b0), .CASI(55'd0), .DOUT(d3), .CASO(), .SOA(), .SOB());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(1), .OUT_REG(1'b1), .PIPE0_REG(1'b1), .PIPE1_REG(1'b1)) u4 (
    .A0(sh[19:2]), .B0(sh[37:20]), .A1(sh[52:35]), .B1(sh[17:0]), .C(54'd0), .ASIGN(2'b00), .BSIGN(2'b11),
    .ASEL(2'b00), .BSEL(2'b00), .SIA(18'd0), .SIB(18'd0), .ACCLOAD(sw[3]), .CE(1'b1), .CLK(clk), .RESET(sw[2]), .CASI(55'd0), .DOUT(d4), .CASO(), .SOA(), .SOB());
  MULTADDALU18X18 #(.MULTADDALU18X18_MODE(2)) u5 (
    .A0(sh[21:4]), .B0(sh[39:22]), .A1(sh[51:34]), .B1(sh[16:0]), .C(54'd0), .ASIGN(2'b10), .BSIGN(2'b01),
    .ASEL(2'b00), .BSEL(2'b00), .SIA(18'd0), .SIB(18'd0), .ACCLOAD(1'b0), .CE(1'b1), .CLK(clk), .RESET(1'b0), .CASI(55'd0), .DOUT(d5), .CASO(), .SOA(), .SOB());
  assign led = {^d5, ^d4, ^d3, ^d2, ^d1, ^d0};
endmodule
