// SDPB のバイトイネーブル書き込みの自己検査（Gowin の公式ツール用、./build.sh check）。sdpb_be_diag2 の L0・L1 と同じ内容。
// LED0 = u0（X10Y9、番地ごとのイネーブル）、LED1 = u1（X10Y27、使わない番地ビットを 0）、LED2 = u2（X13Y9、相で決まるイネーブル）、
// LED3 = u3（X7Y27）、LED4 = u4（X16Y9）、LED5 = 点滅。実機（2026-12-08）では LED0〜4 がすべて消えた
module top(input clk, input rst_n, input btn_n, output [5:0] led);
  reg [8:0] addr; reg [1:0] phase; reg [7:0] rnd;
  always @(posedge clk or negedge rst_n)
    if (!rst_n) begin addr <= 0; phase <= 0; rnd <= 0; end
    else begin
      addr <= addr + 1'b1;
      if (addr == 9'd511) begin phase <= phase + 1'b1; if (phase == 2'd3) rnd <= rnd + 1'b1; end
    end
  reg [1:0] btn_s;
  always @(posedge clk or negedge rst_n) if (!rst_n) btn_s <= 2'b11; else btn_s <= {btn_s[0], btn_n};
  wire inj = ~btn_s[1];

  function [31:0] pf(input [10:0] a, input [7:0] r); pf = {a[7:0] ^ r, ~a[10:3], r, a[7:0] ^ 8'h96}; endfunction
  function [31:0] pg(input [10:0] a, input [7:0] r); pg = {r ^ 8'h3C, a[7:0], ~r, a[10:3] ^ 8'hA5}; endfunction
  function [31:0] ph(input [10:0] a, input [7:0] r); ph = {~a[7:0], r ^ a[10:3], a[7:0] ^ 8'h5A, r}; endfunction

  wire [10:0] ea = {2'b0, addr};
  wire [31:0] fw = pf(ea, rnd), gw = pg(ea, rnd), hw = ph(ea, rnd);
  wire [1:0] mw = ea[3:2] ^ rnd[1:0];
  wire [15:0] wd = (phase == 0 ? fw[15:0] : phase == 1 ? gw[15:0] : hw[15:0]) ^ {16{inj}};
  wire [1:0] wv = phase == 0 ? 2'b11 : phase == 1 ? mw : phase == 2 ? ~mw : 2'b00;
  wire [1:0] wp = phase == 0 ? 2'b11 : phase == 1 ? 2'b01 : phase == 2 ? 2'b10 : 2'b00;
  wire [8:0] ra = phase == 3 ? addr : ~addr;

  // 書き込みの信号は FF に入れてから BSRAM へ（veryl-gowin の出力と同じ形）
  reg [8:0] wa_q; reg [15:0] wd_q; reg [1:0] wv_q, wp_q;
  always @(posedge clk) begin wa_q <= addr; wd_q <= wd; wv_q <= wv; wp_q <= wp; end

  wire [31:0] do0, do1, do2, do3, do4;
`define SDP16(name, dout, be, dc) \
  SDPB name (.DO(dout), .DI({16'h0, wd_q}), .CLKA(clk), .CEA(|be), .RESETA(1'b0), .CLKB(clk), .CEB(1'b1), .RESETB(1'b0), .OCE(1'b1), \
    .BLKSELA(3'b000), .BLKSELB(3'b000), .ADA({1'b0, wa_q, dc, be}), .ADB({1'b0, ra, 4'b0000})); \
  defparam name.READ_MODE = 1'b0; defparam name.BIT_WIDTH_0 = 16; defparam name.BIT_WIDTH_1 = 16; \
  defparam name.BLK_SEL_0 = 3'b000; defparam name.BLK_SEL_1 = 3'b000; defparam name.RESET_MODE = "SYNC";
  `SDP16(u0, do0, wv_q, 2'b11)
  `SDP16(u1, do1, wv_q, 2'b00)
  `SDP16(u2, do2, wp_q, 2'b11)
  `SDP16(u3, do3, wv_q, 2'b11)
  `SDP16(u4, do4, wv_q, 2'b11)

  // 期待値（読んだサイクルの番地・相・周回を 1 段遅らせる）
  reg [1:0] ph1; reg [8:0] a1; reg [7:0] r1; reg v1;
  always @(posedge clk or negedge rst_n)
    if (!rst_n) begin ph1 <= 0; a1 <= 0; r1 <= 0; v1 <= 0; end
    else begin ph1 <= phase; a1 <= addr; r1 <= rnd; v1 <= 1'b1; end
  wire [10:0] ec = {2'b0, a1};
  wire [31:0] gc = pg(ec, r1), hc = ph(ec, r1);
  wire [1:0] mc = ec[3:2] ^ r1[1:0];
  wire [15:0] e0 = {mc[1] ? gc[15:8] : hc[15:8], mc[0] ? gc[7:0] : hc[7:0]};
  wire [15:0] e1 = {hc[15:8], gc[7:0]};
  wire k = v1 && ph1 == 2'd3;
  wire [4:0] bad = {k && do4[15:0] != e0, k && do3[15:0] != e0, k && do2[15:0] != e1, k && do1[15:0] != e0, k && do0[15:0] != e0};
  reg [4:0] ok; reg seen;
  always @(posedge clk or negedge rst_n)
    if (!rst_n) begin ok <= 5'b11111; seen <= 0; end
    else begin ok <= ok & ~bad; seen <= seen | k; end
  reg [23:0] blink;
  always @(posedge clk or negedge rst_n) if (!rst_n) blink <= 0; else blink <= blink + 1'b1;
  assign led = ~{blink[23], ok & {5{seen}}};
endmodule
