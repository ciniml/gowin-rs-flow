// SDPB のバイトイネーブルの振る舞いを調べる（Gowin の公式ツール用、./build.sh dump）: 書いた後の中身を UART（ピン 17、115200 bps、8N1）で送る。
// 読むのは uart_read.py（FT2232 の B 側を libftdi で開く）、解析は ana.py。2026-12-08 の結果は dump_2026-12-08.txt
// 相 0: 語全体に F、相 1: G をイネーブルで一部に、相 2: H をイネーブルで一部に書く。その後 512 番地を読み出して送り、しばらく待って繰り返す。
// 値: 上位バイト = {p[1:0], a[8:3]}、下位バイト = a[7:0] ^ {4{p}}（p: F=1, G=2, H=3）
module top(input clk, input rst_n, output reg tx, output [5:0] led);
  localparam RUN = 0, DUMP = 1, IDLE = 2;
  reg [1:0] st; reg [8:0] addr; reg [1:0] phase; reg [24:0] idle;
  // 送り出し
  reg [8:0] da; reg [4:0] ci; reg [2:0] sub; reg [79:0] line; reg busy; reg [9:0] sh; reg [3:0] bc; reg [7:0] div;
  wire [1:0] p = phase + 2'd1;
  wire [15:0] wd = {p, addr[8:3], addr[7:0] ^ {4{p}}};
  wire [1:0] mA = addr[1:0];        // 番地ごとに 1 サイクルで変わる
  wire [1:0] mS = addr[5:4];        // 16 サイクルごとに変わる
  wire wr = st == RUN && phase != 3;
  wire [1:0] be0 = !wr ? 2'b00 : phase == 0 ? 2'b11 : phase == 1 ? mA : ~mA;
  wire [1:0] be1 = !wr ? 2'b00 : phase == 0 ? 2'b11 : phase == 1 ? 2'b01 : 2'b10;
  wire [1:0] be3 = !wr ? 2'b00 : phase == 0 ? 2'b11 : phase == 1 ? mS : ~mS;
  reg [8:0] wa_q; reg [15:0] wd_q; reg [1:0] be0_q, be1_q, be3_q; reg wr_q;
  always @(posedge clk) begin wa_q <= addr; wd_q <= wd; be0_q <= be0; be1_q <= be1; be3_q <= be3; wr_q <= wr; end
  wire [8:0] ra = st == RUN ? ~addr : da;
  wire rd_run = st != RUN;
  wire [31:0] do0, do1, do2, do3, do4;
`define SDP16(name, dout, be, di, ceb) \
  SDPB name (.DO(dout), .DI(di), .CLKA(clk), .CEA(|be), .RESETA(1'b0), .CLKB(clk), .CEB(ceb), .RESETB(1'b0), .OCE(1'b1), \
    .BLKSELA(3'b000), .BLKSELB(3'b000), .ADA({1'b0, wa_q, 2'b11, be}), .ADB({1'b0, ra, 4'b0000})); \
  defparam name.READ_MODE = 1'b0; defparam name.BIT_WIDTH_0 = 16; defparam name.BIT_WIDTH_1 = 16; \
  defparam name.BLK_SEL_0 = 3'b000; defparam name.BLK_SEL_1 = 3'b000; defparam name.RESET_MODE = "SYNC";
  `SDP16(u0, do0, be0_q, {16'h0, wd_q}, 1'b1)       // 番地ごとのイネーブル、書く間も別の番地を読む
  `SDP16(u1, do1, be1_q, {16'h0, wd_q}, 1'b1)       // 相で決まるイネーブル
  `SDP16(u2, do2, be0_q, {16'h0, wd_q}, rd_run)     // u0 と同じだが書く間は読まない
  `SDP16(u3, do3, be3_q, {16'h0, wd_q}, 1'b1)       // 16 サイクルごとに変わるイネーブル
  `SDP16(u4, do4, be0_q, {16'h0, wd_q}, 1'b1)       // u0 と同じ（場所違い）
  function [7:0] hx(input [3:0] v); hx = v < 10 ? 8'h30 + v : 8'h57 + v; endfunction
  // 1 行: "aaa" + 5 × " xxxx" + "\r\n" = 30 文字
  reg [15:0] w [0:4];
  function [7:0] ch(input [4:0] i);
    reg [15:0] x; reg [2:0] k; reg [2:0] j;
    begin
      if (i < 3) ch = hx(i == 0 ? {3'b0, da[8]} : i == 1 ? da[7:4] : da[3:0]);
      else if (i == 28) ch = 8'h0d; else if (i == 29) ch = 8'h0a;
      else begin
        k = (i - 3) / 5; j = (i - 3) % 5;
        x = k == 0 ? w[0] : k == 1 ? w[1] : k == 2 ? w[2] : k == 3 ? w[3] : w[4];
        ch = j == 0 ? 8'h20 : hx(j == 1 ? x[15:12] : j == 2 ? x[11:8] : j == 3 ? x[7:4] : x[3:0]);
      end
    end
  endfunction
  reg go; reg [7:0] tb;
  always @(posedge clk or negedge rst_n)
    if (!rst_n) begin st <= RUN; addr <= 0; phase <= 0; idle <= 0; da <= 0; ci <= 0; sub <= 0; go <= 0; end
    else begin
      go <= 0;
      case (st)
        RUN: begin addr <= addr + 1'b1; if (addr == 9'd511) begin phase <= phase + 1'b1; if (phase == 2'd3) begin st <= DUMP; phase <= 0; da <= 0; sub <= 0; end end end
        DUMP: begin
          if (sub < 4) sub <= sub + 1'b1;                // 番地を出して 2 サイクル待って取り込む
          if (sub == 3) begin w[0] <= do0[15:0]; w[1] <= do1[15:0]; w[2] <= do2[15:0]; w[3] <= do3[15:0]; w[4] <= do4[15:0]; ci <= 0; end
          if (sub == 4 && !busy && !go) begin
            tb <= ch(ci); go <= 1;
            if (ci == 29) begin if (da == 9'd511) begin st <= IDLE; idle <= 0; end else begin da <= da + 1'b1; sub <= 0; end end
            else ci <= ci + 1'b1;
          end
        end
        IDLE: begin idle <= idle + 1'b1; if (&idle) begin st <= RUN; addr <= 0; phase <= 0; end end
      endcase
    end
  // UART 送信（27 MHz / 234 ≒ 115385 bps）
  always @(posedge clk or negedge rst_n)
    if (!rst_n) begin busy <= 0; tx <= 1; bc <= 0; div <= 0; sh <= 10'h3ff; end
    else if (!busy) begin if (go) begin busy <= 1; sh <= {1'b1, tb, 1'b0}; bc <= 0; div <= 0; end end
    else if (div == 8'd233) begin div <= 0; tx <= sh[0]; sh <= {1'b1, sh[9:1]}; bc <= bc + 1'b1; if (bc == 4'd10) busy <= 0; end
    else div <= div + 1'b1;
  reg [23:0] blink; always @(posedge clk) blink <= blink + 1'b1;
  assign led = ~{blink[23], st == DUMP, 4'b0};
endmodule
