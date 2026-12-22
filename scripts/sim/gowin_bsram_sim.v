// BSRAM（SDPB・SP・pROM と、9 ビット単位の SDPX9B・SPX9・pROMX9）のシミュレーション用モデル。scripts/sim_compare.py が使う。
// X9 の型: 中身は 18432 ビット、データは 36 ビット、ビット幅は 9・18・36、バイトイネーブルの「バイト」は 9 ビット、
// INIT_RAM_xx は 288 ビットずつ。番地の扱いは 8・16・32 ビット幅と同じ。
// Gowin UG285（BSRAM & SSRAM User Guide）の説明に合わせて書いたもの:
// - 番地 AD は 14 ビットで、ビット幅 BIT_WIDTH が W のとき語の番地は AD[13:log2(W)]。16・32 ビット幅の書き込みでは
//   AD[1:0]・AD[3:0] がバイトイネーブル（1 で書く）。その上の使わないビット（16 ビット幅の AD[3:2]、32 ビット幅の AD[4]）は
//   UG285 では無関係とされているが、1 でないと正しく書けない（Apicula の実機テストで見つかったシリコンのバグ、Yosys の PR #6579。
//   このモデルでは 1 でなければ書く語全体を x にする
// - バイトイネーブルで書かないバイトでも、直前のサイクルのイネーブルが 1 だったバイトには（一部のビットだけのこともある）
//   書き込まれてしまう（GW1NR-9C の実機で確かめた。Gowin の公式ツールで作っても同じ）。
//   このモデルではそのバイトを x にする（直前のサイクルの CE に関係なく、AD の値で決める）。veryl-gowin はバイトイネーブルを使わない
// - READ_MODE = 0（bypass）: CLK の立ち上がりで CE = 1 なら読んだ値がラッチに入り DO に出る（CE = 0 なら保持）
//   READ_MODE = 1（pipeline）: さらに OCE = 1 のとき出力レジスタに入る
// - RESET（正論理）はラッチと出力レジスタを 0 にする。RESET_MODE = "SYNC" なら CLK の立ち上がりで（CE に関係なく）、
//   "ASYNC" なら直ちに
// - 同じ番地への読み書きが同時に起きることは「許されない」（UG285 3.1・3.3 節）。このモデルでは書き込むビットの読み出しを x にする
// - SP の RESET は書き込み中は 0 にしなければならない（UG285 4 章）。このモデルでは調べていない
// - 初期値 INIT_RAM_xx は 16384 ビットを 256 ビットずつ並べたもの（ビット i は INIT_RAM_(i/256) の i%256 ビット目）
`define GOWIN_INIT_PARAMS \
  parameter [255:0] INIT_RAM_00 = 0, INIT_RAM_01 = 0, INIT_RAM_02 = 0, INIT_RAM_03 = 0, INIT_RAM_04 = 0, INIT_RAM_05 = 0, INIT_RAM_06 = 0, INIT_RAM_07 = 0, \
  INIT_RAM_08 = 0, INIT_RAM_09 = 0, INIT_RAM_0A = 0, INIT_RAM_0B = 0, INIT_RAM_0C = 0, INIT_RAM_0D = 0, INIT_RAM_0E = 0, INIT_RAM_0F = 0, \
  INIT_RAM_10 = 0, INIT_RAM_11 = 0, INIT_RAM_12 = 0, INIT_RAM_13 = 0, INIT_RAM_14 = 0, INIT_RAM_15 = 0, INIT_RAM_16 = 0, INIT_RAM_17 = 0, \
  INIT_RAM_18 = 0, INIT_RAM_19 = 0, INIT_RAM_1A = 0, INIT_RAM_1B = 0, INIT_RAM_1C = 0, INIT_RAM_1D = 0, INIT_RAM_1E = 0, INIT_RAM_1F = 0, \
  INIT_RAM_20 = 0, INIT_RAM_21 = 0, INIT_RAM_22 = 0, INIT_RAM_23 = 0, INIT_RAM_24 = 0, INIT_RAM_25 = 0, INIT_RAM_26 = 0, INIT_RAM_27 = 0, \
  INIT_RAM_28 = 0, INIT_RAM_29 = 0, INIT_RAM_2A = 0, INIT_RAM_2B = 0, INIT_RAM_2C = 0, INIT_RAM_2D = 0, INIT_RAM_2E = 0, INIT_RAM_2F = 0, \
  INIT_RAM_30 = 0, INIT_RAM_31 = 0, INIT_RAM_32 = 0, INIT_RAM_33 = 0, INIT_RAM_34 = 0, INIT_RAM_35 = 0, INIT_RAM_36 = 0, INIT_RAM_37 = 0, \
  INIT_RAM_38 = 0, INIT_RAM_39 = 0, INIT_RAM_3A = 0, INIT_RAM_3B = 0, INIT_RAM_3C = 0, INIT_RAM_3D = 0, INIT_RAM_3E = 0, INIT_RAM_3F = 0;

`define GOWIN_INIT_LOAD(m) \
  initial begin : init_load \
    reg [16383:0] all; \
    all = {INIT_RAM_3F, INIT_RAM_3E, INIT_RAM_3D, INIT_RAM_3C, INIT_RAM_3B, INIT_RAM_3A, INIT_RAM_39, INIT_RAM_38, \
           INIT_RAM_37, INIT_RAM_36, INIT_RAM_35, INIT_RAM_34, INIT_RAM_33, INIT_RAM_32, INIT_RAM_31, INIT_RAM_30, \
           INIT_RAM_2F, INIT_RAM_2E, INIT_RAM_2D, INIT_RAM_2C, INIT_RAM_2B, INIT_RAM_2A, INIT_RAM_29, INIT_RAM_28, \
           INIT_RAM_27, INIT_RAM_26, INIT_RAM_25, INIT_RAM_24, INIT_RAM_23, INIT_RAM_22, INIT_RAM_21, INIT_RAM_20, \
           INIT_RAM_1F, INIT_RAM_1E, INIT_RAM_1D, INIT_RAM_1C, INIT_RAM_1B, INIT_RAM_1A, INIT_RAM_19, INIT_RAM_18, \
           INIT_RAM_17, INIT_RAM_16, INIT_RAM_15, INIT_RAM_14, INIT_RAM_13, INIT_RAM_12, INIT_RAM_11, INIT_RAM_10, \
           INIT_RAM_0F, INIT_RAM_0E, INIT_RAM_0D, INIT_RAM_0C, INIT_RAM_0B, INIT_RAM_0A, INIT_RAM_09, INIT_RAM_08, \
           INIT_RAM_07, INIT_RAM_06, INIT_RAM_05, INIT_RAM_04, INIT_RAM_03, INIT_RAM_02, INIT_RAM_01, INIT_RAM_00}; \
    m = all; \
  end

// ビット幅 W の語の番地
`define GOWIN_WADDR(ad, w) ((w) >= 32 ? (ad) >> 5 : (w) >= 16 ? (ad) >> 4 : (w) >= 8 ? (ad) >> 3 : (w) >= 4 ? (ad) >> 2 : (w) >= 2 ? (ad) >> 1 : (ad))
`define GOWIN_W(w) ((w) == 9 ? 8 : (w) == 18 ? 16 : (w) == 36 ? 32 : (w))


// 読み出し側の共通部分: ラッチ（bypass）と出力レジスタ（pipeline）。`rd` は CLK の立ち上がりで読む語、`rd_en` は読むか
`define GOWIN_READ_REGS(CLK, RESET, rd_en, rd, OCE) \
  reg [35:0] latch = 0, oreg = 0; \
  generate if (RESET_MODE == "ASYNC") begin : g_arst \
    always @(posedge CLK or posedge RESET) \
      if (RESET) begin latch <= 0; oreg <= 0; end \
      else begin if (rd_en) latch <= rd; if (OCE) oreg <= latch; end \
  end else begin : g_srst \
    always @(posedge CLK) \
      if (RESET) begin latch <= 0; oreg <= 0; end \
      else begin if (rd_en) latch <= rd; if (OCE) oreg <= latch; end \
  end endgenerate

// 16・32 ビット幅の書き込みで、バイトイネーブルの上の使わないビットが 1 か
`define GOWIN_DC_OK(ad, w) ((w) == 16 ? (ad[3:2] == 2'b11) : (w) == 32 ? ad[4] : 1'b1)

module SDPB (DO, DI, BLKSELA, BLKSELB, ADA, ADB, CLKA, CLKB, CEA, CEB, OCE, RESETA, RESETB);
  parameter READ_MODE = 1'b0;
  parameter BIT_WIDTH_0 = 32;
  parameter BIT_WIDTH_1 = 32;
  parameter BLK_SEL_0 = 3'b000;
  parameter BLK_SEL_1 = 3'b000;
  parameter RESET_MODE = "SYNC";
  `GOWIN_INIT_PARAMS
  input CLKA, CEA, CLKB, CEB, OCE, RESETA, RESETB;
  input [13:0] ADA, ADB;
  input [31:0] DI;
  input [2:0] BLKSELA, BLKSELB;
  output [31:0] DO;
  reg [16383:0] mem;
  `GOWIN_INIT_LOAD(mem)
  localparam WA = `GOWIN_W(BIT_WIDTH_0), WB = `GOWIN_W(BIT_WIDTH_1);
  wire wsel = CEA && BLKSELA == BLK_SEL_0;
  wire rsel = CEB && BLKSELB == BLK_SEL_1;
  wire [13:0] wbase = `GOWIN_WADDR(ADA, WA) * WA, rbase = `GOWIN_WADDR(ADB, WB) * WB;
  integer i;
  reg [3:0] be_prev = 4'b0000;
  always @(posedge CLKA) be_prev <= ADA[3:0];
  always @(posedge CLKA) if (wsel)
    for (i = 0; i < WA; i = i + 1)
      if (!`GOWIN_DC_OK(ADA, WA)) mem[wbase + i] <= 1'bx;
      else if (WA < 16 || ADA[i / 8]) mem[wbase + i] <= DI[i];
      else if (be_prev[i / 8]) mem[wbase + i] <= 1'bx;
  // 書き込むビットを同時に読めば、そのビットは x（CLKA と CLKB が同じクロックである前提。クロックが違う場合は調べすぎになる）。
  // バイトイネーブルで書かないバイトは x にしない（UG285 に記述はなく、書き込みが起きるセルだけが衝突するという仮定）
  reg [31:0] rd;
  integer j;
  always @* begin
    for (i = 0; i < 32; i = i + 1) rd[i] = i < WB ? mem[rbase + i] : 1'b0;
    if (wsel)
      for (i = 0; i < WA; i = i + 1)
        if ((WA < 16 || ADA[i / 8]) && wbase + i >= rbase && wbase + i < rbase + WB) begin
          j = wbase + i - rbase;
          rd[j] = 1'bx;
        end
  end
  `GOWIN_READ_REGS(CLKB, RESETB, rsel, rd, OCE)
  assign DO = READ_MODE ? oreg : latch;
endmodule

module SP (DO, DI, BLKSEL, AD, WRE, CLK, CE, OCE, RESET);
  parameter READ_MODE = 1'b0;
  parameter WRITE_MODE = 2'b00;
  parameter BIT_WIDTH = 32;
  parameter BLK_SEL = 3'b000;
  parameter RESET_MODE = "SYNC";
  `GOWIN_INIT_PARAMS
  input CLK, CE, OCE, RESET, WRE;
  input [13:0] AD;
  input [31:0] DI;
  input [2:0] BLKSEL;
  output [31:0] DO;
  reg [16383:0] mem;
  `GOWIN_INIT_LOAD(mem)
  localparam W = `GOWIN_W(BIT_WIDTH);
  wire sel = CE && BLKSEL == BLK_SEL;
  wire [13:0] base = `GOWIN_WADDR(AD, W) * W;
  integer i;
  reg [3:0] be_prev = 4'b0000;
  always @(posedge CLK) be_prev <= AD[3:0];
  always @(posedge CLK) if (sel && WRE)
    for (i = 0; i < W; i = i + 1)
      if (!`GOWIN_DC_OK(AD, W)) mem[base + i] <= 1'bx;
      else if (W < 16 || AD[i / 8]) mem[base + i] <= DI[i];
      else if (be_prev[i / 8]) mem[base + i] <= 1'bx;
  // 書き込み中の読み出し: WRITE_MODE 0 は保持、1 は書き込む値、2 は書き込む前の値
  reg [31:0] rd;
  always @* begin
    for (i = 0; i < 32; i = i + 1) rd[i] = i < W ? mem[base + i] : 1'b0;
    if (WRE && WRITE_MODE == 1) for (i = 0; i < W; i = i + 1) if (W < 16 || AD[i / 8]) rd[i] = DI[i];
  end
  wire rd_en = sel && !(WRE && WRITE_MODE == 0);
  `GOWIN_READ_REGS(CLK, RESET, rd_en, rd, OCE)
  assign DO = READ_MODE ? oreg : latch;
endmodule

module pROM (DO, AD, CLK, CE, OCE, RESET);
  parameter READ_MODE = 1'b0;
  parameter BIT_WIDTH = 32;
  parameter RESET_MODE = "SYNC";
  `GOWIN_INIT_PARAMS
  input CLK, CE, OCE, RESET;
  input [13:0] AD;
  output [31:0] DO;
  reg [16383:0] mem;
  `GOWIN_INIT_LOAD(mem)
  localparam W = `GOWIN_W(BIT_WIDTH);
  wire [13:0] base = `GOWIN_WADDR(AD, W) * W;
  integer i;
  reg [31:0] rd;
  always @* for (i = 0; i < 32; i = i + 1) rd[i] = i < W ? mem[base + i] : 1'b0;
  `GOWIN_READ_REGS(CLK, RESET, CE, rd, OCE)
  assign DO = READ_MODE ? oreg : latch;
endmodule

// ---- 9 ビット単位の型（X9） ----
`define GOWIN_INIT_PARAMS_X9 parameter [287:0] INIT_RAM_00 = 0, INIT_RAM_01 = 0, INIT_RAM_02 = 0, INIT_RAM_03 = 0, INIT_RAM_04 = 0, INIT_RAM_05 = 0, INIT_RAM_06 = 0, INIT_RAM_07 = 0, INIT_RAM_08 = 0, INIT_RAM_09 = 0, INIT_RAM_0A = 0, INIT_RAM_0B = 0, INIT_RAM_0C = 0, INIT_RAM_0D = 0, INIT_RAM_0E = 0, INIT_RAM_0F = 0, INIT_RAM_10 = 0, INIT_RAM_11 = 0, INIT_RAM_12 = 0, INIT_RAM_13 = 0, INIT_RAM_14 = 0, INIT_RAM_15 = 0, INIT_RAM_16 = 0, INIT_RAM_17 = 0, INIT_RAM_18 = 0, INIT_RAM_19 = 0, INIT_RAM_1A = 0, INIT_RAM_1B = 0, INIT_RAM_1C = 0, INIT_RAM_1D = 0, INIT_RAM_1E = 0, INIT_RAM_1F = 0, INIT_RAM_20 = 0, INIT_RAM_21 = 0, INIT_RAM_22 = 0, INIT_RAM_23 = 0, INIT_RAM_24 = 0, INIT_RAM_25 = 0, INIT_RAM_26 = 0, INIT_RAM_27 = 0, INIT_RAM_28 = 0, INIT_RAM_29 = 0, INIT_RAM_2A = 0, INIT_RAM_2B = 0, INIT_RAM_2C = 0, INIT_RAM_2D = 0, INIT_RAM_2E = 0, INIT_RAM_2F = 0, INIT_RAM_30 = 0, INIT_RAM_31 = 0, INIT_RAM_32 = 0, INIT_RAM_33 = 0, INIT_RAM_34 = 0, INIT_RAM_35 = 0, INIT_RAM_36 = 0, INIT_RAM_37 = 0, INIT_RAM_38 = 0, INIT_RAM_39 = 0, INIT_RAM_3A = 0, INIT_RAM_3B = 0, INIT_RAM_3C = 0, INIT_RAM_3D = 0, INIT_RAM_3E = 0, INIT_RAM_3F = 0;
`define GOWIN_INIT_LOAD_X9(m) initial m = {INIT_RAM_3F, INIT_RAM_3E, INIT_RAM_3D, INIT_RAM_3C, INIT_RAM_3B, INIT_RAM_3A, INIT_RAM_39, INIT_RAM_38, INIT_RAM_37, INIT_RAM_36, INIT_RAM_35, INIT_RAM_34, INIT_RAM_33, INIT_RAM_32, INIT_RAM_31, INIT_RAM_30, INIT_RAM_2F, INIT_RAM_2E, INIT_RAM_2D, INIT_RAM_2C, INIT_RAM_2B, INIT_RAM_2A, INIT_RAM_29, INIT_RAM_28, INIT_RAM_27, INIT_RAM_26, INIT_RAM_25, INIT_RAM_24, INIT_RAM_23, INIT_RAM_22, INIT_RAM_21, INIT_RAM_20, INIT_RAM_1F, INIT_RAM_1E, INIT_RAM_1D, INIT_RAM_1C, INIT_RAM_1B, INIT_RAM_1A, INIT_RAM_19, INIT_RAM_18, INIT_RAM_17, INIT_RAM_16, INIT_RAM_15, INIT_RAM_14, INIT_RAM_13, INIT_RAM_12, INIT_RAM_11, INIT_RAM_10, INIT_RAM_0F, INIT_RAM_0E, INIT_RAM_0D, INIT_RAM_0C, INIT_RAM_0B, INIT_RAM_0A, INIT_RAM_09, INIT_RAM_08, INIT_RAM_07, INIT_RAM_06, INIT_RAM_05, INIT_RAM_04, INIT_RAM_03, INIT_RAM_02, INIT_RAM_01, INIT_RAM_00};
`define GOWIN_WADDR_X9(ad, w) ((w) >= 36 ? (ad) >> 5 : (w) >= 18 ? (ad) >> 4 : (ad) >> 3)
`define GOWIN_DC_OK_X9(ad, w) ((w) == 18 ? (ad[3:2] == 2'b11) : (w) == 36 ? ad[4] : 1'b1)

module SDPX9B (DO, DI, BLKSELA, BLKSELB, ADA, ADB, CLKA, CLKB, CEA, CEB, OCE, RESETA, RESETB);
  parameter READ_MODE = 1'b0;
  parameter BIT_WIDTH_0 = 36;
  parameter BIT_WIDTH_1 = 36;
  parameter BLK_SEL_0 = 3'b000;
  parameter BLK_SEL_1 = 3'b000;
  parameter RESET_MODE = "SYNC";
  `GOWIN_INIT_PARAMS_X9
  input CLKA, CEA, CLKB, CEB, OCE, RESETA, RESETB;
  input [13:0] ADA, ADB;
  input [35:0] DI;
  input [2:0] BLKSELA, BLKSELB;
  output [35:0] DO;
  reg [18431:0] mem;
  `GOWIN_INIT_LOAD_X9(mem)
  localparam WA = BIT_WIDTH_0, WB = BIT_WIDTH_1;
  wire wsel = CEA && BLKSELA == BLK_SEL_0;
  wire rsel = CEB && BLKSELB == BLK_SEL_1;
  wire [14:0] wbase = `GOWIN_WADDR_X9(ADA, WA) * WA, rbase = `GOWIN_WADDR_X9(ADB, WB) * WB;
  integer i;
  reg [3:0] be_prev = 4'b0000;
  always @(posedge CLKA) be_prev <= ADA[3:0];
  always @(posedge CLKA) if (wsel)
    for (i = 0; i < WA; i = i + 1)
      if (!`GOWIN_DC_OK_X9(ADA, WA)) mem[wbase + i] <= 1'bx;
      else if (WA < 18 || ADA[i / 9]) mem[wbase + i] <= DI[i];
      else if (be_prev[i / 9]) mem[wbase + i] <= 1'bx;
  reg [35:0] rd;
  integer j;
  always @* begin
    for (i = 0; i < 36; i = i + 1) rd[i] = i < WB ? mem[rbase + i] : 1'b0;
    if (wsel)
      for (i = 0; i < WA; i = i + 1)
        if ((WA < 18 || ADA[i / 9]) && wbase + i >= rbase && wbase + i < rbase + WB) begin
          j = wbase + i - rbase;
          rd[j] = 1'bx;
        end
  end
  `GOWIN_READ_REGS(CLKB, RESETB, rsel, rd, OCE)
  assign DO = READ_MODE ? oreg : latch;
endmodule

module SPX9 (DO, DI, BLKSEL, AD, WRE, CLK, CE, OCE, RESET);
  parameter READ_MODE = 1'b0;
  parameter WRITE_MODE = 2'b00;
  parameter BIT_WIDTH = 36;
  parameter BLK_SEL = 3'b000;
  parameter RESET_MODE = "SYNC";
  `GOWIN_INIT_PARAMS_X9
  input CLK, CE, OCE, RESET, WRE;
  input [13:0] AD;
  input [35:0] DI;
  input [2:0] BLKSEL;
  output [35:0] DO;
  reg [18431:0] mem;
  `GOWIN_INIT_LOAD_X9(mem)
  localparam W = BIT_WIDTH;
  wire sel = CE && BLKSEL == BLK_SEL;
  wire [14:0] base = `GOWIN_WADDR_X9(AD, W) * W;
  integer i;
  reg [3:0] be_prev = 4'b0000;
  always @(posedge CLK) be_prev <= AD[3:0];
  always @(posedge CLK) if (sel && WRE)
    for (i = 0; i < W; i = i + 1)
      if (!`GOWIN_DC_OK_X9(AD, W)) mem[base + i] <= 1'bx;
      else if (W < 18 || AD[i / 9]) mem[base + i] <= DI[i];
      else if (be_prev[i / 9]) mem[base + i] <= 1'bx;
  reg [35:0] rd;
  always @* begin
    for (i = 0; i < 36; i = i + 1) rd[i] = i < W ? mem[base + i] : 1'b0;
    if (WRE && WRITE_MODE == 1) for (i = 0; i < W; i = i + 1) if (W < 18 || AD[i / 9]) rd[i] = DI[i];
  end
  wire rd_en = sel && !(WRE && WRITE_MODE == 0);
  `GOWIN_READ_REGS(CLK, RESET, rd_en, rd, OCE)
  assign DO = READ_MODE ? oreg : latch;
endmodule

module pROMX9 (DO, AD, CLK, CE, OCE, RESET);
  parameter READ_MODE = 1'b0;
  parameter BIT_WIDTH = 36;
  parameter RESET_MODE = "SYNC";
  `GOWIN_INIT_PARAMS_X9
  input CLK, CE, OCE, RESET;
  input [13:0] AD;
  output [35:0] DO;
  reg [18431:0] mem;
  `GOWIN_INIT_LOAD_X9(mem)
  localparam W = BIT_WIDTH;
  wire [14:0] base = `GOWIN_WADDR_X9(AD, W) * W;
  integer i;
  reg [35:0] rd;
  always @* for (i = 0; i < 36; i = i + 1) rd[i] = i < W ? mem[base + i] : 1'b0;
  `GOWIN_READ_REGS(CLK, RESET, CE, rd, OCE)
  assign DO = READ_MODE ? oreg : latch;
endmodule
