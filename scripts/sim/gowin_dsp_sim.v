// DSP の乗算器 MULT9X9・MULT18X18 などと、GW5A の MULT12X12・MULTALU27X18（ファイルの後半）の動作モデル（sim_compare.py・
// equiv_synth.sh 用。Yosys の cells_xtra_gw1n.v には中身がない）。
// Gowin の prim_sim.v（IDE の simlib/gw1n）の MULT18X18 と同じ動き: DOUT = A × B。ASIGN・BSIGN が 1 ならその入力を符号付きとみなす。
// ASEL・BSEL が 1 なら A・B の代わりにシフトの入力 SIA・SIB を使う。
// レジスタ: AREG・BREG（入力）、ASIGN_REG・BSIGN_REG（符号）、PIPE_REG（積）、OUT_REG（出力）。すべて CLK の立ち上がりで、
// RESET（1 で 0 にする。MULT_RESET_MODE が ASYNC なら非同期）が CE より優先。電源投入時（GSR）は 0。
// SOA_REG（シフトの出力のレジスタ）は本ツールが使わないので x を出す。

module MULT9X9 (DOUT, SOA, SOB, A, B, SIA, SIB, ASIGN, BSIGN, ASEL, BSEL, CE, CLK, RESET);
    parameter AREG = 1'b0, BREG = 1'b0, OUT_REG = 1'b0, PIPE_REG = 1'b0, ASIGN_REG = 1'b0, BSIGN_REG = 1'b0, SOA_REG = 1'b0;
    parameter MULT_RESET_MODE = "SYNC";
    input [8:0] A, B, SIA, SIB;
    input ASIGN, BSIGN, ASEL, BSEL, CE, CLK, RESET;
    output [17:0] DOUT;
    output [8:0] SOA, SOB;
    reg [8:0] ra = 0, rb = 0;
    reg rsa = 0, rsb = 0;
    reg [17:0] rp = 0, ro = 0;
    wire [8:0] a = AREG ? ra : (ASEL ? SIA : A);
    wire [8:0] b = BREG ? rb : (BSEL ? SIB : B);
    wire asg = ASIGN_REG ? rsa : ASIGN;
    wire bsg = BSIGN_REG ? rsb : BSIGN;
    wire signed [9:0] sa = {asg & a[8], a};
    wire signed [9:0] sb = {bsg & b[8], b};
    wire signed [19:0] p = sa * sb;
    wire [17:0] p1 = PIPE_REG ? rp : p[17:0];
    generate
        if (MULT_RESET_MODE == "ASYNC") begin : g_async
            always @(posedge CLK or posedge RESET)
        if (RESET) begin
            ra <= 0; rb <= 0; rsa <= 0; rsb <= 0; rp <= 0; ro <= 0;
        end else if (CE) begin
            ra <= ASEL ? SIA : A;
            rb <= BSEL ? SIB : B;
            rsa <= ASIGN;
            rsb <= BSIGN;
            rp <= p[17:0];
            ro <= p1;
        end
        end else begin : g_sync
            always @(posedge CLK)
        if (RESET) begin
            ra <= 0; rb <= 0; rsa <= 0; rsb <= 0; rp <= 0; ro <= 0;
        end else if (CE) begin
            ra <= ASEL ? SIA : A;
            rb <= BSEL ? SIB : B;
            rsa <= ASIGN;
            rsb <= BSIGN;
            rp <= p[17:0];
            ro <= p1;
        end
        end
    endgenerate
    assign DOUT = OUT_REG ? ro : p1;
    assign SOA = SOA_REG ? 9'bx : a;
    assign SOB = b;
endmodule

module MULT18X18 (DOUT, SOA, SOB, A, B, SIA, SIB, ASIGN, BSIGN, ASEL, BSEL, CE, CLK, RESET);
    parameter AREG = 1'b0, BREG = 1'b0, OUT_REG = 1'b0, PIPE_REG = 1'b0, ASIGN_REG = 1'b0, BSIGN_REG = 1'b0, SOA_REG = 1'b0;
    parameter MULT_RESET_MODE = "SYNC";
    input [17:0] A, B, SIA, SIB;
    input ASIGN, BSIGN, ASEL, BSEL, CE, CLK, RESET;
    output [35:0] DOUT;
    output [17:0] SOA, SOB;
    reg [17:0] ra = 0, rb = 0;
    reg rsa = 0, rsb = 0;
    reg [35:0] rp = 0, ro = 0;
    wire [17:0] a = AREG ? ra : (ASEL ? SIA : A);
    wire [17:0] b = BREG ? rb : (BSEL ? SIB : B);
    wire asg = ASIGN_REG ? rsa : ASIGN;
    wire bsg = BSIGN_REG ? rsb : BSIGN;
    wire signed [18:0] sa = {asg & a[17], a};
    wire signed [18:0] sb = {bsg & b[17], b};
    wire signed [37:0] p = sa * sb;
    wire [35:0] p1 = PIPE_REG ? rp : p[35:0];
    generate
        if (MULT_RESET_MODE == "ASYNC") begin : g_async
            always @(posedge CLK or posedge RESET)
        if (RESET) begin
            ra <= 0; rb <= 0; rsa <= 0; rsb <= 0; rp <= 0; ro <= 0;
        end else if (CE) begin
            ra <= ASEL ? SIA : A;
            rb <= BSEL ? SIB : B;
            rsa <= ASIGN;
            rsb <= BSIGN;
            rp <= p[35:0];
            ro <= p1;
        end
        end else begin : g_sync
            always @(posedge CLK)
        if (RESET) begin
            ra <= 0; rb <= 0; rsa <= 0; rsb <= 0; rp <= 0; ro <= 0;
        end else if (CE) begin
            ra <= ASEL ? SIA : A;
            rb <= BSEL ? SIB : B;
            rsa <= ASIGN;
            rsb <= BSIGN;
            rp <= p[35:0];
            ro <= p1;
        end
        end
    endgenerate
    assign DOUT = OUT_REG ? ro : p1;
    assign SOA = SOA_REG ? 18'bx : a;
    assign SOB = b;
endmodule

// DSP の積和 MULTALU18X18・MULTADDALU18X18 の動作モデル（Gowin の prim_sim.v の段の構成に合わせ、実機で確かめた
// examples/dsp_alu・dsp_alu2 の振る舞いと比べたもの。scripts/sim/dsp_alu_replay.py）。
// 積は A・B を ASIGN・BSIGN で符号付き・なしとみなした正確な値（55 ビットに広げる）。C は 0 で広げ、D は DSIGN で広げる。
// 結果の下位 54 ビットを DOUT に出す。ACC は DOUT（OUT_REG = 1 なら出力のレジスタの値）。
// レジスタ（*REG・*_REG）はすべて CLK の立ち上がりで CE のとき取り込み、RESET（MULT_RESET_MODE が ASYNC なら非同期）で 0。
// 電源投入時は 0。ACCLOAD_REG0・ACCLOAD_REG1 を使うと、レジスタが埋まるまで（Gowin のモデルの alu_sel が 0 の間）は振る舞いが違う:
//   Gowin のモデルは ALU の入力を 0 にするが、MULTALU18X18 の実機では積が 18 ビット左にずれて入り、ACCLOAD のレジスタは
//   電源投入時に 1 だった（examples/dsp_alu2 の m4、書き込み直後の 1〜2 歩。このモデルはそれに合わせた）。
//   MULTADDALU18X18 の ACCLOAD_REG は実機で確かめていないので Gowin のモデルのまま。
// 演算子の鎖 CASI は、MULTALU18X18 のモード 1・2 と MULTADDALU18X18 のモード 2 で足す（x・z なら 0 とみなす）。
// CASO は Gowin のモデルと同じく {DOUT[53] & (ASIGN | BSIGN), DOUT}。SIA・SIB・ASEL・BSEL は使わない（SOA・SOB は x）。

module MULTALU18X18 (DOUT, CASO, A, B, C, D, CASI, ACCLOAD, ASIGN, BSIGN, DSIGN, CLK, CE, RESET);
    parameter AREG = 1'b0, BREG = 1'b0, CREG = 1'b0, DREG = 1'b0, DSIGN_REG = 1'b0, ASIGN_REG = 1'b0, BSIGN_REG = 1'b0;
    parameter ACCLOAD_REG0 = 1'b0, ACCLOAD_REG1 = 1'b0, PIPE_REG = 1'b0, OUT_REG = 1'b0;
    parameter B_ADD_SUB = 1'b0, C_ADD_SUB = 1'b0, MULTALU18X18_MODE = 0, MULT_RESET_MODE = "SYNC";
    input [17:0] A, B;
    input [53:0] C, D;
    input [54:0] CASI;
    input ACCLOAD, ASIGN, BSIGN, DSIGN, CLK, CE, RESET;
    output [53:0] DOUT;
    output [54:0] CASO;
    reg [17:0] ra = 0, rb = 0;
    reg [53:0] rc = 0, rd = 0;
    reg rsa = 0, rsb = 0, rsd = 0, racc0 = 1, racc1 = 1, rsel0 = 0, rsel1 = 0;
    reg [54:0] rp = 0, ro = 0;
    wire [17:0] a = AREG ? ra : A;
    wire [17:0] b = BREG ? rb : B;
    wire [53:0] c = CREG ? rc : C;
    wire [53:0] d = DREG ? rd : D;
    wire asg = ASIGN_REG ? rsa : ASIGN;
    wire bsg = BSIGN_REG ? rsb : BSIGN;
    wire dsg = DSIGN_REG ? rsd : DSIGN;
    wire acc0 = ACCLOAD_REG0 ? racc0 : ACCLOAD;
    wire sel0 = ACCLOAD_REG0 ? rsel0 : 1'b1;
    wire acc1 = ACCLOAD_REG1 ? racc1 : acc0;
    wire sel1 = ACCLOAD_REG1 ? rsel1 : sel0;
    wire signed [18:0] sa = {asg & a[17], a};
    wire signed [18:0] sb = {bsg & b[17], b};
    wire signed [37:0] p = sa * sb;
    wire [54:0] pe = {{17{p[37]}}, p};
    wire [54:0] pp = PIPE_REG ? rp : pe;
    wire [54:0] pv = sel1 ? pp : pp << 18;  // 実機（上の注）
    wire [54:0] cv = sel1 ? {1'b0, c} : 55'd0;
    wire [54:0] dv = sel1 ? {dsg & d[53], d} : 55'd0;
    wire [54:0] accv = acc1 ? {1'b0, DOUT} : 55'd0;
    wire [54:0] pv_s = B_ADD_SUB ? -pv : pv;
    wire [54:0] casi = (^CASI === 1'bx) ? 55'd0 : CASI;
    wire [54:0] sum = MULTALU18X18_MODE == 0 ? accv + pv_s + (C_ADD_SUB ? -cv : cv)
                    : MULTALU18X18_MODE == 1 ? accv + pv_s + casi
                    : pv + (B_ADD_SUB ? -dv : dv) + casi;
    task clr; begin
        ra <= 0; rb <= 0; rc <= 0; rd <= 0; rsa <= 0; rsb <= 0; rsd <= 0; racc0 <= 0; racc1 <= 0; rsel0 <= 0; rsel1 <= 0; rp <= 0; ro <= 0;
    end endtask
    task load; begin
        ra <= A; rb <= B; rc <= C; rd <= D; rsa <= ASIGN; rsb <= BSIGN; rsd <= DSIGN;
        racc0 <= ACCLOAD; racc1 <= acc0; rsel0 <= 1'b1; rsel1 <= sel0; rp <= pe; ro <= sum;
    end endtask
    generate
        if (MULT_RESET_MODE == "ASYNC") begin : g_async
            always @(posedge CLK or posedge RESET) if (RESET) clr; else if (CE) load;
        end else begin : g_sync
            always @(posedge CLK) if (RESET) clr; else if (CE) load;
        end
    endgenerate
    assign DOUT = OUT_REG ? ro[53:0] : sum[53:0];
    assign CASO = {DOUT[53] & (asg | bsg), DOUT};
endmodule

module MULTADDALU18X18 (DOUT, CASO, SOA, SOB, A0, B0, A1, B1, C, SIA, SIB, CASI, ACCLOAD, ASEL, BSEL, ASIGN, BSIGN, CLK, CE, RESET);
    parameter A0REG = 1'b0, A1REG = 1'b0, B0REG = 1'b0, B1REG = 1'b0, CREG = 1'b0, PIPE0_REG = 1'b0, PIPE1_REG = 1'b0, OUT_REG = 1'b0;
    parameter ASIGN0_REG = 1'b0, ASIGN1_REG = 1'b0, BSIGN0_REG = 1'b0, BSIGN1_REG = 1'b0, ACCLOAD_REG0 = 1'b0, ACCLOAD_REG1 = 1'b0;
    parameter SOA_REG = 1'b0, B_ADD_SUB = 1'b0, C_ADD_SUB = 1'b0, MULTADDALU18X18_MODE = 0, MULT_RESET_MODE = "SYNC";
    input [17:0] A0, B0, A1, B1, SIA, SIB;
    input [53:0] C;
    input [54:0] CASI;
    input [1:0] ASIGN, BSIGN, ASEL, BSEL;
    input ACCLOAD, CLK, CE, RESET;
    output [53:0] DOUT;
    output [54:0] CASO;
    output [17:0] SOA, SOB;
    reg [17:0] ra0 = 0, rb0 = 0, ra1 = 0, rb1 = 0;
    reg [53:0] rc = 0;
    reg rsa0 = 0, rsb0 = 0, rsa1 = 0, rsb1 = 0, racc0 = 0, racc1 = 0, rsel0 = 0, rsel1 = 0;
    reg [54:0] rp0 = 0, rp1 = 0, ro = 0;
    wire [17:0] a0 = A0REG ? ra0 : A0, b0 = B0REG ? rb0 : B0, a1 = A1REG ? ra1 : A1, b1 = B1REG ? rb1 : B1;
    wire [53:0] c = CREG ? rc : C;
    wire asg0 = ASIGN0_REG ? rsa0 : ASIGN[0], bsg0 = BSIGN0_REG ? rsb0 : BSIGN[0];
    wire asg1 = ASIGN1_REG ? rsa1 : ASIGN[1], bsg1 = BSIGN1_REG ? rsb1 : BSIGN[1];
    wire acc0 = ACCLOAD_REG0 ? racc0 : ACCLOAD;
    wire sel0 = ACCLOAD_REG0 ? rsel0 : 1'b1;
    wire acc1 = ACCLOAD_REG1 ? racc1 : acc0;
    wire sel1 = ACCLOAD_REG1 ? rsel1 : sel0;
    wire signed [37:0] p0 = $signed({asg0 & a0[17], a0}) * $signed({bsg0 & b0[17], b0});
    wire signed [37:0] p1 = $signed({asg1 & a1[17], a1}) * $signed({bsg1 & b1[17], b1});
    wire [54:0] pe0 = {{17{p0[37]}}, p0}, pe1 = {{17{p1[37]}}, p1};
    wire [54:0] pv0 = sel1 ? (PIPE0_REG ? rp0 : pe0) : 55'd0;
    wire [54:0] pv1 = sel1 ? (PIPE1_REG ? rp1 : pe1) : 55'd0;
    wire [54:0] cv = sel1 ? {1'b0, c} : 55'd0;
    wire [54:0] accv = acc1 ? {1'b0, DOUT} : 55'd0;
    wire [54:0] pv1_s = B_ADD_SUB ? -pv1 : pv1;
    wire [54:0] casi = (^CASI === 1'bx) ? 55'd0 : CASI;
    wire [54:0] sum = MULTADDALU18X18_MODE == 0 ? pv0 + pv1_s + (C_ADD_SUB ? -cv : cv)
                    : MULTADDALU18X18_MODE == 1 ? accv + pv0 + pv1_s
                    : pv0 + pv1_s + casi;
    task clr; begin
        ra0 <= 0; rb0 <= 0; ra1 <= 0; rb1 <= 0; rc <= 0; rsa0 <= 0; rsb0 <= 0; rsa1 <= 0; rsb1 <= 0;
        racc0 <= 0; racc1 <= 0; rsel0 <= 0; rsel1 <= 0; rp0 <= 0; rp1 <= 0; ro <= 0;
    end endtask
    task load; begin
        ra0 <= A0; rb0 <= B0; ra1 <= A1; rb1 <= B1; rc <= C; rsa0 <= ASIGN[0]; rsb0 <= BSIGN[0]; rsa1 <= ASIGN[1]; rsb1 <= BSIGN[1];
        racc0 <= ACCLOAD; racc1 <= acc0; rsel0 <= 1'b1; rsel1 <= sel0; rp0 <= pe0; rp1 <= pe1; ro <= sum;
    end endtask
    generate
        if (MULT_RESET_MODE == "ASYNC") begin : g_async
            always @(posedge CLK or posedge RESET) if (RESET) clr; else if (CE) load;
        end else begin : g_sync
            always @(posedge CLK) if (RESET) clr; else if (CE) load;
        end
    endgenerate
    assign DOUT = OUT_REG ? ro[53:0] : sum[53:0];
    assign CASO = {DOUT[53] & (asg0 | bsg0 | asg1 | bsg1), DOUT};
    assign SOA = 18'bx;
    assign SOB = 18'bx;
endmodule

// 前置加算器 PADD9・PADD18: DOUT = A ± B（ADD_SUB = 1 で引く。その幅で折り返す）。合成は乗算器の A にだけつなぐ。
// レジスタ（AREG・BREG・SOREG）と鎖（SI・SBI・ASEL・SO・SBO）は使わない（レジスタは Gowin のモデルと同じく CLK の立ち上がり）。
module PADD18 (DOUT, SO, SBO, A, B, SI, SBI, ASEL, CLK, CE, RESET);
    parameter AREG = 1'b0, BREG = 1'b0, ADD_SUB = 1'b0, PADD_RESET_MODE = "SYNC", SOREG = 1'b0, BSEL_MODE = 1'b1;
    input [17:0] A, B, SI, SBI;
    input ASEL, CLK, CE, RESET;
    output [17:0] DOUT, SO, SBO;
    reg [17:0] ra = 0, rb = 0;
    always @(posedge CLK) if (RESET) begin ra <= 0; rb <= 0; end else if (CE) begin ra <= A; rb <= B; end
    wire [17:0] a = AREG ? ra : A;
    wire [17:0] b = BREG ? rb : B;
    assign DOUT = ADD_SUB ? a - b : a + b;
    assign SO = 18'bx;
    assign SBO = 18'bx;
endmodule

module PADD9 (DOUT, SO, SBO, A, B, SI, SBI, ASEL, CLK, CE, RESET);
    parameter AREG = 1'b0, BREG = 1'b0, ADD_SUB = 1'b0, PADD_RESET_MODE = "SYNC", SOREG = 1'b0, BSEL_MODE = 1'b1;
    input [8:0] A, B, SI, SBI;
    input ASEL, CLK, CE, RESET;
    output [8:0] DOUT, SO, SBO;
    reg [8:0] ra = 0, rb = 0;
    always @(posedge CLK) if (RESET) begin ra <= 0; rb <= 0; end else if (CE) begin ra <= A; rb <= B; end
    wire [8:0] a = AREG ? ra : A;
    wire [8:0] b = BREG ? rb : B;
    assign DOUT = ADD_SUB ? a - b : a + b;
    assign SO = 9'bx;
    assign SBO = 9'bx;
endmodule

// MULTALU36X18: A（18 ビット）× B（36 ビット）。MULTALU36X18_MODE 0: A*B ± C、1: ACC（ACCLOAD = 1 のとき前の DOUT、0 なら 0）+ A*B、
// 2: A*B + CASI。レジスタは MULTALU18X18 と同じ並び（ACCLOAD_REG0・1 は ACCLOAD を遅らせるだけとみる）。
module MULTALU36X18 (DOUT, CASO, A, B, C, CASI, ACCLOAD, ASIGN, BSIGN, CLK, CE, RESET);
    parameter AREG = 1'b0, BREG = 1'b0, CREG = 1'b0, OUT_REG = 1'b0, PIPE_REG = 1'b0, ASIGN_REG = 1'b0, BSIGN_REG = 1'b0;
    parameter ACCLOAD_REG0 = 1'b0, ACCLOAD_REG1 = 1'b0, MULT_RESET_MODE = "SYNC", MULTALU36X18_MODE = 0, C_ADD_SUB = 1'b0;
    input [17:0] A;
    input [35:0] B;
    input [53:0] C;
    input [54:0] CASI;
    input ACCLOAD, ASIGN, BSIGN, CLK, CE, RESET;
    output [53:0] DOUT;
    output [54:0] CASO;
    reg [17:0] ra = 0;
    reg [35:0] rb = 0;
    reg [53:0] rc = 0, ro = 0, rp = 0;
    reg rsa = 0, rsb = 0, racc0 = 0, racc1 = 0;
    wire [17:0] a = AREG ? ra : A;
    wire [35:0] b = BREG ? rb : B;
    wire [53:0] c = CREG ? rc : C;
    wire asg = ASIGN_REG ? rsa : ASIGN;
    wire bsg = BSIGN_REG ? rsb : BSIGN;
    wire acc0 = ACCLOAD_REG0 ? racc0 : ACCLOAD;
    wire acc1 = ACCLOAD_REG1 ? racc1 : acc0;
    wire signed [18:0] sa = {asg & a[17], a};
    wire signed [36:0] sb = {bsg & b[35], b};
    wire signed [55:0] p = sa * sb;
    wire [53:0] pp = PIPE_REG ? rp : p[53:0];
    wire [53:0] casi = (^CASI === 1'bx) ? 54'd0 : CASI[53:0];
    wire [53:0] sum = MULTALU36X18_MODE == 0 ? (C_ADD_SUB ? pp - c : pp + c)
                    : MULTALU36X18_MODE == 1 ? (acc1 ? DOUT : 54'd0) + pp
                    : pp + casi;
    task clr; begin
        ra <= 0; rb <= 0; rc <= 0; rsa <= 0; rsb <= 0; racc0 <= 0; racc1 <= 0; rp <= 0; ro <= 0;
    end endtask
    task load; begin
        ra <= A; rb <= B; rc <= C; rsa <= ASIGN; rsb <= BSIGN; racc0 <= ACCLOAD; racc1 <= acc0; rp <= p[53:0]; ro <= sum;
    end endtask
    generate
        if (MULT_RESET_MODE == "ASYNC") begin : g_async
            always @(posedge CLK or posedge RESET) if (RESET) clr; else if (CE) load;
        end else begin : g_sync
            always @(posedge CLK) if (RESET) clr; else if (CE) load;
        end
    endgenerate
    assign DOUT = OUT_REG ? ro : sum;
    assign CASO = {DOUT[53] & (asg | bsg), DOUT};
endmodule

// MULT36X36: DOUT = A × B（72 ビット）。OUT0_REG は下位 36 ビット、OUT1_REG は上位 36 ビットの出力のレジスタ。
module MULT36X36 (DOUT, A, B, ASIGN, BSIGN, CLK, CE, RESET);
    parameter AREG = 1'b0, BREG = 1'b0, OUT0_REG = 1'b0, OUT1_REG = 1'b0, PIPE_REG = 1'b0, ASIGN_REG = 1'b0, BSIGN_REG = 1'b0;
    parameter MULT_RESET_MODE = "SYNC";
    input [35:0] A, B;
    input ASIGN, BSIGN, CLK, CE, RESET;
    output [71:0] DOUT;
    reg [35:0] ra = 0, rb = 0;
    reg rsa = 0, rsb = 0;
    reg [71:0] rp = 0, ro = 0;
    wire [35:0] a = AREG ? ra : A;
    wire [35:0] b = BREG ? rb : B;
    wire asg = ASIGN_REG ? rsa : ASIGN;
    wire bsg = BSIGN_REG ? rsb : BSIGN;
    wire signed [36:0] sa = {asg & a[35], a};
    wire signed [36:0] sb = {bsg & b[35], b};
    wire signed [73:0] p = sa * sb;
    wire [71:0] pp = PIPE_REG ? rp : p[71:0];
    task clr; begin
        ra <= 0; rb <= 0; rsa <= 0; rsb <= 0; rp <= 0; ro <= 0;
    end endtask
    task load; begin
        ra <= A; rb <= B; rsa <= ASIGN; rsb <= BSIGN; rp <= p[71:0]; ro <= pp;
    end endtask
    generate
        if (MULT_RESET_MODE == "ASYNC") begin : g_async
            always @(posedge CLK or posedge RESET) if (RESET) clr; else if (CE) load;
        end else begin : g_sync
            always @(posedge CLK) if (RESET) clr; else if (CE) load;
        end
    endgenerate
    assign DOUT = {OUT1_REG ? ro[71:36] : pp[71:36], OUT0_REG ? ro[35:0] : pp[35:0]};
endmodule

// GW5A 系の DSP の MULT12X12・MULTALU27X18 の動作モデル（Gowin の prim_sim.v（IDE の simlib/gw5a）と同じ動き）。
// レジスタの段は *_CLK が BYPASS なら素通し、CLK0・CLK1 ならその線の立ち上がりで取り込む（*_CE・*_RESET で CE・RESET の
// どちらの線を使うかを選ぶ。RESET が CE より優先、MULT_RESET_MODE が ASYNC なら非同期）。電源投入時（GSR）は 0。

module GW5A_DSP_REG #(parameter W = 1, parameter CLKSEL = "BYPASS", parameter CESEL = "CE0", parameter RSTSEL = "RESET0",
                      parameter MODE = "SYNC") (input [W-1:0] D, input [1:0] CLK, input [1:0] CE, input [1:0] RESET,
                      output [W-1:0] Q);
    generate
        if (CLKSEL == "BYPASS") begin : g_bypass
            assign Q = D;
        end else begin : g_reg
            wire c = CLKSEL == "CLK1" ? CLK[1] : CLK[0];
            wire e = CESEL == "CE1" ? CE[1] : CE[0];
            wire r = RSTSEL == "RESET1" ? RESET[1] : RESET[0];
            reg [W-1:0] q = 0;
            if (MODE == "ASYNC") begin : g_async
                always @(posedge c or posedge r)
                    if (r) q <= 0;
                    else if (e) q <= D;
            end else begin : g_sync
                always @(posedge c)
                    if (r) q <= 0;
                    else if (e) q <= D;
            end
            assign Q = q;
        end
    endgenerate
endmodule

// DOUT = A × B（どちらも符号付き 12 ビット）。段: A・B → 積（PREG）→ 出力（OREG）。
module MULT12X12 (DOUT, A, B, CLK, CE, RESET);
    parameter AREG_CLK = "BYPASS", AREG_CE = "CE0", AREG_RESET = "RESET0";
    parameter BREG_CLK = "BYPASS", BREG_CE = "CE0", BREG_RESET = "RESET0";
    parameter PREG_CLK = "BYPASS", PREG_CE = "CE0", PREG_RESET = "RESET0";
    parameter OREG_CLK = "BYPASS", OREG_CE = "CE0", OREG_RESET = "RESET0";
    parameter MULT_RESET_MODE = "SYNC";
    output [23:0] DOUT;
    input [11:0] A, B;
    input [1:0] CLK, CE, RESET;
    wire [11:0] a, b;
    wire [23:0] p;
    GW5A_DSP_REG #(12, AREG_CLK, AREG_CE, AREG_RESET, MULT_RESET_MODE) u_a (A, CLK, CE, RESET, a);
    GW5A_DSP_REG #(12, BREG_CLK, BREG_CE, BREG_RESET, MULT_RESET_MODE) u_b (B, CLK, CE, RESET, b);
    wire signed [23:0] m = $signed(a) * $signed(b);
    GW5A_DSP_REG #(24, PREG_CLK, PREG_CE, PREG_RESET, MULT_RESET_MODE) u_p (m, CLK, CE, RESET, p);
    GW5A_DSP_REG #(24, OREG_CLK, OREG_CE, OREG_RESET, MULT_RESET_MODE) u_o (p, CLK, CE, RESET, DOUT);
endmodule

// DOUT = ACC ± (A' × B) ± C' + CASI'。A' は P_SEL で A（27 ビット）か前置加算 A[25:0] ± D[25:0]（26 ビットを符号拡張）、
// MULT12X12_EN = "TRUE" なら 12x12（A' は A[11:0] か A[10:0] ± D[10:0]、B は B[11:0]）。乗算は符号付き。
// C' は C_SEL で C か 0、CASI' は CASI_SEL で CASI か 0、ACC は ACC_SEL で PRE_LOAD（0）か DOUT の帰還（1）。
// ADD_SUB_0 が積の、ADD_SUB_1 が C' の符号（1 で減算）。DYN_* = "TRUE" なら、その選択をポートから取る。
module MULTALU27X18 (DOUT, CASO, SOA, A, B, C, D, SIA, CASI, PSEL, ASEL, CSEL, CASISEL, PADDSUB, ACCSEL, ADDSUB, CLK, CE, RESET);
    parameter AREG_CLK = "BYPASS", AREG_CE = "CE0", AREG_RESET = "RESET0";
    parameter BREG_CLK = "BYPASS", BREG_CE = "CE0", BREG_RESET = "RESET0";
    parameter DREG_CLK = "BYPASS", DREG_CE = "CE0", DREG_RESET = "RESET0";
    parameter C_IREG_CLK = "BYPASS", C_IREG_CE = "CE0", C_IREG_RESET = "RESET0";
    parameter PSEL_IREG_CLK = "BYPASS", PSEL_IREG_CE = "CE0", PSEL_IREG_RESET = "RESET0";
    parameter PADDSUB_IREG_CLK = "BYPASS", PADDSUB_IREG_CE = "CE0", PADDSUB_IREG_RESET = "RESET0";
    parameter ADDSUB0_IREG_CLK = "BYPASS", ADDSUB0_IREG_CE = "CE0", ADDSUB0_IREG_RESET = "RESET0";
    parameter ADDSUB1_IREG_CLK = "BYPASS", ADDSUB1_IREG_CE = "CE0", ADDSUB1_IREG_RESET = "RESET0";
    parameter CSEL_IREG_CLK = "BYPASS", CSEL_IREG_CE = "CE0", CSEL_IREG_RESET = "RESET0";
    parameter CASISEL_IREG_CLK = "BYPASS", CASISEL_IREG_CE = "CE0", CASISEL_IREG_RESET = "RESET0";
    parameter ACCSEL_IREG_CLK = "BYPASS", ACCSEL_IREG_CE = "CE0", ACCSEL_IREG_RESET = "RESET0";
    parameter PREG_CLK = "BYPASS", PREG_CE = "CE0", PREG_RESET = "RESET0";
    parameter ADDSUB0_PREG_CLK = "BYPASS", ADDSUB0_PREG_CE = "CE0", ADDSUB0_PREG_RESET = "RESET0";
    parameter ADDSUB1_PREG_CLK = "BYPASS", ADDSUB1_PREG_CE = "CE0", ADDSUB1_PREG_RESET = "RESET0";
    parameter CSEL_PREG_CLK = "BYPASS", CSEL_PREG_CE = "CE0", CSEL_PREG_RESET = "RESET0";
    parameter CASISEL_PREG_CLK = "BYPASS", CASISEL_PREG_CE = "CE0", CASISEL_PREG_RESET = "RESET0";
    parameter ACCSEL_PREG_CLK = "BYPASS", ACCSEL_PREG_CE = "CE0", ACCSEL_PREG_RESET = "RESET0";
    parameter C_PREG_CLK = "BYPASS", C_PREG_CE = "CE0", C_PREG_RESET = "RESET0";
    parameter FB_PREG_EN = "FALSE", SOA_PREG_EN = "FALSE";
    parameter OREG_CLK = "BYPASS", OREG_CE = "CE0", OREG_RESET = "RESET0";
    parameter MULT_RESET_MODE = "SYNC";
    parameter [47:0] PRE_LOAD = 48'h0;
    parameter DYN_P_SEL = "FALSE", P_SEL = 1'b0, DYN_P_ADDSUB = "FALSE", P_ADDSUB = 1'b0;
    parameter DYN_A_SEL = "FALSE", A_SEL = 1'b0;
    parameter DYN_ADD_SUB_0 = "FALSE", ADD_SUB_0 = 1'b0, DYN_ADD_SUB_1 = "FALSE", ADD_SUB_1 = 1'b0;
    parameter DYN_C_SEL = "FALSE", C_SEL = 1'b1, DYN_CASI_SEL = "FALSE", CASI_SEL = 1'b0;
    parameter DYN_ACC_SEL = "FALSE", ACC_SEL = 1'b0;
    parameter MULT12X12_EN = "FALSE";
    output [47:0] DOUT, CASO;
    output [26:0] SOA;
    input [26:0] A, SIA;
    input [17:0] B;
    input [47:0] C, CASI;
    input [25:0] D;
    input PSEL, ASEL, CSEL, CASISEL, PADDSUB, ACCSEL;
    input [1:0] ADDSUB, CLK, CE, RESET;
    localparam M = MULT_RESET_MODE;
    wire a_sel = DYN_A_SEL == "TRUE" ? ASEL : A_SEL;
    wire [26:0] ina, soa_r;
    wire [17:0] inb;
    wire [25:0] ind;
    GW5A_DSP_REG #(27, AREG_CLK, AREG_CE, AREG_RESET, M) u_a (a_sel ? SIA : A, CLK, CE, RESET, ina);
    GW5A_DSP_REG #(18, BREG_CLK, BREG_CE, BREG_RESET, M) u_b (B, CLK, CE, RESET, inb);
    GW5A_DSP_REG #(26, DREG_CLK, DREG_CE, DREG_RESET, M) u_d (D, CLK, CE, RESET, ind);
    wire psel_0, paddsub_0;
    GW5A_DSP_REG #(1, PSEL_IREG_CLK, PSEL_IREG_CE, PSEL_IREG_RESET, M) u_ps (DYN_P_SEL == "TRUE" ? PSEL : P_SEL, CLK, CE, RESET, psel_0);
    GW5A_DSP_REG #(1, PADDSUB_IREG_CLK, PADDSUB_IREG_CE, PADDSUB_IREG_RESET, M) u_pa (DYN_P_ADDSUB == "TRUE" ? PADDSUB : P_ADDSUB, CLK, CE, RESET, paddsub_0);
    wire [26:0] ina_ext = {ina[25], ina[25:0]}, ind_ext = {ind[25], ind[25:0]};
    wire [26:0] a_in = psel_0 ? (paddsub_0 ? ina_ext - ind_ext : ina_ext + ind_ext) : ina;
    wire [11:0] ina12 = {ina[10], ina[10:0]}, ind12 = {ind[10], ind[10:0]};
    wire [11:0] a12 = psel_0 ? (paddsub_0 ? ina12 - ind12 : ina12 + ind12) : ina[11:0];
    wire [44:0] a0 = MULT12X12_EN == "FALSE" ? {{18{a_in[26]}}, a_in} : {{33{a12[11]}}, a12};
    wire [44:0] b0 = MULT12X12_EN == "FALSE" ? {{27{inb[17]}}, inb} : {{33{inb[11]}}, inb[11:0]};
    wire [44:0] mult = a0 * b0;
    wire [44:0] out0;
    GW5A_DSP_REG #(45, PREG_CLK, PREG_CE, PREG_RESET, M) u_p (mult, CLK, CE, RESET, out0);
    wire [47:0] inc_0, inc_1;
    GW5A_DSP_REG #(48, C_IREG_CLK, C_IREG_CE, C_IREG_RESET, M) u_ci (C, CLK, CE, RESET, inc_0);
    GW5A_DSP_REG #(48, C_PREG_CLK, C_PREG_CE, C_PREG_RESET, M) u_cp (inc_0, CLK, CE, RESET, inc_1);
    wire as0_0, as0_1, as1_0, as1_1, cs_0, cs_1, ci_0, ci_1;
    wire [1:0] acc_i = (DYN_ACC_SEL == "FALSE" ? ACC_SEL : ACCSEL) ? 2'b10 : 2'b01;
    wire [1:0] acc_0, acc_1;
    GW5A_DSP_REG #(1, ADDSUB0_IREG_CLK, ADDSUB0_IREG_CE, ADDSUB0_IREG_RESET, M) u_a0i (DYN_ADD_SUB_0 == "FALSE" ? ADD_SUB_0 : ADDSUB[0], CLK, CE, RESET, as0_0);
    GW5A_DSP_REG #(1, ADDSUB0_PREG_CLK, ADDSUB0_PREG_CE, ADDSUB0_PREG_RESET, M) u_a0p (as0_0, CLK, CE, RESET, as0_1);
    GW5A_DSP_REG #(1, ADDSUB1_IREG_CLK, ADDSUB1_IREG_CE, ADDSUB1_IREG_RESET, M) u_a1i (DYN_ADD_SUB_1 == "FALSE" ? ADD_SUB_1 : ADDSUB[1], CLK, CE, RESET, as1_0);
    GW5A_DSP_REG #(1, ADDSUB1_PREG_CLK, ADDSUB1_PREG_CE, ADDSUB1_PREG_RESET, M) u_a1p (as1_0, CLK, CE, RESET, as1_1);
    GW5A_DSP_REG #(1, CSEL_IREG_CLK, CSEL_IREG_CE, CSEL_IREG_RESET, M) u_csi (DYN_C_SEL == "FALSE" ? C_SEL : CSEL, CLK, CE, RESET, cs_0);
    GW5A_DSP_REG #(1, CSEL_PREG_CLK, CSEL_PREG_CE, CSEL_PREG_RESET, M) u_csp (cs_0, CLK, CE, RESET, cs_1);
    GW5A_DSP_REG #(1, CASISEL_IREG_CLK, CASISEL_IREG_CE, CASISEL_IREG_RESET, M) u_cii (DYN_CASI_SEL == "FALSE" ? CASI_SEL : CASISEL, CLK, CE, RESET, ci_0);
    GW5A_DSP_REG #(1, CASISEL_PREG_CLK, CASISEL_PREG_CE, CASISEL_PREG_RESET, M) u_cip (ci_0, CLK, CE, RESET, ci_1);
    GW5A_DSP_REG #(2, ACCSEL_IREG_CLK, ACCSEL_IREG_CE, ACCSEL_IREG_RESET, M) u_aci (acc_i, CLK, CE, RESET, acc_0);
    GW5A_DSP_REG #(2, ACCSEL_PREG_CLK, ACCSEL_PREG_CE, ACCSEL_PREG_RESET, M) u_acp (acc_0, CLK, CE, RESET, acc_1);
    wire [47:0] d_out, fb_r;
    wire [47:0] dout_reg = FB_PREG_EN == "FALSE" ? d_out : fb_r;
    wire [47:0] acc_load = acc_1[1] ? dout_reg : (acc_1 == 2'b01 ? PRE_LOAD : 48'b0);
    wire [47:0] m_out0 = {{3{out0[44]}}, out0};
    wire [47:0] c_sig = cs_1 ? inc_1 : 48'b0;
    wire [47:0] d_casi = ci_1 ? CASI : 48'b0;
    wire [47:0] alu = acc_load + (as0_1 ? -m_out0 : m_out0) + (as1_1 ? -c_sig : c_sig) + d_casi;
    GW5A_DSP_REG #(48, OREG_CLK, OREG_CE, OREG_RESET, M) u_o (alu, CLK, CE, RESET, d_out);
    GW5A_DSP_REG #(48, FB_PREG_EN == "FALSE" ? "BYPASS" : OREG_CLK, OREG_CE, OREG_RESET, M) u_fb (d_out, CLK, CE, RESET, fb_r);
    GW5A_DSP_REG #(27, SOA_PREG_EN == "FALSE" ? "BYPASS" : AREG_CLK, AREG_CE, AREG_RESET, M) u_soa (ina, CLK, CE, RESET, soa_r);
    assign DOUT = d_out;
    assign CASO = d_out;
    assign SOA = soa_r;
endmodule

// DOUT = ACC ± (A0 × B0) ± (A1 × B1) + CASI'（積はどちらも符号付き 12x12 で 24 ビット、48 ビットに符号拡張）。
// ADD_SUB_0・ADD_SUB_1 がそれぞれの積の符号（1 で減算）。ACC・CASI'・段は MULTALU27X18 と同じ。
module MULTADDALU12X12 (DOUT, CASO, A0, B0, A1, B1, CASI, ACCSEL, CASISEL, ADDSUB, CLK, CE, RESET);
    parameter A0REG_CLK = "BYPASS", A0REG_CE = "CE0", A0REG_RESET = "RESET0";
    parameter A1REG_CLK = "BYPASS", A1REG_CE = "CE0", A1REG_RESET = "RESET0";
    parameter B0REG_CLK = "BYPASS", B0REG_CE = "CE0", B0REG_RESET = "RESET0";
    parameter B1REG_CLK = "BYPASS", B1REG_CE = "CE0", B1REG_RESET = "RESET0";
    parameter ACCSEL_IREG_CLK = "BYPASS", ACCSEL_IREG_CE = "CE0", ACCSEL_IREG_RESET = "RESET0";
    parameter CASISEL_IREG_CLK = "BYPASS", CASISEL_IREG_CE = "CE0", CASISEL_IREG_RESET = "RESET0";
    parameter ADDSUB0_IREG_CLK = "BYPASS", ADDSUB0_IREG_CE = "CE0", ADDSUB0_IREG_RESET = "RESET0";
    parameter ADDSUB1_IREG_CLK = "BYPASS", ADDSUB1_IREG_CE = "CE0", ADDSUB1_IREG_RESET = "RESET0";
    parameter PREG0_CLK = "BYPASS", PREG0_CE = "CE0", PREG0_RESET = "RESET0";
    parameter PREG1_CLK = "BYPASS", PREG1_CE = "CE0", PREG1_RESET = "RESET0";
    parameter FB_PREG_EN = "FALSE";
    parameter ACCSEL_PREG_CLK = "BYPASS", ACCSEL_PREG_CE = "CE0", ACCSEL_PREG_RESET = "RESET0";
    parameter CASISEL_PREG_CLK = "BYPASS", CASISEL_PREG_CE = "CE0", CASISEL_PREG_RESET = "RESET0";
    parameter ADDSUB0_PREG_CLK = "BYPASS", ADDSUB0_PREG_CE = "CE0", ADDSUB0_PREG_RESET = "RESET0";
    parameter ADDSUB1_PREG_CLK = "BYPASS", ADDSUB1_PREG_CE = "CE0", ADDSUB1_PREG_RESET = "RESET0";
    parameter OREG_CLK = "BYPASS", OREG_CE = "CE0", OREG_RESET = "RESET0";
    parameter MULT_RESET_MODE = "SYNC";
    parameter [47:0] PRE_LOAD = 48'h0;
    parameter DYN_ADD_SUB_0 = "FALSE", ADD_SUB_0 = 1'b0, DYN_ADD_SUB_1 = "FALSE", ADD_SUB_1 = 1'b0;
    parameter DYN_CASI_SEL = "FALSE", CASI_SEL = 1'b0;
    parameter DYN_ACC_SEL = "FALSE", ACC_SEL = 1'b0;
    output [47:0] DOUT, CASO;
    input [11:0] A0, B0, A1, B1;
    input [47:0] CASI;
    input ACCSEL, CASISEL;
    input [1:0] ADDSUB, CLK, CE, RESET;
    localparam M = MULT_RESET_MODE;
    wire [11:0] a0, b0, a1, b1;
    GW5A_DSP_REG #(12, A0REG_CLK, A0REG_CE, A0REG_RESET, M) u_a0 (A0, CLK, CE, RESET, a0);
    GW5A_DSP_REG #(12, B0REG_CLK, B0REG_CE, B0REG_RESET, M) u_b0 (B0, CLK, CE, RESET, b0);
    GW5A_DSP_REG #(12, A1REG_CLK, A1REG_CE, A1REG_RESET, M) u_a1 (A1, CLK, CE, RESET, a1);
    GW5A_DSP_REG #(12, B1REG_CLK, B1REG_CE, B1REG_RESET, M) u_b1 (B1, CLK, CE, RESET, b1);
    wire signed [23:0] m0 = $signed(a0) * $signed(b0), m1 = $signed(a1) * $signed(b1);
    wire [23:0] out0, out1;
    GW5A_DSP_REG #(24, PREG0_CLK, PREG0_CE, PREG0_RESET, M) u_p0 (m0, CLK, CE, RESET, out0);
    GW5A_DSP_REG #(24, PREG1_CLK, PREG1_CE, PREG1_RESET, M) u_p1 (m1, CLK, CE, RESET, out1);
    wire as0_0, as0_1, as1_0, as1_1, ci_0, ci_1;
    wire [1:0] acc_i = (DYN_ACC_SEL == "FALSE" ? ACC_SEL : ACCSEL) ? 2'b10 : 2'b01;
    wire [1:0] acc_0, acc_1;
    GW5A_DSP_REG #(1, ADDSUB0_IREG_CLK, ADDSUB0_IREG_CE, ADDSUB0_IREG_RESET, M) u_a0i (DYN_ADD_SUB_0 == "FALSE" ? ADD_SUB_0 : ADDSUB[0], CLK, CE, RESET, as0_0);
    GW5A_DSP_REG #(1, ADDSUB0_PREG_CLK, ADDSUB0_PREG_CE, ADDSUB0_PREG_RESET, M) u_a0p (as0_0, CLK, CE, RESET, as0_1);
    GW5A_DSP_REG #(1, ADDSUB1_IREG_CLK, ADDSUB1_IREG_CE, ADDSUB1_IREG_RESET, M) u_a1i (DYN_ADD_SUB_1 == "FALSE" ? ADD_SUB_1 : ADDSUB[1], CLK, CE, RESET, as1_0);
    GW5A_DSP_REG #(1, ADDSUB1_PREG_CLK, ADDSUB1_PREG_CE, ADDSUB1_PREG_RESET, M) u_a1p (as1_0, CLK, CE, RESET, as1_1);
    GW5A_DSP_REG #(1, CASISEL_IREG_CLK, CASISEL_IREG_CE, CASISEL_IREG_RESET, M) u_cii (DYN_CASI_SEL == "FALSE" ? CASI_SEL : CASISEL, CLK, CE, RESET, ci_0);
    GW5A_DSP_REG #(1, CASISEL_PREG_CLK, CASISEL_PREG_CE, CASISEL_PREG_RESET, M) u_cip (ci_0, CLK, CE, RESET, ci_1);
    GW5A_DSP_REG #(2, ACCSEL_IREG_CLK, ACCSEL_IREG_CE, ACCSEL_IREG_RESET, M) u_aci (acc_i, CLK, CE, RESET, acc_0);
    GW5A_DSP_REG #(2, ACCSEL_PREG_CLK, ACCSEL_PREG_CE, ACCSEL_PREG_RESET, M) u_acp (acc_0, CLK, CE, RESET, acc_1);
    wire [47:0] d_out, fb_r;
    wire [47:0] dout_reg = FB_PREG_EN == "FALSE" ? d_out : fb_r;
    wire [47:0] acc_load = acc_1[1] ? dout_reg : (acc_1 == 2'b01 ? PRE_LOAD : 48'b0);
    wire [47:0] m_out0 = {{24{out0[23]}}, out0}, m_out1 = {{24{out1[23]}}, out1};
    wire [47:0] d_casi = ci_1 ? CASI : 48'b0;
    wire [47:0] alu = acc_load + (as0_1 ? -m_out0 : m_out0) + (as1_1 ? -m_out1 : m_out1) + d_casi;
    GW5A_DSP_REG #(48, OREG_CLK, OREG_CE, OREG_RESET, M) u_o (alu, CLK, CE, RESET, d_out);
    GW5A_DSP_REG #(48, FB_PREG_EN == "FALSE" ? "BYPASS" : OREG_CLK, OREG_CE, OREG_RESET, M) u_fb (d_out, CLK, CE, RESET, fb_r);
    assign DOUT = d_out;
    assign CASO = d_out;
endmodule

// DOUT = A' × B（符号付き、63 ビット）。A' は P_SEL で A（27 ビット）か前置加算 A[25:0] ± D[25:0]（26 ビットを符号拡張）。
// 段: A・B・D・PSEL・PADDSUB → 積（PREG）→ 出力（OREG）。
module MULT27X36 (DOUT, A, B, D, PSEL, PADDSUB, CLK, CE, RESET);
    parameter AREG_CLK = "BYPASS", AREG_CE = "CE0", AREG_RESET = "RESET0";
    parameter BREG_CLK = "BYPASS", BREG_CE = "CE0", BREG_RESET = "RESET0";
    parameter DREG_CLK = "BYPASS", DREG_CE = "CE0", DREG_RESET = "RESET0";
    parameter PADDSUB_IREG_CLK = "BYPASS", PADDSUB_IREG_CE = "CE0", PADDSUB_IREG_RESET = "RESET0";
    parameter PREG_CLK = "BYPASS", PREG_CE = "CE0", PREG_RESET = "RESET0";
    parameter PSEL_IREG_CLK = "BYPASS", PSEL_IREG_CE = "CE0", PSEL_IREG_RESET = "RESET0";
    parameter OREG_CLK = "BYPASS", OREG_CE = "CE0", OREG_RESET = "RESET0";
    parameter MULT_RESET_MODE = "SYNC";
    parameter DYN_P_SEL = "FALSE", P_SEL = 1'b0, DYN_P_ADDSUB = "FALSE", P_ADDSUB = 1'b0;
    output [62:0] DOUT;
    input [26:0] A;
    input [35:0] B;
    input [25:0] D;
    input PSEL, PADDSUB;
    input [1:0] CLK, CE, RESET;
    localparam M = MULT_RESET_MODE;
    wire [26:0] ina;
    wire [35:0] inb;
    wire [25:0] ind;
    wire psel_0, paddsub_0;
    GW5A_DSP_REG #(27, AREG_CLK, AREG_CE, AREG_RESET, M) u_a (A, CLK, CE, RESET, ina);
    GW5A_DSP_REG #(36, BREG_CLK, BREG_CE, BREG_RESET, M) u_b (B, CLK, CE, RESET, inb);
    GW5A_DSP_REG #(26, DREG_CLK, DREG_CE, DREG_RESET, M) u_d (D, CLK, CE, RESET, ind);
    GW5A_DSP_REG #(1, PSEL_IREG_CLK, PSEL_IREG_CE, PSEL_IREG_RESET, M) u_ps (DYN_P_SEL == "TRUE" ? PSEL : P_SEL, CLK, CE, RESET, psel_0);
    GW5A_DSP_REG #(1, PADDSUB_IREG_CLK, PADDSUB_IREG_CE, PADDSUB_IREG_RESET, M) u_pa (DYN_P_ADDSUB == "TRUE" ? PADDSUB : P_ADDSUB, CLK, CE, RESET, paddsub_0);
    wire [26:0] ina_ext = {ina[25], ina[25:0]}, ind_ext = {ind[25], ind[25:0]};
    wire [26:0] a_in = psel_0 ? (paddsub_0 ? ina_ext - ind_ext : ina_ext + ind_ext) : ina;
    wire signed [62:0] m = $signed(a_in) * $signed(inb);
    wire [62:0] out0;
    GW5A_DSP_REG #(63, PREG_CLK, PREG_CE, PREG_RESET, M) u_p (m, CLK, CE, RESET, out0);
    GW5A_DSP_REG #(63, OREG_CLK, OREG_CE, OREG_RESET, M) u_o (out0, CLK, CE, RESET, DOUT);
endmodule
