// DSP の乗算器 MULT9X9・MULT18X18 の動作モデル（sim_compare.py・equiv_synth.sh 用。Yosys の cells_xtra_gw1n.v には中身がない）。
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
