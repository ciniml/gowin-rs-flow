use std::collections::BTreeMap;

use wir::{CellKind, Design, FlipFlop, Memory, Net, Param, Value};

use crate::Sources;

const PRIMS: &str = "module rPLL(output CLKOUT, input CLKIN, input RESET); parameter FCLKIN = \"100.0\"; parameter IDIV_SEL = 0; endmodule
module IOBUF(output O, inout IO, input I, OEN); endmodule
module GW_JTAG(input tck_pad_i, output tck_o); endmodule\n";

fn low(src: &str) -> Design {
    try_low(src).unwrap_or_else(|e| panic!("{e:#}\n{src}"))
}

fn try_low(src: &str) -> anyhow::Result<Design> {
    Sources::from_text(src, PRIMS)?.elaborate("t", &BTreeMap::new())
}

fn err(src: &str) -> String {
    format!("{:#}", try_low(src).expect_err(src))
}

fn out<'a>(d: &'a Design, name: &str) -> &'a Value {
    let i = d.ports.iter().position(|p| p.name == name).unwrap();
    &d.outputs[&i]
}

/// `y` に代入する本体を下ろし、定数になった値を返す。
fn y(body: &str) -> u64 {
    let d = low(&format!("module t(output logic [63:0] y); {body} endmodule"));
    let v = out(&d, "y");
    v.as_const_u64().unwrap_or_else(|| panic!("定数でない: {v:?}\n{body}"))
}

/// 式の値（64 ビットの変数に代入したもの）。
fn e(x: &str) -> u64 {
    y(&format!("assign y = {x};"))
}

fn ffs(d: &Design) -> Vec<&FlipFlop> {
    d.cells.iter().filter_map(|c| if let CellKind::Dff(f) = &c.kind { Some(f) } else { None }).collect()
}

fn mems(d: &Design) -> Vec<&Memory> {
    d.cells.iter().filter_map(|c| if let CellKind::Mem(m) = &c.kind { Some(&**m) } else { None }).collect()
}

#[test]
fn widths_and_signs() {
    // 文脈の幅で計算する
    assert_eq!(e("8'hff + 8'h01"), 0x100);
    assert_eq!(e("{8'hff + 8'h01}"), 0);
    assert_eq!(e("(8'hff + 8'h01) >> 1"), 0x80);
    assert_eq!(e("~4'h0"), u64::MAX);
    // 符号: 全部が符号つきのときだけ符号つき
    assert_eq!(e("4'shf"), u64::MAX);
    assert_eq!(e("4'shf + 4'h0"), 15);
    assert_eq!(e("-8'sd8 >>> 1"), (-4i64) as u64);
    assert_eq!(e("-8'sd8 / 8'sd3"), (-2i64) as u64);
    assert_eq!(e("-8'sd8 % 8'sd3"), (-2i64) as u64);
    assert_eq!(e("8'shff < 8'sd0"), 1);
    assert_eq!(e("8'hff < 8'sd0"), 0);
    assert_eq!(e("$signed(8'hf0) >>> 2"), (-4i64) as u64);
    assert_eq!(e("8'(300) + 10'(300)"), 44 + 300);
    assert_eq!(e("signed'(4'h8)"), (-8i64) as u64);
    assert_eq!(e("2 ** 10 - 1"), 1023);
    assert_eq!(e("1 ? 4'shf : 4'h0"), 15);
}

#[test]
fn operators() {
    assert_eq!(e("{2{4'h5, 2'b10}}"), 0b010110_010110);
    assert_eq!(e("{&4'hf, |4'h0, ^4'h7, ~&4'hf, ~|4'h0, ~^4'h7}"), 0b101010);
    assert_eq!(e("8'b1010_1100 ==? 8'b1x1x_11zz"), 1);
    assert_eq!(e("5 inside {1, [4:6]}"), 1);
    assert_eq!(e("7 inside {1, [4:6]}"), 0);
    // ストリームは左詰めで代入する
    assert_eq!(e("{<<{8'b0001_0110}}"), 0b0110_1000 << 56);
    assert_eq!(y("wire [7:0] a = {<<4{8'h12}}; assign y = a;"), 0x21);
    assert_eq!(e("$clog2(1) + $clog2(5) * 10 + $clog2(8) * 100"), 330);
    assert_eq!(e("$countones(8'hb1) + $onehot(8'h10) * 10 + $onehot0(8'h11) * 100"), 14);
    assert_eq!(e("$rtoi(2.5 * 3) + int'(3.5)"), 11);
    assert_eq!(e("\"AB\" == 16'h4142"), 1);
    assert_eq!(e("1'b0 && 1 || !0"), 1);
}

#[test]
fn selects() {
    assert_eq!(y("wire [15:0] a = 16'habcd; assign y = {a[15:12], a[4 +: 4], a[7 -: 4], a[0]};"), 0xacc << 1 | 1);
    assert_eq!(y("wire [0:15] a = 16'habcd; assign y = {a[0:3], a[4 +: 4], a[7 -: 4]};"), 0xabb);
    assert_eq!(y("wire [3:0][7:0] a = 32'h11223344; assign y = {a[3], a[1:0], a[2][3:0]};"), 0x11_3344_2);
    assert_eq!(y("logic [7:0] m [2][3]; always_comb begin foreach (m[i, j]) m[i][j] = i * 16 + j; y = {m[1][2], m[0][1]}; end"), 0x1201);
    assert_eq!(y("wire [7:0] a = 8'hff; always_comb begin y = 0; y[a[1:0] +: 2] = 2'b11; end"), 0b11000);
    // 範囲の外への書き込みは無視する
    assert_eq!(y("always_comb begin logic [3:0] v; v = 0; v[6:2] = '1; y = v; end"), 0b1100);
}

#[test]
fn types() {
    let pk = "package p; typedef enum logic [1:0] {A, B = 2, C} st; typedef struct packed {logic v; st s; logic [4:0] d;} rec;
        typedef union packed {logic [7:0] raw; rec r;} un; localparam rec R = '{v: 1, s: C, default: 0}; endpackage\n";
    let f = |x: &str| {
        let d = low(&format!("{pk} module t import p::*; (output logic [63:0] y); {x} endmodule"));
        out(&d, "y").as_const_u64().unwrap()
    };
    assert_eq!(f("assign y = R;"), 0b1_11_00000);
    assert_eq!(f("un u; assign u.raw = 8'b0_10_00111; assign y = {u.r.s == B, u.r.d};"), 0b100111);
    assert_eq!(f("rec r; always_comb begin r = '{1'b0, A, 5'd3}; r.s = st'(2); y = r; end"), 0b0_10_00011);
    assert_eq!(f("assign y = $bits(rec) + $size(un) * 100;"), 808);
    assert_eq!(f("localparam int T [0:3] = '{10, 20, 30, 40}; assign y = T[1] + T[3];"), 60);
}

#[test]
fn statements() {
    // break・continue・関数の途中の return・再帰
    assert_eq!(y("always_comb begin y = 0; for (int i = 0; i < 10; i++) begin if (i == 2) continue; if (i == 5) break; y += i; end end"), 8);
    assert_eq!(y("function automatic int f(int n); if (n <= 1) return 1; return n * f(n - 1); endfunction assign y = f(5);"), 120);
    assert_eq!(y("task automatic sw(input int a, b, output int c, d); c = b; d = a; endtask int p, q; always_comb begin sw(3, 4, p, q); y = p * 10 + q; end"), 43);
    assert_eq!(y("always_comb begin int k; k = 1; while (k < 100) k *= 3; do k++; while (k % 5 != 0); repeat (3) k += 2; y = k; end"), 251);
    assert_eq!(y("always_comb casez (4'b0110) 4'b1???: y = 1; 4'b01?0: y = 2; default: y = 3; endcase"), 2);
    assert_eq!(y("always_comb unique case (1'b1) 1'b0: y = 1; (2 > 1): y = 2; endcase"), 2);
}

#[test]
fn generate_and_hierarchy() {
    let src = "`define N 4
        interface bus #(parameter W = 4); logic [W-1:0] d; modport m(output d); modport s(input d); endinterface
        module src(bus.m b); assign b.d = 4'h6; endmodule
        module add #(parameter int W = 2, parameter type T = logic [W-1:0], localparam X = W + 1)(input T a, b, output [X-1:0] s); assign s = a + b; endmodule
        module leaf(a, y); parameter K = 0; input [3:0] a; output [3:0] y; assign y = a ^ K; endmodule
        module t(output [63:0] y);
          bus b(); src s(.b(b)); wire [4:0] sum; add #(.W(4)) u(.a(b.d), .b(4'hf), .s(sum));
          wire [15:0] g; for (genvar i = 0; i < `N; i++) begin : gg if (i % 2) assign g[i*4 +: 4] = i; else begin : z leaf #(5) l(4'(i), g[i*4 +: 4]); end end
          wire [3:0] q; leaf d(b.d, q); defparam d.K = 1;
          wire [7:0] ar; leaf #(3) la [1:0] (.a(8'h12), .y(ar));
          assign y = {ar, q, g, 3'b0, sum};
        endmodule";
    let d = low(src);
    assert_eq!(out(&d, "y").as_const_u64().unwrap(), 0x21_7_3715_15);
    assert_eq!(d.instances["gg[2].z.l"], "leaf");
}

#[test]
fn flip_flops() {
    let d = low("module t(input clk, rst_n, en, input [3:0] d, output logic [3:0] q, output logic [3:0] h); logic [3:0] x = 4'd3;
        always_ff @(posedge clk or negedge rst_n) if (!rst_n) q <= 4'h5; else begin if (en) q <= d; h <= x; end
        always @(negedge clk) x <= x + 1; endmodule");
    let f = ffs(&d);
    assert_eq!(f.len(), 3);
    let r = f.iter().find_map(|f| f.reset.as_ref()).unwrap();
    assert!(r.asynchronous && !r.active_high);
    assert_eq!(r.value, [true, false, true, false]);
    let x = f.iter().find(|f| !f.posedge).unwrap();
    assert_eq!(x.init.as_deref(), Some(&[true, true, false, false][..]));
    // ブロッキングの一時変数は FF にならない。ノンブロッキングは古い値を読む
    let d = low("module t(input clk, input [3:0] d, output logic [3:0] a, b); logic [3:0] t; always @(posedge clk) begin t = d ^ 1; a <= t; b <= a; end endmodule");
    assert_eq!(ffs(&d).len(), 2);
}

#[test]
fn memories() {
    let d = low("module t(input clk, we, input [1:0] be, input [3:0] a, input [15:0] d, output logic [15:0] q); logic [15:0] m [0:15];
        always_ff @(posedge clk) begin for (int i = 0; i < 2; i++) if (we && be[i]) m[a][i*8 +: 8] <= d[i*8 +: 8]; q <= m[a]; end endmodule");
    let m = mems(&d);
    assert_eq!((m.len(), m[0].width, m[0].depth, m[0].writes.len(), m[0].reads.len()), (1, 16, 16, 1, 1));
    assert_eq!(m[0].writes[0].en.bit(0), m[0].writes[0].en.bit(7));
    assert_ne!(m[0].writes[0].en.bit(0), m[0].writes[0].en.bit(8));
    // ROM（initial とパラメータの配列）
    let d = low("module t(input [2:0] a, output [7:0] x, y); logic [7:0] r [0:7]; initial for (int i = 0; i < 8; i++) r[i] = i * 3; assign x = r[a];
        localparam logic [7:0] T [0:7] = '{1, 2, 3, 4, 5, 6, 7, 8}; assign y = T[a]; endmodule");
    let m = mems(&d);
    assert_eq!(m.len(), 2);
    for m in m {
        let w: u32 = (0..8).map(|b| (m.init.as_ref().unwrap()[8 + b] as u32) << b).sum();
        assert!(w == 3 || w == 2);
    }
    // シフトレジスタとリセットで消す配列はレジスタ
    let d = low("module t(input clk, rst, input [3:0] d, input [1:0] a, output [3:0] q, z); logic [3:0] s [0:3], r [0:3];
        always_ff @(posedge clk) begin s[0] <= d; for (int i = 1; i < 4; i++) s[i] <= s[i-1]; end assign q = s[3];
        always_ff @(posedge clk) if (rst) begin for (int i = 0; i < 4; i++) r[i] <= 0; end else r[a] <= d; assign z = r[a]; endmodule");
    assert_eq!(mems(&d).len(), 0);
}

#[test]
fn primitives() {
    let d = low("module t(input c, inout [1:0] p, input i, oe, output k, o); wire u; rPLL #(.FCLKIN(\"27\")) pll(.CLKOUT(k), .CLKIN(c), .RESET()); IOBUF b(.O(o), .IO(p[1]), .I(i), .OEN(~oe)); assign p[0] = oe ? i : 1'bz; endmodule");
    let (params, inputs) = d
        .cells
        .iter()
        .find_map(|c| if let CellKind::Target { prim, params, inputs, .. } = &c.kind { (prim == "rPLL").then_some((params, inputs)) } else { None })
        .unwrap();
    assert_eq!(params["FCLKIN"], Param::Str("27".into()));
    // つないでいない入力は外す
    assert_eq!(inputs.len(), 1);
    let v = out(&d, "p");
    assert_eq!(v.width(), 4);
    assert_eq!(v.bit(2), v.bit(3));
    // ソースにある同じ名前の空の宣言は、プリミティブの宣言とみなす
    let d = low("module GW_JTAG(tck_pad_i, tck_o) /* synthesis syn_black_box */; input tck_pad_i; output tck_o; endmodule
        module t(input a, output y); GW_JTAG j(.tck_pad_i(a), .tck_o(y)); endmodule");
    assert!(matches!(out(&d, "y").bit(0), Net::Cell(..)));
}

#[test]
fn top_parameters() {
    let s = Sources::from_text("module t #(parameter N = 1, parameter S = \"a\")(output [7:0] y); assign y = S == \"bc\" ? N : 0; endmodule", PRIMS).unwrap();
    let d = s.elaborate("t", &BTreeMap::from([("N".to_string(), Param::Int(7)), ("S".to_string(), Param::Str("bc".into()))])).unwrap();
    assert_eq!(out(&d, "y").as_const_u64(), Some(7));
    assert_eq!(s.module_names().collect::<Vec<_>>(), ["t"]);
}

#[test]
fn errors() {
    // ラッチ・組合せループ・多重駆動・見つからない名前
    let m = err("module t(input a, b, output logic y); always_comb if (a) y = b; endmodule");
    assert!(m.contains("ラッチ") && m.contains('y'), "{m}");
    let m = err("module t(input a, b, output y);\nassign y = a;\nassign y = b; endmodule");
    assert!(m.contains("y を 2 か所以上から駆動"), "{m}");
    let m = err("`default_nettype none\nmodule t(input a, output y);\nassign y = a & nai;\nendmodule");
    assert!(m.contains("text.sv:3") && m.contains("nai"), "{m}");
    assert!(err("module t(output y); foo u(y); endmodule").contains("モジュール foo の定義がない"));
    assert!(err("module t(input [15:0] n, output logic [7:0] y); always_comb begin y = 0; for (int i = 0; i < n; i++) y += i; end endmodule").contains("上限が決まらない"));
    // 配線の語の中を通る繰り上がり（語としては輪だが、ビットごとには輪でない）は使える
    low("module t(input [3:0] a, b, output [4:0] c); assign c[0] = 0; assign c[4:1] = (a & b) | (c[3:0] & (a ^ b)); endmodule");
}

#[test]
fn sync_resets() {
    // ビットごとの定数: 下位の 31 ビットだけが同期リセットになる
    let d = low("module t(input clk, r, input [31:0] a, output reg [62:0] q); always @(posedge clk) if (r) q <= {a, 31'b0}; else q <= q >> 1; endmodule");
    let mut f: Vec<_> = ffs(&d).into_iter().map(|f| (f.d.width(), f.reset.as_ref().map(|r| (r.asynchronous, r.active_high, r.value.contains(&true))))).collect();
    f.sort();
    assert_eq!(f, [(31, Some((false, true, false))), (32, None)]);
    // 初期値がなければ 1 にするリセットも取り出す。初期値がリセットの値と違うビットは取り出さない
    let q = |init: &str| {
        let d = low(&format!("module t(input clk, r, input [15:0] a, output reg [15:0] q{init}); always @(posedge clk) if (!r) q <= 16'hffff; else q <= a; endmodule"));
        let f = ffs(&d);
        assert_eq!(f.len(), 1);
        f[0].reset.as_ref().map(|r| r.value.clone())
    };
    assert_eq!(q(""), Some(vec![true; 16]));
    assert_eq!(q(" = '1"), Some(vec![true; 16]));
    assert_eq!(q(" = 0"), None);
    // 同じ値にする条件が続くものは 1 本にする
    let d = low("module t(input clk, r, output reg [7:0] c); always @(posedge clk) if (!r) c <= 0; else if (c == 99) c <= 0; else c <= c + 1; endmodule");
    assert!(ffs(&d)[0].reset.is_some());
    assert!(!d.cells.iter().any(|c| matches!(c.kind, CellKind::Mux { .. })));
    // 少ない FF だけの信号は D の論理のままにする
    let d = low("module t(input clk, r, a, output reg q); always @(posedge clk) if (r) q <= 0; else q <= a; endmodule");
    assert!(ffs(&d)[0].reset.is_none());
}

#[test]
fn runtime_loops() {
    // 同じ回路を回数の決まったループで書いたものと、入力の全部の値で比べる
    let run = |decl: &str, body: &str, i: u64| y(&format!("wire [2:0] i = {i}; {decl} always_comb begin y = 0; {body} end"));
    for i in 0..8 {
        assert_eq!(run("", "for (int k = 0; k < i; k++) y += 3;", i), 3 * i);
        assert_eq!(run("", "repeat (i) y += 5;", i), 5 * i);
    }
    // 回数が実行時に決まっても展開できる（条件は、とりうる範囲から定数になる）
    let ok = |body: &str| {
        let d = low(&format!("module t(input [2:0] i, input signed [2:0] j, input [7:0] a, output logic [7:0] y); int k; always_comb begin y = 0; k = 0; {body} end endmodule"));
        assert!(!d.cells.is_empty());
    };
    ok("for (int n = 0; n < i; n++) y += a;");
    ok("for (k = 0; k <= j; k++) if (a[k]) break; y = k;");
    ok("while (k < i) begin y += a; k++; end");
    ok("do begin y += a; k++; end while (k < i);");
    ok("repeat (i) y += a;");
    ok("repeat (j) begin y += a; if (y[7]) break; end");
    // 始まりの値も実行時に決まると、上限が分からない
    assert!(err("module t(input [2:0] i, output logic [7:0] y); always_comb begin y = 0; for (int n = i; n > 0; n--) y++; end endmodule").contains("上限"));
    assert!(err("module t(input [31:0] i, output logic [7:0] y); always_comb begin y = 0; for (int k = 0; k < i; k++) y++; end endmodule").contains("上限"));
}

#[test]
fn lets() {
    assert_eq!(y("let mx(p, q) = p > q ? p : q; assign y = mx(3, 8'd9) + mx(7, 2);"), 16);
    // 本体は書いた場所の幅で計算する。型のある引数はその型にする
    assert_eq!(y("wire [7:0] a = 255; let s(p, q = 8'd1) = p + q; assign y = s(a);"), 256);
    assert_eq!(y("let s(logic [3:0] p) = p; assign y = s(8'hab);"), 0xb);
    assert_eq!(y("wire [7:0] a = 9; let nx = a + 1; always_comb begin let t(x) = x * nx; y = t(.x(2)); end"), 20);
    assert_eq!(y("wire [15:0] a = 16'habcd; let hi(v) = v[15:8]; assign y = hi(a);"), 0xab);
}

#[test]
fn iff_events() {
    let d = low("module t(input clk, r, en, input [7:0] a, output reg [7:0] q); always_ff @(posedge clk iff en or posedge r) if (r) q <= 5; else q <= a; endmodule");
    let f = ffs(&d);
    assert_eq!(f.len(), 1);
    assert!(f[0].reset.as_ref().unwrap().asynchronous);
    assert_ne!(f[0].d, *d.cells.iter().enumerate().find_map(|(i, c)| matches!(c.kind, CellKind::Input { port: 3 }).then(|| d.output(wir::CellId(i as u32)))).as_ref().unwrap());
    assert!(err("module t(input clk, en, a, output reg q); always @(a iff en) q = a; endmodule").contains("iff"));
}
