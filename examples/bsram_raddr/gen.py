#!/usr/bin/env python3
"""src/top.veryl を作る（同じ式を何か所にも書く部分を生成する）。 python3 gen.py"""

F = "{{{a}[7:0] ^ {r}, ~{a}[10:3], {r}, {a}[7:0] ^ 8'h96}}"
G = "{{{r} ^ 8'h3C, {a}[7:0], ~{r}, {a}[10:3] ^ 8'hA5}}"
H = "{{~{a}[7:0], {r} ^ {a}[10:3], {a}[7:0] ^ 8'h5A, {r}}}"


def pats(suffix, a, r):
    out = []
    for n, p in (('f', F), ('g', G), ('h', H)):
        out.append(f"    var {n}_{suffix}: logic<32>;\n    assign {n}_{suffix} = {p.format(a=a, r=r)};")
    return '\n'.join(out)


src = f'''/// 番地をレジスタに入れてから読むメモリ（`ra_q = ra; q = mem[ra_q]`）の BSRAM の推論の実機確認（自己検査）。
/// このファイルは gen.py で作る。
///
/// RTL では、番地のレジスタに入った番地へ同じクロックで書けば、読む値は書いた値になる（透過）。veryl-gowin は番地の
/// レジスタの D を番地とする同期読み出しにし、同じ番地への書き込みは書く値を出力に回す（SP は WRITE_MODE = 1）。
///
/// 番地 0〜2047 を 4 回まわる。メモリごとに語数より大きい番地では書かず、検査もしない。
/// - 相 0: 模様 F を書く
/// - 相 1: 模様 G を書き、同じ番地を読む（書いた G が読めるはず）
/// - 相 2: 模様 H を書き、1 つ前の番地を読む（H が読めるはず）
/// - 相 3: 読むだけ（H が読めるはず）
/// 読んだ値は番地のレジスタの値から作った期待値と比べ、一度でも違えばその LED を消す。
///
/// LED（負論理）: LED0 = F（SDPB 16 ビット × 1024）、LED1 = G（8 ビット × 512、番地のレジスタに CE）、
/// LED2 = H（SP 8 ビット × 256、読み書きが同じ番地）、LED5 = 動作中の点滅。
/// ボタン S2（ピン 3）を押している間は書く値を反転する（検査が働いていれば LED0〜2 が消える）。S1 でリセット。
module Top (
    i_clk  : input  clock          ,
    i_rst_n: input  reset_async_low,
    i_btn_n: input  logic          ,
    o_led  : output logic       <6>,
) {{
    var addr : logic<11>;
    var phase: logic<2> ;
    var rnd  : logic<8> ;
    always_ff {{
        if_reset {{
            addr  = 0;
            phase = 0;
            rnd   = 0;
        }} else {{
            addr += 1;
            if addr == 2047 {{
                phase += 1;
                if phase == 3 {{
                    rnd += 1;
                }}
            }}
        }}
    }}

    var btn_s: logic<2>;
    always_ff {{
        if_reset {{
            btn_s = 2'b11;
        }} else {{
            btn_s = {{btn_s[0], i_btn_n}};
        }}
    }}
    var inj: logic;
    assign inj = ~btn_s[1];

    var raddr: logic<11>;
    assign raddr = if phase == 2 ? addr - 1 : addr;

{pats('w', 'addr', 'rnd')}
    var wd: logic<32>;
    assign wd = (case phase {{
        0      : f_w,
        1      : g_w,
        default: h_w,
    }}) ^ {{inj repeat 32}};
    var wr: logic;
    assign wr = phase != 3;
    // G の番地のレジスタの CE（ときどき止める）
    var ce_g: logic;
    assign ce_g = addr[1] ^ addr[4];

    // ---- メモリ ----
    var mem_f: logic<16> [1024];
    var mem_g: logic<8> [512];
    var mem_h: logic<8> [256];
    var ra_f : logic<10>;
    var ra_g : logic<9> ;
    var a_h  : logic<8> ;
    always_ff (i_clk) {{
        if wr && addr <: 1024 {{
            mem_f[addr[9:0]] = wd[15:0];
        }}
        if wr && addr <: 512 {{
            mem_g[addr[8:0]] = wd[7:0];
        }}
        if wr && addr <: 256 {{
            mem_h[addr[7:0]] = wd[15:8];
        }}
        ra_f = raddr[9:0];
        if ce_g {{
            ra_g = raddr[8:0];
        }}
        a_h = addr[7:0];
    }}
    var q_f: logic<16>;
    var q_g: logic<8> ;
    var q_h: logic<8> ;
    assign q_f = mem_f[ra_f];
    assign q_g = mem_g[ra_g];
    assign q_h = mem_h[a_h];

    // ---- 検査（読む値は番地のレジスタの値と、そのレジスタが変わったときの相で決まる） ----
    var ph_d : logic<2> ;
    var a_d  : logic<11>;
    var r_d  : logic<8> ;
    var v_d  : logic    ;
    var rf_hi: logic    ;
    var rg_hi: logic    ;
    var rh_hi: logic    ;
    always_ff {{
        if_reset {{
            ph_d  = 0;
            a_d   = 0;
            r_d   = 0;
            v_d   = 0;
            rf_hi = 0;
            rg_hi = 0;
            rh_hi = 0;
        }} else {{
            ph_d  = phase;
            a_d   = addr;
            r_d   = rnd;
            v_d   = 1;
            rf_hi = raddr >= 1024;
            if ce_g {{
                rg_hi = raddr >= 512;
            }}
            rh_hi = addr >= 256;
        }}
    }}
    var ext_f: logic<11>;
    var ext_g: logic<11>;
    var ext_h: logic<11>;
    assign ext_f = {{1'b0, ra_f}};
    assign ext_g = {{2'b0, ra_g}};
    assign ext_h = {{3'b0, a_h}};
{pats('f', 'ext_f', 'r_d')}
{pats('g', 'ext_g', 'r_d')}
{pats('h', 'ext_h', 'r_d')}

    // 相の始めの数クロックは、前の相に書いた番地を読んでいることがあるので比べない
    var chk: logic;
    assign chk = v_d && ph_d != 0 && a_d >= 4;
    var exp_f: logic<16>;
    var exp_g: logic<8> ;
    var exp_h: logic<8> ;
    assign exp_f = if ph_d == 1 ? g_f[15:0] : h_f[15:0];
    assign exp_g = if ph_d == 1 ? g_g[7:0] : h_g[7:0];
    assign exp_h = if ph_d == 1 ? g_h[15:8] : h_h[15:8];
    var c_f: logic;
    var c_g: logic;
    var c_h: logic;
    assign c_f = chk && !rf_hi;
    assign c_g = chk && !rg_hi;
    assign c_h = chk && !rh_hi;
    var bad: logic<3>;
    assign bad = {{c_h && q_h != exp_h, c_g && q_g != exp_g, c_f && q_f != exp_f}};
    var did: logic<3>;
    assign did = {{c_h, c_g, c_f}};

    var ok  : logic<3>;
    var seen: logic<3>;
    always_ff {{
        if_reset {{
            ok   = 3'b111;
            seen = 0;
        }} else {{
            ok   = ok & ~bad;
            seen = seen | did;
        }}
    }}

    var blink: logic<24>;
    always_ff {{
        if_reset {{
            blink = 0;
        }} else {{
            blink += 1;
        }}
    }}

    assign o_led = ~{{blink[23], 2'b00, ok & seen}};
}}
'''
open('src/top.veryl', 'w').write(src)
