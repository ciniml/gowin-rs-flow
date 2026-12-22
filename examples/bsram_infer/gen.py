#!/usr/bin/env python3
"""src/top.veryl を作る（ROM の表と、同じ式を何か所にも書く部分を生成する）。 python3 gen.py"""

# 書き込む値の模様（32 ビット）。a は番地（11 ビット）、r は周回の番号（8 ビット）
F = "{{{a}[7:0] ^ {r}, ~{a}[10:3], {r}, {a}[7:0] ^ 8'h96}}"
G = "{{{r} ^ 8'h3C, {a}[7:0], ~{r}, {a}[10:3] ^ 8'hA5}}"
H = "{{~{a}[7:0], {r} ^ {a}[10:3], {a}[7:0] ^ 8'h5A, {r}}}"


def rom(a):
    return (a ^ (((a & 0xF) << 4) | (a >> 4)) ^ 0x6B) & 0xFF


def pats(suffix, a, r):
    out = []
    for n, p in (('f', F), ('g', G), ('h', H)):
        out.append(f"    var {n}_{suffix}: logic<32>;\n    assign {n}_{suffix} = {p.format(a=a, r=r)};")
    return '\n'.join(out)


table = ', '.join(f"8'h{rom(a):02x}" for a in range(256))

src = f'''/// BSRAM の推論の実機確認（自己検査）。veryl-gowin が Veryl の配列から BSRAM を作ることを確かめる。
/// このファイルは gen.py で作る。
///
/// 番地 0〜2047 を 4 回まわる（1 周 = 4 相 × 2048 クロック）。メモリごとに語数より大きい番地では書かず、検査もしない。
/// - 相 0: 模様 F を書く
/// - 相 1: 模様 G を書き、同じ番地を同時に読む（書く前の値 F が読めるはず）
/// - 相 2: 模様 H を書き、1 つ前の番地を読む（1 クロック前に書いた H が読めるはず。SP は同じ番地で、書く前の G）
/// - 相 3: 読むだけ（H が読めるはず）
/// 読んだ値を期待値と比べ、メモリごとに一度でも違えばその LED を消す（一度も比べていなくても消えたまま）。
///
/// LED（負論理）: LED0 = A（SDPB 32 ビット × 512）、LED1 = B（12 ビット × 2048。BSRAM 2 個）、LED2 = C（SP 8 ビット × 512）、
/// LED3 = D（定数の配列 8 ビット × 256 → pROM）、LED4 = E（4 ビットずつ書く 8 ビット × 256。バイトイネーブルで BSRAM 1 個、
/// 読み出しの FF は非同期リセットと許可付き）、LED5 = 動作中の点滅。
/// ボタン S2（ピン 3）を押している間は書く値を反転する（検査が働いていれば LED0〜4 が消える）。S1 でリセット。
module Top (
    i_clk  : input  clock          ,
    i_rst_n: input  reset_async_low,
    i_btn_n: input  logic          ,
    o_led  : output logic       <6>,
) {{
    // ---- 番地と相 ----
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

    // 読む番地（相 2 では 1 つ前）
    var raddr: logic<11>;
    assign raddr = if phase == 2 ? addr - 1 : addr;

    // 書く値
{pats('w', 'addr', 'rnd')}
    var wd: logic<32>;
    assign wd = (case phase {{
        0      : f_w,
        1      : g_w,
        default: h_w,
    }}) ^ {{inj repeat 32}};
    var wr: logic;
    assign wr = phase != 3;

    // ---- メモリ ----
    var mem_a: logic<32> [512];
    var mem_b: logic<12> [2048];
    var mem_c: logic<8> [512];
    var mem_e: logic<8> [256];
    const ROM_D: logic<8> [256] = '{{{table}}};
    var q_a: logic<32>;
    var q_b: logic<12>;
    var q_c: logic<8> ;
    var q_d: logic<8> ;
    var q_e: logic<8> ;

    always_ff (i_clk) {{
        if wr && addr <: 512 {{
            mem_a[addr[8:0]] = wd;
        }}
        q_a = mem_a[raddr[8:0]];
    }}

    always_ff (i_clk) {{
        if wr {{
            mem_b[addr] = wd[11:0];
        }}
        q_b = mem_b[raddr];
    }}

    // 同じ番地で読み書き（SP）
    always_ff (i_clk) {{
        if wr && addr <: 512 {{
            mem_c[addr[8:0]] = wd[7:0];
        }}
        q_c = mem_c[addr[8:0]];
    }}

    always_ff (i_clk) {{
        q_d = ROM_D[addr[7:0]];
    }}

    // 相 0 は 8 ビット、相 1 は下位 4 ビット、相 2 は上位 4 ビットを書く
    always_ff (i_clk) {{
        if wr && addr <: 256 {{
            if phase == 0 {{
                mem_e[addr[7:0]] = wd[7:0];
            }} else if phase == 1 {{
                mem_e[addr[7:0]][3:0] = wd[3:0];
            }} else {{
                mem_e[addr[7:0]][7:4] = wd[7:4];
            }}
        }}
    }}
    always_ff {{
        if_reset {{
            q_e = 0;
        }} else if phase != 0 {{
            q_e = mem_e[raddr[7:0]];
        }}
    }}

    // ---- 検査（読み出しは 1 クロック後なので、番地と相を 1 クロック遅らせて期待値を作る） ----
    var a_d : logic<11>;
    var ra_d: logic<11>;
    var ph_d: logic<2> ;
    var r_d : logic<8> ;
    var v_d : logic    ;
    always_ff {{
        if_reset {{
            a_d  = 0;
            ra_d = 0;
            ph_d = 0;
            r_d  = 0;
            v_d  = 0;
        }} else {{
            a_d  = addr;
            ra_d = raddr;
            ph_d = phase;
            r_d  = rnd;
            v_d  = 1;
        }}
    }}
{pats('r', 'ra_d', 'r_d')}
{pats('s', 'a_d', 'r_d')}

    // 相 2 の先頭（番地 0）は 1 つ前の番地が 2047 になるので比べない
    var chk: logic;
    assign chk = v_d && ph_d != 0 && !(ph_d == 2 && a_d == 0);
    var exp_r: logic<32>;
    assign exp_r = if ph_d == 1 ? f_r : h_r;
    var exp_s: logic<32>;
    assign exp_s = case ph_d {{
        1      : f_s,
        2      : g_s,
        default: h_s,
    }};
    var exp_e: logic<8>;
    assign exp_e = if ph_d == 1 ? f_r[7:0] : {{h_r[7:4], g_r[3:0]}};
    var exp_d: logic<8>;
    assign exp_d = a_d[7:0] ^ {{a_d[3:0], a_d[7:4]}} ^ 8'h6B;

    var c_a: logic;
    var c_b: logic;
    var c_c: logic;
    var c_d: logic;
    var c_e: logic;
    assign c_a = chk && ra_d <: 512;
    assign c_b = chk;
    assign c_c = v_d && ph_d != 0 && a_d <: 512;
    assign c_d = v_d && a_d <: 256;
    assign c_e = chk && ra_d <: 256;
    var bad: logic<5>;
    assign bad = {{c_e && q_e != exp_e, c_d && q_d != exp_d, c_c && q_c != exp_s[7:0], c_b && q_b != exp_r[11:0], c_a && q_a != exp_r}};
    var did: logic<5>;
    assign did = {{c_e, c_d, c_c, c_b, c_a}};

    var ok  : logic<5>;
    var seen: logic<5>;
    always_ff {{
        if_reset {{
            ok   = 5'b11111;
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

    assign o_led = ~{{blink[23], ok & seen}};
}}
'''
open('src/top.veryl', 'w').write(src)
