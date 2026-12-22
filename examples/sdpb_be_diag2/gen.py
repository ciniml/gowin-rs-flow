#!/usr/bin/env python3
"""src/top.veryl を作る。 python3 gen.py

sdpb_be_diag で SDPB のバイトイネーブルの書き込みが（同じ番地の読み書きが重ならなくても）実機で NG だった。
一方 bsram_infer の E（16 ビット幅の SDPB、バイトイネーブル）は実機で OK だった。違いを 1 つずつ変えて調べる。
すべて 16 ビット幅の SDPB 1 個（書く相では別の番地を読み、相 3 だけ検査する）。
"""

F = "{{{a}[7:0] ^ {r}, ~{a}[10:3], {r}, {a}[7:0] ^ 8'h96}}"
G = "{{{r} ^ 8'h3C, {a}[7:0], ~{r}, {a}[10:3] ^ 8'hA5}}"
H = "{{~{a}[7:0], {r} ^ {a}[10:3], {a}[7:0] ^ 8'h5A, {r}}}"
M = "({a}[3:2] ^ {r}[1:0])"


def pats(suffix, a, r):
    out = []
    for n, p in (('f', F), ('g', G), ('h', H)):
        out.append(f"    var {n}_{suffix}: logic<32>;\n    assign {n}_{suffix} = {p.format(a=a, r=r)};")
    out.append(f"    var m_{suffix}: logic<2>;\n    assign m_{suffix} = {M.format(a=a, r=r)};")
    return '\n'.join(out)


src = f'''/// SDPB のバイトイネーブルの切り分け、その 2（自己検査）。このファイルは gen.py で作る。リセットは非同期（bsram_infer と同じ）。
///
/// 番地 0〜511 を 4 回まわる。相 0 は語全体に F、相 1 は G を一部に、相 2 は H を残りに書き、相 3 で読んで検査する。
/// 書く相では別の番地（~addr）を読む（同じ番地の読み書きは重ならない）。どれも 16 ビット幅の SDPB 1 個になる。
///
/// LED（負論理）:
/// - LED0 = L0（16 ビット × 512、8 ビットずつ。書くバイトは番地ごとに変わる m。sdpb_be_diag の B と同じ）
/// - LED1 = L1（L0 と同じだが、書くバイトは相で決まる: 相 1 は下位、相 2 は上位）
/// - LED2 = L2（8 ビット × 512、4 ビットずつ（レーンに 4 ビット）。書く半分は番地ごとに変わる m）
/// - LED3 = L3（L0 と同じだが、読み出しの FF に非同期リセット → RESET_MODE = ASYNC）
/// - LED4 = L4（対照: bsram_infer の E と同じ形。8 ビット × 512、4 ビットずつ、書く半分は相で決まる、非同期リセット付きで許可付きの読み出し）
/// - LED5 = 動作中の点滅
/// ボタン S2（ピン 3）を押している間は書く値を反転する（検査が働いていれば LED0〜4 が消える）。S1 でリセット。
module Top (
    i_clk  : input  clock          ,
    i_rst_n: input  reset_async_low,
    i_btn_n: input  logic          ,
    o_led  : output logic       <6>,
) {{
    var addr : logic<9>;
    var phase: logic<2>;
    var rnd  : logic<8>;
    always_ff {{
        if_reset {{
            addr  = 0;
            phase = 0;
            rnd   = 0;
        }} else {{
            addr += 1;
            if addr == 511 {{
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

    var ext_w: logic<11>;
    assign ext_w = {{2'b0, addr}};
{pats('w', 'ext_w', 'rnd')}
    var wd: logic<16>;
    assign wd = (case phase {{
        0      : f_w[15:0],
        1      : g_w[15:0],
        default: h_w[15:0],
    }}) ^ {{inj repeat 16}};
    // 番地ごとに変わる許可と、相で決まる許可
    var wv: logic<2>;
    assign wv = case phase {{
        0      : 2'b11,
        1      : m_w,
        2      : ~m_w,
        default: 2'b00,
    }};
    var wp: logic<2>;
    assign wp = case phase {{
        0      : 2'b11,
        1      : 2'b01,
        2      : 2'b10,
        default: 2'b00,
    }};
    var ra: logic<9>;
    assign ra = if phase == 3 ? addr : ~addr;

    var mem0: logic<16> [512];
    var mem1: logic<16> [512];
    var mem2: logic<8>  [512];
    var mem3: logic<16> [512];
    var mem4: logic<8>  [512];
    always_ff (i_clk) {{
        if wv[0] {{
            mem0[addr][7:0] = wd[7:0];
        }}
        if wv[1] {{
            mem0[addr][15:8] = wd[15:8];
        }}
    }}
    always_ff (i_clk) {{
        if wp[0] {{
            mem1[addr][7:0] = wd[7:0];
        }}
        if wp[1] {{
            mem1[addr][15:8] = wd[15:8];
        }}
    }}
    always_ff (i_clk) {{
        if wv[0] {{
            mem2[addr][3:0] = wd[3:0];
        }}
        if wv[1] {{
            mem2[addr][7:4] = wd[7:4];
        }}
    }}
    always_ff (i_clk) {{
        if wv[0] {{
            mem3[addr][7:0] = wd[7:0];
        }}
        if wv[1] {{
            mem3[addr][15:8] = wd[15:8];
        }}
    }}
    always_ff (i_clk) {{
        if phase == 0 {{
            mem4[addr] = wd[7:0];
        }} else if phase == 1 {{
            mem4[addr][3:0] = wd[3:0];
        }} else if phase == 2 {{
            mem4[addr][7:4] = wd[7:4];
        }}
    }}
    var q0: logic<16>;
    var q1: logic<16>;
    var q2: logic<8> ;
    always_ff (i_clk) {{
        q0 = mem0[ra];
        q1 = mem1[ra];
        q2 = mem2[ra];
    }}
    var q3: logic<16>;
    var q4: logic<8> ;
    always_ff {{
        if_reset {{
            q3 = 0;
        }} else {{
            q3 = mem3[ra];
        }}
    }}
    always_ff {{
        if_reset {{
            q4 = 0;
        }} else if phase != 0 {{
            q4 = mem4[ra];
        }}
    }}

    // ---- 期待値（相 3 で読んだ語。番地・周回を 1 段遅らせて作る） ----
    var ph1: logic<2>;
    var a1 : logic<9>;
    var r1 : logic<8>;
    var v1 : logic;
    always_ff {{
        if_reset {{
            ph1 = 0;
            a1  = 0;
            r1  = 0;
            v1  = 0;
        }} else {{
            ph1 = phase;
            a1  = addr;
            r1  = rnd;
            v1  = 1;
        }}
    }}
    var ext_1: logic<11>;
    assign ext_1 = {{2'b0, a1}};
{pats('c', 'ext_1', 'r1')}
    var e0: logic<16>;
    var e1: logic<16>;
    var e2: logic<8> ;
    var e4: logic<8> ;
    assign e0 = {{(if m_c[1] ? g_c[15:8] : h_c[15:8]), (if m_c[0] ? g_c[7:0] : h_c[7:0])}};
    assign e1 = {{h_c[15:8], g_c[7:0]}};
    assign e2 = {{(if m_c[1] ? g_c[7:4] : h_c[7:4]), (if m_c[0] ? g_c[3:0] : h_c[3:0])}};
    assign e4 = {{h_c[7:4], g_c[3:0]}};
    var k: logic;
    assign k = v1 && ph1 == 3;

    var bad: logic<5>;
    assign bad = {{k && q4 != e4, k && q3 != e0, k && q2 != e2, k && q1 != e1, k && q0 != e0}};

    var ok  : logic<5>;
    var seen: logic;
    always_ff {{
        if_reset {{
            ok   = 5'b11111;
            seen = 0;
        }} else {{
            ok   = ok & ~bad;
            seen = seen | k;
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

    assign o_led = ~{{blink[23], ok & {{seen repeat 5}}}};
}}
'''
open('src/top.veryl', 'w').write(src)
