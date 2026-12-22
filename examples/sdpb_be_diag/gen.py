#!/usr/bin/env python3
"""src/top.veryl を作る。 python3 gen.py

bsram_modes の実機確認で SDPB のバイトイネーブルを使う P・Q（LED0・1）が NG、SP の R（LED2）は OK だった。
原因が「バイトイネーブルで書くこと自体」か「同じ番地の読み書きが同時に起きたときの書いていないバイト」かを切り分ける。
"""

F = "{{{a}[7:0] ^ {r}, ~{a}[10:3], {r}, {a}[7:0] ^ 8'h96}}"
G = "{{{r} ^ 8'h3C, {a}[7:0], ~{r}, {a}[10:3] ^ 8'hA5}}"
H = "{{~{a}[7:0], {r} ^ {a}[10:3], {a}[7:0] ^ 8'h5A, {r}}}"
M = "({a}[5:2] ^ {r}[3:0])"


def pats(suffix, a, r):
    out = []
    for n, p in (('f', F), ('g', G), ('h', H)):
        out.append(f"    var {n}_{suffix}: logic<32>;\n    assign {n}_{suffix} = {p.format(a=a, r=r)};")
    out.append(f"    var m_{suffix}: logic<4>;\n    assign m_{suffix} = {M.format(a=a, r=r)};")
    return '\n'.join(out)


def mix(m, a, b, nbytes=4):
    parts = [f"(if {m}[{k}] ? {a}[{8 * k + 7}:{8 * k}] : {b}[{8 * k + 7}:{8 * k}])" for k in reversed(range(nbytes))]
    return '{' + ', '.join(parts) + '}'


def byte_writes(mem, addr, nbytes):
    out = []
    for k in range(nbytes):
        out.append(f"        if we[{k}] {{\n            {mem}[{addr}][{8 * k + 7}:{8 * k}] = wd[{8 * k + 7}:{8 * k}];\n        }}")
    return '\n'.join(out)


def after(s):
    """相 ph1 に番地へ書いた後の語。"""
    return f"""case ph1 {{
        0      : f_{s},
        1      : {mix('m_' + s, 'g_' + s, 'f_' + s)},
        default: {mix('m_' + s, 'g_' + s, 'h_' + s)},
    }}"""


src = f'''/// SDPB のバイトイネーブルの切り分け（自己検査）。このファイルは gen.py で作る。リセットは同期。
///
/// 番地 0〜511 を 4 回まわる。書き分けの模様 m は番地と周回で変わる 4 ビット。
/// - 相 0: 模様 F を語全体に書く
/// - 相 1: 模様 G を m が 1 のバイトにだけ書く
/// - 相 2: 模様 H を m が 0 のバイトにだけ書く
/// - 相 3: 書かない
/// 読んだ値を期待値と比べ、一度でも違えばその LED を消す。
///
/// LED（負論理）:
/// - LED0 = A（SDPB 32 ビット、バイトイネーブル。書く相では別の番地を読み、相 3 だけ検査 → 同じ番地の読み書きが重ならない）
/// - LED1 = B（A の 16 ビット版）
/// - LED2 = C（SDPB 32 ビット、バイトイネーブル。番地のレジスタ = 同期リセット付きの番地のレジスタ = 透過の読み出しで、書いている番地を読む → 重なる）
/// - LED3 = D（SDPB 16 ビット、バイトイネーブル。読み出しの FF で 1 つ前の番地を読む = 書き込みを遅らせるので重なる）
/// - LED4 = E（対照: SDPB 32 ビット、語全体だけ書く（相 1 は G、相 2 は H）。D と同じ読み方）
/// - LED5 = 動作中の点滅
/// ボタン S2（ピン 3）を押している間は書く値を反転する（検査が働いていれば LED0〜4 が消える）。S1 でリセット。
module Top (
    i_clk  : input  clock         ,
    i_rst_n: input  reset_sync_low,
    i_btn_n: input  logic         ,
    o_led  : output logic      <6>,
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
    var wd: logic<32>;
    assign wd = (case phase {{
        0      : f_w,
        1      : g_w,
        default: h_w,
    }}) ^ {{inj repeat 32}};
    var we: logic<4>;
    assign we = case phase {{
        0      : 4'b1111,
        1      : m_w,
        2      : ~m_w,
        default: 4'b0000,
    }};
    var we_e: logic;
    assign we_e = phase != 3;

    var ra_ab: logic<9>;
    assign ra_ab = if phase == 3 ? addr : ~addr;
    var ra_d: logic<9>;
    assign ra_d = addr - 1;

    // ---- メモリ ----
    var mem_a: logic<32> [512];
    var mem_b: logic<16> [512];
    var mem_c: logic<32> [512];
    var mem_d: logic<16> [512];
    var mem_e: logic<32> [512];
    always_ff (i_clk) {{
{byte_writes('mem_a', 'addr', 4)}
    }}
    always_ff (i_clk) {{
{byte_writes('mem_b', 'addr', 2)}
    }}
    always_ff (i_clk) {{
{byte_writes('mem_c', 'addr', 4)}
    }}
    always_ff (i_clk) {{
{byte_writes('mem_d', 'addr', 2)}
    }}
    always_ff (i_clk) {{
        if we_e {{
            mem_e[addr] = wd;
        }}
    }}
    var q_a : logic<32>;
    var q_b : logic<16>;
    var q_d : logic<16>;
    var q_e : logic<32>;
    var ra_c: logic<9> ;
    always_ff (i_clk) {{
        q_a  = mem_a[ra_ab];
        q_b  = mem_b[ra_ab];
        q_d  = mem_d[ra_d];
        q_e  = mem_e[ra_d];
    }}
    // C: 番地のレジスタに同期リセット（リセット付きの読み出しは SDPB になる）
    always_ff {{
        if_reset {{
            ra_c = 0;
        }} else {{
            ra_c = addr;
        }}
    }}
    var q_c: logic<32>;
    assign q_c = mem_c[ra_c];

    // ---- 期待値（読んだサイクルの相・番地・周回を 1 段遅らせて作る） ----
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
    var ext_p: logic<11>;
    assign ext_p = {{2'b0, a1 - 9'd1}};
{pats('c', 'ext_1', 'r1')}
{pats('d', 'ext_p', 'r1')}
    // A・B: 相 3 の語
    var e_ab: logic<32>;
    assign e_ab = {mix('m_c', 'g_c', 'h_c')};
    // C（透過）: このサイクルに書いた後の値。D・E（書き込む前の値を読むが、読むのは前のサイクルに書いた番地）: 書いた後の値
    var e_c: logic<32>;
    assign e_c = {after('c')};
    var e_d: logic<32>;
    assign e_d = {after('d')};
    var e_e: logic<32>;
    assign e_e = case ph1 {{
        0      : f_d,
        1      : g_d,
        default: h_d,
    }};
    var k_ab: logic;
    var k_cd: logic;
    assign k_ab = v1 && ph1 == 3;
    assign k_cd = v1 && a1 >= 2;

    var bad: logic<5>;
    assign bad = {{k_cd && q_e != e_e, k_cd && q_d != e_d[15:0], k_cd && q_c != e_c, k_ab && q_b != e_ab[15:0], k_ab && q_a != e_ab}};

    var ok  : logic<5>;
    var seen: logic<5>;
    always_ff {{
        if_reset {{
            ok   = 5'b11111;
            seen = 0;
        }} else {{
            ok   = ok & ~bad;
            seen = seen | {{k_cd, k_cd, k_cd, k_ab, k_ab}};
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
