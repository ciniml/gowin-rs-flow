#!/usr/bin/env python3
"""src/top.veryl を作る（同じ式を何か所にも書く部分と、定数の配列を生成する）。 python3 gen.py"""

F = "{{{a}[7:0] ^ {r}, ~{a}[10:3], {r}, {a}[7:0] ^ 8'h96}}"
G = "{{{r} ^ 8'h3C, {a}[7:0], ~{r}, {a}[10:3] ^ 8'hA5}}"
H = "{{~{a}[7:0], {r} ^ {a}[10:3], {a}[7:0] ^ 8'h5A, {r}}}"
M = "({a}[5:2] ^ {r}[3:0])"  # バイトごとの書き分けの模様（4 ビット）


def pats(suffix, a, r):
    out = []
    for n, p in (('f', F), ('g', G), ('h', H)):
        out.append(f"    var {n}_{suffix}: logic<32>;\n    assign {n}_{suffix} = {p.format(a=a, r=r)};")
    out.append(f"    var m_{suffix}: logic<4>;\n    assign m_{suffix} = {M.format(a=a, r=r)};")
    return '\n'.join(out)


def mix(m, a, b, nbytes):
    """バイト k は m[k] なら a、でなければ b。"""
    parts = [f"(if {m}[{k}] ? {a}[{8 * k + 7}:{8 * k}] : {b}[{8 * k + 7}:{8 * k}])" for k in reversed(range(nbytes))]
    return '{' + ', '.join(parts) + '}'


def byte_writes(mem, addr, we, nbytes, indent):
    sp = ' ' * indent
    out = []
    for k in range(nbytes):
        out.append(f"{sp}if {we}[{k}] {{\n{sp}    {mem}[{addr}][{8 * k + 7}:{8 * k}] = wd[{8 * k + 7}:{8 * k}];\n{sp}}}")
    return '\n'.join(out)


def rom_word(a):
    """S の語（Veryl 側の rom_s と同じ式）。"""
    lo = a & 0xFF
    w = ((lo ^ 0xC3) << 24) | ((~(a >> 1) & 0xFF) << 16) | (((((a & 0xF) << 4) | ((a >> 5) & 0xF)) ^ 0x3C) << 8) | lo
    return w


rom = ', '.join(f"32'h{rom_word(a):08x}" for a in range(512))
ROMF = "{{{a}[7:0] ^ 8'hC3, ~{a}[8:1], {{{a}[3:0], {a}[8:5]}} ^ 8'h3C, {a}[7:0]}}"

src = f'''/// BSRAM の使い方の追加分（バイトイネーブル、出力レジスタ = READ_MODE 1、同期リセット付きの番地のレジスタ）の
/// 実機確認（自己検査）。このファイルは gen.py で作る。リセットは同期（Veryl.toml の reset_type = "sync_low"）。
///
/// 番地 0〜2047 を 4 回まわる。メモリごとに語数より大きい番地では書かず、検査もしない。書き分けの模様 m は番地と周回で変わる 4 ビット。
/// - 相 0: 模様 F を語全体に書く
/// - 相 1: 模様 G を m が 1 のバイトにだけ書き、同じ番地を読む
/// - 相 2: 模様 H を m が 0 のバイトにだけ書き、1 つ前の番地を読む（R は同じ番地）
/// - 相 3: 読むだけ（m が 1 のバイトは G、0 のバイトは H が読めるはず）
/// 読んだ値を期待値と比べ、一度でも違えばその LED を消す。
///
/// LED（負論理）:
/// - LED0 = P（SDPB 32 ビット × 512。バイトごとに別の if で書く → バイトイネーブル。番地のレジスタに同期リセット → 透過の読み出し）
/// - LED1 = Q（SDPB 16 ビット × 1024。バイトイネーブル。読み出しの FF の後ろに CE 付きの 2 段目 → 出力レジスタ）
/// - LED2 = R（SP 16 ビット × 1024。読み書きが同じ番地。バイトイネーブル、出力レジスタ）
/// - LED3 = S（定数の配列 32 ビット × 512 → pROM。出力レジスタ）
/// - LED5 = 動作中の点滅
/// ボタン S2（ピン 3）を押している間は書く値と S の期待値を反転する（検査が働いていれば LED0〜3 が消える）。S1 でリセット。
module Top (
    i_clk  : input  clock         ,
    i_rst_n: input  reset_sync_low,
    i_btn_n: input  logic         ,
    o_led  : output logic      <6>,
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
    // バイトごとの書き込みの許可
    var we: logic<4>;
    assign we = case phase {{
        0      : 4'b1111,
        1      : m_w,
        2      : ~m_w,
        default: 4'b0000,
    }};
    // 2 段目の FF の CE（ときどき止める）
    var ce2: logic;
    assign ce2 = addr[2] ^ addr[6];

    // ---- メモリ ----
    var mem_p: logic<32> [512];
    var mem_q: logic<16> [1024];
    var mem_r: logic<16> [1024];
    const ROM_S: logic<32> [512] = '{{{rom}}};
    always_ff (i_clk) {{
        if addr <: 512 {{
{byte_writes('mem_p', 'addr[8:0]', 'we', 4, 12)}
        }}
        if addr <: 1024 {{
{byte_writes('mem_q', 'addr[9:0]', 'we', 2, 12)}
{byte_writes('mem_r', 'addr[9:0]', 'we', 2, 12)}
        }}
    }}
    // P: 番地のレジスタ（同期リセット付き）
    var ra_p: logic<9>;
    always_ff {{
        if_reset {{
            ra_p = 0;
        }} else {{
            ra_p = raddr[8:0];
        }}
    }}
    var q_p: logic<32>;
    assign q_p = mem_p[ra_p];
    // Q・R・S: 読み出しの FF と、CE 付きの 2 段目
    // R はリセットなし（SP の RESET は書き込み中に 1 にできないので、リセット付きの読み出しは SDPB になる）
    var q1_q: logic<16>;
    var q2_q: logic<16>;
    var q1_r: logic<16>;
    var q2_r: logic<16>;
    var q1_s: logic<32>;
    var q2_s: logic<32>;
    always_ff {{
        if_reset {{
            q1_q = 0;
            q2_q = 0;
            q1_s = 0;
            q2_s = 0;
        }} else {{
            q1_q = mem_q[raddr[9:0]];
            q1_s = ROM_S[addr[8:0]];
            if ce2 {{
                q2_q = q1_q;
                q2_s = q1_s;
            }}
        }}
    }}
    always_ff (i_clk) {{
        q1_r = mem_r[addr[9:0]];
        if ce2 {{
            q2_r = q1_r;
        }}
    }}

    // ---- 期待値 ----
    // P: 番地のレジスタの値と、そのレジスタが変わったときの相で決まる（透過: 同じ番地に書いた値が読める）
    var ph_p: logic<2>;
    var a_p : logic<11>;
    var r_p : logic<8>;
    var v_p : logic;
    var hi_p: logic;
    always_ff {{
        if_reset {{
            ph_p = 0;
            a_p  = 0;
            r_p  = 0;
            v_p  = 0;
            hi_p = 0;
        }} else {{
            ph_p = phase;
            a_p  = addr;
            r_p  = rnd;
            v_p  = 1;
            hi_p = raddr >= 512;
        }}
    }}
    var ext_p: logic<11>;
    assign ext_p = {{2'b0, ra_p}};
{pats('p', 'ext_p', 'r_p')}
    var exp_p: logic<32>;
    assign exp_p = if ph_p == 1 ? {mix('m_p', 'g_p', 'f_p', 4)} : {mix('m_p', 'g_p', 'h_p', 4)};
    var c_p: logic;
    assign c_p = v_p && ph_p != 0 && a_p >= 4 && !hi_p;

    // Q・R・S: 読んだ時点の番地から期待値を作り、読み出しと同じ 2 段の FF に通す
{pats('q', 'raddr', 'rnd')}
{pats('r', 'addr', 'rnd')}
    var e_q: logic<16>;
    var e_r: logic<16>;
    var e_s: logic<32>;
    // Q（SDPB、書き込む前の値を読む）: 相 1 は同じ番地の F、相 2 は 1 つ前の番地（書き終わっている）
    assign e_q = if phase == 1 ? f_q[15:0] : {mix('m_q', 'g_q', 'h_q', 2)};
    // R（SP、同じ番地、書き込む前の値を読む）: 相 1 は F、相 2 は相 1 の後の値、相 3 は相 2 の後の値
    assign e_r = case phase {{
        1      : f_r[15:0],
        2      : {mix('m_r', 'g_r', 'f_r', 2)},
        default: {mix('m_r', 'g_r', 'h_r', 2)},
    }};
    var a9: logic<9>;
    assign a9 = addr[8:0];
    assign e_s = {ROMF.format(a='a9')} ^ {{inj repeat 32}};
    var k_q: logic;
    var k_r: logic;
    assign k_q = phase != 0 && addr >= 4 && raddr <: 1024;
    assign k_r = phase != 0 && addr >= 4 && addr <: 1024;
    var e1_q: logic<16>;
    var e2_q: logic<16>;
    var e1_r: logic<16>;
    var e2_r: logic<16>;
    var e1_s: logic<32>;
    var e2_s: logic<32>;
    var k1  : logic<3> ;
    var k2  : logic<3> ;
    always_ff {{
        if_reset {{
            e1_q = 0;
            e2_q = 0;
            e1_r = 0;
            e2_r = 0;
            e1_s = 0;
            e2_s = 0;
            k1   = 0;
            k2   = 0;
        }} else {{
            e1_q = e_q;
            e1_r = e_r;
            e1_s = e_s;
            k1   = {{1'b1, k_r, k_q}};
            if ce2 {{
                e2_q = e1_q;
                e2_r = e1_r;
                e2_s = e1_s;
                k2   = k1;
            }}
        }}
    }}

    var bad: logic<4>;
    assign bad = {{k2[2] && q2_s != e2_s, k2[1] && q2_r != e2_r, k2[0] && q2_q != e2_q, c_p && q_p != exp_p}};
    var did: logic<4>;
    assign did = {{k2[2], k2[1], k2[0], c_p}};

    var ok  : logic<4>;
    var seen: logic<4>;
    always_ff {{
        if_reset {{
            ok   = 4'b1111;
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

    assign o_led = ~{{blink[23], 1'b0, ok & seen}};
}}
'''
open('src/top.veryl', 'w').write(src)
