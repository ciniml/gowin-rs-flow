#!/usr/bin/env python3
"""src/top.veryl を作る（比べる側の CRC と popcount を展開して書く）。 python3 gen.py"""


def crc_steps(name, poly, c, d):
    """CRC-8 の 1 バイト分を 8 段に展開した Veryl。最後の値は {name}8。"""
    lines = [f"    var {name}0: logic<8>;", f"    assign {name}0 = {c} ^ {d};"]
    for i in range(8):
        p, q = f"{name}{i}", f"{name}{i + 1}"
        lines.append(f"    var {q}: logic<8>;")
        lines.append(f"    assign {q} = if {p}[7] ? {{{p}[6:0], 1'b0}} ^ 8'h{poly:02X} : {{{p}[6:0], 1'b0}};")
    return '\n'.join(lines)


def pop_tree():
    """32 ビットの 1 の数を、2 つずつ足す木で数える Veryl（最後の値は pt5_0）。"""
    lines = []
    level = [f"rd[{i}]" for i in range(32)]
    w = 1
    k = 0
    while len(level) > 1:
        k += 1
        nw = w + 1
        nxt = []
        for j in range(0, len(level), 2):
            n = f"pt{k}_{j // 2}"
            a, b = level[j], level[j + 1]
            if w == 1:
                lines.append(f"    var {n}: logic<{nw}>;\n    assign {n} = {{1'b0, {a}}} + {{1'b0, {b}}};")
            else:
                lines.append(f"    var {n}: logic<{nw}>;\n    assign {n} = {{1'b0, {a}}} + {{1'b0, {b}}};")
            nxt.append(n)
        level = nxt
        w = nw
    return '\n'.join(lines)

src = f'''/// SystemVerilog の IP（ip/crc8.v、ip/popcount.v、ip/delay_line.v）を Yosys で合成して取り込む例（Yosys との混在モード）。実機確認用の自己検査。
/// このファイルは gen.py で作る。
///
/// LFSR で作るデータを IP に入れ、Veryl で書いた（展開した）同じ計算と毎クロック比べる。一度でも違えばその LED を消す。
/// LED（負論理）: LED0 = CRC-8（多項式 07）、LED1 = CRC-8（多項式 1D。同じ IP をパラメータを変えて使う）、
/// LED2 = popcount（32 ビット）、LED3 = 遅延線（IP の中のメモリ 16 ビット × 512 → BSRAM。513 クロック遅れて動かした
/// 同じ LFSR と比べる）、LED5 = 動作中の点滅。
/// ボタン S2（ピン 3）を押している間は比べる側のデータを反転する（検査が働いていれば LED0〜3 が消える）。S1 でリセット。
module Top (
    i_clk  : input  clock          ,
    i_rst_n: input  reset_async_low,
    i_btn_n: input  logic          ,
    o_led  : output logic       <6>,
) {{
    var lfsr: logic<32>;
    always_ff {{
        if_reset {{
            lfsr = 32'h1;
        }} else {{
            lfsr = {{lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]}};
        }}
    }}
    var en: logic;
    assign en = lfsr[5];

    var btn_s: logic<2>;
    always_ff {{
        if_reset {{
            btn_s = 2'b11;
        }} else {{
            btn_s = {{btn_s[0], i_btn_n}};
        }}
    }}
    var rd: logic<32>;
    assign rd = lfsr ^ {{~btn_s[1] repeat 32}};

    // ---- IP ----
    var crc_a: logic<8>;
    var crc_b: logic<8>;
    var pc   : logic<6>;
    inst u_crc_a: crc8 #(
        POLY: 8'h07,
        INIT: 8'h00,
    ) (
        clk  : i_clk      ,
        rst_n: i_rst_n    ,
        en   : en         ,
        din  : lfsr[7:0]  ,
        crc  : crc_a      ,
    );
    inst u_crc_b: crc8 #(
        POLY: 8'h1D,
        INIT: 8'hFF,
    ) (
        clk  : i_clk      ,
        rst_n: i_rst_n    ,
        en   : en         ,
        din  : lfsr[15:8] ,
        crc  : crc_b      ,
    );
    inst u_pc: popcount #(
        W: 32,
    ) (
        a: lfsr,
        n: pc  ,
    );
    var dl: logic<16>;
    inst u_dl: delay_line #(
        W : 16,
        AW: 9 ,
    ) (
        clk  : i_clk      ,
        rst_n: i_rst_n    ,
        din  : lfsr[15:0] ,
        dout : dl         ,
    );

    // ---- 比べる側 ----
    var ref_a: logic<8>;
    var ref_b: logic<8>;
{crc_steps('sa', 0x07, 'ref_a', 'rd[7:0]')}
{crc_steps('sb', 0x1D, 'ref_b', 'rd[15:8]')}
    always_ff {{
        if_reset {{
            ref_a = 8'h00;
            ref_b = 8'hFF;
        }} else if en {{
            ref_a = sa8;
            ref_b = sb8;
        }}
    }}
{pop_tree()}
    var ref_pc: logic<6>;
    assign ref_pc = pt5_0;

    // 遅延線: 同じ LFSR を 513 クロック遅れて動かす（リセットの後 513 クロック目から比べる）
    var cnt  : logic<10>;
    var lfsr2: logic<32>;
    always_ff {{
        if_reset {{
            cnt   = 0;
            lfsr2 = 32'h1;
        }} else {{
            if cnt != 1023 {{
                cnt += 1;
            }}
            if cnt >= 513 {{
                lfsr2 = {{lfsr2[30:0], lfsr2[31] ^ lfsr2[21] ^ lfsr2[1] ^ lfsr2[0]}};
            }}
        }}
    }}
    var ref_dl: logic<16>;
    assign ref_dl = lfsr2[15:0] ^ {{~btn_s[1] repeat 16}};
    var bad_dl: logic;
    assign bad_dl = cnt >= 513 && dl != ref_dl;

    var ok: logic<4>;
    always_ff {{
        if_reset {{
            ok = 4'b1111;
        }} else {{
            ok = ok & ~{{bad_dl, pc != ref_pc, crc_b != ref_b, crc_a != ref_a}};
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

    assign o_led = ~{{blink[23], 1'b0, ok}};
}}
'''
open('src/top.veryl', 'w').write(src)
