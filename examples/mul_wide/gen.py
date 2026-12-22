#!/usr/bin/env python3
"""src/top.veryl を作る。 python3 gen.py

18 ビットより広い乗算（DSP の切れ端に分けて足す）の自己検査。
"""

# (名前, 説明, 被乗数の式, 乗数の式, 積の幅, 符号付きか（被乗数, 乗数）, 被乗数の幅, 乗数の幅)
CHECKS = [
    # LED0
    [('p0', '符号なし 32 × 32 → 64', 'x[31:0]', 'y[31:0]', 64, (False, False), 32, 32)],
    # LED1
    [('p1', '符号なし 32 × 32 の下位 32 ビット', 'x[31:0]', 'y[31:0]', 32, (False, False), 32, 32)],
    # LED2
    [('p2', '符号付き 36 × 36 → 72', 'x[35:0]', 'y[35:0]', 72, (True, True), 36, 36)],
    # LED3
    [('p3', '符号付き 24 × 12 → 36', 'x[23:0]', 'y[11:0]', 36, (True, True), 24, 12),
     ('q3', '符号なし 20 × 8 → 28', 'x[19:0]', 'y[7:0]', 28, (False, False), 20, 8)],
    # LED4
    [('p4', '符号なし 48 × 18 → 66', 'x[47:0]', 'y[17:0]', 66, (False, False), 48, 18)],
]
W = 72  # 逐次の乗算器の幅


def ext(expr, w, signed):
    if w == W:
        return expr
    if signed:
        return f"{{{expr}[{w - 1}] repeat {W - w}, {expr}}}"
    return f"{{{W - w}'d0, {expr}}}"


decl, prod, serial, cmp = [], [], [], []
for led, group in enumerate(CHECKS):
    terms = []
    for (n, desc, ea, eb, pw, (sa, sb), wa, wb) in group:
        # 被乗数・乗数の変数（符号付きなら signed）
        for suf, e, s, w in (('a', ea, sa, wa), ('b', eb, sb, wb)):
            decl.append(f"    var {n}{suf}: {'signed ' if s else ''}logic<{w}>;\n    assign {n}{suf} = {e};")
        decl.append(f"    var {n}: {'signed ' if sa and sb else ''}logic<{pw}>;\n    assign {n} = {n}a * {n}b;  // {desc}")
        serial.append(f'''    var ea_{n}: logic<{W}>;
    var eb_{n}: logic<{W}>;
    var ac_{n}: logic<{W}>;
    always_ff {{
        if_reset {{
            ea_{n} = 0;
            eb_{n} = 0;
            ac_{n} = 0;
        }} else if cnt == 0 {{
            ea_{n} = {ext(n + "a", wa, sa)};
            eb_{n} = {ext(n + "b", wb, sb)};
            ac_{n} = 0;
        }} else {{
            if eb_{n}[0] {{
                ac_{n} = ac_{n} + ea_{n};
            }}
            ea_{n} = {{ea_{n}[{W - 2}:0], 1'b0}};
            eb_{n} = {{1'b0, eb_{n}[{W - 1}:1]}};
        }}
    }}''')
        terms.append(f"({n} != (ac_{n}[{pw - 1}:0] ^ {{inj repeat {pw}}}))")
    cmp.append(' || '.join(terms))

leds = '\n'.join(f"/// - LED{i} = " + '、'.join(c[1] for c in g) for i, g in enumerate(CHECKS))
bad = ', '.join(f"({c})" for c in reversed(cmp))
nl = '\n'
src = f'''/// 18 ビットより広い乗算の実機確認（自己検査）。このファイルは gen.py で作る。リセットは同期。
///
/// 128 クロックを 1 回の試行とし、試行の始めに LFSR から x・y（48 ビット）を取り込む。組合せの積（`*`。DSP の切れ端に
/// 分けて足す）と、1 クロックに 1 ビットずつ足していく逐次の乗算器（72 クロック）の結果を試行の終わりに比べ、
/// 一度でも違えばその LED を消す。
///
/// LED（負論理）:
{leds}
/// - LED5 = 動作中の点滅
/// ボタン S2（ピン 3）を押している間は逐次の乗算器の結果を反転する（検査が働いていれば LED0〜4 が消える）。S1 でリセット。
module Top (
    i_clk  : input  clock         ,
    i_rst_n: input  reset_sync_low,
    i_btn_n: input  logic         ,
    o_led  : output logic      <6>,
) {{
    var cnt : logic<7> ;
    var lfsr: logic<64>;
    var x   : logic<48>;
    var y   : logic<48>;
    always_ff {{
        if_reset {{
            cnt  = 0;
            lfsr = 64'h0123_4567_89AB_CDEF;
            x    = 0;
            y    = 0;
        }} else {{
            cnt  += 1;
            lfsr =  {{lfsr[62:0], lfsr[63] ^ lfsr[62] ^ lfsr[60] ^ lfsr[59]}};
            if cnt == 127 {{
                x = lfsr[47:0];
                y = lfsr[63:16] ^ {{lfsr[15:0], lfsr[47:16]}};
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

    // ---- 組合せの積 ----
{nl.join(decl)}

    // ---- 逐次の乗算器（{W} ビットに拡張した被乗数を 1 ビットずつ足す） ----
{nl.join(serial)}

    // ---- 比較（試行の終わり） ----
    var bad: logic<5>;
    assign bad = if cnt == 127 ? {{{bad}}} : 5'b0;
    var ok  : logic<5>;
    var seen: logic;
    always_ff {{
        if_reset {{
            ok   = 5'b11111;
            seen = 0;
        }} else {{
            ok   = ok & ~bad;
            seen = seen | (cnt == 127);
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
