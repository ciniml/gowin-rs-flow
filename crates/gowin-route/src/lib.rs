//! 配線。
//!
//! - `check`: 配置配線済みネットリスト（nextpnr の JSON）の配線が、`gowin_chipdb::arch` のモデルで正しい経路かを調べる
//!   （モデルの検証用）
//! - `router`: PathFinder
//! - `pnrjson`: 配置済みネットリストからのネットの取り出しと、配線結果の書き戻し
//! - `lw`: 長配線（LW）に載せるネットの選択と、入口・トラックの割り当て

pub mod check;
pub mod lw;
pub mod pnrjson;
pub mod router;

/// ポートのビット i のピン名。複数ビットのポート（nextpnr の出力の SSRAM の DI など）は `DI[0]` のようにする。
pub fn port_bit_name(port: &str, width: usize, i: usize) -> String {
    if width == 1 { port.to_string() } else { format!("{port}[{i}]") }
}

/// IO ロジックのセル種別か。
pub fn is_iologic(t: &str) -> bool {
    matches!(
        t,
        "OSER4" | "OSER8" | "OSER10" | "OVIDEO" | "ODDR" | "ODDRC" | "IDES4" | "IDES8" | "IDES10" | "IVIDEO" | "IDDR" | "IDDRC" | "IOLOGIC_DUMMY" | "IOLOGICO_EMPTY"
    )
}

/// IO の中に入れた FF の種別（出力の `OREG_DFFRE`、入力の `IREG_DFFE` など）なら、元の FF の種別。
pub fn io_ff(t: &str) -> Option<&str> {
    t.strip_prefix("OREG_").or_else(|| t.strip_prefix("IREG_"))
}

/// セルのポート名 → BEL のピン名。パッドなど配線しないポートは `None`。
pub fn bel_pin<'a>(cell_type: &str, port: &'a str) -> Option<&'a str> {
    let t = cell_type;
    let p = port;
    let same = |names: &[&'static str]| names.contains(&p).then_some(p);
    if t.starts_with("LUT") {
        return same(&["I0", "I1", "I2", "I3", "F"]);
    }
    if t.starts_with("DFF") {
        return same(&["D", "Q", "CLK", "CE", "SET", "RESET", "PRESET", "CLEAR"]);
    }
    if t.starts_with("IREG_") {
        // パッドから D へは専用の経路（パッキングで外してある）
        return match p {
            "Q" => Some("IREG_Q"),
            "CE" => Some("IREG_CE"),
            _ => same(&["CLK", "SET", "RESET", "PRESET", "CLEAR"]),
        };
    }
    if io_ff(t).is_some() {
        // Q からパッドへは専用の経路（パッキングで外してある）
        return match p {
            "D" => Some("OREG_D"),
            "CE" => Some("OREG_CE"),
            _ => same(&["CLK", "SET", "RESET", "PRESET", "CLEAR"]),
        };
    }
    if t.starts_with("MUX2_LUT") {
        return same(&["I0", "I1", "O", "S0"]);
    }
    match t {
        "ALU" => same(&["I0", "I1", "I2", "I3", "CIN", "COUT", "SUM"]),
        "IBUF" => (p == "O").then_some("O"),
        // 出力の許可 OEN（負論理）は BEL の OE のワイヤ（配線のモデルではピン名 OEN）。ボトムの IO の BOTTOM_IO_PORT_A・B は
        // 配置で定数につなぐ。
        // パッド（OBUF・TBUF の O、IOBUF の IO）は配線しない
        "OBUF" | "TBUF" | "IOBUF" => match p {
            "I" | "BOTTOM_IO_PORT_A" | "BOTTOM_IO_PORT_B" => Some(p),
            "OEN" if t != "OBUF" => Some("OEN"),
            "O" if t == "IOBUF" => Some("O"),
            _ => None,
        },
        "GSR" => (p == "GSRI").then_some("GSRI"),
        // ピン名はポート名と同じ（tck_o など。パッドのポートと pause_dr_o はワイヤがないので BEL のピンにない）
        "GW_JTAG" => Some(p),
        // ピン名はポート名と同じ（バスは nextpnr と同じく FBDSEL0 のように番号を付けたもの）
        // PLLA の CLKIN_PAD: ピンからの専用の入力（パッキングで CLKIN から付け替えたもの）。配線しない
        "PLLA" if p == "CLKIN_PAD" => None,
        "rPLL" | "PLLA" => Some(p),
        // DCS: ピン名はポート名と同じ（CLKSEL は CLKSEL0〜3）
        "DCS" => Some(p),
        // GW5A 系の内蔵発振器
        "OSCA" => same(&["OSCOUT", "OSCEN"]),
        // GW5AT-60B の DHCE（パッキングで CEN だけにしたもの）
        "DHCE" => same(&["CEN"]),
        // nextpnr のパッキング後の BSRAM（ピン名は DO0、ADA3、CLKB など）
        "SP" | "SDP" | "DP" | "ROM" => Some(p),
        // SSRAM（ピン名は nextpnr と同じく DI[0]、RAD[3] など。バスのポートは呼び出し側でビットごとの名前にする）
        "RAM16SDP4" | "RAM16SDP2" | "RAM16SDP1" => Some(p),
        // DSP の乗算器（ピン名は A0、DOUT35 など）。CE・CLK・RESET はマクロの共有の入力（CE0〜3 など）のどれかに割り当てて
        // 名前を変えたものだけを配線する（nextpnr の adjust_dsp_pin_mapping。定数ならつながない）。SIA・SIB・SOA・SOB は使わない
        "MULT9X9" | "MULT18X18" | "MULTALU18X18" | "MULTADDALU18X18" | "MULTALU36X18" | "MULT36X36" => {
            // CASI・CASO（演算子の鎖）は専用の配線なので配線しない
            if matches!(p, "CE" | "CLK" | "RESET") || p.starts_with("SI") || p.starts_with("SO") || p.starts_with("CAS") {
                None
            } else {
                Some(p)
            }
        }
        // GW5A 系の DSP（ピン名はポート名と同じで、バスは A3 のように番号を付けたもの）。ACCSEL は nextpnr と同じく
        // ACCSEL0・ACCSEL1 の両方につなぐ（2 本目は呼び出し側で足す）。演算子の鎖（CASI・CASO・SIA・SOA）は専用の配線なので配線しない
        "MULT12X12" | "MULTALU27X18" | "MULTADDALU12X12" => {
            if p == "ACCSEL" {
                Some("ACCSEL0")
            } else if ["CASI", "CASO", "SIA", "SOA"].iter().any(|s| p.starts_with(s)) {
                None
            } else {
                Some(p)
            }
        }
        // IO ロジック（ピン名はポート名と同じ。IOB とのあいだの Q・D はパッキングで外してあり、専用の配線）
        _ if is_iologic(t) => Some(p),
        "CLKDIV" => same(&["HCLKIN", "RESETN", "CALIB", "CLKOUT"]),
        "CLKDIV2" => same(&["HCLKIN", "RESETN", "CLKOUT"]),
        // SerDes のハードブロック（ピンの名前は BEL と同じ。バスは `PORT[i]`）
        "GTR12_QUADA" | "GTR12_UPARA" => Some(p),
        _ => None,
    }
}
