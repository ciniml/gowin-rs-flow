//! 配置配線済みネットリストからヒューズを決め、ビットストリームを作る。
//!
//! Apicula の `gowin_pack.py` のうち GW1N 系（GW1N-9C）と GW2A 系（GW2A-18C）の部分を移植したもの（ファミリの違いは [`Series`]）。
//! 対応セル: LUT1〜4、MUX2_LUT5〜8、ALU、DFF 系（ラッチを除く）、IBUF、OBUF（差動の ELVDS・TLVDS を含む）、GSR、rPLL、
//! BSRAM、SSRAM（RAM16SDP1/2/4）、DSP、IO ロジック（OSER・IDES・ODDR・IDDR）、CLKDIV。
//! 出力は gowin_pack とビット単位で一致させる（`scripts/cmp_bitgen.sh` で確認）。

mod bitstream;
pub use bitstream::parse_serdes_csr;
mod bsram;
mod dsp;
mod dsp5;
mod iologic;
mod netlist;
mod pll;
mod unused_wires;

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::{ChipDb, Coord};

pub use bitstream::write_fs;
pub use netlist::{Pip, PlacedCell, PnrNetlist};

/// ビットマップ（`bits[row][col]`）。
pub struct Fuses {
    pub bits: Vec<Vec<u8>>,
    /// BSRAM の初期値の領域（初期値を持つ BSRAM がなければ空）。構成データの後ろに続けて書く。
    pub bsram_init: Vec<Vec<u8>>,
    /// GW5A 系: 初期値を持つ BSRAM の列（`bsram_init` のブロックの順）。
    pub bsram_cols: Vec<usize>,
    /// GW5A 系の追加スロット（番号, 8 × 35 のビットマップ）。PLLA が使う。
    pub slots: Vec<(u8, Vec<Vec<u8>>)>,
}

impl Fuses {
    fn set(&mut self, db: &ChipDb, x: usize, y: usize, coords: impl IntoIterator<Item = Coord>) {
        let (r0, c0) = db.dev.tile_origin[y][x];
        for (r, c) in coords {
            self.bits[r0 + r as usize][c0 + c as usize] = 1;
        }
    }

    fn clear(&mut self, db: &ChipDb, x: usize, y: usize, coords: impl IntoIterator<Item = Coord>) {
        let (r0, c0) = db.dev.tile_origin[y][x];
        for (r, c) in coords {
            self.bits[r0 + r as usize][c0 + c as usize] = 0;
        }
    }
}

/// IO 規格 → VCCIO（`BankDesc._vcc_ios`）。
fn vcc_io(io_type: &str) -> Option<&'static str> {
    Some(match io_type {
        "LVCMOS10" => "1.0",
        "LVCMOS12" | "LVCMOS12D" => "1.2",
        "LVCMOS15" | "LVCMOS15D" | "SSTL15" | "SSTL15D" | "SSTL15_I" | "SSTL15D_I" | "HSTL15" | "HSTL15_I" | "HSTL15_II"
        | "HSTL15D" | "HSTL15D_I" | "HSTL15D_II" => "1.5",
        "LVCMOS18" | "LVCMOS18D" | "SSTL18_I" | "SSTL18_II" | "SSTL18D_I" | "SSTL18D_II" | "HSTL18_I" | "HSTL18_II"
        | "HSTL18D_I" | "HSTL18D_II" => "1.8",
        "LVCMOS25" | "LVCMOS25D" | "LVDS25" | "LVDS25E" | "SSTL25_I" | "SSTL25_II" | "SSTL25D_I" | "SSTL25D_II" | "MIPI"
        | "MINILVDS" | "PPLVDS" | "RSDS" | "RSDS25" | "RSDS25E" | "BLVDS25" | "BLVDS25E" | "MLVDS25" | "MLVDS25E" => "2.5",
        "LVCMOS33" | "LVCMOS33D" | "LVCMOS_D" | "SSTL33_I" | "SSTL33_II" | "SSTL33D_I" | "SSTL33D_II" | "PCI33" | "LVTTL33"
        | "LVPECL33" | "LVPECL33E" => "3.3",
        _ => return None,
    })
}

/// 擬似差動の規格のシングルエンドの名前: `SSTL_D` → `SSTL`、`SSTL15D_I` → `SSTL15_I`、`SSTL15D` → `SSTL15`。
fn pseudo_diff_base(t: &str) -> String {
    if let Some(b) = t.strip_suffix("_D") {
        return b.into();
    }
    let (head, tail) = t.split_at(t.find('_').unwrap_or(t.len()));
    match head.strip_suffix('D') {
        Some(h) if h.ends_with(|c: char| c.is_ascii_digit()) => format!("{h}{tail}"),
        _ => t.into(),
    }
}

fn volts(v: &str) -> f64 {
    v.parse().unwrap_or(0.0)
}

/// IO 規格の別名（`Device.io_type_alias`）。
/// IO の属性 VREF の、内蔵の基準電圧などの値（attrids の iob_attrvals。これ以外は USE_VREF_DRIVER の名前）。
fn is_vref_value(v: &str) -> bool {
    matches!(v, "OFF" | "INTERNAL" | "VREF1_LOAD" | "VREF2_LOAD" | "0_6V" | "0_75V" | "0_9V" | "0_643VCCIO" | "0_357VCCIO")
}

fn io_type_alias(t: &str) -> &str {
    match t {
        "BLVDS25E" => "BLVDS_E",
        "LVTTL33" => "LVCMOS33",
        "LVCMOS12D" | "LVCMOS15D" | "LVCMOS18D" | "LVCMOS25D" | "LVCMOS33D" => "LVCMOS_D",
        "HSTL15" | "HSTL15_I" | "HSTL18_I" | "HSTL18_II" => "HSTL",
        "SSTL15" | "SSTL18_I" | "SSTL18_II" | "SSTL25_I" | "SSTL25_II" | "SSTL33_I" | "SSTL33_II" => "SSTL",
        "MLVDS25E" => "MLVDS_E",
        "SSTL15D" | "SSTL18D_I" | "SSTL18D_II" | "SSTL25D_I" | "SSTL25D_II" | "SSTL33D_I" | "SSTL33D_II" => "SSTL_D",
        "HSTL15D" | "HSTL15D_I" | "HSTL18D_I" | "HSTL18D_II" => "HSTL_D",
        "RSDS" => "RSDS25",
        "RSDS25E" => "RSDS_E",
        other => other,
    }
}

const DEFAULT_IBUF_ATTRS: &[(&str, &str)] = &[
    ("PADDI", "PADDI"),
    ("HYSTERESIS", "NONE"),
    ("PULLMODE", "UP"),
    ("SLEWRATE", "SLOW"),
    ("DRIVE", "0"),
    ("CLAMP", "ON"),
    ("OPENDRAIN", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("VREF", "OFF"),
    ("LVDS_OUT", "OFF"),
];

/// GW1N 系の OBUF の既定値（`GW1N.__init__`）。
/// DRIVE は gowin_pack では UNKNOWN だが、Gowin の公式ツールは 8 にする（LVCMOS18・LVCMOS25 で違いが出る。
/// LVCMOS33 は同じヒューズ）。
const GW1N_DEFAULT_OBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "1"),
    ("PULLMODE", "UP"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "8"),
    ("HYSTERESIS", "NONE"),
    ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("DDR_DYNTERM", "NA"),
    ("TO", "INV"),
    ("OPENDRAIN", "OFF"),
    ("DRIVE_LEVEL", "8"),
];

/// GW1N 系の TBUF・IOBUF の既定値（`GW1N.__init__`。DRIVE は OBUF と同じく公式ツールに合わせて 8）。
const GW1N_DEFAULT_TBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "UNKNOWN"),
    ("PULLMODE", "UP"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "8"),
    ("HYSTERESIS", "NONE"),
    ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("DDR_DYNTERM", "NA"),
    ("TO", "INV"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("OPENDRAIN", "OFF"),
    ("DRIVE_LEVEL", "8"),
];
const GW1N_DEFAULT_IOBUF_ATTRS: &[(&str, &str)] = &[
    ("PULLMODE", "UP"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "8"),
    ("HYSTERESIS", "NONE"),
    ("CLAMP", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("DDR_DYNTERM", "NA"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("PADDI", "PADDI"),
    ("OPENDRAIN", "OFF"),
    ("DRIVE_LEVEL", "8"),
];

/// GW1N 系の値（`GW1N` クラス）。
const GW1N_GSR_TTYPES: &[u32] = &[50, 83];
const GW1N_CFG_TTYPES: &[u32] = &[50, 51];
/// GW2A 系の値（`GW2A` クラス）。
const GW2A_GSR_TTYPES: &[u32] = &[1, 83];
const GW2A_CFG_TTYPES: &[u32] = &[1, 51];
/// GW5A-25A の値（`GW5A_25A` クラス）。
const GW5A_GSR_TTYPES: &[u32] = &[49, 83];
const GW5A_CFG_TTYPES: &[u32] = &[49, 51];

/// GW5AT-60B の値（`GW5AT_60B` クラス）。
pub(crate) const GW5AT_60B: &str = "GW5AT-60B";
const GW5AT_60B_GSR_TTYPES: &[u32] = &[49];
const GW5AT_60B_CFG_TTYPES: &[u32] = &[48, 49];

/// GW5A 系の IO の既定値（`GW5A.__init__`）。GW5AT-60B は出力の SLEWRATE だけが SLOW（`GW5AT_60B.__init__`）。
const GW5A_DEFAULT_IBUF_ATTRS: &[(&str, &str)] = &[
    ("PADDI", "PADDI"), ("HYSTERESIS", "NONE"), ("PULLMODE", "UP"), ("SLEWRATE", "SLOW"),
    ("DRIVE", "0"), ("CLAMP", "OFF"), ("OPENDRAIN", "OFF"), ("DIFFRESISTOR", "OFF"),
    ("VREF", "OFF"), ("LVDS_OUT", "OFF"), ("PULL_STRENGTH", "MEDIUM"),
];
const GW5A_DEFAULT_OBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "1"), ("PULLMODE", "UP"), ("SLEWRATE", "FAST"),
    ("DRIVE", "8"), ("HYSTERESIS", "NONE"), ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"), ("LVDS_OUT", "OFF"), ("DDR_DYNTERM", "NA"),
    ("TO", "INV"), ("OPENDRAIN", "OFF"), ("PULL_STRENGTH", "MEDIUM"), ("IOB_UNKNOWN51", "TRIMUX"),
];
const GW5A_DEFAULT_TBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "UNKNOWN"), ("PULLMODE", "UP"), ("SLEWRATE", "FAST"),
    ("DRIVE", "8"), ("HYSTERESIS", "NONE"), ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"), ("LVDS_OUT", "OFF"), ("DDR_DYNTERM", "NA"),
    ("TO", "INV"), ("PERSISTENT", "OFF"), ("ODMUX", "TRIMUX"), ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"), ("IOB_UNKNOWN51", "TRIMUX"),
];
const GW5A_DEFAULT_IOBUF_ATTRS: &[(&str, &str)] = &[
    ("PULLMODE", "UP"), ("SLEWRATE", "FAST"),
    ("DRIVE", "8"), ("HYSTERESIS", "NONE"), ("CLAMP", "OFF"), ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "OFF"), ("LVDS_OUT", "OFF"), ("DDR_DYNTERM", "NA"),
    ("PERSISTENT", "OFF"), ("ODMUX", "TRIMUX"), ("PADDI", "PADDI"), ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"), ("IOB_UNKNOWN51", "TRIMUX"),
];

/// GW5A-25A の公式ツールの IO の既定値（`GW5A_DEFAULT_*` との違い。最小の回路とディスプレイポートの回路で、全ピンのヒューズを
/// 公式ツールと比べた）。入力は DRIVE・OPENDRAIN なし、HYSTERESIS=ON、PULLMODE=NONE。出力は PULLMODE=NONE で SLEWRATE なし。
const GW5A_25A_DEFAULT_IBUF_ATTRS: &[(&str, &str)] = &[
    ("PADDI", "PADDI"), ("HYSTERESIS", "ON"), ("PULLMODE", "NONE"), ("SLEWRATE", "SLOW"),
    ("CLAMP", "OFF"), ("DIFFRESISTOR", "OFF"), ("VREF", "OFF"), ("LVDS_OUT", "OFF"), ("PULL_STRENGTH", "MEDIUM"),
];
/// GW5AT-60B の公式ツール（1.9.12）の入力の既定値: GW5A-25A と同じで、OPENDRAIN=OFF も書く（UG225 の SLogic32U3 のピンで比べた）。
const GW5AT_60B_DEFAULT_IBUF_ATTRS: &[(&str, &str)] = &[
    ("PADDI", "PADDI"), ("HYSTERESIS", "ON"), ("PULLMODE", "NONE"), ("SLEWRATE", "SLOW"), ("OPENDRAIN", "OFF"),
    ("CLAMP", "OFF"), ("DIFFRESISTOR", "OFF"), ("VREF", "OFF"), ("LVDS_OUT", "OFF"), ("PULL_STRENGTH", "MEDIUM"),
];
const GW5A_25A_DEFAULT_OBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "1"), ("PULLMODE", "NONE"),
    ("DRIVE", "8"), ("HYSTERESIS", "NONE"), ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"), ("LVDS_OUT", "OFF"), ("DDR_DYNTERM", "NA"),
    ("TO", "INV"), ("OPENDRAIN", "OFF"), ("PULL_STRENGTH", "MEDIUM"), ("IOB_UNKNOWN51", "TRIMUX"),
];
const GW5A_25A_DEFAULT_TBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "UNKNOWN"), ("PULLMODE", "NONE"),
    ("DRIVE", "8"), ("HYSTERESIS", "NONE"), ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"), ("LVDS_OUT", "OFF"), ("DDR_DYNTERM", "NA"),
    ("TO", "INV"), ("PERSISTENT", "OFF"), ("ODMUX", "TRIMUX"), ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"), ("IOB_UNKNOWN51", "TRIMUX"),
];
const GW5A_25A_DEFAULT_IOBUF_ATTRS: &[(&str, &str)] = &[
    ("PULLMODE", "NONE"),
    ("DRIVE", "8"), ("HYSTERESIS", "NONE"), ("CLAMP", "OFF"), ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "OFF"), ("LVDS_OUT", "OFF"), ("DDR_DYNTERM", "NA"),
    ("PERSISTENT", "OFF"), ("ODMUX", "TRIMUX"), ("PADDI", "PADDI"), ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"), ("IOB_UNKNOWN51", "TRIMUX"),
];
/// GW5A-25A の、IO 規格を指定しない IO の規格（公式ツールと同じ）。
const GW5A_25A_DEFAULT_IO_TYPE: &str = "LVCMOS33";

/// ファミリ（GW1N 系・GW2A 系）で違うところ。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Series {
    Gw1n,
    Gw2a,
    Gw5a,
}

impl Series {
    pub(crate) fn of(family: &str) -> Result<Series> {
        if family.starts_with("GW1N") {
            Ok(Series::Gw1n)
        } else if family.starts_with("GW2A") {
            Ok(Series::Gw2a)
        } else if family == "GW5A-25A" || family == GW5AT_60B {
            Ok(Series::Gw5a)
        } else {
            bail!("今は GW1N 系、GW2A 系、GW5A-25A、GW5AT-60B だけに対応（{family}）")
        }
    }

    fn gsr_ttypes(self) -> &'static [u32] {
        match self {
            Series::Gw1n => GW1N_GSR_TTYPES,
            Series::Gw2a => GW2A_GSR_TTYPES,
            Series::Gw5a => GW5A_GSR_TTYPES,
        }
    }

    fn cfg_ttypes(self) -> &'static [u32] {
        match self {
            Series::Gw1n => GW1N_CFG_TTYPES,
            Series::Gw2a => GW2A_CFG_TTYPES,
            Series::Gw5a => GW5A_CFG_TTYPES,
        }
    }

    /// 出力の IO の既定値。GW2A 系は `Device` の既定値で、GW1N 系から DRIVE_LEVEL を除いたもの。
    fn io_defaults(self, typ: &str) -> impl Iterator<Item = &'static (&'static str, &'static str)> {
        let d = if self == Series::Gw5a {
            match typ {
                "IBUF" => GW5A_DEFAULT_IBUF_ATTRS,
                "TBUF" => GW5A_DEFAULT_TBUF_ATTRS,
                "IOBUF" => GW5A_DEFAULT_IOBUF_ATTRS,
                _ => GW5A_DEFAULT_OBUF_ATTRS,
            }
        } else {
            match typ {
            "IBUF" => DEFAULT_IBUF_ATTRS,
            "TBUF" => GW1N_DEFAULT_TBUF_ATTRS,
            "IOBUF" => GW1N_DEFAULT_IOBUF_ATTRS,
            _ => GW1N_DEFAULT_OBUF_ATTRS,
            }
        };
        d.iter().filter(move |(a, _)| self == Series::Gw1n || *a != "DRIVE_LEVEL")
    }
}

/// VCCIO が 3.3 V に固定されたバンク。GW2AR-18C は内蔵の SDRAM のポートがあるバンク 2・3・6・7
/// （Gowin の公式ツールで、ほかの電圧の IO を置くと CT1136 "vccio(3.3) is locked by … embedded port" になる。
/// 使っていなくても 3.3 V にする。QN88 で確かめた）。SDRAM 入りの GW1NR-9（QN88。PSRAM の QN88P ではない）はバンク 2
/// （公式ツール 1.9.12 で、バンク 0〜3 に LVCMOS18 を置いて CT1136 になったのはバンク 2 だけ）。
fn locked_3v3_banks(partno: &str) -> &'static [i64] {
    if partno.starts_with("GW2AR-") {
        &[2, 3, 6, 7]
    } else if partno.starts_with("GW1NR-") && partno.contains("9QN88") && !partno.contains("QN88P") {
        &[2]
    } else {
        &[]
    }
}
/// VCCIO を共有するバンク。GW5A-25A の MBGA121N はバンク 0・1 と 6・7（公式ツールで、片方のバンクに LVDS25 だけを置くと、
/// IO のないもう片方も 2.5 V になる。片方に LVCMOS33 があれば両方 3.3 V）。
fn shared_vccio_banks(partno: &str) -> &'static [&'static [i64]] {
    if partno.starts_with("GW5A-") && partno.contains("25MG121") { &[&[0, 1], &[6, 7]] } else { &[] }
}
const DEFAULT_IO_TYPE: &str = "LVCMOS12";
/// バンクの電圧の LVCMOS の規格。
fn lvcmos_of_vccio(v: &str) -> Option<&'static str> {
    Some(match v {
        "3.3" => "LVCMOS33",
        "2.5" => "LVCMOS25",
        "1.8" => "LVCMOS18",
        "1.5" => "LVCMOS15",
        "1.2" => "LVCMOS12",
        "1.0" => "LVCMOS10",
        _ => return None,
    })
}
const DEFAULT_UNUSED_IO_TYPE: &str = "LVCMOS18";
const GW1N_DEFAULT_PULL_STRENGTH: &str = "UNKNOWN";

#[derive(Debug, Clone)]
struct IoBel {
    x: usize,
    y: usize,
    idx: String,
    name: String,
    typ: String,
    /// 正規化した属性（`&IO_TYPE=LVCMOS33` → `IO_TYPE: LVCMOS33` など）。
    attrs: BTreeMap<String, String>,
    is_output: bool,
    /// 別名にする前の IO 規格の VCCIO。
    io_type_vccio: Option<&'static str>,
    /// 別名にする前の IO 規格（GW5AT-60B の公式ツールは、IO には別名でなくこちらを書く。SSTL33_I など）。
    orig_io_type: Option<String>,
    /// 差動 IO の種類（`ELVDS_OBUF` など。nextpnr の `DIFF_TYPE`）。
    diff_type: Option<String>,
    /// IOBUF の OEN のつながり（nextpnr のパラメータ `NET_OEN`: GND・VCC・NET。反転を吸収したら INV、
    /// IO ロジック（OSER の TX）から取るなら IOLOGIC）。
    oen: Option<String>,
    /// 擬似差動（SSTL15D などを普通のバッファに付けたもの。N 側も同じ規格）。
    pseudo_diff: bool,
    /// GW5A-25A: HCLK を通るクロックの入力（対になる IO にもヒューズが要る）。
    hclk: bool,
    /// CST の USE_VREF_DRIVER のピン（外からバンクの基準電圧を入れる。セルはない）。
    vref_driver: bool,
}

/// GW5A-25A の、HCLK を通るクロックの入力に使うと、別の IO にもヒューズが要るピン（`GW5A_25A.hclk_io_pairs`）。
const GW5A_25A_HCLK_IO_PAIRS: &[((usize, usize), (usize, usize))] =
    &[((11, 36), (30, 36)), ((25, 36), (32, 36)), ((53, 36), (28, 36)), ((74, 36), (90, 36))];

/// バンクの差動 IO をまとめたもの。
#[derive(Debug, Clone)]
struct Diff {
    /// バンクの IO_TYPE にする規格。TLVDS はその規格、ELVDS は LVCMOS_D。両方あれば TLVDS の規格（公式ツールで確かめた）。
    io_type: String,
    tlvds: bool,
    vccio: String,
    /// SSTL・HSTL の差動入力がある（バンクの基準電圧の設定が要る）。
    terminated: bool,
    /// ELVDS の出力の VCCIO。
    elvds_out: BTreeSet<String>,
    /// TLVDS の出力の駆動電流（CST の DRIVE。mA）。公式ツールはバンクの DIFFDRIVE に入れる（既定の 3.5 はヒューズなし）。
    drive: Option<String>,
}

#[derive(Debug, Default)]
struct Bank {
    x: usize,
    y: usize,
    attrs: BTreeMap<String, String>,
    /// 属性を最初に決めた IO（`bels` の添字）。
    set_by: HashMap<String, usize>,
    bels: Vec<IoBel>,
    has_outputs: bool,
    has_lvds_outputs: bool,
    has_true_lvds_outputs: bool,
    /// 差動 IO（入力も出力も）の、バンクに入れる IO 規格と、要る VCCIO（いちばん高いもの）。
    diff: Option<Diff>,
    /// USE_VREF_DRIVER のピンがある。
    vref_driver: bool,
    /// ピンから入れる基準電圧（VREF1_LOAD）を使う入力がある。
    vref_load: bool,
}

impl Bank {
    fn io_type(&self) -> Option<&str> {
        self.attrs.get("IO_TYPE").map(|s| s.as_str())
    }
    fn bank_vccio(&self) -> Option<&str> {
        self.attrs.get("BANK_VCCIO").map(|s| s.as_str())
    }

    fn io_type_vccio(&self, io_type: &str, bel: Option<usize>) -> Result<String> {
        // 擬似差動の IO がバンクの規格を決めたときは、バンクの規格は `_D` を除いたもの
        let same = |t: &str| t == io_type || pseudo_diff_base(t) == io_type;
        if let Some(b) = bel.map(|i| &self.bels[i])
            && b.attrs.get("IO_TYPE").is_some_and(|t| same(t))
            && let Some(v) = b.io_type_vccio
        {
            return Ok(v.into());
        }
        vcc_io(io_type).map(|s| s.to_string()).ok_or_else(|| anyhow!("IO 規格 {io_type} の VCCIO が不明"))
    }

    fn set_vccio_by_io_type(&mut self, io_type: &str) -> Result<()> {
        let v = self.io_type_vccio(io_type, self.set_by.get("IO_TYPE").copied())?;
        self.attrs.insert("BANK_VCCIO".into(), v);
        Ok(())
    }

    fn check_or_set(&mut self, i: usize, attr: &str) -> Result<()> {
        let Some(new) = self.bels[i].attrs.get(attr).cloned() else { return Ok(()) };
        self.check_or_set_val(i, attr, new)
    }

    fn check_or_set_val(&mut self, i: usize, attr: &str, new: String) -> Result<()> {
        if new.is_empty() {
            return Ok(());
        }
        match self.set_by.get(attr) {
            None => {
                self.set_by.insert(attr.into(), i);
                self.attrs.insert(attr.into(), new);
            }
            Some(&j) => {
                let cur = self.attrs.get(attr).cloned().unwrap_or_default();
                if new != cur {
                    bail!("{attr} が衝突: {} は {new}、{} は {cur}", self.bels[i].name, self.bels[j].name);
                }
            }
        }
        Ok(())
    }

    fn add(&mut self, bel: IoBel) -> Result<()> {
        self.vref_load |= bel.attrs.get("VREF").is_some_and(|v| v == "VREF1_LOAD");
        // 基準電圧を入れるピンは、バンクの規格・電圧を決めない
        if bel.vref_driver {
            self.vref_driver = true;
            self.bels.push(bel);
            return Ok(());
        }
        self.bels.push(bel);
        let i = self.bels.len() - 1;
        self.check_or_set(i, "PULL_STRENGTH")?;
        if let Some(dt) = self.bels[i].diff_type.clone() {
            let tlvds = dt.starts_with("TLVDS");
            let is_output = self.bels[i].is_output;
            // IO 規格がなければ、出力は gowin_pack と同じ MIPI の規格（LVDS25）
            let default = if tlvds || is_output { "LVDS25" } else { "LVDS25E" };
            let t = self.bels[i].attrs.get("IO_TYPE").cloned().unwrap_or_else(|| default.into());
            let new = Diff {
                io_type: if tlvds { io_type_alias(&t) } else { "LVCMOS_D" }.to_string(),
                tlvds,
                vccio: self.io_type_vccio(&t, Some(i))?,
                terminated: !is_output && (t.starts_with("SSTL") || t.starts_with("HSTL")),
                elvds_out: if is_output && !tlvds { BTreeSet::from([self.io_type_vccio(&t, Some(i))?]) } else { BTreeSet::new() },
                drive: if tlvds && is_output { self.bels[i].attrs.get("DRIVE").filter(|s| !s.is_empty()).cloned() } else { None },
            };
            self.diff = Some(match self.diff.take() {
                None => new,
                Some(old) => {
                    let terminated = old.terminated || new.terminated;
                    let vccio = if volts(&new.vccio) > volts(&old.vccio) { &new } else { &old }.vccio.clone();
                    let elvds_out = &old.elvds_out | &new.elvds_out;
                    if let (Some(a), Some(b)) = (&old.drive, &new.drive)
                        && a != b
                    {
                        bail!("差動出力の DRIVE が衝突: {} は {b}、ほかは {a}", self.bels[i].name);
                    }
                    let drive = old.drive.clone().or(new.drive.clone());
                    Diff { vccio, terminated, elvds_out, drive, ..if new.tlvds && !old.tlvds { new } else { old } }
                }
            });
            if is_output {
                self.has_lvds_outputs = true;
                self.has_true_lvds_outputs |= tlvds;
            }
            return Ok(());
        }
        if self.bels[i].pseudo_diff {
            // 擬似差動（SSTL_D・HSTL_D）のバンクの規格は、シングルエンドのもの（公式ツールは SSTL15 と SSTL15D の混ざった
            // バンクを IO_TYPE=SSTL にする）
            if let Some(t) = self.bels[i].attrs.get("IO_TYPE").cloned() {
                let base = pseudo_diff_base(&t);
                self.check_or_set_val(i, "IO_TYPE", base)?;
            }
        } else {
            self.check_or_set(i, "IO_TYPE")?;
        }
        if self.bels[i].is_output {
            self.check_or_set(i, "BANK_VCCIO")?;
            self.has_outputs = true;
        }
        Ok(())
    }

    fn check_vccio_conflict(&mut self) -> Result<()> {
        let io_bel = self.set_by.get("IO_TYPE").copied();
        let io_type = if io_bel.is_some() { self.io_type().unwrap().to_string() } else { DEFAULT_IO_TYPE.to_string() };
        if let Some(v) = self.bank_vccio() {
            if self.io_type_vccio(&io_type, io_bel)? != v {
                bail!("IO_TYPE（{io_type}）と BANK_VCCIO（{v}）が合わない");
            }
        }
        Ok(())
    }
}

/// 1 スライス（LUT 2 個 + FF 2 個）の設定。
#[derive(Default)]
struct Slice {
    has_dff: [bool; 2],
    attrs: Vec<(String, String)>,
}

struct Packer<'a> {
    /// GW5A-25A: HCLK のクロックの入力と対になる IO。
    hclk_pair_ios: HashSet<(usize, usize)>,
    /// HCLK の MUX のうち、同じノードのヒューズが複数のタイルに分かれているもの: (row, col, 行き先) → 他のタイル (row, col)。
    hclk_twins: HashMap<(u32, u32, String), Vec<(u32, u32)>>,
    /// PLLA の専用の入力のうち HCLK を通るもの（IOB12A）の IO の位置。配線には出てこないが、HCLK の GCLK を通る IBUF と同じ扱いにする。
    plla_hclk_ios: HashSet<(usize, usize)>,
    /// パッケージのピンの IO の位置名 → 兼用の機能（GW5AT-60B の使っていない IO に使う）。
    loc_funcs: HashMap<String, Vec<String>>,
    db: &'a ChipDb,
    locked: &'static [i64],
    shared_vccio: &'static [&'static [i64]],
    series: Series,
    fuses: Fuses,
    slices: BTreeMap<(usize, usize, usize), Slice>,
    banks: BTreeMap<i64, Bank>,
}

/// HCLK の PIP の行き先のうち、同じノード（`nodes`）に属し、別のタイルの `hclk_pips` にも同じ名前で載っているもの。
/// GOWIN の表では 1 つの MUX のヒューズが隣り合うタイルに分かれることがあり、Apicula はタイルごとに別の PIP として載せる。
fn hclk_twins(db: &ChipDb) -> HashMap<(u32, u32, String), Vec<(u32, u32)>> {
    let mut out: HashMap<(u32, u32, String), Vec<(u32, u32)>> = HashMap::new();
    for (_, locs) in &db.dev.nodes {
        let with_fuses: Vec<(u32, u32, &String)> = locs
            .iter()
            .filter(|(r, c, w)| {
                db.dev.hclk_pips.get(&(*r, *c)).and_then(|h| h.get(w)).is_some_and(|m| m.values().any(|b| !b.is_empty()))
            })
            .map(|(r, c, w)| (*r, *c, w))
            .collect();
        for &(r, c, w) in &with_fuses {
            let others: Vec<(u32, u32)> =
                with_fuses.iter().filter(|o| (o.0, o.1) != (r, c) && o.2 == w).map(|o| (o.0, o.1)).collect();
            if !others.is_empty() {
                out.entry((r, c, w.clone())).or_default().extend(others);
            }
        }
    }
    out
}

/// 配置配線済みネットリストからビットマップを作る。
pub fn pack(db: &ChipDb, pnr: &PnrNetlist) -> Result<Fuses> {
    let series = Series::of(&db.dev.family)?;
    if !pnr.chipdb.is_empty() && pnr.chipdb != db.dev.family {
        bail!("ネットリストのデバイス {} と指定 {} が違う", pnr.chipdb, db.dev.family);
    }
    let mut p = Packer {
        hclk_pair_ios: HashSet::new(),
        // GW1N・GW2A の HCLK は表の作り方が違い、確かめていないので GW5A 系だけ
        hclk_twins: if series == Series::Gw5a { hclk_twins(db) } else { HashMap::new() },
        plla_hclk_ios: pnr
            .cells
            .iter()
            .filter(|c| c.typ == "PLLA")
            .filter_map(|c| c.params.get("GOWIN_CLKIN_IO"))
            .filter(|io| db.dev.plla_pin_input(io).is_some_and(|pi| !pi.fuses.is_empty()))
            .filter_map(|io| db.dev.io_loc_to_xy(io).ok().map(|(x, y, _)| (x, y)))
            .collect(),
        loc_funcs: db.dev.loc_funcs(&pnr.partno),
        db,
        locked: locked_3v3_banks(&pnr.partno),
        shared_vccio: shared_vccio_banks(&pnr.partno),
        series,
        fuses: Fuses { bits: vec![vec![0; db.dev.width()]; db.dev.height()], bsram_init: Vec::new(), bsram_cols: Vec::new(), slots: Vec::new() },
        slices: BTreeMap::new(),
        banks: BTreeMap::new(),
    };
    for (n, (x, y)) in db.dev.bank_tiles() {
        p.banks.insert(n, Bank { x, y, ..Default::default() });
    }
    p.route(&pnr.pips, &pnr.isolate)?;
    if series == Series::Gw2a {
        for (x, y, b) in unused_wires::fuses(db, &pnr.pips) {
            p.fuses.set(db, x, y, b);
        }
    }
    p.const_fuses();
    for c in &pnr.cells {
        p.place(c, &pnr.cells).map_err(|e| e.context(format!("セル {}（{}）", c.name, c.typ)))?;
    }
    p.vref_drivers(&pnr.vref_drivers)?;
    p.final_fuses(&pnr.gpio_pins)?;
    if db.dev.family == GW5AT_60B {
        p.gw5at60_segment_isolation(&pnr.pips)?;
    }
    // GW_JTAG のパッドをつないだとき（GW5AT-60B）: JTAG のピンの IO のビット（Gowin EDA の値。未使用の IO の既定値の後に書く）
    if let Some(j) = &db.dev.jtag
        && pnr.cells.iter().any(|c| c.typ == "GW_JTAG" && c.params.contains_key("JTAG_PADS"))
    {
        for &(r, c, i, k, v) in &j.pad_bits {
            let coord = [(i as u16, k as u16)];
            if v != 0 { p.fuses.set(db, c as usize, r as usize, coord) } else { p.fuses.clear(db, c as usize, r as usize, coord) }
        }
    }
    let mut init: Vec<&PlacedCell> = pnr.cells.iter().filter(|c| bsram::is_bsram(&c.typ) && bsram::has_init(c)).collect();
    if !init.is_empty() {
        init.sort_by_key(|c| (c.x, c.y));
        if series == Series::Gw5a {
            p.fuses.bsram_init = bsram::init_map_gw5a(db, &init)?;
            p.fuses.bsram_cols = init.iter().map(|c| c.x).collect();
        } else {
            p.fuses.bsram_init = bsram::init_map(db, &init)?;
        }
    }
    Ok(p.fuses)
}

impl Packer<'_> {
    /// GW5AT-60B: 使っていないセグメント（LT の線）の端を絶縁する（`GW5AT_60B.get_work_in_progress_fuses`）。
    /// nextpnr はこのデバイスでセグメントを使わないので、gowin_pack はいつも全部を絶縁する。使ったかどうかは
    /// `collect_segment_wires` と同じく、PIP の行き先がセグメントの上端・下端の線であることで見る。
    fn gw5at60_segment_isolation(&mut self, pips: &[Pip]) -> Result<()> {
        let db = self.db;
        let (cols, ex) = (db.dev.cols(), db.dev.empty_cell_col.unwrap_or(usize::MAX));
        let mut top_of: HashMap<(usize, usize, &str), (usize, usize, &str)> = HashMap::new();
        for sg in &db.dev.segments {
            let top = (sg.x, sg.top_row, sg.top_wire.as_str());
            top_of.insert(top, top);
            top_of.insert((sg.x, sg.bottom_row, sg.bottom_wire.as_str()), top);
        }
        let used: HashSet<(usize, usize, &str)> = pips
            .iter()
            .filter(|p| p.dest.starts_with("LT"))
            .filter_map(|p| top_of.get(&(p.x, p.y, p.dest.as_str())).copied())
            .collect();
        let mut wires: Vec<(usize, usize, &str)> = Vec::new();
        // 全長のスパイン
        for y in [37, 46, 55, 64] {
            for x in (0..cols).filter(|&x| x != ex) {
                wires.extend([(x, y, "LT00"), (x, y, "LT10")]);
            }
        }
        for x in (0..cols).filter(|&x| x != ex) {
            wires.extend([(x, 73, "LT02"), (x, 73, "LT13")]);
        }
        // 半分のスパイン
        for x in 0..ex.min(cols) {
            wires.extend([(x, 28, "LT02"), (x, 28, "LT13")]);
        }
        for x in ex.min(cols)..cols {
            wires.extend([(x, 0, "LT02"), (x, 0, "LT13")]);
        }
        for y in [27, 18, 9] {
            for x in ex.min(cols)..cols {
                wires.extend([(x, y, "LT00"), (x, y, "LT10")]);
            }
        }
        for (x, y, w) in wires {
            if used.contains(&(x, y, w)) {
                continue;
            }
            let e = db.dev.tile(x, y).alonenode_6.get(w).ok_or_else(|| anyhow!("X{x}Y{y}/{w} が alonenode_6 にない"))?;
            if e.len() != 1 {
                bail!("X{x}Y{y}/{w} の alonenode_6 が 1 行でない");
            }
            self.fuses.set(db, x, y, e[0].1.iter().copied());
        }
        Ok(())
    }

    fn gsr_ttypes(&self) -> &'static [u32] {
        if self.db.dev.family == GW5AT_60B { GW5AT_60B_GSR_TTYPES } else { self.series.gsr_ttypes() }
    }

    fn cfg_ttypes(&self) -> &'static [u32] {
        if self.db.dev.family == GW5AT_60B { GW5AT_60B_CFG_TTYPES } else { self.series.cfg_ttypes() }
    }

    fn route(&mut self, pips: &[Pip], isolate: &[(usize, usize, String)]) -> Result<()> {
        let db = self.db;
        // 長配線（LW）のスパインのビットは 0 でつながる。使わないものは 1（公式ツールと同じ）
        let mut spine_bits: HashMap<(usize, usize, String, String), Vec<Coord>> = HashMap::new();
        if let Some(lw) = gowin_chipdb::lw::lw_desc(&db.dev.family) {
            for sp in lw.spines {
                let t = db.dev.tile(sp.x, sp.y);
                let bits = [&t.clock_pips, &t.pips]
                    .iter()
                    .find_map(|tab| tab.get(&sp.dest).and_then(|m| m.get(&sp.src)))
                    .ok_or_else(|| anyhow!("LW のスパイン X{}Y{}/{}/{} が DB にない", sp.x, sp.y, sp.dest, sp.src))?;
                self.fuses.set(db, sp.x, sp.y, bits.iter().copied());
                spine_bits.insert((sp.x, sp.y, sp.dest, sp.src), bits.clone());
            }
        }
        let mut used_spines = HashSet::new();
        // GW5AT-60B の LW: 中心でトラックを選んだら、そのトラックを有効にするビットを立てる（DB にない。crate::lw::Gw5aLw）
        if let Some(g) = gowin_chipdb::lw::lw_desc(&db.dev.family).and_then(|l| l.g5) {
            for pip in pips.iter().filter(|p| (p.x, p.y) == g.mux) {
                if let Some(k) = gowin_chipdb::lw::Gw5aLw::track_of(&pip.dest) {
                    let (r, c) = g.enable_bit;
                    self.fuses.set(db, g.enable.0, g.enable.1, [(r as _, (c + 2 * k) as _)]);
                }
            }
        }
        for pip in pips {
            // FF の D を SEL から取る: PIP のヒューズではなく、スライスの属性 REG(n%2)_SD = 0
            if let (Some(d), Some(s)) = (pip.dest.strip_prefix("XD"), pip.src.strip_prefix("SEL"))
                && d == s
                && let Ok(i) = d.parse::<usize>()
                && i < 6
            {
                self.slice(pip.x, pip.y, i / 2, [false, false], vec![(format!("REG{}_SD", i % 2), "0".into())]);
                continue;
            }
            if let Some(bits) = spine_bits.get(&(pip.x, pip.y, pip.dest.clone(), pip.src.clone())) {
                self.fuses.clear(db, pip.x, pip.y, bits.iter().copied());
                continue;
            }
            let tile = db.dev.tile(pip.x, pip.y);
            // GW5A 系のクロックの MUX は、ヒューズが全タイルに散らばる（`GW5A.get_clock_pip_fuses`）
            if self.series == Series::Gw5a
                && tile.clock_pips.get(&pip.dest).is_some_and(|m| m.contains_key(&pip.src))
                && !db.dev.hclk_pips.get(&(pip.y as u32, pip.x as u32)).is_some_and(|h| h.get(&pip.dest).is_some_and(|m| m.contains_key(&pip.src)))
            {
                self.gw5a_clock_pip(pip, &mut used_spines);
                continue;
            }
            let hclk = db.dev.hclk_pips.get(&(pip.y as u32, pip.x as u32));
            if let Some(h) = hclk
                && let Some(srcs) = h.get(&pip.dest)
                && let Some(bits) = srcs.get(&pip.src)
            {
                // HCLK の間の橋は GW5AT-60B だけ（本ツールの補助データ。送る側のタイルの有効のヒューズも PIP に入れてある）
                if pip.dest.starts_with("HCLK_BANK_OUT") || (pip.dest.starts_with("HCLK_TO_IHCLK") && db.dev.family != "GW5AT-60B") {
                    bail!("未対応の HCLK の PIP: X{}Y{}/{}/{}", pip.x, pip.y, pip.dest, pip.src);
                }
                self.fuses.set(db, pip.x, pip.y, bits.iter().copied());
                // 同じ MUX の残りのヒューズ（GW5A-25A の左の HCLK_MUX_BETA22 は X0Y0 と X0Y1 に分かれ、
                // L2HCLK22 などは X0Y1 の (10,4) も要る。立てないと X0Y0 の分だけで別の入力 HCLK_UNK374 を選んでしまう）
                for &(r, c) in self.hclk_twins.get(&(pip.y as u32, pip.x as u32, pip.dest.clone())).into_iter().flatten() {
                    if let Some(bits) = db.dev.hclk_pips[&(r, c)].get(&pip.dest).and_then(|m| m.get(&pip.src)) {
                        self.fuses.set(db, c as usize, r as usize, bits.iter().copied());
                    }
                }
            } else if let Some(srcs) = tile.clock_pips.get(&pip.dest) {
                if let Some(bits) = srcs.get(&pip.src) {
                    self.fuses.set(db, pip.x, pip.y, bits.iter().copied());
                }
            } else {
                let bits = tile
                    .pips
                    .get(&pip.dest)
                    .and_then(|m| m.get(&pip.src))
                    .ok_or_else(|| anyhow!("PIP が DB にない: X{}Y{}/{}/{}", pip.x, pip.y, pip.dest, pip.src))?;
                self.fuses.set(db, pip.x, pip.y, bits.iter().copied());
                // 指定した src のどれにもつながらないときに立てるヒューズ
                for (srcs, bits) in tile.alonenode.get(&pip.dest).into_iter().flatten() {
                    if !srcs.contains(&pip.src) {
                        self.fuses.set(db, pip.x, pip.y, bits.iter().copied());
                    }
                }
            }
        }
        for (x, y, w) in isolate {
            let t = db.dev.tile(*x, *y);
            let e = t.alonenode_6.get(w).ok_or_else(|| anyhow!("X{x}Y{y}/{w} が alonenode_6 にない"))?;
            if e.len() != 1 {
                bail!("X{x}Y{y}/{w} の alonenode_6 が 1 行でない");
            }
            self.fuses.set(db, *x, *y, e[0].1.iter().copied());
        }
        Ok(())
    }

    fn gw5a_clock_pip(&mut self, pip: &Pip, used_spines: &mut HashSet<String>) {
        let db = self.db;
        // スパインから GT00・GT10 へは、そのタイルだけ
        if pip.dest == "GT00" || pip.dest == "GT10" {
            if let Some(bits) = db.dev.tile(pip.x, pip.y).clock_pips.get(&pip.dest).and_then(|m| m.get(&pip.src)) {
                self.fuses.set(db, pip.x, pip.y, bits.iter().copied());
            }
            return;
        }
        // スパインを初めて使うときは、有効にするヒューズも立てる（スパインの番号はワイヤの番号と同じ）。
        // GW5AT-60B は PCLK0〜9 で、表は `5A_60_PCLK_ENABLE_{n}`（`GW5AT_60B.get_set_spine_enable_table`）
        let (prefix, table) = if db.dev.family == GW5AT_60B { ("PCLK", "5A_60_PCLK_ENABLE") } else { ("SPINE", "5A_PCLK_ENABLE") };
        let enable = pip
            .dest
            .strip_prefix(prefix)
            .filter(|n| prefix != "PCLK" || n.len() == 1)
            .and_then(|n| n.parse::<u32>().ok())
            .filter(|_| used_spines.insert(pip.dest.clone()))
            .map(|n| format!("{table}_{n:02}"));
        for x in 0..db.dev.cols() {
            for y in 0..db.dev.rows() {
                if let Some(bits) = db.dev.tile(x, y).clock_pips.get(&pip.dest).and_then(|m| m.get(&pip.src)) {
                    self.fuses.set(db, x, y, bits.iter().copied());
                }
                if let Some(t) = &enable
                    && let Some(tab) = db.dev.shortval.get(&db.dev.ttyp(x, y)).and_then(|m| m.get(t))
                    && let Some((_, bits)) = tab.iter().find(|(k, _)| k.as_slice() == [1, 0])
                {
                    self.fuses.set(db, x, y, bits.iter().copied());
                }
            }
        }
    }

    fn const_fuses(&mut self) {
        let db = self.db;
        for x in 0..db.dev.cols() {
            for y in 0..db.dev.rows() {
                if let Some(bits) = db.dev.const_fuses.get(&db.dev.ttyp(x, y)) {
                    self.fuses.set(db, x, y, bits.iter().copied());
                }
            }
        }
    }

    fn slice(&mut self, x: usize, y: usize, idx: usize, dff: [bool; 2], attrs: Vec<(String, String)>) {
        let s = self.slices.entry((x, y, idx)).or_default();
        s.has_dff[0] |= dff[0];
        s.has_dff[1] |= dff[1];
        s.attrs.extend(attrs);
    }

    /// 真理値表のビットが 0 の位置のヒューズを立てる。
    fn lut_init(&mut self, c: &PlacedCell, init: &str, idx: usize) -> Result<()> {
        let init = if init.len() > 16 { init[init.len() - 16..].to_string() } else { init.repeat(16 / init.len().max(1)) };
        let tile = self.db.dev.tile(c.x, c.y);
        let lut = tile.bels.get(&format!("LUT{idx}")).ok_or_else(|| anyhow!("LUT{idx} がタイルにない"))?;
        let mut bits = Vec::new();
        for (bitnum, ch) in init.chars().rev().enumerate() {
            if ch == '0' {
                bits.extend(lut.flags.get(&(bitnum as i64)).into_iter().flatten().copied());
            }
        }
        self.fuses.set(self.db, c.x, c.y, bits);
        Ok(())
    }

    fn place(&mut self, c: &PlacedCell, cells: &[PlacedCell]) -> Result<()> {
        let t = c.typ.as_str();
        match t {
            "LUT1" | "LUT2" | "LUT3" | "LUT4" => {
                let idx = c.idx_int()?;
                let init = c.params.get("INIT").ok_or_else(|| anyhow!("INIT がない"))?.clone();
                self.lut_init(c, &init, idx)?;
                // FF のあるスライスの LUT（GW5A 系は 4 スライス）
                if idx < if self.series == Series::Gw5a { 8 } else { 6 } {
                    self.slice(c.x, c.y, idx / 2, [false, false], vec![]);
                }
            }
            "MUX2_LUT5" | "MUX2_LUT6" | "MUX2_LUT7" | "MUX2_LUT8" => {}
            // SSRAM（`get_RAM16SDP4_fuses`）。nextpnr はどの幅でも RAM16SDP4 の bel に置く。
            // LUT0〜3 が記憶（INIT_0〜3）、スライス 0〜3 を SSRAM にし、スライス 2 で書き込みのクロックと WRE（LSR、反転）を選ぶ。
            "RAM16SDP4" | "RAM16SDP2" | "RAM16SDP1" => {
                for i in 0..4 {
                    let init = c.params.get(&format!("INIT_{i}")).cloned().unwrap_or_else(|| "0".repeat(16));
                    self.lut_init(c, &init, i)?;
                    self.slice(c.x, c.y, i, [false, false], vec![("MODE".into(), "SSRAM".into())]);
                }
                let a = |x: &str, y: &str| (x.to_string(), y.to_string());
                self.slice(
                    c.x,
                    c.y,
                    2,
                    [false, false],
                    vec![a("LSRONMUX", "LSRMUX"), a("LSR_MUX_LSR", "INV"), a("CLKMUX_1", "UNKNOWN"), a("CLKMUX_CLK", "SIG")],
                );
            }
            "ALU" => {
                let idx = c.idx_int()?;
                let raw = c.attrs.get("RAW_ALU_LUT").or_else(|| c.params.get("RAW_ALU_LUT")).filter(|s| !s.is_empty());
                if let Some(init) = raw.cloned() {
                    self.lut_init(c, &init, idx)?;
                } else {
                    let mode = c.params.get("ALU_MODE").ok_or_else(|| anyhow!("ALU_MODE がない"))?;
                    let alu = self.db.dev.tile(c.x, c.y).bels.get(&format!("ALU{idx}")).ok_or_else(|| anyhow!("ALU{idx} がない"))?;
                    let bits = match alu.modes.get(mode.as_str()).filter(|b| !b.is_empty()) {
                        Some(b) => b,
                        None => {
                            let m = i64::from_str_radix(mode, 2).map_err(|_| anyhow!("ALU_MODE {mode} が不明"))?;
                            alu.modes.get(&m.to_string()).ok_or_else(|| anyhow!("ALU_MODE {mode} が DB にない"))?
                        }
                    };
                    self.fuses.set(self.db, c.x, c.y, bits.iter().copied());
                }
                let mut attrs = vec![("MODE".to_string(), "ALU".to_string())];
                if self.series == Series::Gw5a {
                    // `GW5A.get_ALU_fuses`
                    attrs.push((format!("MODE_5A_{}", idx % 2), "ALU".into()));
                    if idx == 0 {
                        let cin = match c.params.get("CIN_NETTYPE").map(|s| s.as_str()) {
                            Some("VCC") => "ALU_5A_CIN_VCC",
                            Some("GND") => "ALU_5A_CIN_GND",
                            _ => "ALU_5A_CIN_COUT",
                        };
                        attrs.push(("ALU_CIN_MUX".into(), cin.into()));
                    }
                }
                self.slice(c.x, c.y, idx / 2, [false, false], attrs);
            }
            _ if t.starts_with("DFF") => self.dff(c)?,
            "IBUF" | "OBUF" | "TBUF" | "IOBUF" => self.io(c, cells)?,
            _ if iologic::is_io_ff(t) => {
                if let Some(av) = iologic::io_ff_attrvals(self.db, c, cells, self.series == Series::Gw5a)? {
                    let site = iologic::site(&c.idx);
                    let table = format!("IOLOGIC{site}");
                    // GW5A 系の B 側のヒューズは IOB の fuse_cell_offset のタイルにある
                    let (mut x, mut y) = (c.x, c.y);
                    if self.series == Series::Gw5a
                        && let Some((dr, dc)) = self.db.dev.tile(x, y).bels.get(&format!("IOB{site}")).and_then(|b| b.fuse_cell_offset)
                    {
                        x = (x as i64 + dc) as usize;
                        y = (y as i64 + dr) as usize;
                    }
                    let b = self.db.shortval_fuses(self.db.dev.ttyp(x, y), &av, &table)?;
                    self.fuses.set(self.db, x, y, b);
                }
            }
            _ if iologic::is_iologic(t) => {
                let main = match t {
                    "IOLOGIC_DUMMY" => {
                        let m = c.attrs.get("MAIN_CELL").ok_or_else(|| anyhow!("MAIN_CELL がない"))?;
                        cells.iter().find(|x| &x.name == m).ok_or_else(|| anyhow!("本体のセル {m} がない"))?
                    }
                    _ => c,
                };
                let site = iologic::site(&c.idx);
                let table = format!("IOLOGIC{site}");
                if self.series == Series::Gw5a {
                    let Some(av) = iologic::attrvals_gw5a(self.db, c, main)? else { return Ok(()) };
                    // GW5A 系の B 側のヒューズは IOB の fuse_cell_offset のタイルにある（`get_iologic_fuses`）
                    let (mut x, mut y) = (c.x, c.y);
                    if let Some((dr, dc)) = self.db.dev.tile(x, y).bels.get(&format!("IOB{site}")).and_then(|b| b.fuse_cell_offset) {
                        x = (x as i64 + dc) as usize;
                        y = (y as i64 + dr) as usize;
                    }
                    let b = self.db.shortval_fuses(self.db.dev.ttyp(x, y), &av, &table)?;
                    self.fuses.set(self.db, x, y, b);
                } else {
                    let av = iologic::attrvals(self.db, c, main)?;
                    let b = self.db.shortval_fuses(self.db.dev.ttyp(c.x, c.y), &av, &table)?;
                    self.fuses.set(self.db, c.x, c.y, b);
                }
            }
            "DCS" => self.dcs(c)?,
            // GW5AT-60B の DHCE: 線 k の有効化のヒューズ（CEN は配線で入口のワイヤに入る）
            "DHCE" => {
                let k: usize = c.idx.parse().map_err(|_| anyhow!("DHCE の BEL の番号が不正: {}", c.idx))?;
                let site = self
                    .db
                    .dev
                    .dhce_sites()
                    .iter()
                    .find(|s| (s.col as usize, s.row as usize) == (c.x, c.y) && k < 4)
                    .ok_or_else(|| anyhow!("X{}Y{}/DHCE{k} は DHCE の場所ではない", c.x, c.y))?;
                self.fuses.set(self.db, c.x, c.y, [site.enable[k]]);
            }
            "CLKDIV" => {
                let av = iologic::clkdiv_attrvals(self.db, self.series, c)?;
                let b = self.db.shortval_fuses(self.db.dev.ttyp(c.x, c.y), &av, "HCLK")?;
                self.fuses.set(self.db, c.x, c.y, b);
            }
            // GW5AT-60B の CLKDIV2: 設定のヒューズはない（線 i の CLKDIV2 は、迂回の PIP を立てなければ通る。配線だけ）
            "CLKDIV2" if self.db.dev.family == "GW5AT-60B" => {}
            "GSR" => self.gsr()?,
            "GW_JTAG" => self.jtag(c)?,
            "BUFG" => {}
            // SerDes のハードブロック。設定は CSR（ヘッダーの行）だけで、タイルのビットはない（配線だけ）
            "GTR12_QUADA" | "GTR12_UPARA" => {}
            // nextpnr の GW5A の出力にある設定ピンの指定（gowin_pack も、オプションとの食い違いを調べるだけ）
            "PINCFG" => {}
            // GW5A 系の内蔵発振器（`GW5A.get_OSCA_fuses`）
            "OSCA" if self.series == Series::Gw5a => {
                let div = match c.params.get("FREQ_DIV") {
                    Some(v) => i64::from_str_radix(v, 2).map_err(|_| anyhow!("FREQ_DIV が 2 進数でない: {v}"))?,
                    None => 100,
                };
                if div % 2 == 1 {
                    bail!("OSCA の分周比 FREQ_DIV は偶数でないといけない（{div}）");
                }
                let db = self.db;
                let mut av = HashSet::new();
                db.add_attr_num("OSC", "osc", "MCLKCIB", div, &mut av)?;
                db.add_attr_val("OSC", "osc", "MCLKCIB_EN", "ENABLE", &mut av)?;
                let b = db.shortval_fuses(db.dev.ttyp(c.x, c.y), &av, "OSC")?;
                self.fuses.set(db, c.x, c.y, b);
            }
            // GW5A 系の PLL。ヒューズはタイルではなく追加スロットにある（`GW5A.common_pll_handler`）
            "PLLA" if self.series == Series::Gw5a => {
                let av = pll::attrvals_plla(self.db, &c.params)?;
                if let Some(pi) = c.params.get("GOWIN_CLKIN_IO").and_then(|io| self.db.dev.plla_pin_input(io)) {
                    for &(x, y, r, col) in pi.fuses {
                        self.fuses.set(self.db, x as usize, y as usize, [(r, col)]);
                    }
                }
                let idx = *self
                    .db
                    .dev
                    .pll_slots
                    .get(&(c.y as u32, c.x as u32))
                    .ok_or_else(|| anyhow!("X{}Y{} に PLLA のスロットがない", c.x, c.y))?;
                let bits = self.db.shortval_fuses(1024, &av, "PLL")?;
                if !bits.is_empty() {
                    let mut bm = vec![vec![0u8; 35]; 8];
                    for &(r, col) in &bits {
                        bm[r as usize][col as usize] = 1;
                    }
                    self.fuses.slots.retain(|(i, _)| *i != idx);
                    self.fuses.slots.push((idx, bm));
                }
            }
            "rPLL" => {
                if self.series == Series::Gw5a {
                    bail!("GW5A に rPLL はない（PLLA を使う）");
                }
                let av = pll::attrvals(self.db, self.series, &c.params)?;
                for (x, y) in pll::tiles(c.x, c.y) {
                    let ttyp = self.db.dev.ttyp(x, y);
                    if self.db.dev.shortval.get(&ttyp).is_some_and(|m| m.contains_key("PLL")) {
                        let b = self.db.shortval_fuses(ttyp, &av, "PLL")?;
                        self.fuses.set(self.db, x, y, b);
                    }
                }
            }
            _ if bsram::is_bsram(t) => {
                let av = bsram::attrvals(self.db, c)?;
                let table = format!("BSRAM_{t}");
                for (x, y) in bsram::tiles(c.x, c.y) {
                    let ttyp = self.db.dev.ttyp(x, y);
                    if self.db.dev.shortval.get(&ttyp).is_some_and(|m| m.contains_key(&table)) {
                        let b = self.db.shortval_fuses(ttyp, &av, &table)?;
                        self.fuses.set(self.db, x, y, b);
                    }
                }
            }
            _ if self.series == Series::Gw5a && dsp5::is_dsp5(t) => {
                for (x, y, b) in dsp5::fuses(self.db, c)? {
                    self.fuses.set(self.db, x, y, b);
                }
            }
            _ if dsp::is_dsp(t) => {
                for (av, table) in dsp::attrvals(self.db, c)? {
                    for (x, y) in dsp::tiles(c.x, c.y) {
                        let ttyp = self.db.dev.ttyp(x, y);
                        if self.db.dev.shortval.get(&ttyp).is_some_and(|m| m.contains_key(&table)) {
                            let b = self.db.shortval_fuses(ttyp, &av, &table)?;
                            self.fuses.set(self.db, x, y, b);
                        }
                    }
                }
            }
            // DSP の前置加算器などの場所取り（ヒューズなし）
            "DUMMY_CELL" => {}
            _ => bail!("未対応のセル種別 {t}"),
        }
        Ok(())
    }

    fn dff(&mut self, c: &PlacedCell) -> Result<()> {
        // DFF[N][R|S|C|P][E]
        let mut rest = &c.typ[3..];
        let neg = rest.starts_with('N');
        if neg {
            rest = &rest[1..];
        }
        let sr = rest.chars().next().filter(|ch| "RSCP".contains(*ch));
        if sr.is_some() {
            rest = &rest[1..];
        }
        let ce = rest == "E";
        if !(rest.is_empty() || ce) {
            bail!("未対応の FF {}", c.typ);
        }
        let idx = c.idx_int()?;
        let a = |x: &str, y: &str| (x.to_string(), y.to_string());
        let mut attrs = Vec::new();
        if ce {
            attrs.push(a("CEMUX_1", "UNKNOWN"));
            attrs.push(a("CEMUX_CE", "SIG"));
        } else {
            attrs.push(a("CEMUX_1", "1"));
        }
        let set = matches!(sr, Some('S') | Some('P'));
        attrs.push(a(&format!("REG{}_REGSET", idx % 2), if set { "SET" } else { "RESET" }));
        if sr.is_some() {
            attrs.push(a("LSRONMUX", "LSRMUX"));
        }
        if matches!(sr, Some('C') | Some('P')) {
            attrs.push(a("SRMODE", "ASYNC"));
        }
        attrs.push(a("CLKMUX_CLK", if neg { "INV" } else { "SIG" }));
        let latch = c.attrs.get("LATCH").is_some_and(|v| v.trim().chars().any(|ch| ch.is_ascii_digit() && ch != '0'));
        attrs.push(a("REGMODE", if latch { "LATCH" } else { "FF" }));
        self.slice(c.x, c.y, idx / 2, [idx % 2 == 0, idx % 2 == 1], attrs);
        Ok(())
    }

    fn io(&mut self, c: &PlacedCell, cells: &[PlacedCell]) -> Result<()> {
        let diff_type = c.params.get("DIFF_TYPE").cloned();
        if let Some(dt) = &diff_type {
            if !matches!(dt.as_str(), "ELVDS_OBUF" | "TLVDS_OBUF" | "ELVDS_IBUF" | "TLVDS_IBUF" | "ELVDS_IOBUF" | "TLVDS_IOBUF") {
                bail!("差動 IO {dt} は未対応");
            }
            self.check_diff_placement(c, dt.starts_with("TLVDS"))?;
        }
        let mut attrs = BTreeMap::new();
        let mut orig_io_type = None;
        // 差動の N 側は、CST の属性（IO_TYPE など）を同じタイルの P 側から受け継ぐ（Gowin の公式ツールと同じ。
        // nextpnr は P 側にしか付けない）。N 側に同じ属性があればそちらを使う
        let p_side = (c.params.get("DIFF").map(|s| s.as_str()) == Some("N"))
            .then(|| cells.iter().find(|p| p.x == c.x && p.y == c.y && p.params.get("DIFF").map(|s| s.as_str()) == Some("P")))
            .flatten();
        let inherited = p_side.into_iter().flat_map(|p| p.attrs.iter().filter(|(k, _)| k.starts_with('&')));
        for (k, v) in inherited.chain(&c.attrs) {
            let (k, v) = match k.strip_prefix('&') {
                Some(kv) => {
                    let mut it = kv.splitn(2, '=');
                    (it.next().unwrap_or_default().to_string(), it.next().unwrap_or_default().to_string())
                }
                None => (k.clone(), v.clone()),
            };
            if k == "IO_TYPE" {
                orig_io_type = Some(v.clone());
            }
            let k = match k.as_str() {
                "SLEW_RATE" => "SLEWRATE".to_string(),
                "PULL_MODE" => "PULLMODE".into(),
                "OPEN_DRAIN" => "OPENDRAIN".into(),
                "PCI_CLAMP" => "CLAMP".into(),
                // TLVDS_IBUF のチップ内の終端（100 Ω）
                "DIFF_RESISTOR" => "DIFFRESISTOR".into(),
                _ => k,
            };
            // VREF=<USE_VREF_DRIVER の名前>: ピンから入れる基準電圧を使う（公式ツールと同じく VREF1_LOAD。内蔵の基準電圧の
            // 値（INTERNAL・0_6V など）はそのまま）
            let v = if k == "VREF" && !is_vref_value(&v) { "VREF1_LOAD".to_string() } else { v };
            attrs.insert(k, v);
        }
        // GW5A-25A の公式ツールは、IO 規格を指定しない普通の IO を LVCMOS33 にする
        if (self.db.dev.family == "GW5A-25A" || self.db.dev.family == GW5AT_60B) && diff_type.is_none() && !attrs.contains_key("IO_TYPE") {
            attrs.insert("IO_TYPE".into(), GW5A_25A_DEFAULT_IO_TYPE.into());
            orig_io_type = Some(GW5A_25A_DEFAULT_IO_TYPE.into());
        }
        if let Some(t) = attrs.get("IO_TYPE").cloned() {
            attrs.insert("IO_TYPE".into(), io_type_alias(&t).to_string());
        }
        let bel = IoBel {
            x: c.x,
            y: c.y,
            idx: c.idx.clone(),
            name: c.name.clone(),
            typ: c.typ.clone(),
            attrs,
            is_output: c.typ != "IBUF",
            io_type_vccio: orig_io_type.as_deref().and_then(vcc_io),
            orig_io_type: orig_io_type.clone(),
            diff_type,
            // 擬似差動の N 側（ポートなし）は P 側の OEN のつながり
            oen: c.params.get("NET_OEN").or_else(|| p_side.and_then(|p| p.params.get("NET_OEN"))).cloned(),
            pseudo_diff: c.params.contains_key("PSEUDO_DIFF"),
            hclk: false,
            vref_driver: false,
        };
        let mut bel = bel;
        if self.db.dev.family == "GW5A-25A" && c.typ == "IBUF" && (c.o_via_hclk_gclk || self.plla_hclk_ios.contains(&(c.x, c.y)))
            && let Some(&(_, pair)) = GW5A_25A_HCLK_IO_PAIRS.iter().find(|(io, _)| *io == (c.x, c.y))
        {
            bel.hclk = true;
            self.hclk_pair_ios.insert(pair);
        }
        let bank = self.db.dev.loc_bank(c.x, c.y).ok_or_else(|| anyhow!("X{}Y{} は IO でない", c.x, c.y))?;
        self.banks.get_mut(&bank).ok_or_else(|| anyhow!("バンク {bank} がない"))?.add(bel)
    }

    /// 差動 IO のピンが合っているか（`check_elvds_placement`・`check_tlvds_placement`）。
    fn check_diff_placement(&self, c: &PlacedCell, tlvds: bool) -> Result<()> {
        let tile = self.db.dev.tile(c.x, c.y);
        let bel = tile.bels.get(&format!("IOB{}", c.idx)).ok_or_else(|| anyhow!("IOB{} がない", c.idx))?;
        // N 側（B）は同じタイルの A 側で決める（Apicula の GW5A-25A の上辺の IOBB は、組になるピンでも is_diff が偽）
        let pair = if c.idx == "B" { tile.bels.get("IOBA").filter(|a| a.is_diff && a.is_diff_p) } else { None };
        let (is_diff, is_true_lvds) = match pair {
            Some(a) => (true, a.is_true_lvds),
            None => (bel.is_diff, bel.is_true_lvds),
        };
        if !is_diff {
            bail!("X{}Y{}/IOB{} は差動のピンでない", c.x, c.y, c.idx);
        }
        // ELVDS は真の LVDS のピンにも置ける（Gowin の公式ツールは置く。gowin_pack は拒む）。TLVDS は真の LVDS のピンだけ
        if tlvds && !is_true_lvds {
            bail!("X{}Y{}/IOB{} はエミュレーションの LVDS のピン", c.x, c.y, c.idx);
        }
        if bel.is_diff_p != (c.params.get("DIFF").map(|s| s.as_str()) == Some("P")) {
            bail!("X{}Y{}/IOB{}: P は IOBA、N は IOBB に置く", c.x, c.y, c.idx);
        }
        Ok(())
    }

    /// DCS（gowin_pack の get_DCS_fuses）: 象限の番号の属性に DCS_MODE の値を入れ、タイルの longfuses の表 DCS6・DCS7 から
    /// ヒューズを取る。DCS_MODE のない DCS は使っていない。
    fn dcs(&mut self, c: &PlacedCell) -> Result<()> {
        let Some(mode) = c.attrs.get("DCS_MODE") else { return Ok(()) };
        let db = self.db;
        let idx: u8 = c.idx.parse().map_err(|_| anyhow!("DCS の BEL の番号が不正: {}", c.idx))?;
        let h = db
            .dev
            .dcs
            .iter()
            .find(|h| (h.col as usize, h.row as usize, h.idx) == (c.x, c.y, idx))
            .ok_or_else(|| anyhow!("X{}Y{}/DCS{idx} は DCS の場所ではない", c.x, c.y))?;
        let (q, table) = h.quadrant().ok_or_else(|| anyhow!("DCS の出力 {} の象限が分からない", h.clkout))?;
        let mut av = HashSet::new();
        db.add_attr_val("DCS", "dcs", &q.to_string(), mode.trim(), &mut av)?;
        let b = db.longfuses_fuses(db.dev.ttyp(c.x, c.y), &av, table)?;
        self.fuses.set(db, c.x, c.y, b);
        Ok(())
    }

    /// GW_JTAG: CFG の `JTAG_ER1`・`JTAG_ER2` を `USED` にし（gowin_pack の get_GW_JTAG_fuses）、
    /// JTAG のピンを Gowin EDA と同じく IBUF（TMS・TCK・TDI）と OBUF（TDO。入力は配線しない）にする。
    fn jtag(&mut self, c: &PlacedCell) -> Result<()> {
        let db = self.db;
        let mut av = HashSet::new();
        for a in ["JTAG_ER1", "JTAG_ER2"] {
            db.add_attr_val("CFG", "cfg", a, "USED", &mut av)?;
        }
        let (cy, cx) = db.dev.jtag.as_ref().map_or((c.y, c.x), |j| (j.cfg.0 as usize, j.cfg.1 as usize));
        let b = db.shortval_fuses(db.dev.ttyp(cx, cy), &av, "CFG")?;
        self.fuses.set(db, cx, cy, b);
        let pads = db.dev.jtag.as_ref().map(|j| j.pads.clone()).unwrap_or_default();
        for (f, loc) in pads {
            let (x, y, idx) = db.dev.io_loc_to_xy(&loc)?;
            let is_output = f == "TDO";
            let bel = IoBel {
                x,
                y,
                idx,
                name: format!("$JTAG_{f}"),
                typ: if is_output { "OBUF" } else { "IBUF" }.into(),
                // 入力は属性なしで Gowin EDA と同じになる。出力は IO_TYPE がないと DRIVE などが立たない
                attrs: if is_output { BTreeMap::from([("IO_TYPE".to_string(), "LVCMOS18".to_string())]) } else { BTreeMap::new() },
                is_output,
                io_type_vccio: None,
                orig_io_type: None,
                diff_type: None,
                oen: None,
                pseudo_diff: false,
                hclk: false,
                vref_driver: false,
            };
            let bank = db.dev.loc_bank(x, y).ok_or_else(|| anyhow!("{loc} は IO でない"))?;
            self.banks.get_mut(&bank).ok_or_else(|| anyhow!("バンク {bank} がない"))?.add(bel)?;
        }
        Ok(())
    }

    /// CST の USE_VREF_DRIVER のピン（IO の名前）: バンクの基準電圧を外から入れる。セルはないので IO を足す。
    fn vref_drivers(&mut self, locs: &[String]) -> Result<()> {
        let db = self.db;
        for loc in locs {
            let (x, y, idx) = db.dev.io_loc_to_xy(loc)?;
            let bel = IoBel {
                x,
                y,
                idx,
                name: format!("$VREF_{loc}"),
                typ: "IBUF".into(),
                attrs: BTreeMap::new(),
                is_output: false,
                io_type_vccio: None,
                orig_io_type: None,
                diff_type: None,
                oen: None,
                pseudo_diff: false,
                hclk: false,
                vref_driver: true,
            };
            let bank = db.dev.loc_bank(x, y).ok_or_else(|| anyhow!("{loc} は IO でない"))?;
            self.banks.get_mut(&bank).ok_or_else(|| anyhow!("バンク {bank} がない"))?.add(bel)?;
        }
        Ok(())
    }

    fn gsr(&mut self) -> Result<()> {
        let db = self.db;
        let mut gsr_av = HashSet::new();
        db.add_attr_val("GSR", "gsr", "GSRMODE", "ACTIVE_LOW", &mut gsr_av)?;
        let mut cfg_av = HashSet::new();
        // GW5A 系は F1・F3（`GW5A.get_GSR_fuses`）
        let f = |gw5a: &'static str| if self.series == Series::Gw5a { gw5a } else { "F0" };
        for (a, v) in [("GSR", "USED"), ("GOE", f("F1")), ("GSR", f("F1")), ("DONE", f("F3")), ("GWD", f("F1"))] {
            db.add_attr_val("CFG", "cfg", a, v, &mut cfg_av)?;
        }
        for x in 0..db.dev.cols() {
            for y in 0..db.dev.rows() {
                let ttyp = db.dev.ttyp(x, y);
                if self.gsr_ttypes().contains(&ttyp) {
                    let b = db.shortval_fuses(ttyp, &gsr_av, "GSR")?;
                    self.fuses.set(db, x, y, b);
                }
                if self.cfg_ttypes().contains(&ttyp) {
                    let b = db.shortval_fuses(ttyp, &cfg_av, "CFG")?;
                    self.fuses.set(db, x, y, b);
                }
            }
        }
        Ok(())
    }

    fn final_fuses(&mut self, gpio_pins: &[String]) -> Result<()> {
        let db = self.db;
        // スライス
        let mut defaults: HashMap<&str, HashSet<i64>> = HashMap::new();
        for (name, a, v) in [
            ("no_dff", "LSRONMUX", "0"),
            ("no_dff", "CLKMUX_1", "1"),
            ("no_dff", "REG0_REGSET", "RESET"),
            ("no_dff", "REG1_REGSET", "RESET"),
            ("no_dff0", "REG0_REGSET", "RESET"),
            ("no_dff1", "REG1_REGSET", "RESET"),
        ] {
            db.add_attr_val("SLICE", "cls", a, v, defaults.entry(name).or_default())?;
        }
        let mut ssram = HashSet::new();
        db.add_attr_val("SLICE", "cls", "MODE", "SSRAM", &mut ssram)?;
        let mut ssram_defaults = HashSet::new();
        for a in ["REG0_REGSET", "REG1_REGSET"] {
            db.add_attr_val("SLICE", "cls", a, "UNKNOWN", &mut ssram_defaults)?;
        }
        for (&(x, y, idx), s) in &self.slices {
            let mut av = HashSet::new();
            for (a, v) in &s.attrs {
                db.add_attr_val("SLICE", "cls", a, v, &mut av)?;
            }
            // GW5A 系: スライス 0 のキャリー入力の選択（`GW5A.get_slice_fuses`）
            if self.series == Series::Gw5a && idx == 0 && !s.attrs.iter().any(|(a, _)| a == "ALU_CIN_MUX") {
                db.add_attr_val("SLICE", "cls", "ALU_CIN_MUX", "ALU_5A_CIN_COUT", &mut av)?;
            }
            // gowin_pack は MODE=SSRAM の属性値（1 個目）があるかで見る
            if ssram.iter().next().is_some_and(|c| av.contains(c)) {
                av.extend(&ssram_defaults);
            } else if !(s.has_dff[0] || s.has_dff[1]) {
                av.extend(&defaults["no_dff"]);
            } else {
                if !s.has_dff[0] {
                    av.extend(&defaults["no_dff0"]);
                }
                if !s.has_dff[1] {
                    av.extend(&defaults["no_dff1"]);
                }
            }
            let b = db.shortval_fuses(db.dev.ttyp(x, y), &av, &format!("CLS{idx}"))?;
            self.fuses.set(db, x, y, b);
        }

        // IO バンクの既定値
        // 差動入力の終端（DIFF_RESISTOR）があるバンク。分からないデバイスは調べない
        let resistor_banks: Option<&[i64]> = match db.dev.family.as_str() {
            "GW1N-9C" => Some(&[0]),
            "GW2A-18" | "GW2A-18C" => Some(&[0, 1]),
            _ => None,
        };
        for (&n, bank) in self.banks.iter_mut() {
            if bank.bels.is_empty() {
                continue;
            }
            if let Some(ok) = resistor_banks
                && !ok.contains(&n)
                && let Some(b) = bank.bels.iter().find(|b| b.attrs.get("DIFFRESISTOR").is_some_and(|v| v != "OFF"))
            {
                bail!("{}: バンク {n} には DIFF_RESISTOR がない（使えるバンクは {ok:?}）", b.name);
            }
            bank.check_vccio_conflict()?;
            if bank.has_true_lvds_outputs {
                bank.attrs.insert("LVDS_OUT".into(), "ON".into());
            } else if self.series == Series::Gw5a {
                bank.attrs.insert("LVDS_OUT".into(), "OFF".into());
            }
            if !bank.attrs.contains_key("PULL_STRENGTH") {
                let ps = if self.series == Series::Gw5a { "MEDIUM" } else { GW1N_DEFAULT_PULL_STRENGTH };
                bank.attrs.insert("PULL_STRENGTH".into(), ps.into());
            }
            // 電圧は、普通の IO の規格（なければ差動の規格）で決まる。gowin_pack は、差動出力があると 1.2 V に固定し、入力だけの
            // バンクも既定の LVCMOS12 の 1.2 V にする
            if bank.bank_vccio().is_none()
                && let Some(t) = bank.io_type().map(|t| t.to_string())
            {
                bank.set_vccio_by_io_type(&t)?;
            }
            if let Some(d) = bank.diff.clone() {
                match bank.bank_vccio() {
                    // 普通の IO の電圧のほうが高いのは、公式ツールでも許される（LVCMOS33 と LVDS25 など）
                    Some(v) if volts(v) < volts(&d.vccio) => {
                        bail!("同じバンクのほかの IO の規格は {v} V だが、差動の IO には {} V が要る", d.vccio)
                    }
                    Some(_) => {}
                    None => {
                        bank.attrs.insert("BANK_VCCIO".into(), d.vccio);
                    }
                }
                // 普通の出力がなく差動の出力があるバンクは、普通の入力の規格より差動の規格を優先する
                if bank.io_type().is_none() || (bank.has_lvds_outputs && !bank.has_outputs) {
                    bank.attrs.insert("IO_TYPE".into(), d.io_type);
                }
                // ELVDS の出力は普通の出力 2 本なので、電圧がぴったり合っていないといけない
                let v = bank.bank_vccio().unwrap().to_string();
                if let Some(need) = d.elvds_out.iter().find(|need| **need != v) {
                    bail!("バンク {n} の VCCIO は {v} V だが、ELVDS の出力には {need} V が要る");
                }
            }
            if bank.io_type().is_none() {
                bank.attrs.insert("IO_TYPE".into(), DEFAULT_IO_TYPE.into());
            }
            if bank.bank_vccio().is_none() {
                bank.set_vccio_by_io_type(DEFAULT_IO_TYPE)?;
            }
        }
        let unused_io_type = if self.series == Series::Gw5a { "LVCMOS33" } else { DEFAULT_UNUSED_IO_TYPE };
        for (n, bank) in self.banks.iter_mut() {
            if bank.bels.is_empty() {
                bank.attrs.insert("IO_TYPE".into(), unused_io_type.into());
                bank.set_vccio_by_io_type(unused_io_type)?;
            }
            if self.locked.contains(n) {
                match bank.bank_vccio() {
                    Some(v) if v != "3.3" && !bank.bels.is_empty() => {
                        bail!("バンク {n} の VCCIO は 3.3 V に固定されている（内蔵のポート）が、IO の規格は {v} V")
                    }
                    _ => {
                        bank.attrs.insert("BANK_VCCIO".into(), "3.3".into());
                    }
                }
            }
        }
        // VCCIO を共有するバンク（パッケージで電源がつながっている）は、IO のあるバンクのいちばん高い電圧にそろえる
        for &group in self.shared_vccio {
            let used: Vec<(i64, String)> = group
                .iter()
                .filter_map(|n| self.banks.get(n).filter(|b| !b.bels.is_empty()).map(|b| (*n, b)))
                .filter_map(|(n, b)| b.bank_vccio().map(|v| (n, v.to_string())))
                .collect();
            let Some(v) = used.iter().map(|(_, v)| v.clone()).max_by(|a, b| volts(a).total_cmp(&volts(b))) else {
                continue;
            };
            for n in group {
                let Some(bank) = self.banks.get_mut(n) else { continue };
                if bank.has_outputs && bank.bank_vccio() != Some(v.as_str()) {
                    bail!(
                        "バンク {n} の VCCIO は {} V だが、VCCIO を共有するバンク {group:?} には {v} V の IO がある",
                        bank.bank_vccio().unwrap_or("?")
                    );
                }
                bank.attrs.insert("BANK_VCCIO".into(), v.clone());
            }
        }

        // 使っている IO の既定値は、GW5AT-60B も GW5A-25A と同じ扱い（公式ツールと比べた。入力は OPENDRAIN=OFF も書く）
        let is_25a = db.dev.family == "GW5A-25A" || db.dev.family == GW5AT_60B;
        let only_25a = db.dev.family == "GW5A-25A";
        // 使っていない IO
        for loc in &db.dev.io_cfg {
            let (x, y, idx) = db.dev.io_loc_to_xy(loc)?;
            let Some(bn) = db.dev.loc_bank(x, y) else { continue };
            let bank = &self.banks[&bn];
            if bank.bels.iter().any(|b| b.x == x && b.y == y && b.idx == idx) {
                continue;
            }
            let mut av = HashSet::new();
            // GW5A-25A の公式ツールの使っていない IO: バンクの電圧の LVCMOS、DRIVE=8、HYSTERESIS=ON、入力バッファ（PADDI）なし
            let unused_25a = only_25a.then(|| lvcmos_of_vccio(bank.bank_vccio().unwrap())).flatten();
            // GW5AT-60B の SSTL・HSTL のバンクの使っていない IO の規格は、バンクの電圧の LVCMOS（公式ツール 1.9.12 の SSTL15 で比べた）
            let unused_60b = (db.dev.family == GW5AT_60B && bank.io_type().is_some_and(|t| t.starts_with("SSTL") || t.starts_with("HSTL")))
                .then(|| lvcmos_of_vccio(bank.bank_vccio().unwrap()))
                .flatten();
            let unused_io_type = unused_25a.or(unused_60b).unwrap_or(bank.io_type().unwrap());
            if self.series == Series::Gw5a {
                // `GW5A.get_unused_io_attrvals`
                let io_type = unused_io_type;
                let drive = if io_type == "LVCMOS10" { "4" } else { "8" };
                let mut attrs = vec![("OPENDRAIN", "OFF"), ("IO_TYPE", io_type), ("DRIVE", drive), ("DRIVE_LEVEL", drive)];
                // GW5AT-60B の公式ツール（1.9.12）の使っていない IO は DRIVE なし（UG225 の全ピンで比べた）
                if db.dev.family == GW5AT_60B {
                    attrs.retain(|(a, _)| !a.starts_with("DRIVE"));
                }
                // GW5AT-60B: Apicula の io_cfg には D10〜D14・PUDC_B などの機能がないので、パッケージのピンの機能を使う。
                // JTAG のピンは下で書く。DOUT は普通の使っていない IO と同じ（公式ツールと比べた）
                let fns = if db.dev.family == GW5AT_60B {
                    self.loc_funcs.get(loc).map(|v| v.as_slice()).unwrap_or(&[])
                } else {
                    db.dev.io_cfg_fns.get(loc).map(|v| v.as_slice()).unwrap_or(&[])
                };
                let has = |n: &str| fns.iter().any(|f| f == n);
                if db.dev.family == GW5AT_60B && ["TCK", "TDI", "TMS", "TDO"].iter().any(|f| has(f)) {
                    continue;
                }
                if db.dev.family != GW5AT_60B && (has("TDO") || has("DOUT")) {
                    attrs.extend([("TO", "INV"), ("ODMUX_1", "1"), ("PULLMODE", "UP")]);
                } else if has("RDWR") || has("RDWR_B") || has("PUDC_B") {
                    attrs.extend([("PADDI", "PADDI"), ("PULLMODE", "DOWN")]);
                } else if fns.iter().any(|f| f == "INITDLY0" || f == "INITDLY1" || f.strip_prefix('D').and_then(|n| n.parse::<u32>().ok()).is_some_and(|n| (if unused_25a.is_some() { 9 } else { 8 }..32).contains(&n) && f.len() == 3)) {
                    attrs.extend([("PADDI", "PADDI"), ("PULLMODE", "NONE")]);
                } else {
                    attrs.extend([("PADDI", "PADDI"), ("PULLMODE", "UP")]);
                }
                if unused_25a.is_some() {
                    attrs.retain(|(a, _)| *a != "PADDI");
                    attrs.push(("HYSTERESIS", "ON"));
                }
                if idx == "A" && self.hclk_pair_ios.contains(&(x, y)) {
                    attrs.push(("IOB_UNKNOWN67", "INCK_II"));
                }
                for (a, v) in attrs {
                    db.add_attr_val("IOB", "iob", a, v, &mut av)?;
                }
            }
            db.add_attr_val("IOB", "iob", "IO_TYPE", unused_io_type, &mut av)?;
            db.add_attr_val("IOB", "iob", "BANK_VCCIO", bank.bank_vccio().unwrap(), &mut av)?;
            let (fx, fy, b) = iob_fuses(db, x, y, &idx, &av)?;
            self.fuses.set(db, fx, fy, b);
        }
        // GW5AT-60B の JTAG のピン（右上の隅の 4 つのタイルの IOBA。パッケージでは IOR1A・IOR1B・IOR3A・IOR3B）。
        // 公式ツールは LVCMOS33・DRIVE=8・OPENDRAIN=OFF・入力バッファ（TDO は入力バッファなし）にする。GW_JTAG でパッドを
        // つなぐときは、この上に `jtag.pad_bits` を重ねる
        if db.dev.family == GW5AT_60B {
            let x = db.dev.cols() - 1;
            for (y, f) in [(0, "TCK"), (1, "TDI"), (2, "TMS"), (3, "TDO")] {
                if self.banks.values().any(|b| b.bels.iter().any(|b| b.x == x && b.y == y)) {
                    continue;
                }
                let mut av = HashSet::new();
                let mut attrs = vec![("IO_TYPE", "LVCMOS33"), ("DRIVE", "8"), ("OPENDRAIN", "OFF"), ("BANK_VCCIO", "3.3")];
                if f != "TDO" {
                    attrs.push(("PADDI", "PADDI"));
                }
                for (a, v) in attrs {
                    db.add_attr_val("IOB", "iob", a, v, &mut av)?;
                }
                let (fx, fy, b) = iob_fuses(db, x, y, "A", &av)?;
                self.fuses.set(db, fx, fy, b);
            }
        }

        // バンク
        for (&bn, bank) in &self.banks {
            let mut av = HashSet::new();
            for (a, v) in &bank.attrs {
                db.add_attr_val("IOB", "iob", a, v, &mut av)?;
            }
            // GW5A: VCCIO が 3.3 V より低いバンクは、補助電源（VCCX）の 3.3 V も書く（公式ツールと同じ。3.3 V のバンクには書かない）
            if self.series == Series::Gw5a && bank.bank_vccio().is_some_and(|v| v != "3.3") {
                db.add_attr_val("IOB", "iob", "IOBUF_VCCX", "3.3", &mut av)?;
            }
            // 差動の IO があれば、ほかの IO で決まる規格に、差動の規格を重ねる（公式ツールと同じ）
            if let Some(d) = &bank.diff {
                db.add_attr_val("IOB", "iob", "IO_TYPE", &d.io_type, &mut av)?;
                if d.terminated {
                    db.add_attr_val("IOB", "iob", "IO_BANK", "I50", &mut av)?;
                }
                if let Some(dr) = d.drive.as_deref().filter(|v| *v != "3.5") {
                    db.add_attr_val("IOB", "iob", "DIFFDRIVE", dr, &mut av)?;
                }
            }
            // SSTL・HSTL のバンク（出力だけのバンクも。DDR3 の SSTL15 で公式ツールと比べた）
            if matches!(bank.io_type(), Some("SSTL" | "HSTL")) {
                db.add_attr_val("IOB", "iob", "IO_BANK", "I50", &mut av)?;
            }
            // バンクのタイルの IO の表には、ここから下の属性は入れない（公式ツールと同じ）
            let av_io = av.clone();
            // GW5AT-60B の公式ツール（1.9.12）: IO を使うバンクは IOBUF_INR=10uA、SSTL・HSTL のバンクの規格は別名でなく
            // IO の規格の名前（SSTL33_I など）も書く（UG225 で比べた）
            if db.dev.family == GW5AT_60B && bank.bels.iter().any(|b| !b.vref_driver) {
                db.add_attr_val("IOB", "iob", "IOBUF_INR", "10uA", &mut av)?;
                if let Some(i) = bank.set_by.get("IO_TYPE")
                    && let Some(t) = bank.bels[*i].orig_io_type.as_ref().filter(|t| t.starts_with("SSTL") || t.starts_with("HSTL"))
                {
                    db.add_attr_val("IOB", "iob", "IO_TYPE", t, &mut av)?;
                }
            }
            // ピンから入れる基準電圧（USE_VREF_DRIVER）: 入れるピンがあるバンクと、使う入力があるバンク
            if bank.vref_driver {
                db.add_attr_val("IOB", "iob", "IO_TYPE", "VREF1_DRIVER", &mut av)?;
            }
            if bank.vref_load {
                db.add_attr_val("IOB", "iob", "VREF", "VREF1_LOAD", &mut av)?;
            }
            if bank.vref_driver || bank.vref_load {
                db.add_attr_val("IOB", "iob", "PADDI", "PADDI", &mut av)?;
            }
            let ttyp = db.dev.ttyp(bank.x, bank.y);
            let mut b = db.bank_fuses(ttyp, &av, "BANK", bn)?;
            b.extend(db.bank_io_fuses(ttyp, &av_io)?);
            self.fuses.set(db, bank.x, bank.y, b);
            // 同じバンクのほかのタイル（GW5A-25A のバンク 1・3）にも、そのタイルの表で書く（公式ツールと同じ。
            // バンク 1 の VCCIO・DIFFDRIVE は (91, 0) のタイルにある）
            for (x, y) in db.dev.all_bank_tiles(bn) {
                if (x, y) != (bank.x, bank.y) {
                    let b = db.bank_fuses(db.dev.ttyp(x, y), &av, "BANK", bn)?;
                    self.fuses.set(db, x, y, b);
                }
            }
        }

        // 使っている IO
        for bank in self.banks.values() {
            for bel in &bank.bels {
                // 基準電圧を入れるピン（公式ツールと同じく IO_TYPE=VREF1_DRIVER、入力バッファ、プルなし）
                if bel.vref_driver {
                    let mut av = HashSet::new();
                    db.add_attr_val("IOB", "iob", "IO_TYPE", "VREF1_DRIVER", &mut av)?;
                    db.add_attr_val("IOB", "iob", "PADDI", "PADDI", &mut av)?;
                    db.add_attr_val("IOB", "iob", "PULLMODE", "NONE", &mut av)?;
                    let (fx, fy, b) = iob_fuses(db, bel.x, bel.y, &bel.idx, &av)?;
                    self.fuses.set(db, fx, fy, b);
                    continue;
                }
                if let Some(dt) = &bel.diff_type {
                    let av = diff_io_attrvals(db, bel, dt, bank.bank_vccio().unwrap())?;
                    let (fx, fy, b) = iob_fuses(db, bel.x, bel.y, &bel.idx, &av)?;
                    self.fuses.set(db, fx, fy, b);
                    continue;
                }
                // 擬似差動の出力（SSTL15D の OBUF）は、公式ツールでは TBUF と同じ既定値（ODMUX=TRIMUX、ODMUX_1 なし）に
                // DIFFRESISTOR=OFF
                let pseudo_out = bel.pseudo_diff && bel.typ == "OBUF";
                let defaults: Vec<&(&str, &str)> = if is_25a && !bel.pseudo_diff {
                    match bel.typ.as_str() {
                        "IBUF" if db.dev.family == GW5AT_60B => GW5AT_60B_DEFAULT_IBUF_ATTRS.iter().collect(),
                        "IBUF" => GW5A_25A_DEFAULT_IBUF_ATTRS.iter().collect(),
                        "TBUF" => GW5A_25A_DEFAULT_TBUF_ATTRS.iter().collect(),
                        "IOBUF" => GW5A_25A_DEFAULT_IOBUF_ATTRS.iter().collect(),
                        _ => GW5A_25A_DEFAULT_OBUF_ATTRS.iter().collect(),
                    }
                } else if pseudo_out {
                    self.series.io_defaults("TBUF").chain(&[("DIFFRESISTOR", "OFF")]).collect()
                } else {
                    self.series.io_defaults(&bel.typ).collect()
                };
                let mut av = HashSet::new();
                let is_60b = db.dev.family == GW5AT_60B;
                let sstl = bel.orig_io_type.as_ref().is_some_and(|t| t.starts_with("SSTL") || t.starts_with("HSTL"));
                // GW5AT-60B の公式ツール（1.9.12）: 擬似差動の IOBUF（DDR3 の DQS）は、P 側に 100 Ω の差動の終端を付ける
                let diff_term = is_60b && bel.pseudo_diff && bel.typ == "IOBUF" && bel.idx == "A";
                for &&(a, v) in &defaults {
                    // GW1N の出力の SLEWRATE は、Gowin の公式ツールでは指定しても無視される（NOTE CT1146 "ignore SlewRate
                    // setting"。ヒューズは FAST のまま）。GW5AT-60B は、既定が SLOW で SSTL・HSTL の出力だけ FAST、CST の
                    // SLEW_RATE に従う（SSTL15 で比べた）
                    let v = if a == "SLEWRATE" && is_60b { if sstl && bel.is_output { "FAST" } else { "SLOW" } } else { v };
                    let v = if a == "DIFFRESISTOR" && diff_term { "ON" } else { v };
                    let ignore = bel.is_output && a == "SLEWRATE" && !is_60b;
                    let v = if ignore { v } else { bel.attrs.get(a).filter(|s| !s.is_empty()).map(|s| s.as_str()).unwrap_or(v) };
                    // OEN が GND（いつも出す）の TBUF は、公式ツールでは OBUF と同じく ODMUX_1 = 1（gowin_pack は UNKNOWN）
                    let v = if a == "ODMUX_1" && bel.oen.as_deref() == Some("GND") { "1" } else { v };
                    if a == "SINGLERESISTOR" && v != "OFF" && matches!(bel.typ.as_str(), "IBUF" | "IOBUF") {
                        db.add_attr_val("IOB", "iob", "DDR_DYNTERM", "ON", &mut av)?;
                    }
                    db.add_attr_val("IOB", "iob", a, v, &mut av)?;
                }
                let io_type = if bel.pseudo_diff {
                    bel.attrs.get("IO_TYPE").cloned().unwrap_or_else(|| DEFAULT_IO_TYPE.into())
                } else if db.dev.family == GW5AT_60B
                    && let Some(t) = bel.orig_io_type.as_ref().filter(|t| t.starts_with("SSTL") || t.starts_with("HSTL"))
                {
                    t.clone()
                } else if is_25a {
                    // GW5A-25A の公式ツールは、IO ごとの規格を書く（バンクに LVDS25 しか出力がなくても、LVCMOS33 の入力は LVCMOS33）
                    bel.attrs.get("IO_TYPE").cloned().unwrap_or_else(|| GW5A_25A_DEFAULT_IO_TYPE.into())
                } else if bel.is_output || bank.has_outputs || (self.series == Series::Gw5a && bel.typ == "IBUF") {
                    bank.io_type().unwrap().to_string()
                } else {
                    bel.attrs.get("IO_TYPE").cloned().unwrap_or_else(|| DEFAULT_IO_TYPE.into())
                };
                db.add_attr_val("IOB", "iob", "IO_TYPE", &io_type, &mut av)?;
                db.add_attr_val("IOB", "iob", "BANK_VCCIO", bank.bank_vccio().unwrap(), &mut av)?;
                if diff_term {
                    db.add_attr_val("IOB", "iob", "DIFF_RESISTOR_VALUE", "100", &mut av)?;
                }
                // GW5AT-60B の SSTL・HSTL の出力は、既定値の表に SLEWRATE がなくても FAST（CST の SLEW_RATE に従う）
                if is_60b && sstl && bel.is_output && !defaults.iter().any(|(a, _)| *a == "SLEWRATE") {
                    let v = bel.attrs.get("SLEWRATE").filter(|s| !s.is_empty()).map(|s| s.as_str()).unwrap_or("FAST");
                    db.add_attr_val("IOB", "iob", "SLEWRATE", v, &mut av)?;
                }
                // GW5AT-60B の公式ツールは、擬似差動の IO の P・N 両側に、このビット（attrids の名前は IOB_GW5_ADC_DYN_IN）を立てる
                if is_60b && bel.pseudo_diff {
                    db.add_attr_val("IOB", "iob", "IOB_GW5_ADC_DYN_IN", "ENABLE", &mut av)?;
                }
                // GW5A-25A の公式ツールは、入力のある IO にはいつも DISELMUX を書く
                if bel.hclk || (is_25a && matches!(bel.typ.as_str(), "IBUF" | "IOBUF")) {
                    db.add_attr_val("IOB", "iob", "IOB_UNKNOWN67", "DISELMUX", &mut av)?;
                }
                if bel.typ == "TBUF" && bel.oen.as_deref() == Some("INV") {
                    db.add_attr_val("IOB", "iob", "TRIMUX_PADDT", "INV", &mut av)?;
                }
                if bel.typ == "TBUF" && bel.oen.as_deref() == Some("IOLOGIC") {
                    db.add_attr_val("IOB", "iob", "TRI_MUX", "TMDDR", &mut av)?;
                }
                if bel.typ == "IOBUF" {
                    // OEN のつながりで決まる設定（`set_iobuf_attrs`）
                    let extra: &[(&str, &str)] = match bel.oen.as_deref() {
                        // gowin_pack は ODMUX_1 = UNKNOWN だが、公式ツールは 1（上の TBUF と同じ）
                        Some("GND") => &[("TRIMUX_PADDT", "SIG"), ("ODMUX_1", "1")],
                        Some("VCC") => &[("TRIMUX_PADDT", "SIG"), ("ODMUX_1", "0")],
                        // 反転の LUT を吸収した OEN（公式ツールと同じ。IO ロジックの TSMUX_TS=INV と同じヒューズ）
                        Some("INV") => &[("TRIMUX_PADDT", "INV"), ("ODMUX_1", "UNKNOWN"), ("TO", "SIG")],
                        // OSER の TX（IO ロジックの Q1）から（公式ツールの DDR3 の DQ・DQS と同じ）
                        Some("IOLOGIC") => &[("TRI_MUX", "TMDDR")],
                        Some(_) => &[("TRIMUX_PADDT", "SIG"), ("ODMUX_1", "UNKNOWN"), ("TO", "SIG")],
                        None => &[("ODMUX_1", "1")],
                    };
                    for &(a, v) in extra {
                        db.add_attr_val("IOB", "iob", a, v, &mut av)?;
                    }
                }
                let (fx, fy, b) = iob_fuses(db, bel.x, bel.y, &bel.idx, &av)?;
                self.fuses.set(db, fx, fy, b);
            }
        }

        // 兼用ピン: 普通の IO に使う種類だけ <種類>_AS_GPIO = YES（gowin_pack の --sspi_as_gpio などと同じ）
        let mut av = HashSet::new();
        // GW5A-25A は SSPI を常に GPIO にする（`GW5A_25A.get_pins_attr_vals`）
        if self.series == Series::Gw5a && !gpio_pins.iter().any(|g| g == "SSPI") {
            db.add_attr_val("CFG", "cfg", "SSPI_AS_GPIO", "YES", &mut av)?;
        }
        for g in gpio_pins {
            // CPU は GW5A-25A・GW5AT-60B では CPU_AS_GPIO_25（`GW5AT_60B.get_pins_attr_vals`）
            let a = if g == "CPU" && self.series == Series::Gw5a { "CPU_AS_GPIO_25".to_string() } else { format!("{g}_AS_GPIO") };
            db.add_attr_val("CFG", "cfg", &a, "YES", &mut av)?;
        }
        for x in 0..db.dev.cols() {
            for y in 0..db.dev.rows() {
                let ttyp = db.dev.ttyp(x, y);
                if self.cfg_ttypes().contains(&ttyp) {
                    let b = db.shortval_fuses(ttyp, &av, "CFG")?;
                    self.fuses.set(db, x, y, b);
                }
            }
        }
        Ok(())
    }
}


const ELVDS_OBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "0"),
    ("PULLMODE", "NONE"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "8"),
    ("HYSTERESIS", "NA"),
    ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("DDR_DYNTERM", "NA"),
    ("TO", "INV"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("OPENDRAIN", "OFF"),
    ("DIFFRESISTOR", "OFF"),
];
const TLVDS_OBUF_ATTRS: &[(&str, &str)] = &[
    ("ODMUX_1", "UNKNOWN"),
    ("PULLMODE", "NONE"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "0"),
    ("HYSTERESIS", "NA"),
    ("CLAMP", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "NA"),
    ("DDR_DYNTERM", "NA"),
    ("TO", "INV"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("OPENDRAIN", "OFF"),
];
const TLVDS_IOBUF_ATTRS: &[(&str, &str)] = &[
    ("PULLMODE", "NONE"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "0"),
    ("HYSTERESIS", "NA"),
    ("CLAMP", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("DDR_DYNTERM", "NA"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("PADDI", "PADDI"),
    ("OPENDRAIN", "OFF"),
];
const ELVDS_IOBUF_ATTRS: &[(&str, &str)] = &[
    ("SLEWRATE", "FAST"),
    ("DRIVE", "UNKNOWN"),
    ("HYSTERESIS", "NA"),
    ("CLAMP", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("DDR_DYNTERM", "NA"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("PADDI", "PADDI"),
    ("OPENDRAIN", "OFF"),
];
const ELVDS_IBUF_ATTRS: &[(&str, &str)] = &[
    ("PADDI", "PADDI"),
    ("HYSTERESIS", "NA"),
    ("SLEWRATE", "SLOW"),
    ("ODMUX_1", "UNKNOWN"),
    ("DRIVE", "0"),
    ("CLAMP", "OFF"),
    ("OPENDRAIN", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("VREF", "OFF"),
    ("LVDS_OUT", "OFF"),
];
const TLVDS_IBUF_ATTRS: &[(&str, &str)] = &[
    ("PADDI", "PADDI"),
    ("HYSTERESIS", "NA"),
    ("SLEWRATE", "SLOW"),
    ("ODMUX_1", "UNKNOWN"),
    ("PULLMODE", "NONE"),
    ("DRIVE", "0"),
    ("CLAMP", "OFF"),
    ("OPENDRAIN", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("VREF", "OFF"),
    ("LVDS_OUT", "OFF"),
];

/// 差動 IO の 1 ピンの属性値（`process_ELVDS_OBUF` など）。入力の設定は Gowin の公式ツールに合わせてあり、gowin_pack とは違う。
/// IOB のヒューズ（`get_iob_fuses`）。GW5A 系は A・B のヒューズが別のタイルにある（bel の `fuse_cell_offset`）。
fn iob_fuses(db: &ChipDb, x: usize, y: usize, idx: &str, av: &HashSet<i64>) -> Result<(usize, usize, HashSet<Coord>)> {
    let (mut x, mut y, mut idx) = (x, y, idx.to_string());
    if let Some((dr, dc)) = db.dev.tile(x, y).bels.get(&format!("IOB{idx}")).and_then(|b| b.fuse_cell_offset) {
        x = (x as i64 + dc) as usize;
        y = (y as i64 + dr) as usize;
    }
    // GW5A-25A の X91Y2 の B は A の表を使う（gowin_pack と同じ）
    if db.dev.family == "GW5A-25A" && (x, y, idx.as_str()) == (91, 2, "B") {
        idx = "A".into();
    }
    let b = db.longval_fuses(db.dev.ttyp(x, y), av, &format!("IOB{idx}"))?;
    Ok((x, y, b))
}

fn diff_io_attrvals(db: &ChipDb, bel: &IoBel, dt: &str, bank_vccio: &str) -> Result<HashSet<i64>> {
    let (defaults, force, default_io_type): (&[(&str, &str)], &[(&str, &str)], &str) = match dt {
        "ELVDS_OBUF" => (ELVDS_OBUF_ATTRS, &[], "LVDS25E"),
        "TLVDS_OBUF" => (TLVDS_OBUF_ATTRS, &[("DRIVE", "0")], "LVDS25"),
        "ELVDS_IBUF" => (ELVDS_IBUF_ATTRS, &[], "LVDS25E"),
        "TLVDS_IBUF" => (TLVDS_IBUF_ATTRS, &[], "LVDS25"),
        "ELVDS_IOBUF" => (ELVDS_IOBUF_ATTRS, &[], "LVDS25E"),
        "TLVDS_IOBUF" => (TLVDS_IOBUF_ATTRS, &[("DRIVE", "0")], "LVDS25"),
        _ => bail!("差動 IO {dt} は未対応"),
    };
    let mut av = HashSet::new();
    let tlvds_iobuf_25a = dt == "TLVDS_IOBUF" && db.dev.family == "GW5A-25A";
    let io_type = bel.attrs.get("IO_TYPE").map(|s| s.as_str()).unwrap_or(default_io_type);
    for &(a, v) in defaults {
        if force.iter().any(|(f, _)| *f == a) {
            continue;
        }
        // 差動入力の N 側には DRIVE を入れない（gowin_pack は P 側と同じ 0）
        if a == "DRIVE" && dt.ends_with("IBUF") && bel.idx == "B" {
            continue;
        }
        // エミュレーションの LVDS の駆動の既定は、Gowin の公式ツールでは BLVDS25E・MLVDS25E・LVPECL33E が 16、
        // ほか（LVDS25E・RSDS25E・LVCMOSxxD）は 8
        let v = if dt == "ELVDS_OBUF" && a == "DRIVE" && matches!(io_type, "BLVDS_E" | "MLVDS_E" | "LVPECL33E") { "16" } else { v };
        let v = bel.attrs.get(a).filter(|s| !s.is_empty()).map(|s| s.as_str()).unwrap_or(v);
        // GW5A-25A の TLVDS_IOBUF は、公式ツールでは P 側にチップ内の終端（100 Ω）を入れる（gowin_pack は入れない）
        let v = if a == "DIFFRESISTOR" && tlvds_iobuf_25a && bel.idx == "A" && !bel.attrs.contains_key(a) { "ON" } else { v };
        db.add_attr_val("IOB", "iob", a, v, &mut av)?;
    }
    if dt == "TLVDS_OBUF" && db.dev.family == "GW5A-25A" {
        // 公式ツールと同じ: P・N の両方に IOB_UNKNOWN51 = TRIMUX と IOB_GW5_ADC_DYN_IN = ENABLE、N 側も LVDS_OUT = ON
        db.add_attr_val("IOB", "iob", "IOB_UNKNOWN51", "TRIMUX", &mut av)?;
        db.add_attr_val("IOB", "iob", "IOB_GW5_ADC_DYN_IN", "ENABLE", &mut av)?;
        if bel.idx == "B" {
            db.add_attr_val("IOB", "iob", "LVDS_OUT", "ON", &mut av)?;
        }
    }
    if tlvds_iobuf_25a {
        // 公式ツールは P・N の両方に IOB_UNKNOWN51 = TRIMUX と IOB_GW5_ADC_DYN_IN = ENABLE を入れる（ないと実機で
        // 入力が読めない。DisplayPort の AUX で確かめた）
        db.add_attr_val("IOB", "iob", "IOB_UNKNOWN51", "TRIMUX", &mut av)?;
        db.add_attr_val("IOB", "iob", "IOB_GW5_ADC_DYN_IN", "ENABLE", &mut av)?;
        // 公式ツールと同じ（小さい設計を公式ツールに通して合わせた）: P 側は終端の値 100、N 側も LVDS_OUT = ON
        if bel.idx == "A" && bel.attrs.get("DIFFRESISTOR").is_none_or(|v| v == "ON") {
            db.add_attr_val("IOB", "iob", "DIFF_RESISTOR_VALUE", "100", &mut av)?;
        } else if bel.idx == "B" {
            db.add_attr_val("IOB", "iob", "LVDS_OUT", "ON", &mut av)?;
        }
    }
    for &(a, v) in force {
        db.add_attr_val("IOB", "iob", a, v, &mut av)?;
    }
    // エミュレーションの LVDS の出力は、Gowin の公式ツールでは規格によらず IO_TYPE=LVCMOS_D になる
    // （LVDS25E・RSDS25E・BLVDS25E・MLVDS25E・LVPECL33E・LVCMOSxxD で確かめた。電圧と駆動だけが違う）
    let fuse_io_type = if matches!(dt, "ELVDS_OBUF" | "ELVDS_IOBUF") { "LVCMOS_D" } else { io_type };
    db.add_attr_val("IOB", "iob", "IO_TYPE", fuse_io_type, &mut av)?;
    let is_out = dt.ends_with("OBUF");
    if is_out {
        // 出力の BANK_VCCIO は IO 規格の電圧（gowin_pack は 1.2 V に固定する）
        let v = match bel.attrs.get("IO_TYPE") {
            Some(_) => bel.io_type_vccio,
            None => vcc_io(default_io_type),
        };
        let v = v.ok_or_else(|| anyhow!("IO 規格 {io_type} の VCCIO が不明"))?;
        db.add_attr_val("IOB", "iob", "BANK_VCCIO", v, &mut av)?;
    }
    match dt {
        "TLVDS_OBUF" | "TLVDS_IOBUF" if bel.idx == "A" => db.add_attr_val("IOB", "iob", "LVDS_OUT", "ON", &mut av)?,
        "ELVDS_IBUF" => {
            // PULL_MODE の指定は P 側だけに効く（gowin_pack は指定を見ない）
            let pull = bel.attrs.get("PULLMODE").map_or("UP", |s| s.as_str());
            db.add_attr_val("IOB", "iob", "PULLMODE", if bel.idx == "A" { pull } else { "NONE" }, &mut av)?;
            if bel.idx == "A" {
                db.add_attr_val("IOB", "iob", "BANK_VCCIO", bank_vccio, &mut av)?;
            }
        }
        _ => {}
    }
    if dt.ends_with("IOBUF") {
        // OEN のつながりで決まる設定（`set_iobuf_attrs`。N 側は P 側のつながり）
        let extra: &[(&str, &str)] = match bel.oen.as_deref() {
            Some("VCC") => &[("TRIMUX_PADDT", "SIG"), ("ODMUX_1", "0")],
            _ => &[("TRIMUX_PADDT", "SIG"), ("ODMUX_1", "UNKNOWN")],
        };
        for &(a, v) in extra {
            db.add_attr_val("IOB", "iob", a, v, &mut av)?;
        }
    }
    Ok(av)
}


/// ネットリストの JSON からビットストリーム（`.fs` の文字列）まで。
pub fn generate(db: &ChipDb, pnr_json: &serde_json::Value) -> Result<String> {
    let pnr = PnrNetlist::parse(pnr_json)?;
    let f = pack(db, &pnr)?;
    if Series::of(&db.dev.family)? == Series::Gw5a {
        // GW5A 系は転置したビットマップを書く（`Bitstream_GW5A.write`）
        let t: Vec<Vec<u8>> = (0..f.bits[0].len()).map(|c| f.bits.iter().map(|r| r[c]).collect()).collect();
        // SerDes の CSR（上位モジュールの属性 GOWIN_SERDES_CSR に CSR ファイルの中身）
        let mut hdr = db.dev.cmd_hdr.clone();
        if let Some(csr) = pnr_json["modules"].as_object().into_iter().flat_map(|m| m.values()).find_map(|m| m["attributes"]["GOWIN_SERDES_CSR"].as_str()) {
            bitstream::insert_serdes_csr(&mut hdr, &bitstream::parse_serdes_csr(csr)?)?;
        }
        return Ok(bitstream::write_fs_gw5a(&t, &hdr, &db.dev.cmd_ftr, 0, &f.slots, &f.bsram_init, &f.bsram_cols));
    }
    Ok(write_fs(&f.bits, &f.bsram_init, &db.dev.cmd_hdr, &db.dev.cmd_ftr, 0))
}

#[cfg(test)]
mod hclk_twin_tests {
    use super::*;

    /// GW5A-25A の左の HCLK_MUX_BETA22 は X0Y0 と X0Y1 にヒューズが分かれる。L2HCLK22 を選ぶには両方が要る。
    /// インストール済みの Apicula があるときだけ。
    #[test]
    fn gw5a25_beta22_split() {
        let Ok(dir) = gowin_chipdb::find_apycula_dir() else {
            eprintln!("Apicula が無いので省略");
            return;
        };
        let db = ChipDb::load(&dir, "GW5A-25A").unwrap();
        let twins = hclk_twins(&db);
        assert_eq!(twins.get(&(0, 0, "HCLK_MUX_BETA22".to_string())), Some(&vec![(1, 0)]));
        let x0y1 = &db.dev.hclk_pips[&(1, 0)]["HCLK_MUX_BETA22"];
        assert!(x0y1["L2HCLK22"].contains(&(10, 4)));
        // 1 つのタイルにしか載っていない MUX は対象外
        assert!(!twins.contains_key(&(1, 0, "HCLK_MUX_BETA21".to_string())));
    }
}

#[cfg(test)]
mod pseudo_diff_tests {
    use super::pseudo_diff_base;

    #[test]
    fn base_names() {
        assert_eq!(pseudo_diff_base("SSTL_D"), "SSTL");
        assert_eq!(pseudo_diff_base("SSTL15D_I"), "SSTL15_I");
        assert_eq!(pseudo_diff_base("HSTL18D_II"), "HSTL18_II");
        assert_eq!(pseudo_diff_base("SSTL15D"), "SSTL15");
        assert_eq!(pseudo_diff_base("SSTL15_I"), "SSTL15_I");
        assert_eq!(pseudo_diff_base("LVDS25"), "LVDS25");
    }
}
