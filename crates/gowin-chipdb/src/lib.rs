//! Apicula のチップ DB を読む。
//!
//! DB は同梱せず、利用者の環境にインストールされた Apicula（PyPI の `apycula`）から実行時に読む
//! （doc/apicula-and-vendor-data.md）。読むのは次の 2 つ。
//! - `<apycula>/<family>.msgpack.xz`: msgspec で書かれたデバイス記述（`chipdb.py` の `Device`）
//! - `<apycula>/attrids.py`: 属性名・値名から番号への表（単純な辞書リテラルだけのファイル）
//!
//! 読み込むのは、ビットストリーム生成と配置配線に必要な部分だけ。

#![allow(clippy::needless_range_loop, clippy::type_complexity)]

pub mod arch;
pub mod fasthash;
pub mod lw;
mod attrids;
mod aux;
mod msgpack;

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, anyhow, bail};

pub use attrids::AttrIds;

/// タイル内のビット位置（行, 列）。
pub type Coord = (u16, u16);

/// 機能の組（`logicinfo` の番号の並び）→ ヒューズの表。キーの 0 は「以降なし」、負数は「その機能が無いこと」。
pub type FeatureTable = Vec<(Vec<i64>, Vec<Coord>)>;

/// `dest → src → ヒューズ`。
pub type PipTable = HashMap<String, HashMap<String, Vec<Coord>>>;

/// `dest → [(この src のどれにもつながらないとき, 立てるヒューズ)]`。
pub type AloneTable = HashMap<String, Vec<(HashSet<String>, Vec<Coord>)>>;

#[derive(Debug, Default)]
pub struct Bel {
    /// LUT の真理値表の各ビット → ヒューズ（ビットが 0 のときに立てる）。
    pub flags: HashMap<i64, Vec<Coord>>,
    /// 排他的なモード → ヒューズ（ALU のモードなど）。
    pub modes: HashMap<String, Vec<Coord>>,
    /// ポート名 → ワイヤ名（IO などでは複数のこともあるので先頭だけ持つ）。
    pub portmap: HashMap<String, String>,
    /// 差動 IO に使えるか、真の LVDS か、P 側か（IOB だけ）。
    pub is_diff: bool,
    pub is_true_lvds: bool,
    pub is_diff_p: bool,
    /// ヒューズを置くタイルのずれ（行, 列）。GW5A 系の IOB。
    pub fuse_cell_offset: Option<(i64, i64)>,
}

#[derive(Debug, Default)]
pub struct Tile {
    pub width: usize,
    pub height: usize,
    pub ttyp: u32,
    pub pips: PipTable,
    pub clock_pips: PipTable,
    pub alonenode: AloneTable,
    pub alonenode_6: AloneTable,
    pub bels: HashMap<String, Bel>,
}

/// 縦の長配線の 1 区間（`Device.segments`）。
#[derive(Debug, Clone)]
pub struct Segment {
    pub x: usize,
    pub idx: usize,
    pub min_x: usize,
    pub min_y: usize,
    pub max_x: usize,
    pub max_y: usize,
    pub top_row: usize,
    pub bottom_row: usize,
    pub top_wire: String,
    pub bottom_wire: String,
}

#[derive(Debug, Default)]
pub struct Device {
    pub family: String,
    /// `grid[row][col]` = タイル種別。
    pub grid: Vec<Vec<u32>>,
    pub tiles: HashMap<u32, Tile>,
    /// `IOT2A` などのピン名 → バンク番号。
    pub pin_bank: HashMap<String, i64>,
    pub cmd_hdr: Vec<Vec<u8>>,
    pub cmd_ftr: Vec<Vec<u8>>,
    /// 表名 → (属性番号, 値番号) → 機能番号。
    pub logicinfo: HashMap<String, HashMap<(i64, i64), i64>>,
    /// タイル種別 → 表名 → 機能の対 → ヒューズ。
    pub shortval: HashMap<u32, HashMap<String, FeatureTable>>,
    /// タイル種別 → 表名 → 機能の 16 組 → ヒューズ。
    pub longval: HashMap<u32, HashMap<String, FeatureTable>>,
    /// `longfuses`（DCS6・DCS7 など。longval とは別の表）。
    pub longfuses: HashMap<u32, HashMap<String, FeatureTable>>,
    /// タイル種別 → 常に立てるヒューズ。
    pub const_fuses: HashMap<u32, Vec<Coord>>,
    /// (row, col) → HCLK の PIP（位置に依存するのでタイル種別とは別）。
    pub hclk_pips: HashMap<(u32, u32), PipTable>,
    /// 全 IO の位置名（`IOT2A` など）。未使用 IO の設定に使う。
    pub io_cfg: Vec<String>,
    /// 兼用ピンの機能（`io_cfg` の値）。
    pub io_cfg_fns: HashMap<String, Vec<String>>,
    /// GW5A 系の PLLA の追加スロットの番号（`extra_func[(row, col)]['pll']['slot_idx']`）。
    pub pll_slots: HashMap<(u32, u32), u8>,
    /// GW5A 系の PLLA の場所とピン（`extra_func[(row, col)]['pll']` の inputs・outputs）。(row, col) の順に並べる。
    pub plla: Vec<Plla>,
    /// GW5A 系の CLKDIV（`extra_func[(row, col)]['clkdiv']`）。(row, col, 番号) の順に並べる。
    pub clkdiv5a: Vec<Clkdiv5a>,
    /// GW5A 系の CLKDIV2（GW5AT-60B だけ。本ツールの補助データ）。(row, col, 番号) の順に並べる。
    pub clkdiv2_5a: Vec<Clkdiv5a>,
    /// クロックの切り替え器 DCS（`extra_func[(row, col)]['dcs']`）。(row, col, 番号) の順に並べる。
    pub dcs: Vec<Dcs>,
    /// 内蔵発振器の BEL (row, col, 種類)（`extra_func[(row, col)]['osc']['type']`。GW5A 系は `OSCA`）。
    pub osc: Option<(u32, u32, String)>,
    /// GW5A 系の IO の位置 (row, col) → その IO ロジックの FCLK に届く HCLK の番号（`io2hclk`）。
    pub io2hclk: HashMap<(u32, u32), u8>,
    /// 公式ツールの PLL の場所の名前（`PLL_T[0]` など。CST の INS_LOC で使う）→ (row, col)。GW5AT-60B だけ
    pub plla_names: HashMap<String, (u32, u32)>,
    /// 角のタイルをどの辺の IO として扱うか。
    pub corner_tiles_io: HashMap<(u32, u32), String>,
    /// 常につながっているワイヤの組（グローバルクロックなど）。(名前, [(row, col, wire)])
    pub nodes: Vec<(String, Vec<(u32, u32, String)>)>,
    /// 機能 → タイル種別（'C' = 論理、'M' = SSRAM、'I' = IO など）。
    pub tile_types: HashMap<String, Vec<u32>>,
    pub chip_flags: Vec<String>,
    /// ワイヤ名 → 遅延の種類。
    pub wire_delay: HashMap<String, String>,
    /// 速度グレード → 群（`lut`、`wire` など）→ 項目 → 値。遅延は [FF, FR, RR, RF]（ns）、`X0FanNum` などは要素 1 個。
    pub timing: HashMap<String, HashMap<String, HashMap<String, Vec<f64>>>>,
    /// 型番 → (パッケージ, 品種, 速度グレード)。
    pub packages: HashMap<String, (String, String, String)>,
    /// 品種 → パッケージ → ピン番号 → IO の位置名（`IOR17A` など）。
    pub pinout: HashMap<String, HashMap<String, HashMap<String, String>>>,
    /// (品種, パッケージ, ピン番号) → 兼用の機能（`SI`・`D2`・`READY` など）。
    pub pin_funcs: HashMap<(String, String, String), Vec<String>>,
    /// 分割された縦の長配線（クロック列）。
    pub segments: Vec<Segment>,
    /// GSR の入力ワイヤ ((row, col), wire)。
    /// PLL が使えないタイル (row, col)（`extra_func` の `disabled`）。
    pub disabled_pll: Vec<(u32, u32)>,
    /// BSRAM のある行（昇順）。BSRAM の初期値の領域はこの順に 256 行ずつ並ぶ。
    pub simplio_rows: Vec<usize>,
    pub gsr_wire: Option<((u32, u32), String)>,
    /// ユーザー回路から JTAG を使うセル（`GW_JTAG`）。
    pub jtag: Option<Jtag>,
    /// タイル列・行の先頭のビット位置（`fuse_bitmap` の配置）。
    pub row_offset: Vec<usize>,
    pub col_offset: Vec<usize>,
    /// タイルごとの先頭のビット位置（行, 列）、`[y][x]`。GW5AT-60B のように幅・高さ 0 のタイル（左上の空き領域）が
    /// あると列ごと・行ごとの表では表せない（`fuse_bitmap_holes`）。
    pub tile_origin: Vec<Vec<(usize, usize)>>,
    /// ビットストリーム全体の（行数, 列数）。
    pub bitmap_size: (usize, usize),
    /// 空き領域の右端の列（GW5AT-60B の `empty_cell_col`）。
    pub empty_cell_col: Option<usize>,
    /// 空き領域の下端の行（`empty_cell_row`）。
    pub empty_cell_row: Option<usize>,
    /// SerDes の GTR12 のセル（GW5AT-60B の `GTR12_QUADA`・`GTR12_UPARA`。本ツールの補助データ）。
    pub gtr: Vec<Gtr>,
}

/// SerDes のハードブロックのセル（`GTR12_QUADA`・`GTR12_UPARA`）。場所は 1 か所で、ピンは周りのタイルのワイヤにつながる。
#[derive(Clone, Debug)]
pub struct Gtr {
    /// セルの種類（BEL の名前も同じ）。
    pub typ: String,
    /// BEL を置くタイル（ピンはほかのタイルにもある）。
    pub row: u32,
    pub col: u32,
    /// ピン名（バスは `PORT[i]`）→ (row, col, wire)。
    pub inputs: Vec<(String, (u32, u32, String))>,
    pub outputs: Vec<(String, (u32, u32, String))>,
    /// 中でじかにつながっていて配線しないピン（相手のセルの同じネットのピンと組で使う）。
    pub internal: Vec<String>,
}

/// GW5A 系の CLKDIV の BEL（`CLKDIV_{idx}`）。入力 HCLKIN は HCLK の線 `HCLK_MUX_ALPHA{hclk}{idx}` からだけ入る。
#[derive(Clone, Debug)]
pub struct Clkdiv5a {
    pub row: u32,
    pub col: u32,
    /// HCLK の番号（辺ごと）。
    pub hclk: u8,
    pub idx: u8,
    /// ピン → タイルのワイヤ名（HCLKIN・RESETN・CALIB・CLKOUT）。
    pub pins: Vec<(String, String)>,
}

/// DCS の BEL（`DCS{idx}`）。1 個が 1 つの象限のスパイン 1 本（SPINE6・7・14・15・22・23・30・31）を駆動する。
#[derive(Clone, Debug)]
pub struct Dcs {
    pub row: u32,
    pub col: u32,
    pub idx: u8,
    /// 出力のスパインのワイヤ。
    pub clkout: String,
    /// CLK0〜3 の入力のワイヤ。
    pub clk: Vec<String>,
    /// CLKSEL0〜3 の入力のワイヤ。
    pub clksel: Vec<String>,
    pub selforce: String,
}

impl Dcs {
    /// 象限の番号（gowin_pack の dcs_spine2quadrant_idx。1〜4）と、ヒューズの表の名前（DCS6・DCS7）。
    pub fn quadrant(&self) -> Option<(u8, &'static str)> {
        let n: u32 = self.clkout.strip_prefix("SPINE")?.parse().ok()?;
        let q = (n / 8 + 1) as u8;
        match n % 8 {
            6 => Some((q, "DCS6")),
            7 => Some((q, "DCS7")),
            _ => None,
        }
    }
}

/// GW5A 系の PLLA の BEL。
#[derive(Clone, Debug)]
pub struct Plla {
    pub row: u32,
    pub col: u32,
    /// ポート名 → タイルのワイヤ名。
    pub inputs: Vec<(String, String)>,
    pub outputs: Vec<(String, String)>,
    /// 本ツールの補助データで足した場所（GW5AT-60B の、Apicula にない 5 つ）。INS_LOC がなければ DB の場所の後に使う
    pub aux: bool,
}

/// `GW_JTAG` のセル。JTAG の 4 本のピンは専用で、パッドのポートはワイヤを持たない。
#[derive(Clone, Debug)]
pub struct Jtag {
    pub row: u32,
    pub col: u32,
    /// ポート名 → (行, 列, ワイヤ名)（パッドのポートと `pause_dr_o` を除く）。GW1N・GW2A はセルのタイル、
    /// GW5AT-60B は 2 つのタイルにまたがる。
    pub inputs: Vec<(String, (u32, u32, String))>,
    pub outputs: Vec<(String, (u32, u32, String))>,
    /// JTAG のピンの IO の位置名（`IOL11A` など）。Gowin EDA は GW_JTAG を使うと、これらを IBUF（TMS・TCK・TDI）と
    /// OBUF（TDO）にする（OBUF の入力は配線しない）。
    pub pads: Vec<(String, String)>,
    /// GW5AT-60B: JTAG のピンからファブリックへのワイヤ（パッドのポート名 → (行, 列, ワイヤ名)）。パッドを GW_JTAG と
    /// ロジックの両方につないだとき、ロジックはここから受ける。BEL のピンの名前は `tck_pad_fabric` など（`_i` を `_fabric` に）。
    pub taps: Vec<(String, (u32, u32, String))>,
    /// CFG の `JTAG_ER1`・`JTAG_ER2` のタイル（行, 列）。
    pub cfg: (u32, u32),
    /// GW5AT-60B: パッドのポートを IBUF・OBUF につないだときに Gowin EDA が立てる、JTAG のピンの IO のビット
    /// （行, 列, タイルの中の行, 列, 値）。Apicula の DB に IOB のないピン（TDI の R13、TDO の U13）があるので、ビットのまま持つ。
    pub pad_bits: Vec<(u32, u32, u32, u32, u8)>,
}

/// GW_JTAG のパッドからファブリックへの BEL のピンの名前（`tck_pad_i` → `tck_pad_fabric`）。
pub fn jtag_tap_pin(pad: &str) -> String {
    format!("{}_fabric", pad.trim_end_matches("_i"))
}

impl Device {
    pub fn rows(&self) -> usize {
        self.grid.len()
    }
    pub fn cols(&self) -> usize {
        self.grid[0].len()
    }
    pub fn ttyp(&self, x: usize, y: usize) -> u32 {
        self.grid[y][x]
    }
    /// SSRAM（RAM16SDP4）を置ける M タイルの数。GW1NS-4 などには M タイルがない。
    pub fn ssram_tiles(&self) -> usize {
        let m = self.tile_types.get("M").map_or(&[][..], |v| v.as_slice());
        self.grid.iter().flatten().filter(|t| m.contains(t)).count()
    }
    /// GW5A 系の DSP のタイル（MULTALU27X18 の BEL がある D5A）の数。GW5A-25A は 28。
    pub fn dsp5a_tiles(&self) -> usize {
        let d = self.tile_types.get("D5A").map_or(&[][..], |v| v.as_slice());
        self.grid.iter().flatten().filter(|t| d.contains(t) && self.tiles[t].bels.contains_key("MULTALU27X1800")).count()
    }
    /// (x = 列, y = 行) のタイル。
    pub fn tile(&self, x: usize, y: usize) -> &Tile {
        &self.tiles[&self.grid[y][x]]
    }
    /// FF の D を SEL から取れる（CLS0〜2 に `REG0_SD = 0`・`REG1_SD = 0` のヒューズがある）タイル種別。
    /// 属性の番号は Apicula の attrids（cls_attrids の REG0_SD = 11・REG1_SD = 12、cls_attrvals の "0" = 1）。
    /// GW1N にもヒューズはあるが、公式ツールは使わない（Tang Nano 9K の設計 2 個で 0 か所）ので GW2A だけにする。
    pub fn ff_sel_ttypes(&self) -> HashSet<u32> {
        if !self.family.starts_with("GW2A") {
            return Default::default();
        }
        let Some(li) = self.logicinfo.get("SLICE") else { return Default::default() };
        let codes: Vec<i64> = [(11, 1), (12, 1)].iter().filter_map(|k| li.get(k).copied()).filter(|&c| c != 0).collect();
        if codes.len() != 2 {
            return Default::default();
        }
        self.shortval
            .iter()
            .filter(|(_, t)| {
                (0..3).all(|i| {
                    t.get(&format!("CLS{i}"))
                        .is_some_and(|tab| codes.iter().all(|c| tab.iter().any(|(k, f)| k.contains(c) && !f.is_empty())))
                })
            })
            .map(|(&ty, _)| ty)
            .collect()
    }

    /// ビットストリーム全体の行数・列数。
    pub fn height(&self) -> usize {
        self.bitmap_size.0
    }
    pub fn width(&self) -> usize {
        self.bitmap_size.1
    }

    /// バンク番号 → バンクのヒューズを持つタイルの (x, y)。`BANKn` という BEL を持つタイルを走査する
    /// （同じ番号が複数あれば後勝ち。`chipdb.Device.bank_tiles` と同じ）。
    /// バンク番号 → `BANKn` という BEL を持つタイルのすべて（GW5A-25A のバンク 1・3 は 2 タイル。公式ツールは両方に書く）。
    pub fn all_bank_tiles(&self, bank: i64) -> Vec<(usize, usize)> {
        let name = format!("BANK{bank}");
        let mut res = Vec::new();
        for row in 0..self.rows() {
            for col in 0..self.cols() {
                if self.tile(col, row).bels.contains_key(&name) {
                    res.push((col, row));
                }
            }
        }
        res
    }

    pub fn bank_tiles(&self) -> Vec<(i64, (usize, usize))> {
        let mut res: Vec<(i64, (usize, usize))> = Vec::new();
        for row in 0..self.rows() {
            for col in 0..self.cols() {
                let mut names: Vec<&String> = self.tile(col, row).bels.keys().collect();
                names.sort();
                for b in names {
                    if let Some(n) = b.strip_prefix("BANK")
                        && let Ok(n) = n.parse::<i64>()
                    {
                        match res.iter_mut().find(|(k, _)| *k == n) {
                            Some(e) => e.1 = (col, row),
                            None => res.push((n, (col, row))),
                        }
                    }
                }
            }
        }
        res
    }

    /// 位置 (row, col) の IO のピン名（`IOT3` など、A/B なし）。`chipdb.rc2tbrl_0` と同じ。
    pub fn loc_pin_name(&self, row: usize, col: usize) -> String {
        let edge = match self.corner_tiles_io.get(&(row as u32, col as u32)) {
            Some(e) => e.clone(),
            None => {
                if row == 0 {
                    "T".into()
                } else if row == self.rows() - 1 {
                    "B".into()
                } else if col == 0 {
                    "L".into()
                } else if col == self.cols() - 1 {
                    "R".into()
                } else {
                    String::new()
                }
            }
        };
        let idx = if edge == "T" || edge == "B" { col + 1 } else { row + 1 };
        format!("IO{edge}{idx}")
    }

    /// 位置 (x, y) の IO のバンク。IO でなければ `None`。
    pub fn loc_bank(&self, x: usize, y: usize) -> Option<i64> {
        let name = self.loc_pin_name(y, x);
        self.pin_bank.get(&format!("{name}A")).or_else(|| self.pin_bank.get(&format!("{name}B"))).copied()
    }

    /// 型番（`GW1NR-LV9QN88PC6/I5` など）とピン番号から IO の位置名。
    pub fn pin_location(&self, partno: &str, pin: &str) -> Result<String> {
        let (pkg, variant, _) = self.packages.get(partno).ok_or_else(|| anyhow!("型番 {partno} が DB にない"))?;
        self.pinout
            .get(variant)
            .and_then(|m| m.get(pkg))
            .and_then(|m| m.get(pin))
            .cloned()
            .ok_or_else(|| anyhow!("{partno} にピン {pin} がない"))
    }

    /// 型番のパッケージのピンの、IO の位置名 → 兼用の機能（`D11`・`PUDC_B` など。機能のないピンは入らない）。
    pub fn loc_funcs(&self, partno: &str) -> HashMap<String, Vec<String>> {
        let Some((pkg, variant, _)) = self.packages.get(partno) else { return HashMap::new() };
        let Some(pins) = self.pinout.get(variant).and_then(|m| m.get(pkg)) else { return HashMap::new() };
        pins.iter()
            .filter_map(|(pin, loc)| {
                self.pin_funcs.get(&(variant.clone(), pkg.clone(), pin.clone())).map(|fs| (loc.clone(), fs.clone()))
            })
            .collect()
    }

    /// 既定では普通の IO に使えない兼用ピンなら、その種類（`JTAG`・`SSPI`・`MSPI`・`READY`・`DONE`）。
    /// Gowin の公式ツールで、機能の付いたピンすべてに出力を置いて PR2017 "dedicated pin" になったもの
    /// （GW1NR-9C の QN88P と GW2A-18C の PG256 で同じ）。RECONFIG_N・MODE・DOUT・FASTRD_N・クロックや PLL の入力は使える。
    pub fn dedicated_pin(&self, partno: &str, pin: &str) -> Option<&'static str> {
        let (pkg, variant, _) = self.packages.get(partno)?;
        let fs = self.pin_funcs.get(&(variant.clone(), pkg.clone(), pin.to_string()))?;
        fs.iter().find_map(|f| match f.as_str() {
            "TMS" | "TCK" | "TDI" | "TDO" => Some("JTAG"),
            "SCLK" | "SSPI_CS_N" | "SO" | "SI" | "DIN" => Some("SSPI"),
            "MCLK" | "MCS_N" | "MI" | "MO" => Some("MSPI"),
            "READY" => Some("READY"),
            "DONE" => Some("DONE"),
            _ => None,
        })
    }

    /// GW5AT-60B の DHCE（HCLK の線ごとのクロックの止め）の場所。他のデバイスは空。
    pub fn dhce_sites(&self) -> &'static [DhceSite] {
        if self.family == "GW5AT-60B" { GW5AT60B_DHCE } else { &[] }
    }

    /// GW5A 系の PLLA の専用のクロック入力: IO の位置名から、その IO をつなげる PLLA の場所 (row, col) と、
    /// `A_CLKIN_SEL` の番号（CLKIN0 は一般の配線）、追加で立てるヒューズ (x, y, 行, 列)。
    pub fn plla_pin_input(&self, io: &str) -> Option<PllaPinInput> {
        let table: &[(&str, (u32, u32), u8, &'static [(u32, u32, u16, u16)])] = match self.family.as_str() {
            "GW5A-25A" => GW5A25_PLLA_PIN_INPUTS,
            _ => &[],
        };
        table.iter().find(|e| e.0 == io).map(|&(_, site, clkin_sel, fuses)| PllaPinInput { site, clkin_sel, fuses })
    }

    /// `IOT2A` → (x, y, "A")。
    pub fn io_loc_to_xy(&self, loc: &str) -> Result<(usize, usize, String)> {
        let b = loc.as_bytes();
        if b.len() < 5 {
            bail!("IO 位置名が短すぎる: {loc}");
        }
        let side = b[2] as char;
        let num: usize = loc[3..loc.len() - 1].parse().with_context(|| format!("IO 位置名: {loc}"))?;
        let idx = loc[loc.len() - 1..].to_string();
        let (col, row) = match side {
            'T' => (num - 1, 0),
            'B' => (num - 1, self.rows() - 1),
            'L' => (0, num - 1),
            'R' => (self.cols() - 1, num - 1),
            _ => bail!("IO 位置名の辺が不明: {loc}"),
        };
        Ok((col, row, idx))
    }
}

/// 機能の集合 `attrs` に合う行のヒューズをすべて集める（`chipdb.get_table_fuses`）。
pub fn table_fuses<'a>(attrs: &HashSet<i64>, table: impl IntoIterator<Item = (&'a [i64], &'a [Coord])>) -> HashSet<Coord> {
    let mut bits = HashSet::new();
    for (key, fuses) in table {
        let mut full = true;
        for &a in key {
            if a == 0 {
                break;
            }
            if a > 0 {
                if !attrs.contains(&a) {
                    full = false;
                    break;
                }
            } else if attrs.contains(&-a) {
                full = false;
                break;
            }
        }
        if full {
            bits.extend(fuses.iter().copied());
        }
    }
    bits
}

/// Apicula のインストール先。
pub fn find_apycula_dir() -> Result<PathBuf> {
    if let Ok(d) = std::env::var("APYCULA_DIR") {
        return Ok(PathBuf::from(d));
    }
    let mut cands = Vec::new();
    if let Ok(oss) = std::env::var("OSS_CAD_SUITE") {
        cands.push(PathBuf::from(oss));
    }
    if let Some(home) = std::env::var_os("HOME") {
        let opt = Path::new(&home).join("opt");
        if let Ok(rd) = std::fs::read_dir(&opt) {
            let mut v: Vec<PathBuf> = rd
                .flatten()
                .map(|e| e.path())
                .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("oss-cad-suite")))
                .collect();
            v.sort();
            v.reverse();
            cands.extend(v);
        }
    }
    for c in &cands {
        let lib = c.join("lib");
        if let Ok(rd) = std::fs::read_dir(&lib) {
            for e in rd.flatten() {
                let p = e.path().join("site-packages/apycula");
                if p.join("attrids.py").exists() {
                    return Ok(p);
                }
            }
        }
    }
    // python3 に入っていればそれを使う
    if let Ok(out) = std::process::Command::new("python3")
        .args(["-I", "-c", "import apycula, os; print(os.path.dirname(apycula.__file__))"])
        .output()
        && out.status.success()
    {
        let p = PathBuf::from(String::from_utf8_lossy(&out.stdout).trim());
        if p.join("attrids.py").exists() {
            return Ok(p);
        }
    }
    Err(anyhow!("Apicula が見つからない。APYCULA_DIR か OSS_CAD_SUITE を設定してください"))
}

/// チップ DB と属性 ID 表。
pub struct ChipDb {
    pub dev: Device,
    pub ids: AttrIds,
}

impl ChipDb {
    pub fn load(apycula_dir: &Path, family: &str) -> Result<ChipDb> {
        let dbp = apycula_dir.join(format!("{family}.msgpack.xz"));
        let dev = msgpack::load_device(&dbp, family).with_context(|| format!("{} の読み込み", dbp.display()))?;
        let idp = apycula_dir.join("attrids.py");
        let ids = AttrIds::parse(&std::fs::read_to_string(&idp).with_context(|| format!("{} の読み込み", idp.display()))?)?;
        Ok(ChipDb { dev, ids })
    }

    /// `(属性, 値)` を表 `table`（`logicinfo` の表名）の機能番号にして `av` に加える。
    /// 番号は `ids_name`（`attrids.py` の `<ids_name>_attrids` / `_attrvals`）で引く。
    /// 機能番号 0 は加えない（`chipdb.add_attr_val` と同じ）。
    pub fn add_attr_val(&self, table: &str, ids_name: &str, attr: &str, val: &str, av: &mut HashSet<i64>) -> Result<()> {
        let a = self.ids.attr(ids_name, attr)?;
        let v = self.ids.val(ids_name, val)?;
        let t = self.dev.logicinfo.get(table).ok_or_else(|| anyhow!("logicinfo に表 {table} がない"))?;
        if let Some(&code) = t.get(&(a, v))
            && code != 0
        {
            av.insert(code);
        }
        Ok(())
    }

    /// 値を番号で与える `add_attr_val`（PLL の分周比のような数値の属性）。
    pub fn add_attr_num(&self, table: &str, ids_name: &str, attr: &str, val: i64, av: &mut HashSet<i64>) -> Result<()> {
        let a = self.ids.attr(ids_name, attr)?;
        let t = self.dev.logicinfo.get(table).ok_or_else(|| anyhow!("logicinfo に表 {table} がない"))?;
        if let Some(&code) = t.get(&(a, val))
            && code != 0
        {
            av.insert(code);
        }
        Ok(())
    }

    pub fn shortval_fuses(&self, ttyp: u32, av: &HashSet<i64>, table: &str) -> Result<HashSet<Coord>> {
        let t = self
            .dev
            .shortval
            .get(&ttyp)
            .and_then(|m| m.get(table))
            .ok_or_else(|| anyhow!("shortval[{ttyp}][{table}] がない"))?;
        Ok(table_fuses(av, t.iter().map(|(k, f)| (k.as_slice(), f.as_slice()))))
    }

    pub fn longval_fuses(&self, ttyp: u32, av: &HashSet<i64>, table: &str) -> Result<HashSet<Coord>> {
        let t = self
            .dev
            .longval
            .get(&ttyp)
            .and_then(|m| m.get(table))
            .ok_or_else(|| anyhow!("longval[{ttyp}][{table}] がない"))?;
        Ok(table_fuses(av, t.iter().map(|(k, f)| (k.as_slice(), f.as_slice()))))
    }

    /// `longfuses[ttyp][table]` の行（gowin_pack の get_long_fuses を longfuses の表に使うもの。DCS）。
    pub fn longfuses_fuses(&self, ttyp: u32, av: &HashSet<i64>, table: &str) -> Result<HashSet<Coord>> {
        let t = self
            .dev
            .longfuses
            .get(&ttyp)
            .and_then(|m| m.get(table))
            .ok_or_else(|| anyhow!("longfuses[{ttyp}][{table}] がない"))?;
        Ok(table_fuses(av, t.iter().map(|(k, f)| (k.as_slice(), f.as_slice()))))
    }

    /// `longval[ttyp][table]` のうち先頭がバンク番号 `bank` の行を、先頭を除いて引く。
    pub fn bank_fuses(&self, ttyp: u32, av: &HashSet<i64>, table: &str, bank: i64) -> Result<HashSet<Coord>> {
        let t = self
            .dev
            .longval
            .get(&ttyp)
            .and_then(|m| m.get(table))
            .ok_or_else(|| anyhow!("longval[{ttyp}][{table}] がない"))?;
        Ok(table_fuses(av, t.iter().filter(|(k, _)| k[0] == bank).map(|(k, f)| (&k[1..], f.as_slice()))))
    }

    /// バンクのタイルにある IOBA（なければ IOBB）の表。
    pub fn bank_io_fuses(&self, ttyp: u32, av: &HashSet<i64>) -> Result<HashSet<Coord>> {
        let Some(m) = self.dev.longval.get(&ttyp) else { return Ok(HashSet::new()) };
        let t = match m.get("IOBA").or_else(|| m.get("IOBB")) {
            Some(t) => t,
            None => return Ok(HashSet::new()),
        };
        Ok(table_fuses(av, t.iter().map(|(k, f)| (k.as_slice(), f.as_slice()))))
    }
}

/// HCLK の 1 つ（辺の 4 本の線）の DHCE。線 k の DHCE は、有効化のヒューズ `enable[k]`（タイルの (行, 列)）を立て、
/// CEN をタイルのワイヤ [`DHCE_CEN_WIRES`]`[k]` に入れる。
#[derive(Clone, Copy, Debug)]
pub struct DhceSite {
    /// HCLK の番号（`io2hclk` と同じ）。
    pub hclk: u8,
    pub row: u32,
    pub col: u32,
    pub enable: [(u16, u16); 4],
}

/// DHCE の CEN の入口（線 0〜3。5 つの HCLK のタイルで同じ名前）。
pub const DHCE_CEN_WIRES: [&str; 4] = ["B0", "B1", "C2", "C3"];

/// GW5AT-60B の DHCE。公式ツール 1.9.12 の試験回路（CEN を FF から取る DHCE を 1〜4 個、5 つの HCLK の全部の線）で測った。
/// 有効化のヒューズは本ツールの HCLK のデータの `HCLK{n}_UNK64`〜`67` の PIP と同じだが、HCLK 3 の線 3 だけは (6,127) でなく (6,129)
const GW5AT60B_DHCE: &[DhceSite] = &[
    DhceSite { hclk: 0, row: 0, col: 109, enable: [(1, 14), (0, 49), (11, 118), (0, 74)] },
    DhceSite { hclk: 1, row: 73, col: 36, enable: [(32, 56), (33, 76), (33, 15), (33, 107)] },
    DhceSite { hclk: 2, row: 46, col: 0, enable: [(7, 0), (12, 8), (9, 7), (4, 6)] },
    DhceSite { hclk: 3, row: 37, col: 146, enable: [(10, 132), (11, 133), (12, 119), (6, 129)] },
    DhceSite { hclk: 4, row: 73, col: 109, enable: [(32, 56), (33, 76), (33, 15), (33, 107)] },
];

/// [`Device::plla_pin_input`] の結果。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PllaPinInput {
    /// PLLA の場所 (row, col)。
    pub site: (u32, u32),
    /// `A_CLKIN_SEL` の番号（`CLKIN{n}`）。
    pub clkin_sel: u8,
    /// 追加で立てるヒューズ (x, y, 行, 列)。
    pub fuses: &'static [(u32, u32, u16, u16)],
}

/// GW5A-25A の PLLA の専用のクロック入力。Gowin の公式ツールで、ピン → PLLA → FF の回路を PLLA の場所を INS_LOC で決めて
/// 作り、同じピンを普通の入力にした回路・別のピンから同じ PLLA に入れた回路と比べたもの（MBGA121N と UBGA324）。
/// ピンの機能名 `xPLLn_T_INm`・`LPLL1_C_IN1` の IO は配線のヒューズを使わず、`A_CLKIN_SEL` だけが変わる。
/// IOB12A（`LPLL1_C_IN1` の対の T 側）は HCLK を通る: HCLK_GCLK11 → HCLK_UNK344 → HCLK_UNK306 と、
/// HCLK の機能 PLL0CLK_3（X27Y36 の (30,24)）を立てて CLKIN1。
const GW5A25_PLLA_PIN_INPUTS: &[(&str, (u32, u32), u8, &[(u32, u32, u16, u16)])] = &[
    // LPLL1（左下、スロット 6）
    ("IOL14A", (27, 0), 4, &[]),
    ("IOB12B", (27, 0), 6, &[]),
    ("IOB12A", (27, 0), 1, &[(27, 36, 30, 105), (27, 36, 30, 22), (27, 36, 30, 24)]),
    // LPLL0（左上、スロット 5）
    ("IOT1A", (0, 0), 2, &[]),
    ("IOL5A", (0, 0), 3, &[]),
    ("IOL3A", (0, 0), 4, &[]),
    // TPLL（上、スロット 4）
    ("IOT61A", (0, 45), 2, &[]),
    ("IOT56A", (0, 45), 3, &[]),
    ("IOT58A", (0, 45), 4, &[]),
    // BPLL（下、スロット 8）
    ("IOB89A", (36, 45), 2, &[]),
    ("IOB33A", (36, 45), 4, &[]),
    // RPLL0（右上、スロット 3）
    ("IOT63A", (0, 91), 3, &[]),
    ("IOT91A", (0, 91), 4, &[]),
    // RPLL1（右下、スロット 2）
    ("IOR31A", (27, 91), 3, &[]),
    ("IOR33A", (27, 91), 4, &[]),
];
