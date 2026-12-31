//! 長配線（LW）の網。公式ツールの小さな回路（BUFS をつないだもの）のビットストリームから調べた（GW2A-18 だけ）。
//!
//! チップ全体に 8 本（トラック 0〜7）あり、ネットを丸ごと載せる。どの終点にも同じくらいの遅延で届く。
//!
//! - 入口: 決まった 16 か所のタイルの `CLK2`（一般配線でつなぐ）。どの入口かで、中心のマルチプレクサのコード（`UNK154`〜`UNK169`）が決まる。
//!   入口から中心へのつながりは固定で、ヒューズはない。
//! - 中心: R28C28 の `LWT0`〜`LWT6`（`LWT7` は R28C27）が上半分、R28C29 の `LWB0`〜`LWB6`（`LWB7` は R28C30）が下半分。
//!   どれも入口のコードを選ぶクロックの PIP（Apicula の `clock_pips`）。公式ツールは同じトラックの `LWTk`・`LWBk` に同じコードを選ぶ。
//! - スパイン: 中心から、分割長配線の上の端の行（0・18・36 行）を横に走る。行と左右の半分ごとに 1 ビットで、**0 にするとつながる**
//!   （使わないときは 1。Apicula はこれを `LWTk` などからの 1 ビットの PIP として持つ）。0・18 行は `LWTk`、36 行は `LWBk` から。
//!   左は 0〜27 列、右は 28 列から。
//! - タップ: スパインは、トラック k の区間（番号 k。[`crate::Segment::idx`]）の上の端の列ごとに、そのタイルの `SS00`（k < 4）・`SS40`（k ≥ 4）
//!   に固定でつながる（ヒューズなし）。そこから `LT00`・`LT10`（0 行は `LT02`・`LT13`）← `SS00`・`SS40` の PIP で区間に入る。
//!   区間の下の端には何も立てない。
//! - 区間からは、各行の `LBO` → 4 列の `LB{k}1` → `X05` など → 終点。
//!
//! 54 行のスパイン（R55C28。区間の下の端を駆動するものらしい）は使わない。

/// LW の網の記述。座標は (列, 行)。
#[derive(Debug, Clone)]
pub struct LwDesc {
    /// 入口: (列, 行, 中心のコードのワイヤ名 `UNK154` など)。ワイヤは [`LwDesc::entry_wires`]（GW2A-18 はどれも `CLK2`）。
    pub entries: Vec<(usize, usize, String)>,
    /// 入口のワイヤ（`entries` と同じ順）。
    pub entry_wires: Vec<String>,
    /// GW5AT-60B の網（中心でトラックを選び、スパインはヒューズなしで区間の端のタップに届く）。GW2A-18 では None。
    pub g5: Option<Gw5aLw>,
    /// 入口のコードのワイヤがある中心のタイル（同じコードは同じ信号）。
    pub center_tiles: Vec<(usize, usize)>,
    /// トラック k の上半分・下半分の中心のワイヤ（`LWTk`・`LWBk`）のあるタイル。
    pub top: [(usize, usize); 8],
    pub bottom: [(usize, usize); 8],
    pub spines: Vec<Spine>,
    /// これ以下の列は左のスパイン。
    pub split_x: usize,
}

/// スパインの 1 本（トラック・行・左右の半分）。
#[derive(Debug, Clone)]
pub struct Spine {
    pub track: usize,
    /// 区間の上の端の行（[`crate::Segment::top_row`]）。
    pub row: usize,
    pub left: bool,
    /// ヒューズのあるタイルと、PIP の先・元のワイヤ（元は `LWTk`・`LWBk`）。
    pub x: usize,
    pub y: usize,
    pub dest: String,
    pub src: String,
}

impl LwDesc {
    /// トラック k のタップのワイヤ（`SS00`・`SS40`）。
    pub fn tap_wire(track: usize) -> &'static str {
        if track < 4 { "SS00" } else { "SS40" }
    }

    /// スパインの元の中心のワイヤのあるタイル。
    pub fn spine_center(&self, sp: &Spine) -> (usize, usize) {
        if sp.src.starts_with("LWB") { self.bottom[sp.track] } else { self.top[sp.track] }
    }
}

/// GW5AT-60B の LW の網。公式ツールの小さな回路（FF を INS_LOC で固定し、1〜6 本のファンアウトの大きなネットを公式ツールが
/// 自動で LW に載せたもの）のビットストリームから調べた。
///
/// - 入口: 決まった 16 か所のタイルの `CLK1`・`CLK2`（一般配線でつなぐ。ヒューズはない）。どの入口かで、中心の R19C74 のコードのワイヤ
///   （`BLMDCLK0`・`TRBDCLK2` など）が決まる。
/// - 中心: R19C74 の `UNK{142+k}`（トラック k = 0〜7）← コードのクロックの PIP（Apicula の `clock_pips`。どのトラックもどのコードも選べる）。
///   使うトラックは、R28C74 の 12 行 (104 + 2k) 列のビットを 1 にする（Apicula の DB にない）。
/// - スパイン: トラック k は、区間の端の行（9・27・46・64 行と、左半分の 37 行）のタイルの `SPCLK_0`（k < 4）・`SPCLK_1`（k ≥ 4）に、
///   ヒューズなしで届く。そこから `LT00`・`LT10`（下の区間の上の端）・`LT20`・`LT30`（上の区間の下の端）の PIP で区間に入る
///   （公式ツールは、どの区間も 1 か所の端からだけ駆動する）。Apicula は `SPCLK_0`・`SPCLK_1` を同じヒューズの PIP として持つ。
/// - 区間からは GW2A-18 と同じく `LT01`・`LT04` → `LBO` → `LB{k}1` → 終点。
/// - 公式ツールの遅延（遅い条件）: 入口までの一般配線を含めて、出発点から終点まで 2.2 ns ほど。
#[derive(Debug, Clone)]
pub struct Gw5aLw {
    /// 中心のマルチプレクサのタイル。
    pub mux: (usize, usize),
    /// トラックを有効にするビットのタイルと、(行, 列) の列の先頭（トラック k は列 + 2k）。
    pub enable: (usize, usize),
    pub enable_bit: (usize, usize),
    /// タップを置く区間の端の行（前のものを優先）。
    pub tap_rows: Vec<usize>,
}

impl Gw5aLw {
    /// トラック k の中心のワイヤ。
    pub fn track_wire(k: usize) -> String {
        format!("UNK{}", 142 + k)
    }

    /// 中心のワイヤ名がトラックならその番号。
    pub fn track_of(wire: &str) -> Option<usize> {
        let n: usize = wire.strip_prefix("UNK")?.parse().ok()?;
        (142..150).contains(&n).then(|| n - 142)
    }

    /// トラック k のタップのワイヤ。
    pub fn tap_wire(k: usize) -> &'static str {
        if k < 4 { "SPCLK_0" } else { "SPCLK_1" }
    }

    /// 区間をどちらの端から駆動するか: (行, 端のワイヤ)。タップの行にない区間は None。
    pub fn tap_end(&self, seg: &crate::Segment) -> Option<(usize, String)> {
        let hi = seg.idx >= 4;
        for &r in &self.tap_rows {
            if seg.top_row == r && (seg.top_wire == "LT00" || seg.top_wire == "LT10") {
                return Some((r, if hi { "LT10" } else { "LT00" }.into()));
            }
            if seg.bottom_row == r && (seg.bottom_wire == "LT20" || seg.bottom_wire == "LT30") {
                return Some((r, if hi { "LT30" } else { "LT20" }.into()));
            }
        }
        None
    }
}

fn lw_desc_gw5at60b() -> LwDesc {
    // (行, 列)（0 から数える）、入口のワイヤ、コード
    let entries = [
        (55, 72, "CLK1", "BLMDCLK0"),
        (64, 72, "CLK2", "BLMDCLK1"),
        (55, 74, "CLK1", "BRMDCLK0"),
        (64, 76, "CLK2", "BRMDCLK1"),
        (27, 73, "CLK1", "TRMDCLK0"),
        (18, 74, "CLK1", "TRMDCLK1"),
        (42, 0, "CLK1", "BLBDCLK0"),
        (60, 0, "CLK1", "BLBDCLK1"),
        (73, 46, "CLK1", "BLBDCLK2"),
        (42, 146, "CLK1", "BRBDCLK0"),
        (60, 146, "CLK1", "BRBDCLK1"),
        (73, 101, "CLK1", "BRBDCLK2"),
        (32, 0, "CLK1", "TLBDCLK0"),
        (33, 146, "CLK1", "TRBDCLK0"),
        (14, 146, "CLK1", "TRBDCLK1"),
        (0, 101, "CLK1", "TRBDCLK2"),
    ];
    LwDesc {
        entries: entries.iter().map(|&(r, c, _, code)| (c, r, code.to_string())).collect(),
        entry_wires: entries.iter().map(|e| e.2.to_string()).collect(),
        g5: Some(Gw5aLw { mux: (73, 18), enable: (73, 27), enable_bit: (12, 104), tap_rows: vec![9, 27, 46, 64, 37] }),
        center_tiles: vec![(73, 18)],
        top: [(0, 0); 8],
        bottom: [(0, 0); 8],
        spines: Vec::new(),
        split_x: 72,
    }
}

/// デバイスの LW の網（分かっているものだけ）。
pub fn lw_desc(family: &str) -> Option<LwDesc> {
    if family == "GW5AT-60B" {
        return Some(lw_desc_gw5at60b());
    }
    if !matches!(family, "GW2A-18" | "GW2A-18C") {
        return None;
    }
    // (行, 列)（1 から数える。公式ツールの表記）→ コード
    let entries = [
        (19, 30, 154),
        (28, 30, 155),
        (19, 27, 156),
        (28, 27, 157),
        (37, 30, 158),
        (37, 27, 159),
        (46, 30, 160),
        (46, 27, 161),
        (1, 31, 162),
        (26, 56, 163),
        (26, 1, 164),
        (1, 26, 165),
        (55, 31, 166),
        (33, 56, 167),
        (55, 26, 168),
        (33, 1, 169),
    ];
    let mut spines = Vec::new();
    for track in 0..8 {
        for (row, y, src, left, right) in [
            (0, 0, "LWT", format!("LWSPINETR{track}"), format!("LWSPINEBL{track}")),
            (18, 17, "LWT", format!("LWSPINEB1R{track}"), format!("UNK{}", 1049 + track)),
            (36, 36, "LWB", format!("UNK{}", 1073 + track), format!("UNK{}", 1081 + track)),
        ] {
            for (l, dest) in [(true, left), (false, right)] {
                spines.push(Spine { track, row, left: l, x: 27, y, dest, src: format!("{src}{track}") });
            }
        }
    }
    let side = |k: usize, l: usize, r: usize| if k == 7 { (l, 27) } else { (r, 27) };
    Some(LwDesc {
        entries: entries.iter().map(|&(r, c, code)| (c - 1, r - 1, format!("UNK{code}"))).collect(),
        entry_wires: vec!["CLK2".into(); entries.len()],
        g5: None,
        center_tiles: (26..30).map(|x| (x, 27)).collect(),
        top: std::array::from_fn(|k| side(k, 26, 27)),
        bottom: std::array::from_fn(|k| side(k, 29, 28)),
        spines,
        split_x: 27,
    })
}
