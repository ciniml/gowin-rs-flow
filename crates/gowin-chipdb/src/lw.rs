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
    /// 入口: (列, 行, 中心のコードのワイヤ名 `UNK154` など)。ワイヤはどれも `CLK2`。
    pub entries: Vec<(usize, usize, String)>,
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

/// デバイスの LW の網（分かっているものだけ）。
pub fn lw_desc(family: &str) -> Option<LwDesc> {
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
        center_tiles: (26..30).map(|x| (x, 27)).collect(),
        top: std::array::from_fn(|k| side(k, 26, 27)),
        bottom: std::array::from_fn(|k| side(k, 29, 28)),
        spines,
        split_x: 27,
    })
}
