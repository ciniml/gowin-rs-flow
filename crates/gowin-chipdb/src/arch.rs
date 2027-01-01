//! 配置配線用のデバイスモデル（ワイヤ・ノード・PIP・BEL）。
//!
//! nextpnr の `himbaechel/uarch/gowin/gowin_arch_gen.py` と同じ規則で、Apicula の DB から組み立てる。
//! - タイル内のワイヤと PIP: `pips`、`clock_pips`、位置ごとの `hclk_pips`
//! - タイルをまたぐノード: 方向つきの配線（`N1x0` → 隣のタイルの `N1x1` など。端では折り返す）、
//!   ALU のキャリー、MUX2_LUT8 の入力、Apicula の `nodes`（グローバルクロックなど）
//! - BEL: 論理タイル（LUT、DFF、ALU、MUX2_LUT5〜8、M タイルの RAM16SDP4）、IO タイル（IOBA/IOBB）、GSR、rPLL、BSRAM、DSP の乗算器
//!
//! 現状は GW1N 系の論理（SSRAM を含む）・IO タイルと rPLL・BSRAM・DSP の乗算器（MULT9X9・MULT18X18）の BEL を作る（DSP のほかの部分などは BEL を作らない。ワイヤと PIP は作る）。

use crate::fasthash::FastMap as HashMap;
use std::rc::Rc;

use crate::{Device, PipTable};

pub type NodeId = u32;
pub type PipId = u32;
pub type Sym = u32;

/// 文字列の表。
#[derive(Default)]
pub struct Strs {
    pub names: Vec<String>,
    ids: HashMap<String, Sym>,
}

impl Strs {
    pub fn id(&mut self, s: &str) -> Sym {
        if let Some(&i) = self.ids.get(s) {
            return i;
        }
        let i = self.names.len() as Sym;
        self.names.push(s.to_string());
        self.ids.insert(s.to_string(), i);
        i
    }
    pub fn get(&self, s: &str) -> Option<Sym> {
        self.ids.get(s).copied()
    }
    pub fn name(&self, i: Sym) -> &str {
        &self.names[i as usize]
    }
}

/// GW5AT-60B の IO ロジックの BEL の、IODELAY の DLYSTEP[i] のピンの名前。
pub const DLYSTEP_PINS: [&str; 8] = ["DLYSTEP0", "DLYSTEP1", "DLYSTEP2", "DLYSTEP3", "DLYSTEP4", "DLYSTEP5", "DLYSTEP6", "DLYSTEP7"];

/// 遅延がファンアウトで変わるワイヤの種類と、`timing` の `fanout` 群での名前（`X0Fan`、`X0FanNum`）。
pub const FANOUT_CLASSES: [(&str, &str); 7] = [
    ("X0", "X0Fan"),
    ("FX1", "X1Fan"),
    ("X2", "X2Fan"),
    ("X8", "X8Fan"),
    ("LUT_OUT", "FFan"),
    ("FF_OUT", "QFan"),
    ("OF", "OFFan"),
];

/// タイル内のワイヤ (x, y, 名前)。
pub type WireKey = (u16, u16, Sym);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PipKind {
    /// ヒューズで切り替える通常の PIP。
    Normal,
    /// クロック網の PIP。
    Clock,
    /// HCLK の PIP。
    Hclk,
    /// LUT の出力 F → 同じ位置の FF の入力 XD。ヒューズはなく、FF を使えば必ずつながる。
    Internal,
    /// SELn → 同じ位置の FF の入力 XDn。PIP のヒューズではなく、スライスの属性 `REG(n%2)_SD = 0` で選ぶ。
    FfSel,
}

#[derive(Clone, Debug)]
pub struct ArchPip {
    pub x: u16,
    pub y: u16,
    pub src: Sym,
    pub dest: Sym,
    pub from: NodeId,
    pub to: NodeId,
    pub kind: PipKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BelType {
    Lut4,
    Dff,
    Alu,
    Mux2Lut5,
    Mux2Lut6,
    Mux2Lut7,
    Mux2Lut8,
    Iob,
    Gsr,
    /// `GW_JTAG`（ユーザー回路から JTAG を使うセル）。
    Jtag,
    /// rPLL（GW1N-9C などの `RPLLA`）と GW5A 系の PLLA。
    Pll,
    /// BSRAM（横に 3 タイルを占めるブロック RAM。BEL は左端のタイル）。
    Bsram,
    /// SSRAM（`RAM16SDP4`。M タイルの LUT0〜3 を 16 語 × 4 ビットの RAM として使う）。
    Ssram,
    /// DSP の乗算器（`MULT9X9<mac><idx>`・`MULT18X18<mac><idx>`。DSP は横に 9 タイルを占め、BEL は左端のタイル）。
    Dsp,
    /// IO ロジック（`IOLOGICAO`・`IOLOGICAI` など。出力用と入力用の 2 個の BEL が同じワイヤを使う）。
    Iologic,
    /// HCLK の分周器（`CLKDIV_HCLK0_SECT0` など）。
    Clkdiv,
    /// 内蔵発振器（GW5A 系の `OSCA`。BEL の名前は種類と同じ）。
    Osc,
    /// SerDes のハードブロック（GW5AT-60B の `GTR12_QUADA`・`GTR12_UPARA`。BEL の名前は種類と同じ。ピンは周りのタイル）。
    Gtr,
    /// クロックの切り替え器（`DCS0`・`DCS1`。出力は象限のスパイン）。
    Dcs,
    /// HCLK の線のクロックの止め（GW5AT-60B の `DHCE0`〜`DHCE3`。ピンは CEN だけ。クロックは HCLK の線をそのまま通る）。
    Dhce,
}

#[derive(Clone, Debug)]
pub struct ArchBel {
    pub x: u16,
    pub y: u16,
    /// `LUT3`、`DFF0`、`IOBA`、`GSR` など（ネットリストの NEXTPNR_BEL の `/` の後ろと同じ）。
    pub name: String,
    pub typ: BelType,
    /// ピン名 → ノード。
    pub pins: Vec<(String, NodeId)>,
}

impl ArchBel {
    pub fn pin(&self, name: &str) -> Option<NodeId> {
        self.pins.iter().find(|(n, _)| n == name).map(|(_, w)| *w)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TileClass {
    Logic,
    Io,
    Other,
}

pub struct Arch {
    pub cols: usize,
    pub rows: usize,
    pub strs: Strs,
    pub tile_class: Vec<Vec<TileClass>>,
    /// ワイヤ → ノード。
    pub wire_node: HashMap<WireKey, NodeId>,
    /// ノードの代表ワイヤ（出力の名前に使う）。
    pub node_root: Vec<WireKey>,
    /// ノードのファンアウト遅延の種類（`wire_delay`）。ファンアウトに依存しないノードは空文字列。
    pub node_class: Vec<Sym>,
    pub pips: Vec<ArchPip>,
    /// ノードから出る PIP（CSR 形式）。
    pub out_start: Vec<u32>,
    pub out_pips: Vec<PipId>,
    /// ノードに入る PIP。
    pub in_start: Vec<u32>,
    pub in_pips: Vec<PipId>,
    pub bels: Vec<ArchBel>,
    /// (x, y, BEL 名) → `bels` の添字。
    pub bel_index: HashMap<(u16, u16, String), usize>,
    /// 定数を出すノード（true = VCC、false = GND）。
    pub const_nodes: Vec<(NodeId, bool)>,
    /// 長配線（LW）の網（分かっているデバイスだけ）。
    pub lw: Option<crate::lw::LwDesc>,
    /// LW のときの、分割長配線の区間の上の端のワイヤ（タップから入る先）。
    pub lw_top_end: std::collections::HashSet<(u16, u16, Sym)>,
    /// LW のときの、分割長配線の区間（`Device.segments`）。
    pub lw_segments: Vec<crate::Segment>,
}

struct UnionFind {
    p: Vec<u32>,
}

impl UnionFind {
    fn find(&mut self, mut a: u32) -> u32 {
        while self.p[a as usize] != a {
            let g = self.p[self.p[a as usize] as usize];
            self.p[a as usize] = g;
            a = g;
        }
        a
    }
    fn union(&mut self, a: u32, b: u32) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            // 小さい番号（先に登録したワイヤ）を代表にする
            if a < b { self.p[b as usize] = a } else { self.p[a as usize] = b }
        }
    }
}

struct Builder<'d> {
    dev: &'d Device,
    strs: Strs,
    wires: Vec<WireKey>,
    wire_idx: HashMap<WireKey, u32>,
    /// (x, y, 元のワイヤ, 先のワイヤ, kind)
    pips: Vec<(u16, u16, u32, u32, PipKind)>,
    /// タイルの種類ごとの PIP の表を、番号に直して並べたもの（同じ種類のタイルで使い回す。鍵は表のアドレス）。
    tables: HashMap<(usize, PipKind), Rc<TileTable>>,
    unions: Vec<(u32, u32)>,
    bels: Vec<(u16, u16, String, BelType, Vec<(String, u32)>)>,
}

/// [`PipTable`] を決まった順に並べたもの。
struct TileTable {
    /// 出てくるワイヤ名（最初に出てくる順。重複なし）。
    wires: Vec<Sym>,
    /// (元、先) = `wires` の添字。
    pips: Vec<(u32, u32, PipKind)>,
}

impl Builder<'_> {
    fn wire(&mut self, x: usize, y: usize, name: &str) -> u32 {
        let s = self.strs.id(name);
        self.wire_sym(x, y, s)
    }

    fn wire_sym(&mut self, x: usize, y: usize, s: Sym) -> u32 {
        let k = (x as u16, y as u16, s);
        if let Some(&i) = self.wire_idx.get(&k) {
            return i;
        }
        let i = self.wires.len() as u32;
        self.wires.push(k);
        self.wire_idx.insert(k, i);
        i
    }

    fn join(&mut self, ws: &[(usize, usize, String)]) {
        let ids: Vec<u32> = ws.iter().map(|(x, y, n)| self.wire(*x, *y, n)).collect();
        for w in ids.windows(2) {
            self.unions.push((w[0], w[1]));
        }
    }

    fn pip_table(&mut self, x: usize, y: usize, t: &PipTable, kind: PipKind) {
        let key = (t as *const PipTable as usize, kind);
        let tt = match self.tables.get(&key) {
            Some(tt) => tt.clone(),
            None => {
                let tt = Rc::new(self.tile_table(t, kind));
                self.tables.insert(key, tt.clone());
                tt
            }
        };
        let ws: Vec<u32> = tt.wires.iter().map(|&s| self.wire_sym(x, y, s)).collect();
        self.pips.extend(tt.pips.iter().map(|&(s, d, k)| (x as u16, y as u16, ws[s as usize], ws[d as usize], k)));
    }

    fn tile_table(&mut self, t: &PipTable, kind: PipKind) -> TileTable {
        let mut tt = TileTable { wires: Vec::new(), pips: Vec::new() };
        let mut index: HashMap<Sym, u32> = HashMap::default();
        let mut add = |tt: &mut TileTable, s: Sym| {
            *index.entry(s).or_insert_with(|| {
                tt.wires.push(s);
                tt.wires.len() as u32 - 1
            })
        };
        // 決まった順序にするため名前で並べる
        let mut dests: Vec<&String> = t.keys().collect();
        dests.sort();
        for d in dests {
            let mut srcs: Vec<&String> = t[d].keys().collect();
            srcs.sort();
            let di = add(&mut tt, self.strs.id(d));
            for s in srcs {
                let si = add(&mut tt, self.strs.id(s));
                let kind = if d.starts_with("XD") && s.starts_with('F') { PipKind::Internal } else { kind };
                tt.pips.push((si, di, kind));
            }
        }
        tt
    }

    fn bel(&mut self, x: usize, y: usize, name: &str, typ: BelType, pins: &[(&str, String)]) {
        self.bel_ext(x, y, name, typ, pins, &[]);
    }

    /// `ext` = ほかのタイルのワイヤにつながるピン (ピン, (列, 行, ワイヤ))。
    fn bel_ext(&mut self, x: usize, y: usize, name: &str, typ: BelType, pins: &[(&str, String)], ext: &[(&str, (usize, usize, String))]) {
        let mut v: Vec<(String, u32)> = pins.iter().map(|(p, w)| (p.to_string(), self.wire(x, y, w))).collect();
        v.extend(ext.iter().map(|(p, (wx, wy, w))| (p.to_string(), self.wire(*wx, *wy, w))));
        self.bels.push((x as u16, y as u16, name.to_string(), typ, v));
    }

    /// 端の外に出た方向つき配線を折り返す（`gowin_arch_gen.uturn`）。
    /// 空き領域のある DB（GW5AT-60B）のタイルをまたぐノード（nextpnr の `create_nodes_with_empty_area`）。
    /// 出元のタイルにワイヤがなければ作らない。空き領域の右の行（y = empty_y、x > empty_x）のタイルは飛ばす。
    fn nodes_with_empty_area(&mut self, tile_class: &[Vec<TileClass>], (ex, ey): (usize, usize)) {
        let dev = self.dev;
        let (rows, cols) = (dev.rows(), dev.cols());
        let e = (ex as i64, ey as i64);
        let dirs = [('N', (0i64, -1i64)), ('S', (0, 1)), ('W', (-1, 0)), ('E', (1, 0))];
        for x in 0..cols {
            for y in 0..rows {
                if y == ey && x > ex {
                    continue;
                }
                let t = dev.tile(x, y);
                let (xi, yi) = (x as i64, y as i64);
                let s = (xi, yi);
                for i in [1, 2] {
                    if !tile_has_wire(t, &format!("SN{i}0")) {
                        continue;
                    }
                    let n = vec![
                        (x, y, format!("SN{i}0")),
                        self.uturn_empty(e, s, (xi, yi - 1), &format!("N1{i}1")),
                        self.uturn_empty(e, s, (xi, yi + 1), &format!("S1{i}1")),
                    ];
                    self.join(&n);
                    if !tile_has_wire(t, &format!("EW{i}0")) {
                        continue;
                    }
                    let n = vec![
                        (x, y, format!("EW{i}0")),
                        self.uturn_empty(e, s, (xi - 1, yi), &format!("W1{i}1")),
                        self.uturn_empty(e, s, (xi + 1, yi), &format!("E1{i}1")),
                    ];
                    self.join(&n);
                }
                for (d, (ox, oy)) in dirs {
                    let add = |b: &mut Self, src: String, hops: &[(i64, String)]| {
                        if !tile_has_wire(t, &src) {
                            return;
                        }
                        let mut n = vec![(x, y, src)];
                        n.extend(hops.iter().map(|(k, w)| b.uturn_empty(e, s, (xi + ox * k, yi + oy * k), w)));
                        b.join(&n);
                    };
                    for i in [0, 3] {
                        add(self, format!("{d}1{i}0"), &[(1, format!("{d}1{i}1"))]);
                    }
                    for i in 0..8 {
                        add(self, format!("{d}2{i}0"), &[(1, format!("{d}2{i}1")), (2, format!("{d}2{i}2"))]);
                    }
                    for i in 0..4 {
                        add(self, format!("{d}8{i}0"), &[(4, format!("{d}8{i}4")), (8, format!("{d}8{i}8"))]);
                    }
                }
                let logic = tile_class[y][x] == TileClass::Logic;
                // MUX2_LUT8 の I0: 右の LOGIC のタイル（空き領域の列は飛ばす）
                if x < cols - 1 && logic {
                    let dx = if x + 1 == ex { x + 2 } else { x + 1 };
                    if dx < cols && tile_class[y][dx] == TileClass::Logic {
                        self.join(&[(x, y, "OF30".into()), (dx, y, "OF3".into())]);
                    }
                }
                if logic {
                    for i in 0..5 {
                        self.join(&[(x, y, format!("COUT{i}")), (x, y, format!("CIN{}", i + 1))]);
                    }
                    // 列をまたぐ桁上げ。空き領域の列は飛ばす（空き領域の右では鎖が切れる）。nextpnr と同じく、
                    // つなぐかどうかは x - 1 のタイルで決める
                    if x > 1 {
                        let mut dx = x - 1;
                        if dx == ex {
                            dx -= 1;
                            if y < ey {
                                continue;
                            }
                        }
                        if tile_class[y][x - 1] == TileClass::Logic {
                            self.join(&[(x, y, "CIN0".into()), (dx, y, "COUT5".into())]);
                        }
                    }
                }
            }
        }
    }

    fn uturn(&self, x: i64, y: i64, wire: &str) -> (usize, usize, String) {
        let (mut x, mut y) = (x, y);
        let mut dir = wire.chars().next().unwrap();
        let rest = &wire[1..];
        let flip = |d: char| match d {
            'N' => 'S',
            'S' => 'N',
            'E' => 'W',
            'W' => 'E',
            o => o,
        };
        let (rows, cols) = (self.dev.rows() as i64, self.dev.cols() as i64);
        if y < 0 {
            y = -1 - y;
            dir = flip(dir);
        }
        if x < 0 {
            x = -1 - x;
            dir = flip(dir);
        }
        if y > rows - 1 {
            y = 2 * rows - 1 - y;
            dir = flip(dir);
        }
        if x > cols - 1 {
            x = 2 * cols - 1 - x;
            dir = flip(dir);
        }
        (x as usize, y as usize, format!("{dir}{rest}"))
    }

    /// 空き領域のある DB（GW5AT-60B）の行き先（nextpnr の `create_nodes_with_empty_area` の `u_turn_N` など）。
    /// 左上の空き領域と、その右の 1 行（y = empty_y、x > empty_x）・その下の 1 列（x = empty_x、y > empty_y）は、
    /// 端と同じく折り返すか、飛び越す。`(sx, sy)` は線の出元のタイル。
    fn uturn_empty(&self, (ex, ey): (i64, i64), (sx, sy): (i64, i64), (x, y): (i64, i64), wire: &str) -> (usize, usize, String) {
        let (rows, cols) = (self.dev.rows() as i64, self.dev.cols() as i64);
        let rest = &wire[1..];
        let (mut x, mut y, mut d) = (x, y, wire.chars().next().unwrap());
        match d {
            'N' => {
                if y < 0 {
                    (y, d) = (-y - 1, 'S');
                } else if x < ex && y < ey {
                    (y, d) = (2 * ey - y - 1, 'S');
                } else if x > ex && sy > ey && y <= ey {
                    y -= 1;
                }
            }
            'S' => {
                if y > rows - 1 {
                    (y, d) = (2 * rows - y - 1, 'N');
                } else if x == ex && y >= ey {
                    (y, d) = (2 * ey - y - 1, 'N');
                } else if x > ex && sy < ey && y >= ey {
                    y += 1;
                }
            }
            'W' => {
                if x < 0 {
                    (x, d) = (-x - 1, 'E');
                } else if x < ex && y < ey {
                    (x, d) = (2 * ex - x - 1, 'E');
                } else if x <= ex && sx > ex && y > ey {
                    x -= 1;
                }
            }
            _ => {
                if x > cols - 1 {
                    (x, d) = (2 * cols - x - 1, 'W');
                } else if x >= ex && y == ey {
                    (x, d) = (2 * ex - x - 1, 'W');
                } else if x >= ex && sx < ex && y > ey {
                    x += 1;
                }
            }
        }
        (x as usize, y as usize, format!("{d}{rest}"))
    }
}

/// タイルにその名前のワイヤがあるか（PIP の行き先・元と BEL のピン）。nextpnr の `tt.has_wire`。
fn tile_has_wire(t: &crate::Tile, w: &str) -> bool {
    let in_table = |p: &crate::PipTable| p.contains_key(w) || p.values().any(|m| m.contains_key(w));
    in_table(&t.pips) || in_table(&t.clock_pips) || t.bels.values().any(|b| b.portmap.values().any(|v| v == w))
}

impl Arch {
    pub fn build(dev: &Device) -> Arch {
        let (cols, rows) = (dev.cols(), dev.rows());
        let has = |k: &str, t: u32| dev.tile_types.get(k).is_some_and(|v| v.contains(&t));
        let tile_class: Vec<Vec<TileClass>> = (0..rows)
            .map(|y| {
                (0..cols)
                    .map(|x| {
                        let t = dev.ttyp(x, y);
                        if has("C", t) || has("M", t) {
                            TileClass::Logic
                        } else if has("I", t) || ["IOBA", "IOBB"].iter().any(|b| dev.tile(x, y).bels.contains_key(*b)) {
                            // GW5AT-60B の J16・L6・M17 の IO のタイル（64・65・462）は Apicula の tile_types の I にない
                            TileClass::Io
                        } else {
                            TileClass::Other
                        }
                    })
                    .collect()
            })
            .collect();
        let has_dff67 = dev.chip_flags.iter().any(|f| f == "HAS_DFF67");
        let sd_ttypes = dev.ff_sel_ttypes();
        // GW5A 系の IO の B は隣のタイルにある（A のタイルの IOLOGICCLK0 などはその別名）。(列, 行) → B のタイル (列, 行)
        let iob_b_tile: HashMap<(usize, usize), (usize, usize)> = dev
            .nodes
            .iter()
            .filter_map(|(_, ws)| {
                let (r, c, _) = ws.iter().find(|w| w.2 == "IOLOGICCLK0")?;
                let (nr, nc, _) = ws.iter().find(|w| w.2 == "CLK0")?;
                Some(((*c as usize, *r as usize), (*nc as usize, *nr as usize)))
            })
            .collect();

        let mut b = Builder {
            dev,
            strs: Strs::default(),
            wires: Vec::new(),
            wire_idx: HashMap::default(),
            pips: Vec::new(),
            tables: HashMap::default(),
            unions: Vec::new(),
            bels: Vec::new(),
        };

        // タイルごとの BEL・ワイヤ・PIP（nextpnr と同じ列優先の順）
        for x in 0..cols {
            for y in 0..rows {
                let tile = dev.tile(x, y);
                match tile_class[y][x] {
                    TileClass::Logic => {
                        for i in 0..8 {
                            for c in ["A", "B", "C", "D"] {
                                b.wire(x, y, &format!("{c}{i}"));
                            }
                            b.wire(x, y, &format!("F{i}"));
                            b.wire(x, y, &format!("XD{i}"));
                            b.wire(x, y, &format!("Q{i}"));
                        }
                        for i in 0..8 {
                            let ins: Vec<(&str, String)> = vec![
                                ("I0", format!("A{i}")),
                                ("I1", format!("B{i}")),
                                ("I2", format!("C{i}")),
                                ("I3", format!("D{i}")),
                                ("F", format!("F{i}")),
                            ];
                            b.bel(x, y, &format!("LUT{i}"), BelType::Lut4, &ins);
                            if i < 6 || has_dff67 {
                                let (fs, ds) = (b.wire(x, y, &format!("F{i}")), b.wire(x, y, &format!("XD{i}")));
                                b.pips.push((x as u16, y as u16, fs, ds, PipKind::Internal));
                                // FF の D を LUT を通さずに SEL から取る（CLS の REGn_SD。公式ツールが FF → FF などに使う）
                                if i < 6 && sd_ttypes.contains(&dev.ttyp(x, y)) {
                                    let ss = b.wire(x, y, &format!("SEL{i}"));
                                    b.pips.push((x as u16, y as u16, ss, ds, PipKind::FfSel));
                                }
                                let j = if i < 6 { i / 2 } else { 2 };
                                let ff: Vec<(&str, String)> = vec![
                                    ("D", format!("XD{i}")),
                                    ("Q", format!("Q{i}")),
                                    ("CLK", format!("CLK{j}")),
                                    ("SET", format!("LSR{j}")),
                                    ("RESET", format!("LSR{j}")),
                                    ("PRESET", format!("LSR{j}")),
                                    ("CLEAR", format!("LSR{j}")),
                                    ("CE", format!("CE{j}")),
                                ];
                                b.bel(x, y, &format!("DFF{i}"), BelType::Dff, &ff);
                            }
                            if i < 6 {
                                let alu: Vec<(&str, String)> = vec![
                                    ("SUM", format!("F{i}")),
                                    ("COUT", format!("COUT{i}")),
                                    ("CIN", format!("CIN{i}")),
                                    ("I0", format!("A{i}")),
                                    ("I1", format!("B{i}")),
                                    ("I2", format!("C{i}")),
                                    ("I3", format!("D{i}")),
                                ];
                                b.bel(x, y, &format!("ALU{i}"), BelType::Alu, &alu);
                            }
                        }
                        for i in 0..4 {
                            let p: Vec<(&str, String)> = vec![
                                ("I0", format!("F{}", i * 2)),
                                ("I1", format!("F{}", i * 2 + 1)),
                                ("O", format!("OF{}", i * 2)),
                                ("S0", format!("SEL{}", i * 2)),
                            ];
                            b.bel(x, y, &format!("MUX{}", i * 2), BelType::Mux2Lut5, &p);
                        }
                        for i in 0..2 {
                            let p: Vec<(&str, String)> = vec![
                                ("I0", format!("OF{}", i * 4 + 2)),
                                ("I1", format!("OF{}", i * 4)),
                                ("O", format!("OF{}", i * 4 + 1)),
                                ("S0", format!("SEL{}", i * 4 + 1)),
                            ];
                            b.bel(x, y, &format!("MUX{}", i * 4 + 1), BelType::Mux2Lut6, &p);
                        }
                        let p: Vec<(&str, String)> =
                            vec![("I0", "OF5".into()), ("I1", "OF1".into()), ("O", "OF3".into()), ("S0", "SEL3".into())];
                        b.bel(x, y, "MUX3", BelType::Mux2Lut7, &p);
                        let p: Vec<(&str, String)> =
                            vec![("I0", "OF30".into()), ("I1", "OF3".into()), ("O", "OF7".into()), ("S0", "SEL7".into())];
                        b.bel(x, y, "MUX7", BelType::Mux2Lut8, &p);
                        // SSRAM（gowin_arch_gen.py の create_ssram_tiletype）。DI[i] は LUT5、WAD[i] は LUT4 の入力を通る。
                        // RAD[i] は LUT0 の入力だけを BEL のピンにし、LUT1〜3 の入力には配置で作る LUT のセルからつなぐ
                        if has("M", dev.ttyp(x, y)) {
                            let mut p: Vec<(String, String)> = Vec::new();
                            for (i, c) in ["A", "B", "C", "D"].iter().enumerate() {
                                p.push((format!("DI[{i}]"), format!("{c}5")));
                                p.push((format!("WAD[{i}]"), format!("{c}4")));
                                p.push((format!("RAD[{i}]"), format!("{c}0")));
                                p.push((format!("DO[{i}]"), format!("F{i}")));
                            }
                            p.push(("CLK".into(), "CLK2".into()));
                            p.push(("CE".into(), "CE2".into()));
                            p.push(("WRE".into(), "LSR2".into()));
                            let p: Vec<(&str, String)> = p.iter().map(|(a, w)| (a.as_str(), w.clone())).collect();
                            b.bel(x, y, "RAM16SDP4", BelType::Ssram, &p);
                        }
                    }
                    TileClass::Io => {
                        for name in ["IOBA", "IOBB"] {
                            let Some(bel) = tile.bels.get(name) else { continue };
                            let (Some(i), Some(o), Some(oe)) = (bel.portmap.get("I"), bel.portmap.get("O"), bel.portmap.get("OE"))
                            else {
                                continue;
                            };
                            let mut p: Vec<(&str, String)> = vec![("I", i.clone()), ("O", o.clone()), ("OEN", oe.clone())];
                            // ボトムの IO の BOTTOM_IO_PORT_A・B（出力のとき定数をつなぐ。GW2A などはワイヤ名が空でないものとする）
                            for k in ["BOTTOM_IO_PORT_A", "BOTTOM_IO_PORT_B"] {
                                if let Some(w) = bel.portmap.get(k).filter(|w| !w.is_empty()) {
                                    p.push((k, w.clone()));
                                }
                            }
                            b.bel(x, y, name, BelType::Iob, &p);
                        }
                        // IO ロジック（gowin_arch_gen.create_io_tiletype）。FCLK のワイヤは FCLKA・FCLKB
                        for name in ["IOLOGICA", "IOLOGICB"] {
                            // ピンのない IO ロジック（tile_types の I にない GW5AT-60B の IO のタイル）は使わない
                            let Some(bel) = tile.bels.get(name).filter(|b| !b.portmap.is_empty()) else { continue };
                            let mut pins: Vec<(&str, String)> = bel
                                .portmap
                                .iter()
                                .map(|(k, w)| (k.as_str(), if k == "FCLK" { format!("FCLK{}", &name[7..]) } else { w.clone() }))
                                .collect();
                            pins.sort();
                            // IO の中の FF の CE は CE0・CE1（公式ツールのビットストリームで確かめた。portmap の CE は
                            // IODELAY の VALUE と同じワイヤで、FF のものではない）。入力の FF（IREG_*）の Q は A なら F0、
                            // B なら Q0。GW5A 系の B は隣のタイル（IOLOGICB の設定もそこにある）の CE0 と F0
                            let site = &name[7..];
                            let gw5b = if site == "B" { iob_b_tile.get(&(x, y)).copied() } else { None };
                            let (ce, q) = match (site, gw5b) {
                                ("A", _) => ("CE0", "F0"),
                                (_, Some(_)) => ("CE0", "IOLOGICF0"),
                                _ => ("CE1", "Q0"),
                            };
                            let ce_w = gw5b.map_or((x, y, ce.to_string()), |(bx, by)| (bx, by, ce.to_string()));
                            // GW5AT-60B の IODELAY の動的な遅延 DLYSTEP[0..7]（Apicula の portmap にない。公式ツールの
                            // ビットストリームで 4 辺とも確かめた）。A はこのタイル、B は隣のタイル（fuse_cell_offset）のワイヤ
                            let mut dly = Vec::new();
                            if dev.family == "GW5AT-60B" {
                                let (ws, (wx, wy)) = match gw5b {
                                    Some(t) => (["A5", "A1", "D7", "B0", "B1", "B2", "B3", "B4"], t),
                                    None => (["A5", "A1", "D7", "SEL0", "B1", "B2", "B3", "B4"], (x, y)),
                                };
                                dly = ws.iter().enumerate().map(|(i, w)| (DLYSTEP_PINS[i], (wx, wy, w.to_string()))).collect();
                            }
                            let mut ipins = pins.clone();
                            ipins.push(("IREG_Q", q.to_string()));
                            let mut iext = vec![("IREG_CE", ce_w.clone())];
                            iext.extend(dly.iter().cloned());
                            b.bel_ext(x, y, &format!("{name}I"), BelType::Iologic, &ipins, &iext);
                            // 出力の FF（OREG_*）の D は IOB の I と同じワイヤ
                            let mut ext = dly;
                            if let Some(w) = tile.bels.get(&format!("IOB{site}")).and_then(|b| b.portmap.get("I")) {
                                pins.push(("OREG_D", w.clone()));
                                ext.push(("OREG_CE", ce_w));
                            }
                            b.bel_ext(x, y, &format!("{name}O"), BelType::Iologic, &pins, &ext);
                        }
                    }
                    TileClass::Other => {
                        let t = dev.ttyp(x, y);
                        // Apicula の DB で使えないことになっている場所も、INS_LOC で指せば使うので BEL を作る
                        if has("P", t)
                            && let Some(bel) = tile.bels.get("RPLLA")
                        {
                            let mut pins: Vec<(&str, String)> = bel.portmap.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                            pins.sort();
                            b.bel(x, y, "PLL", BelType::Pll, &pins);
                        }
                        // GW5A 系の DSP（gowin_arch_gen.create_dsp_5a_tiletype）: MULT12X12 が 2 個、MULTALU27X18、MULTADDALU12X12。
                        // ピンは DB の portmap のまま（演算子の鎖の CASI・CASO・SIA・SOA は専用の配線なので除く）
                        if has("D5A", t) {
                            for name in ["MULT12X1200", "MULT12X1201", "MULTALU27X1800", "MULTADDALU12X1200"] {
                                let Some(bel) = tile.bels.get(name) else { continue };
                                let mut pins: Vec<(&str, String)> = bel
                                    .portmap
                                    .iter()
                                    .filter(|(k, _)| !["CASI", "CASO", "SIA", "SOA"].iter().any(|p| k.starts_with(p)))
                                    .map(|(k, w)| (k.as_str(), w.clone()))
                                    .collect();
                                pins.sort();
                                b.bel(x, y, name, BelType::Dsp, &pins);
                            }
                        }
                        // DSP の乗算器（gowin_arch_gen.create_dsp_tiletype）。前置加算器・ALU54D などはまだ作らない。
                        // ピンは入力 A・B・ASIGN・BSIGN・ASEL・BSEL・CE0〜3・CLK0〜3・RESET0〜3 と出力 DOUT
                        if has("D", t) {
                            for (kind, n, w, wo) in [("MULT9X9", 4, 9, 18), ("MULT18X18", 2, 18, 36)] {
                                for mac in 0..2 {
                                    for idx in 0..n {
                                        let name = format!("{kind}{mac}{idx}");
                                        let Some(bel) = tile.bels.get(&name) else { continue };
                                        let mut want: Vec<String> = Vec::new();
                                        for s in ["A", "B"] {
                                            want.extend((0..w).map(|i| format!("{s}{i}")));
                                        }
                                        want.extend(["ASEL", "BSEL", "ASIGN", "BSIGN"].map(String::from));
                                        for s in ["CE", "CLK", "RESET"] {
                                            want.extend((0..4).map(|i| format!("{s}{i}")));
                                        }
                                        want.extend((0..wo).map(|i| format!("DOUT{i}")));
                                        let pins: Vec<(&str, String)> = want
                                            .iter()
                                            .filter_map(|k| bel.portmap.get(k).map(|w| (k.as_str(), w.clone())))
                                            .collect();
                                        b.bel(x, y, &name, BelType::Dsp, &pins);
                                    }
                                }
                            }
                            // 前置加算器と乗算器を 1 つの枠で使う PADD9<mac><idx>・PADD18<mac><idx>（本ツールの合成用）。
                            // 前置加算器の A・B は乗算器の A・B と同じワイヤ、乗算器のもう片方の値は C、ADDSUB で足すか引くか。
                            // ASIGN・BSIGN・ASEL・BSEL・CE・CLK・RESET と DOUT（積の幅）は同じ番号の乗算器の BEL のピン
                            for (kind, mk, n, w, wo) in [("PADD9", "MULT9X9", 4, 9, 18), ("PADD18", "MULT18X18", 2, 18, 36)] {
                                for mac in 0..2 {
                                    for idx in 0..n {
                                        let name = format!("{kind}{mac}{idx}");
                                        let (Some(pb), Some(mb)) = (tile.bels.get(&name), tile.bels.get(&format!("{mk}{mac}{idx}"))) else { continue };
                                        let mut pins: Vec<(String, String)> = Vec::new();
                                        for s in ["A", "B", "C"] {
                                            for i in 0..w {
                                                let k = format!("{s}{i}");
                                                if let Some(x) = pb.portmap.get(&k) {
                                                    pins.push((k, x.clone()));
                                                }
                                            }
                                        }
                                        if let Some(x) = pb.portmap.get("ADDSUB") {
                                            pins.push(("ADDSUB".into(), x.clone()));
                                        }
                                        let mut want: Vec<String> = ["ASEL", "BSEL", "ASIGN", "BSIGN"].map(String::from).to_vec();
                                        for s in ["CE", "CLK", "RESET"] {
                                            want.extend((0..4).map(|i| format!("{s}{i}")));
                                        }
                                        want.extend((0..wo).map(|i| format!("DOUT{i}")));
                                        for k in want {
                                            if let Some(x) = mb.portmap.get(&k) {
                                                pins.push((k, x.clone()));
                                            }
                                        }
                                        let pins: Vec<(&str, String)> = pins.iter().map(|(k, x)| (k.as_str(), x.clone())).collect();
                                        b.bel(x, y, &name, BelType::Dsp, &pins);
                                    }
                                }
                            }
                            // DSP を丸ごと使う MULT36X36（ピンは portmap のすべて。A・B の各ビットは A<i>0・A<i>1 の 2 本）と、
                            // 下位の 18x18 の符号を 0 にするピン ZERO_ASIGN0 など（nextpnr の gowin_arch_gen と同じ）
                            if let Some(bel) = tile.bels.get("MULT36X36") {
                                let mut pins: Vec<(String, String)> = bel.portmap.iter().map(|(k, w)| (k.clone(), w.clone())).collect();
                                for (pin, mb, port) in [
                                    ("ZERO_ASIGN0", "MULT18X1800", "ASIGN"),
                                    ("ZERO_BSIGN0", "MULT18X1800", "BSIGN"),
                                    ("ZERO_BSIGN1", "MULT18X1801", "BSIGN"),
                                    ("ZERO_ASIGN1", "MULT18X1810", "ASIGN"),
                                ] {
                                    if let Some(w) = tile.bels.get(mb).and_then(|b| b.portmap.get(port)) {
                                        pins.push((pin.into(), w.clone()));
                                    }
                                }
                                pins.sort();
                                let pins: Vec<(&str, String)> = pins.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                                b.bel(x, y, "MULT36X36", BelType::Dsp, &pins);
                            }
                            // マクロを丸ごと使う MULTALU18X18<mac>・MULTADDALU18X18<mac>・MULTALU36X18<mac>（ピンは portmap のすべて。名前は
                            // nextpnr のパッキング後と同じ A01、C53、ACCLOAD0、ALUSEL4 など）
                            for kind in ["MULTALU18X18", "MULTADDALU18X18", "MULTALU36X18"] {
                                for mac in 0..2 {
                                    let name = format!("{kind}{mac}");
                                    let Some(bel) = tile.bels.get(&name) else { continue };
                                    let mut pins: Vec<(&str, String)> = bel.portmap.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                                    pins.sort();
                                    b.bel(x, y, &name, BelType::Dsp, &pins);
                                }
                            }
                        }
                        if has("B", t)
                            && let Some(bel) = tile.bels.get("BSRAM")
                        {
                            let mut pins: Vec<(&str, String)> = bel.portmap.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                            pins.sort();
                            b.bel(x, y, "BSRAM", BelType::Bsram, &pins);
                        }
                    }
                }
                if let Some(((gy, gx), w)) = &dev.gsr_wire
                    && (*gx as usize, *gy as usize) == (x, y)
                {
                    b.bel(x, y, "GSR", BelType::Gsr, &[("GSRI", w.clone())]);
                }
                // 内蔵発振器（gowin_arch_gen の extra_func の 'osc'。ピンはタイルの BEL のもの）
                if let Some((oy, ox, t)) = &dev.osc
                    && (*ox as usize, *oy as usize) == (x, y)
                    && let Some(bel) = tile.bels.get(t)
                {
                    let mut pins: Vec<(&str, String)> = bel.portmap.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                    pins.sort();
                    b.bel(x, y, t, BelType::Osc, &pins);
                }
                for g in dev.gtr.iter().filter(|g| (g.col as usize, g.row as usize) == (x, y)) {
                    let ext: Vec<(&str, (usize, usize, String))> = g
                        .inputs
                        .iter()
                        .chain(&g.outputs)
                        .map(|(p, (r, c, w))| (p.as_str(), (*c as usize, *r as usize, w.clone())))
                        .collect();
                    b.bel_ext(x, y, &g.typ, BelType::Gtr, &[], &ext);
                }
                if let Some(j) = &dev.jtag
                    && (j.col as usize, j.row as usize) == (x, y)
                {
                    let taps: Vec<(String, (u32, u32, String))> =
                        j.taps.iter().map(|(p, w)| (crate::jtag_tap_pin(p), w.clone())).collect();
                    let ext: Vec<(&str, (usize, usize, String))> = j
                        .inputs
                        .iter()
                        .chain(&j.outputs)
                        .chain(&taps)
                        .map(|(p, (r, c, w))| (p.as_str(), (*c as usize, *r as usize, w.clone())))
                        .collect();
                    b.bel_ext(x, y, "GW_JTAG", BelType::Jtag, &[], &ext);
                }
                if let Some(h) = dev.hclk_pips.get(&(y as u32, x as u32)) {
                    b.pip_table(x, y, h, PipKind::Hclk);
                    // HCLK の分周器（gowin_arch_gen.create_hclk_switch_matrix）
                    let mut names: Vec<&String> = tile.bels.keys().filter(|n| n.starts_with("CLKDIV_HCLK")).collect();
                    names.sort();
                    for name in names {
                        let mut pins: Vec<(&str, String)> = tile.bels[name].portmap.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                        pins.sort();
                        b.bel(x, y, name, BelType::Clkdiv, &pins);
                    }
                }
                // GW5A 系の CLKDIV（extra_func の 'clkdiv'。BEL の名前は nextpnr と同じ CLKDIV_{番号}）
                for c in dev.clkdiv5a.iter().filter(|c| (c.col as usize, c.row as usize) == (x, y)) {
                    let pins: Vec<(&str, String)> = c.pins.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                    b.bel(x, y, &format!("CLKDIV_{}", c.idx), BelType::Clkdiv, &pins);
                }
                for c in dev.clkdiv2_5a.iter().filter(|c| (c.col as usize, c.row as usize) == (x, y)) {
                    let pins: Vec<(&str, String)> = c.pins.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                    b.bel(x, y, &format!("CLKDIV2_{}", c.idx), BelType::Clkdiv, &pins);
                }
                // DCS（gowin_arch_gen の extra_func の 'dcs'。BEL の名前は nextpnr と同じ DCS{番号}。入力から出力への PIP は作らない:
                // DCS の出力のネットは、配線でスパインを出発点にする）
                for c in dev.dcs.iter().filter(|c| (c.col as usize, c.row as usize) == (x, y)) {
                    let mut pins: Vec<(String, String)> = vec![("CLKOUT".into(), c.clkout.clone()), ("SELFORCE".into(), c.selforce.clone())];
                    pins.extend(c.clk.iter().enumerate().map(|(i, w)| (format!("CLK{i}"), w.clone())));
                    pins.extend(c.clksel.iter().enumerate().map(|(i, w)| (format!("CLKSEL{i}"), w.clone())));
                    let pins: Vec<(&str, String)> = pins.iter().map(|(k, w)| (k.as_str(), w.clone())).collect();
                    b.bel(x, y, &format!("DCS{}", c.idx), BelType::Dcs, &pins);
                }
                // GW5AT-60B の DHCE（HCLK のタイルに線ごとに 1 つ）
                if dev.dhce_sites().iter().any(|s| (s.col as usize, s.row as usize) == (x, y)) {
                    for (k, w) in crate::DHCE_CEN_WIRES.iter().enumerate() {
                        b.bel(x, y, &format!("DHCE{k}"), BelType::Dhce, &[("CEN", w.to_string())]);
                    }
                }
                // GW5A 系の PLLA（gowin_arch_gen の extra_func の 'pll'。BEL の名前は nextpnr と同じ PLL）
                if let Some(p) = dev.plla.iter().find(|p| (p.col as usize, p.row as usize) == (x, y)) {
                    let pins: Vec<(&str, String)> = p.inputs.iter().chain(&p.outputs).map(|(k, w)| (k.as_str(), w.clone())).collect();
                    b.bel(x, y, "PLL", BelType::Pll, &pins);
                }
                b.pip_table(x, y, &tile.pips, PipKind::Normal);
                b.pip_table(x, y, &tile.clock_pips, PipKind::Clock);
            }
        }

        // タイルをまたぐノード（gowin_arch_gen.create_nodes）
        let dirs = [('N', (0i64, -1i64)), ('S', (0, 1)), ('W', (-1, 0)), ('E', (1, 0))];
        let empty = dev.empty_cell_col.zip(dev.empty_cell_row);
        if let Some((ex, ey)) = empty {
            b.nodes_with_empty_area(&tile_class, (ex, ey));
        }
        for y in (0..rows).filter(|_| empty.is_none()) {
            for x in 0..cols {
                let (xi, yi) = (x as i64, y as i64);
                for i in [1, 2] {
                    let n = vec![(x, y, format!("SN{i}0")), b.uturn(xi, yi - 1, &format!("N1{i}1")), b.uturn(xi, yi + 1, &format!("S1{i}1"))];
                    b.join(&n);
                    let n = vec![(x, y, format!("EW{i}0")), b.uturn(xi - 1, yi, &format!("W1{i}1")), b.uturn(xi + 1, yi, &format!("E1{i}1"))];
                    b.join(&n);
                }
                for (d, (ox, oy)) in dirs {
                    for i in [0, 3] {
                        let n = vec![(x, y, format!("{d}1{i}0")), b.uturn(xi + ox, yi + oy, &format!("{d}1{i}1"))];
                        b.join(&n);
                    }
                    for i in 0..8 {
                        let n = vec![
                            (x, y, format!("{d}2{i}0")),
                            b.uturn(xi + ox, yi + oy, &format!("{d}2{i}1")),
                            b.uturn(xi + ox * 2, yi + oy * 2, &format!("{d}2{i}2")),
                        ];
                        b.join(&n);
                    }
                    for i in 0..4 {
                        let n = vec![
                            (x, y, format!("{d}8{i}0")),
                            b.uturn(xi + ox * 4, yi + oy * 4, &format!("{d}8{i}4")),
                            b.uturn(xi + ox * 8, yi + oy * 8, &format!("{d}8{i}8")),
                        ];
                        b.join(&n);
                    }
                }
                let logic = tile_class[y][x] == TileClass::Logic;
                if x < cols - 1 && logic && tile_class[y][x + 1] == TileClass::Logic {
                    b.join(&[(x, y, "OF30".into()), (x + 1, y, "OF3".into())]);
                }
                if logic {
                    for i in 0..5 {
                        b.join(&[(x, y, format!("COUT{i}")), (x, y, format!("CIN{}", i + 1))]);
                    }
                    if x > 1 && tile_class[y][x - 1] == TileClass::Logic {
                        b.join(&[(x, y, "CIN0".into()), (x - 1, y, "COUT5".into())]);
                    }
                }
            }
        }
        let lw = crate::lw::lw_desc(&dev.family);
        // 分割された縦の長配線と、そこから行に配る LB 配線（空き領域のある DB では nextpnr も作らない。GW5AT-60B は LW に使うので作る）
        let g5 = lw.as_ref().and_then(|l| l.g5.as_ref());
        for seg in dev.segments.iter().filter(|_| empty.is_none() || g5.is_some()) {
            let mut lt = vec![(seg.x, seg.top_row, seg.top_wire.clone()), (seg.x, seg.bottom_row, seg.bottom_wire.clone())];
            for row in seg.min_y..=seg.max_y {
                lt.push((seg.x, row, format!("LT0{}", 1 + (seg.idx / 4) * 3)));
                let mut n = vec![(seg.x, row, format!("LBO{}", seg.idx / 4))];
                for col in seg.min_x..=seg.max_x {
                    n.push((col, row, format!("LB{}1", seg.idx)));
                }
                b.join(&n);
            }
            b.join(&lt);
        }
        // 長配線（LW）の網: 入口の CLK2 と中心のコード、中心のトラックとスパインのタイル、スパインと区間の上の端のタップ（crate::lw）
        if let Some(lw) = &lw {
            for ((x, y, code), w) in lw.entries.iter().zip(&lw.entry_wires) {
                let mut n = vec![(*x, *y, w.clone())];
                n.extend(lw.center_tiles.iter().map(|&(cx, cy)| (cx, cy, code.clone())));
                b.join(&n);
            }
        }
        // GW5AT-60B: 中心のトラックと、区間の端のタップの SPCLK
        if let Some(g) = g5 {
            for k in 0..8 {
                let mut n = vec![(g.mux.0, g.mux.1, crate::lw::Gw5aLw::track_wire(k))];
                for seg in dev.segments.iter().filter(|s| s.idx == k) {
                    if let Some((row, _)) = g.tap_end(seg) {
                        n.push((seg.x, row, crate::lw::Gw5aLw::tap_wire(k).to_string()));
                    }
                }
                n.sort();
                n.dedup();
                b.join(&n);
            }
        }
        if let Some(lw) = lw.as_ref().filter(|l| l.g5.is_none()) {
            for k in 0..8 {
                for (c, name) in [(lw.top[k], format!("LWT{k}")), (lw.bottom[k], format!("LWB{k}"))] {
                    let mut n = vec![(c.0, c.1, name.clone())];
                    n.extend(lw.spines.iter().filter(|s| s.track == k && s.src == name).map(|s| (s.x, s.y, name.clone())));
                    n.dedup();
                    b.join(&n);
                }
            }
            for sp in &lw.spines {
                let mut n = vec![(sp.x, sp.y, sp.dest.clone())];
                for seg in dev.segments.iter().filter(|g| g.idx == sp.track && g.top_row == sp.row && (g.x <= lw.split_x) == sp.left) {
                    n.push((seg.x, seg.top_row, crate::lw::LwDesc::tap_wire(sp.track).to_string()));
                }
                b.join(&n);
            }
        }
        // Apicula の nodes から作るノード（nextpnr の create_global_nodes）。nextpnr はこれにファンアウトの種類を付けない
        let global_from = b.unions.len();
        for (_, ws) in &dev.nodes {
            if ws.len() < 2 {
                continue;
            }
            let mut ws: Vec<(usize, usize, String)> = ws.iter().map(|(r, c, w)| (*c as usize, *r as usize, w.clone())).collect();
            ws.sort_by(|a, b| (a.1, a.0, &a.2).cmp(&(b.1, b.0, &b.2)));
            b.join(&ws);
        }

        // ノードを決める
        let nw = b.wires.len();
        let mut uf = UnionFind { p: (0..nw as u32).collect() };
        for &(a, c) in &b.unions {
            uf.union(a, c);
        }
        let mut node_of_root: HashMap<u32, NodeId> = HashMap::default();
        let mut node_root = Vec::new();
        let mut wire_node = HashMap::with_capacity_and_hasher(nw, Default::default());
        let mut wnode = vec![0u32; nw];
        for (i, wk) in b.wires.iter().enumerate() {
            let r = uf.find(i as u32);
            let n = *node_of_root.entry(r).or_insert_with(|| {
                node_root.push(b.wires[r as usize]);
                (node_root.len() - 1) as NodeId
            });
            wire_node.insert(*wk, n);
            wnode[i] = n;
        }
        let nn = node_root.len();

        // PIP（重複は除く）
        let mut pips = Vec::with_capacity(b.pips.len());
        // 先のワイヤ → そこに入る PIP のうち最後に加えたものと、その元のワイヤ・1 つ前のもの。
        // ワイヤはタイルごとに別なので、同じ先のワイヤの PIP だけ見れば重複がわかる（全部の PIP のハッシュ表より 10 倍ほど速い）
        const NONE: u32 = u32::MAX;
        let mut last = vec![NONE; nw];
        let mut chain: Vec<(u32, u32)> = Vec::with_capacity(b.pips.len());
        for &(x, y, sw, dw, kind) in &b.pips {
            let (s, d) = (b.wires[sw as usize].2, b.wires[dw as usize].2);
            let mut k = last[dw as usize];
            while k != NONE && chain[k as usize].0 != sw {
                k = chain[k as usize].1;
            }
            if k != NONE {
                continue;
            }
            chain.push((sw, last[dw as usize]));
            last[dw as usize] = pips.len() as u32;
            let (from, to) = (wnode[sw as usize], wnode[dw as usize]);
            pips.push(ArchPip { x, y, src: s, dest: d, from, to, kind });
        }
        let csr = |key: &dyn Fn(&ArchPip) -> NodeId| {
            let mut cnt = vec![0u32; nn + 1];
            for p in &pips {
                cnt[key(p) as usize + 1] += 1;
            }
            for i in 0..nn {
                cnt[i + 1] += cnt[i];
            }
            let mut pos = cnt.clone();
            let mut v = vec![0u32; pips.len()];
            for (i, p) in pips.iter().enumerate() {
                let k = key(p) as usize;
                v[pos[k] as usize] = i as PipId;
                pos[k] += 1;
            }
            (cnt, v)
        };
        let (out_start, out_pips) = csr(&|p| p.from);
        let (in_start, in_pips) = csr(&|p| p.to);

        let mut bels = Vec::new();
        let mut bel_index = HashMap::default();
        for (x, y, name, typ, pins) in b.bels {
            let pins = pins.into_iter().map(|(p, w)| (p, wnode[w as usize])).collect();
            bel_index.insert((x, y, name.clone()), bels.len());
            bels.push(ArchBel { x, y, name, typ, pins });
        }

        let mut strs = b.strs;
        let (vcc, vss) = (strs.id("VCC"), strs.id("VSS"));
        let mut const_nodes: Vec<(NodeId, bool)> = Vec::new();
        for (wk, &n) in &wire_node {
            if wk.2 == vcc || wk.2 == vss {
                const_nodes.push((n, wk.2 == vcc));
            }
        }
        const_nodes.sort();
        const_nodes.dedup();
        // ノードの種類: 含まれるワイヤのうち、ファンアウトで遅延が変わる種類のもの（nextpnr の fanout_node_class）
        let none = strs.id("");
        let mut sym_class: HashMap<Sym, Sym> = HashMap::default();
        let mut node_class = vec![none; nn];
        let mut global_node = vec![false; nn];
        for &(a, c) in &b.unions[global_from..] {
            global_node[wnode[a as usize] as usize] = true;
            global_node[wnode[c as usize] as usize] = true;
        }
        for (i, &(_, _, s)) in b.wires.iter().enumerate() {
            let c = *sym_class.entry(s).or_insert_with(|| match dev.wire_delay.get(strs.name(s)) {
                Some(c) if FANOUT_CLASSES.iter().any(|f| f.0 == c) => strs.id(c),
                _ => none,
            });
            let n = wnode[i] as usize;
            if c != none && node_class[n] == none && !global_node[n] {
                node_class[n] = c;
            }
        }

        // LW のタップから入ってよい区間の端（GW2A-18 は上の端、GW5AT-60B は Gw5aLw::tap_end）
        let lw_top_end = match (&lw, g5) {
            (Some(_), Some(g)) => dev
                .segments
                .iter()
                .filter_map(|s| {
                    let (row, w) = g.tap_end(s)?;
                    Some((s.x as u16, row as u16, strs.get(&w)?))
                })
                .collect(),
            (Some(_), None) => dev.segments.iter().filter_map(|g| Some((g.x as u16, g.top_row as u16, strs.get(&g.top_wire)?))).collect(),
            (None, _) => Default::default(),
        };
        Arch {
            cols,
            rows,
            strs,
            tile_class,
            wire_node,
            node_root,
            node_class,
            pips,
            out_start,
            out_pips,
            in_start,
            in_pips,
            bels,
            bel_index,
            const_nodes,
            lw_top_end,
            lw_segments: if lw.is_some() { dev.segments.clone() } else { Vec::new() },
            lw,
        }
    }

    /// タイル (x, y) の、ワイヤ `src` から `dest` への PIP。
    pub fn find_pip(&self, x: u16, y: u16, src: Sym, dest: Sym) -> Option<PipId> {
        let n = *self.wire_node.get(&(x, y, dest))? as usize;
        self.in_pips[self.in_start[n] as usize..self.in_start[n + 1] as usize].iter().copied().find(|&p| {
            let p = &self.pips[p as usize];
            (p.x, p.y, p.src, p.dest) == (x, y, src, dest)
        })
    }

    /// すべての PIP について `f` を並行して計算する（PIP の番号順）。
    pub fn par_pips<T: Send>(&self, f: impl Fn(PipId) -> T + Sync) -> Vec<T> {
        let n = self.pips.len();
        let threads = std::thread::available_parallelism().map_or(1, |t| t.get()).min(8);
        let step = n.div_ceil(threads).max(1);
        std::thread::scope(|s| {
            let f = &f;
            let hs: Vec<_> =
                (0..n).step_by(step).map(|a| s.spawn(move || (a..(a + step).min(n)).map(|p| f(p as PipId)).collect::<Vec<T>>())).collect();
            hs.into_iter().flat_map(|h| h.join().expect("PIP の表の計算が止まった")).collect()
        })
    }

    pub fn num_nodes(&self) -> usize {
        self.node_root.len()
    }

    pub fn downhill(&self, n: NodeId) -> &[PipId] {
        &self.out_pips[self.out_start[n as usize] as usize..self.out_start[n as usize + 1] as usize]
    }

    pub fn uphill(&self, n: NodeId) -> &[PipId] {
        &self.in_pips[self.in_start[n as usize] as usize..self.in_start[n as usize + 1] as usize]
    }

    /// (x, y, ワイヤ名) のノード。
    pub fn node(&self, x: usize, y: usize, wire: &str) -> Option<NodeId> {
        let s = self.strs.get(wire)?;
        self.wire_node.get(&(x as u16, y as u16, s)).copied()
    }

    pub fn node_name(&self, n: NodeId) -> String {
        let (x, y, s) = self.node_root[n as usize];
        format!("X{x}Y{y}/{}", self.strs.name(s))
    }

    pub fn pip_name(&self, p: PipId) -> String {
        let p = &self.pips[p as usize];
        format!("X{}Y{}/{}/{}", p.x, p.y, self.strs.name(p.dest), self.strs.name(p.src))
    }

    pub fn bel(&self, x: usize, y: usize, name: &str) -> Option<&ArchBel> {
        self.bel_index.get(&(x as u16, y as u16, name.to_string())).map(|&i| &self.bels[i])
    }
}
