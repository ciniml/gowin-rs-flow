//! 配置（焼きなまし法）。
//!
//! 単位は ALU チェーン（タイルの ALU0 から x 方向に連続）、LUT + FF の組、MUX2_LUT の組、SSRAM（M タイルを丸ごと使う）、
//! DSP のサイトの中身（2 つのマクロを丸ごと、別のサイトと入れ替える。DSP のピンの位置はサイトの左端からのずれで見る）。費用は各ネットの外接矩形の半周長（HPWL）の和
//! （クロックと定数のネットは除く）。温度・探索範囲の調整は VPR と同じ方式。

use std::collections::{HashMap, HashSet};

use anyhow::{Result, bail};
use gowin_chipdb::arch::{Arch, TileClass};

use crate::design::{CellId, Design, NetId};
use crate::pack::{Packed, ff_key};
use crate::region;
use crate::timing::{DelayTable, build_graph};
use gowin_sta::delay::{Delay, DelayModel};
use gowin_sta::delay::Edge;
use gowin_sta::graph::{Domain, Path, Rel, TimingGraph};

mod global;
pub use global::GlobalOptions;

#[cfg(feature = "gpu")]
#[path = "gpu.rs"]
mod gpu;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Occ {
    Free,
    Lc(usize),
    Chain(usize),
    Wide(usize),
    Ssram(usize),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Unit {
    Lc(usize),
    Chain(usize),
    Wide(usize),
    Ssram(usize),
    Fixed(usize, usize),
    /// DSP のセル（`DspPlan::cells` の番号）。
    Dsp(usize),
}

/// LUT がデバイスに入りきらない。
#[derive(Debug)]
pub struct NoRoom {
    /// 置きたい LUT（FF だけのものも 1 つ使う）の数。
    pub lcs: usize,
    /// そのうち FF の D に素通しする LUT の数。
    pub pass: usize,
    /// ALU・SSRAM・MUX2_LUT の組を置いたあとの、空いている場所の数。
    pub free: usize,
}

impl std::fmt::Display for NoRoom {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "LUT を置ける場所がない（置きたい数 {}（うち FF への素通し {}）、ALU などを置いたあとの空き {}）", self.lcs, self.pass, self.free)
    }
}

impl std::error::Error for NoRoom {}

#[derive(Clone, Debug)]
pub struct PlaceOptions {
    pub seed: u64,
    /// 温度ごとの試行回数の係数（試行回数 = inner × 単位数^(4/3)）。
    pub inner: f64,
    /// 費用のうちタイミングの割合（0 なら配線長だけ）。
    pub timing: f64,
    /// 重要度の指数の最終値（1 から上げていく）。
    pub crit_exp: f64,
    /// 温度ごとの試行回数の上限（単位数が [`SCALE_UNITS`] まで。それより大きな設計では単位数の 1.5 乗に比例して増やす）。
    /// inner × 単位数^(4/3) まで増やさなくても、最大周波数はシードによるばらつきの中に収まる。
    pub max_moves: usize,
    /// 試行回数の上限に掛ける倍率（混雑で配線できなかったときに増やす）。
    pub effort: f64,
    /// 重要な接続の相手へ寄せる移動の割合。
    pub crit_move: f64,
    /// 広い探索: 探索範囲をゆっくり狭め、つながる相手の中央へ向かう移動を混ぜる。セルを遠くまで運べるので、大きな設計の
    /// 配線長が大きく縮む。小さな設計では最大周波数が下がる。None なら単位数で決める（[`WIDE_UNITS`]。
    /// `effort` を上げたときも使う）。
    pub wide: Option<bool>,
    /// 初期温度 = ランダムな移動の費用変化の標準偏差 × これ。
    pub t0_scale: f64,
    /// 冷却の速さ λ。次の温度 = t × exp(−λ t / σ)（Huang の方式。σ はその温度での費用の揺らぎの標準偏差）。
    /// 高温では費用が温度のわりに揺れない（何も決まっていない）ので速く、配置が固まっていく温度ではゆっくり冷やす。
    pub cooling: f64,
    /// 出力のパッドだけを駆動する FF・入力のパッドの値をそのまま取り込む FF を IO の中に入れる（公式ツールの既定と同じ）。
    pub io_ff: bool,
    /// 焼きなましの前に大域配置をする（[`global`]）。None なら単位数が [`GLOBAL_UNITS`] 以上のとき。
    pub global: Option<bool>,
    pub global_opts: GlobalOptions,
    /// 大域配置をしたときの焼きなましの初期温度の係数（`t0_scale` の代わり）と、探索範囲の初期値（デバイスの大きさに対する割合）。
    /// 0.5 では大域配置の結果が崩れる（60K の USB3 で配線長の費用が 35 万 → 165 万に上がってから焼きなまし直し、79 温度）。
    /// 0.1 で 48 温度になり、配線長も見積もりも良い（USB3 の 8 シードの最良で制約に対する割合 1.199 → 1.058、25K の
    /// DisplayPort の 16 シードの中央値 161 → 175 MHz）。0.02 はさらに速いが、見積もりは 0.1 より悪い
    pub global_t0: f64,
    pub global_rlim: f64,
    /// 前の配置（`hint`）から始めるときの初期温度と探索範囲（`global_t0`・`global_rlim` と同じ尺度）。
    pub hint_t0: f64,
    pub hint_rlim: f64,
    /// 普通の IO に使う兼用ピンの種類（`SSPI`・`MSPI`・`READY`・`DONE`・`JTAG`。公式ツールの use_sspi_as_gpio など）。
    pub gpio_pins: Vec<String>,
    /// 焼きなましの LC の移動を GPU（CUDA）で試す。feature `gpu` でビルドしたときだけ使える。
    pub gpu: bool,
    /// 関係のあるクロックの組（送り側のネットの名前・端、受け側のネットの名前・端、端の関係）。
    /// またぐ経路の重要度を、端の間隔に対する必要な間隔の割合にする（[`gowin_sta::pnr::PnrTiming::relations`]）。
    pub cross: Vec<(String, Edge, String, Edge, Rel)>,
    /// クロックのネットの名前と制約の周期（ps。SDC と、PLL などで作ったものはその設定から）。配置の見積もりの良さを、
    /// ビルドの STA と同じ尺度（クロックごとの「必要な周期 / 制約」の最大。制約のないクロックは 1 µs で割る）で比べるのに使う。
    pub clock_periods: Vec<(String, i64)>,
    /// 前の配置（セルの名前 → タイルとタイルの中の場所。場所が分からなければ u8::MAX）。
    /// あれば大域配置の代わりにそこから始める（複製のあとのやり直しなど）。
    pub hint: Option<std::sync::Arc<HashMap<String, (u16, u16, u8)>>>,
    /// 最後に、制約に届かない経路の上の LC を経路の前後の相手の中ほどへ動かす時間の上限（秒。0 ならしない。[`straighten`]）。
    pub straighten: f64,
}

impl PlaceOptions {
    /// 最大周波数より速さを優先する設定。
    pub fn fast(mut self) -> Self {
        self.cooling = 5.0;
        self.max_moves = 50_000;
        self
    }
}

impl Default for PlaceOptions {
    fn default() -> Self {
        PlaceOptions {
            seed: 1,
            inner: 10.0,
            timing: 0.35,
            crit_exp: 20.0,
            max_moves: 100_000,
            effort: 1.0,
            crit_move: 0.2,
            wide: None,
            t0_scale: 20.0,
            io_ff: true,
            global: None,
            global_opts: GlobalOptions::default(),
            global_t0: 0.1,
            global_rlim: 0.15,
            hint_t0: 0.05,
            hint_rlim: 0.03,
            straighten: 30.0,
            gpio_pins: Vec::new(),
            cross: Vec::new(),
            clock_periods: Vec::new(),
            hint: None,
            cooling: 3.0,
            gpu: false,
        }
    }
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        // xorshift64*
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545F4914F6CDD1D)
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[derive(Clone)]
struct Placer<'a> {
    /// 費用を評価した移動の数。
    evals: usize,
    /// 中央へ向かう移動の割合。
    median: f64,
    /// 重要な接続の相手へ寄せる移動の割合。
    crit_move: f64,
    /// 中央を求める作業領域。
    buf_med: [Vec<u32>; 2],
    d: &'a Design,
    p: &'a Packed,
    cols: usize,
    rows: usize,
    logic: Vec<Vec<bool>>,
    /// FF を置けないスライス (x, y, スライス)。GW5AT-60B では GSR の入力が論理タイルの LSR1 のワイヤなので、
    /// そのスライスの FF のリセットとぶつかる。
    ff_block: Vec<(usize, usize, usize)>,
    /// SSRAM を置けるタイル（M タイル）。
    mtile: Vec<Vec<bool>>,
    ssram_loc: Vec<(usize, usize)>,
    ssram_nets: Vec<Vec<NetId>>,
    ssram_conns: Vec<Vec<usize>>,
    /// occ[y][x][z]
    occ: Vec<Vec<[Occ; 8]>>,
    lc_loc: Vec<(usize, usize, usize)>,
    chain_loc: Vec<(usize, usize)>,
    /// (x, y, z0)
    wide_loc: Vec<(usize, usize, usize)>,
    wide_nets: Vec<Vec<NetId>>,
    wide_conns: Vec<Vec<usize>>,
    wide_key: Vec<Vec<u32>>,
    /// ネット → 単位
    net_units: Vec<Vec<Unit>>,
    /// 単位の多いネットの外接矩形を差分で求めるための情報。
    big: BigNets,
    /// (チェーン, ネット) → そのネットにつながる最初の ALU のタイルのずれ。
    chain_net_dx: FastMap<(usize, NetId), usize>,
    /// ネットの外接矩形（いまの配置）。
    boxes: Vec<Box4>,
    /// delta の結果（試している移動のあとのネットの外接矩形・接続の遅延）と、LC の移動の作業用の並び。
    new_box: Vec<Box4>,
    new_delay: Vec<f64>,
    buf_nets: Vec<NetId>,
    buf_conns: Vec<usize>,
    /// 単位 → ネット
    lc_nets: Lists,
    chain_nets: Vec<Vec<NetId>>,
    net_cost: Vec<f64>,
    /// FF の制御信号の組の番号（同じ組なら同じ番号。FF がなければ 0）。
    lc_key: Vec<u32>,
    table: &'a DelayTable,
    /// セル → (単位, チェーン内のタイルのずれ)。
    cell_unit: Vec<Option<(Unit, usize)>>,
    /// タイミングの対象の接続。
    conns: Vec<Conn>,
    /// `conns` と同じ並び。
    wires: Vec<Wire>,
    flat: Flat,
    lc_conns: Lists,
    chain_conns: Vec<Vec<usize>>,
    /// 費用の重み。
    w_wire: f64,
    w_time: f64,
    /// 直前の [`Placer::update_timing`] の、クロックごとの必要な周期（ps）。
    periods: Vec<i64>,
    /// 直前の [`Placer::update_timing`] の見積もりの良さ（[`PlaceOptions::clock_periods`] の尺度。小さいほど良い）。
    score: f64,
    /// DSP: 中身の組（最初のサイトの番号）→ いまのサイト。
    dsp_site: Vec<usize>,
    /// 中身の組 → セル（`DspPlan::cells` の番号）。
    dsp_group: Vec<Vec<usize>>,
    /// (セル, ネット) → そのネットのピンのサイトの左端からの x のずれ。
    dsp_pin_dx: FastMap<(usize, NetId), usize>,
    dsp_nets: Vec<Vec<NetId>>,
    dsp_conns: Vec<Vec<usize>>,
    /// 動かせる組（セルがあり、サイトをまたぐ鎖がない）。
    dsp_movable: Vec<usize>,
    /// サイトの種類（DSP・BSRAM）→ その種類のサイト。
    dsp_kind_sites: Vec<Vec<usize>>,
    /// 単位 → 配置の領域（[`region::NONE`] なら制約なし）。
    lc_reg: Vec<u16>,
    chain_reg: Vec<u16>,
    wide_reg: Vec<u16>,
    ssram_reg: Vec<u16>,
    /// excl[y][x]: そのタイルを占める exclusive の領域（ほかの単位は置けない）。
    excl: Vec<Vec<u16>>,
    /// 領域の幅（列の数。矩形のうち最も広いもの）。
    reg_width: Vec<usize>,
}

/// 単位の多いネット（リセット・CE など）は、動かすたびに全部の単位の位置を見直すと遅い。
/// 列・行ごとの単位の数を持っておき、動いた単位の分だけ直して外接矩形を求める。
#[derive(Default, Clone)]
struct BigNets {
    /// ネット → 番号（単位の多いネットでなければ u32::MAX）
    id: Vec<u32>,
    /// (単位, 番号) → そのネットのピンの、単位の位置からの x のずれ
    dx: FastMap<(Unit, usize), u32>,
    /// 番号 → 列ごと・行ごとの単位の数
    hx: Vec<Vec<u32>>,
    hy: Vec<Vec<u32>>,
    /// いま試している移動で変わる位置（番号, 元の位置, 新しい位置）。commit で確定する
    pending: Vec<(usize, Pos, Pos)>,
}

impl BigNets {
    fn shift(&mut self, b: usize, from: Pos, to: Pos) {
        self.hx[b][from.0 as usize] -= 1;
        self.hy[b][from.1 as usize] -= 1;
        self.hx[b][to.0 as usize] += 1;
        self.hy[b][to.1 as usize] += 1;
    }
}

type Pos = (u32, u32);

/// 外接矩形（両端を含む）。
#[derive(Clone, Copy, PartialEq, Debug)]
struct Box4 {
    x0: u32,
    x1: u32,
    y0: u32,
    y1: u32,
}

impl Box4 {
    fn half(self) -> f64 {
        ((self.x1 - self.x0) + (self.y1 - self.y0)) as f64
    }
}

/// 区間 `lo..=hi` の中の点の 1 つが `from` から `to` へ動いたあとの区間。残りの点を見ないと決まらなければ None。
fn shift_span((lo, hi): (u32, u32), from: u32, to: u32) -> Option<(u32, u32)> {
    if from == to {
        return Some((lo, hi));
    }
    if (from == lo && to > lo) || (from == hi && to < hi) {
        return None;
    }
    Some((lo.min(to), hi.max(to)))
}

/// [`shift_span`] と同じ。位置ごとの点の数 `h`（動く前のもの）から必ず決まる。
fn shift_span_counted((mut lo, mut hi): (u32, u32), from: u32, to: u32, h: &[u32]) -> (u32, u32) {
    if from != to && h[from as usize] == 1 {
        if from == lo {
            lo += 1;
            while lo < to && h.get(lo as usize) == Some(&0) {
                lo += 1;
            }
        }
        if from == hi {
            hi = hi.saturating_sub(1);
            while hi > to && h[hi as usize] == 0 {
                hi -= 1;
            }
        }
    }
    (lo.min(to), hi.max(to))
}

/// 配置の中で何度も引く表に使う速いハッシュ（FxHash と同じ方式。標準の SipHash は遅い）。
#[derive(Default, Clone, Copy)]
struct FastHasher(u64);
impl std::hash::Hasher for FastHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u64(b as u64);
        }
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_usize(&mut self, v: usize) {
        self.write_u64(v as u64);
    }
    fn write_u32(&mut self, v: u32) {
        self.write_u64(v as u64);
    }
    fn write_u8(&mut self, v: u8) {
        self.write_u64(v as u64);
    }
}
type FastMap<K, V> = std::collections::HashMap<K, V, std::hash::BuildHasherDefault<FastHasher>>;

/// これより単位の多いネットを [`BigNets`] で扱う。
const BIG_NET: usize = 32;
/// 中央へ向かう移動の、中央からのずれの上限（タイル）。
const MEDIAN_RANGE: i64 = 3;
/// 広い探索での、中央へ向かう移動の割合。
const MEDIAN_SHARE: f64 = 0.8;
/// 試行回数の上限を増やし始める単位数。
const SCALE_UNITS: f64 = 6000.0;
/// これより単位の多い設計では広い探索にする。
const WIDE_UNITS: usize = 12_000;
/// 大域配置をする単位数（小さな設計は焼きなましだけで寄り集まる）。
const GLOBAL_UNITS: usize = 3000;
/// 接続の相手の位置の中央値からこれより離れた LC を取り残されたとみなす（タイル、マンハッタン距離。[`rescue_strays`]）。
const STRAY_DIST: i64 = 12;
/// 取り残された LC の行き先を探す、中央値のまわりの範囲（タイル）。
const STRAY_SCAN: i64 = 8;
/// 空きが [`STRAY_FREE_TRIES`] 個より少ないときに、空きを探して広げる範囲の上限（チップの端や混んだ所の近くでは、
/// [`STRAY_SCAN`] の中に空きがないことがある。USB3 の GPU の配置の seed 14 で、右端の近くへ戻すべき LC が 55 列離れて残った）。
const STRAY_SCAN_MAX: i64 = 32;
/// 取り残された LC と入れ替える相手を探す、中央値のまわりの範囲（タイル）。
const STRAY_NEAR: i64 = 1;
/// 入れ替える相手 1 つについて試す、空きの位置の数（近い順）。
const STRAY_FREE_TRIES: usize = 4;
/// 最後の貪欲な移動のあとにもう一度戻す LC の、接続の数の上限（戻すのは、重要度が [`CLUSTER_SEED_CRIT`] 以上の接続のある LC だけ）。
const LATE_STRAY_MAX_CONNS: usize = 8;
/// 同じく、相手の中央値からの距離の下限（タイル）。遠くへ追い出されたものだけを戻し、焼きなましで決まった近くの位置は変えない。
const LATE_STRAY_DIST: i64 = 32;
/// 群れとして動かす LC の、相手の中央値からの距離（これより遠いもの）。
const CLUSTER_DIST: i64 = 6;
/// 群れにまとめる、つながった LC どうしの距離。
const CLUSTER_LINK: i64 = 4;
/// 群れの単位の数の上限（これに届いた群れは動かさない）。
const CLUSTER_MAX: usize = 256;
/// 群れの種にする接続の長さと重要度（これより長く、重要なもの）。
const CLUSTER_SEED_LEN: i64 = 24;
const CLUSTER_SEED_CRIT: f64 = 0.05;

/// 数の表の 0 でない最初と最後の添字。
fn span(h: &[u32]) -> (u32, u32) {
    let lo = h.iter().position(|&c| c > 0).unwrap_or(0);
    let hi = h.iter().rposition(|&c| c > 0).unwrap_or(0);
    (lo as u32, hi as u32)
}

#[derive(Clone)]
struct Conn {
    /// グラフのシンクのピン。
    pin: usize,
    from: (Unit, usize),
    to: (Unit, usize),
}

/// 接続の、費用の計算に使う分（移動のたびに引くので小さくまとめる）。
#[derive(Clone, Copy)]
struct Wire {
    crit: f64,
    /// 現在の遅延（ps）。
    delay: f64,
    from: Term,
    to: Term,
}

/// 単位の番号（[`Flat::pos`] の添字）と、単位の位置からの x のずれ。
#[derive(Clone, Copy)]
struct Term {
    unit: u32,
    dx: u32,
}

/// 焼きなましの中で引く、全部の単位の位置とネットの端点。種類ごとの表（`lc_loc` など）を引くより、分岐もハッシュも要らない。
/// 位置は `delta` で動いた単位だけ直し、採用されなければ次の `delta` の前に戻す。
#[derive(Default, Clone)]
struct Flat {
    pos: Vec<(u32, u32)>,
    /// 種類ごとの番号の始まり: LC、チェーン、Wide、SSRAM、DSP（固定の単位はそのあと）。
    base: [u32; 5],
    /// ネットの端点（CSR 形式）。
    start: Vec<u32>,
    terms: Vec<Term>,
    /// 試している移動で変えた単位の、元の位置。
    undo: Vec<(u32, (u32, u32))>,
}

impl Flat {
    /// 固定でない単位の番号。
    fn id(&self, u: Unit) -> u32 {
        let (k, i) = match u {
            Unit::Lc(i) => (0, i),
            Unit::Chain(i) => (1, i),
            Unit::Wide(i) => (2, i),
            Unit::Ssram(i) => (3, i),
            Unit::Dsp(i) => (4, i),
            Unit::Fixed(..) => unreachable!("固定の単位は動かない"),
        };
        self.base[k] + i as u32
    }

    fn at(&self, t: Term) -> (u32, u32) {
        let (x, y) = self.pos[t.unit as usize];
        (x + t.dx, y)
    }

    /// ネットの外接矩形。
    fn bbox(&self, n: NetId) -> Box4 {
        let ts = &self.terms[self.start[n] as usize..self.start[n + 1] as usize];
        let mut b = Box4 { x0: u32::MAX, x1: 0, y0: u32::MAX, y1: 0 };
        for &t in ts {
            let (x, y) = self.at(t);
            b = Box4 { x0: b.x0.min(x), x1: b.x1.max(x), y0: b.y0.min(y), y1: b.y1.max(y) };
        }
        if ts.is_empty() { Box4 { x0: 0, x1: 0, y0: 0, y1: 0 } } else { b }
    }
}

/// 単位 → ネット（や接続）の表を 1 本にまとめたもの（CSR 形式）。
#[derive(Default, Clone)]
struct Lists {
    start: Vec<u32>,
    items: Vec<usize>,
}

impl Lists {
    fn new(v: &[Vec<usize>]) -> Lists {
        let mut l = Lists { start: vec![0], items: Vec::new() };
        for x in v {
            l.items.extend(x);
            l.start.push(l.items.len() as u32);
        }
        l
    }
}

impl std::ops::Index<usize> for Lists {
    type Output = [usize];
    fn index(&self, i: usize) -> &[usize] {
        &self.items[self.start[i] as usize..self.start[i + 1] as usize]
    }
}

/// 昇順の 2 つの並びを、昇順にまとめながら `f(値, a にあるか, b にあるか)` を呼ぶ。
fn merge(a: &[usize], b: &[usize], mut f: impl FnMut(usize, bool, bool)) {
    let (mut i, mut j) = (0, 0);
    loop {
        match (a.get(i), b.get(j)) {
            (Some(&x), Some(&y)) if x == y => {
                f(x, true, true);
                i += 1;
                j += 1;
            }
            (Some(&x), y) if y.is_none_or(|&y| x < y) => {
                f(x, true, false);
                i += 1;
            }
            (_, Some(&y)) => {
                f(y, false, true);
                j += 1;
            }
            (_, None) => break,
        }
    }
}

impl Placer<'_> {
    fn unit_pos(&self, u: Unit, net: NetId) -> (usize, usize) {
        match u {
            Unit::Lc(i) => (self.lc_loc[i].0, self.lc_loc[i].1),
            Unit::Chain(i) => {
                // ネットにつながる ALU の位置（最初のもの）
                let (x, y) = self.chain_loc[i];
                (x + self.chain_net_dx.get(&(i, net)).copied().unwrap_or(0), y)
            }
            Unit::Wide(i) => (self.wide_loc[i].0, self.wide_loc[i].1),
            Unit::Ssram(i) => self.ssram_loc[i],
            Unit::Fixed(x, y) => (x, y),
            Unit::Dsp(k) => {
                let (x, y) = self.dsp_xy(k);
                (x + self.dsp_pin_dx.get(&(k, net)).copied().unwrap_or(0), y)
            }
        }
    }

    /// DSP のセルのいまのサイトの左端。
    fn dsp_xy(&self, k: usize) -> (usize, usize) {
        let g = self.p.dsp.cells[k].1;
        self.p.dsp.sites[self.dsp_site[g]]
    }

    fn compute_net(&self, n: NetId) -> f64 {
        let us = &self.net_units[n];
        if us.len() < 2 {
            return 0.0;
        }
        let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0, 0);
        for &u in us {
            let (x, y) = self.unit_pos(u, n);
            x0 = x0.min(x);
            y0 = y0.min(y);
            x1 = x1.max(x);
            y1 = y1.max(y);
        }
        ((x1 - x0) + (y1 - y0)) as f64
    }

    fn loc(&self, (u, off): (Unit, usize)) -> (usize, usize) {
        match u {
            Unit::Lc(i) => (self.lc_loc[i].0, self.lc_loc[i].1),
            Unit::Chain(i) => (self.chain_loc[i].0 + off, self.chain_loc[i].1),
            Unit::Wide(i) => (self.wide_loc[i].0 + off, self.wide_loc[i].1),
            Unit::Ssram(i) => self.ssram_loc[i],
            Unit::Fixed(x, y) => (x, y),
            Unit::Dsp(k) => {
                let (x, y) = self.dsp_xy(k);
                (x + off, y)
            }
        }
    }

    fn conn_delay(&self, c: usize) -> f64 {
        {
            let (a, b) = (self.loc(self.conns[c].from), self.loc(self.conns[c].to));
            self.table.get((a.0 as u32, a.1 as u32), (b.0 as u32, b.1 as u32)) as f64
        }
    }

    /// 移動後の費用の変化。新しい値（ネットの費用、接続の遅延）は `new_cost`・`new_delay` に置く（commit で確定）。
    /// `moved` は位置の変わった単位（多いネットの差分に使う）。
    fn delta(&mut self, nets: &[NetId], conns: &[usize], moved: &[Unit]) -> f64 {
        self.move_units(moved);
        self.new_box.clear();
        let mut dw = 0.0;
        for &n in nets {
            dw += self.push_net(n, moved);
        }
        self.finish_delta(dw, conns)
    }

    /// LC を 1 つ動かす（行き先に LC があれば入れ替える）ときの [`Self::delta`]。`buf_nets`・`buf_conns` に変わるネットと接続を並べる（commit に渡す）。
    fn delta_lc(&mut self, i: usize, j: Option<usize>) -> f64 {
        let moved = [Unit::Lc(i), Unit::Lc(j.unwrap_or(i))];
        let moved = &moved[..if j.is_some() { 2 } else { 1 }];
        self.move_units(moved);
        self.new_box.clear();
        // 動いた LC の、元の位置と新しい位置（入れ替えなら j はちょうど逆）
        let (from, to) = (self.flat.undo[0].1, self.flat.pos[self.flat.undo[0].0 as usize]);
        let (lc_nets, lc_conns) = (std::mem::take(&mut self.lc_nets), std::mem::take(&mut self.lc_conns));
        let (mut nets, mut conns) = (std::mem::take(&mut self.buf_nets), std::mem::take(&mut self.buf_conns));
        nets.clear();
        conns.clear();
        let mut dw = 0.0;
        merge(&lc_nets[i], j.map_or(&[], |j| &lc_nets[j]), |n, a, b| {
            // 両方がつながるネットは、端点が入れ替わるだけで外接矩形は変わらない
            if a && b {
                return;
            }
            nets.push(n);
            dw += if a { self.push_lc_net(n, from, to) } else { self.push_lc_net(n, to, from) };
        });
        merge(&lc_conns[i], j.map_or(&[], |j| &lc_conns[j]), |c, _, _| conns.push(c));
        let dc = self.finish_delta(dw, &conns);
        (self.lc_nets, self.lc_conns, self.buf_nets, self.buf_conns) = (lc_nets, lc_conns, nets, conns);
        dc
    }

    /// 採用されなかった前の移動を戻し、今度動いた単位の位置を直す。
    fn move_units(&mut self, moved: &[Unit]) {
        self.big.pending.clear();
        while let Some((u, p)) = self.flat.undo.pop() {
            self.flat.pos[u as usize] = p;
        }
        for &u in moved {
            let (x, y) = self.unit_base(u);
            let i = self.flat.id(u);
            let old = std::mem::replace(&mut self.flat.pos[i as usize], (x as u32, y as u32));
            self.flat.undo.push((i, old));
        }
    }

    /// ネットの移動後の外接矩形を `new_box` に積み、費用の変化を返す。
    fn push_net(&mut self, n: NetId, moved: &[Unit]) -> f64 {
        let b = self.big.id[n];
        let v = if b != u32::MAX { self.big_net_box(b as usize, moved) } else { self.flat.bbox(n) };
        self.new_box.push(v);
        v.half() - self.boxes[n].half()
    }

    /// 端点の LC が 1 つだけ `from` から `to` へ動くネットの [`Self::push_net`]。外接矩形の辺から離れるときだけ、ほかの端点を見る。
    fn push_lc_net(&mut self, n: NetId, from: Pos, to: Pos) -> f64 {
        let old = self.boxes[n];
        let (sx, sy) = ((old.x0, old.x1), (old.y0, old.y1));
        let b = self.big.id[n];
        let v = if b != u32::MAX {
            let b = b as usize;
            self.big.pending.push((b, from, to));
            let (x0, x1) = shift_span_counted(sx, from.0, to.0, &self.big.hx[b]);
            let (y0, y1) = shift_span_counted(sy, from.1, to.1, &self.big.hy[b]);
            Box4 { x0, x1, y0, y1 }
        } else if let (Some((x0, x1)), Some((y0, y1))) = (shift_span(sx, from.0, to.0), shift_span(sy, from.1, to.1)) {
            Box4 { x0, x1, y0, y1 }
        } else {
            self.flat.bbox(n)
        };
        self.new_box.push(v);
        v.half() - old.half()
    }

    /// 配線長の変化 `dw` に、接続の遅延の変化を合わせる。
    fn finish_delta(&mut self, dw: f64, conns: &[usize]) -> f64 {
        self.evals += 1;
        self.new_delay.clear();
        if self.w_time == 0.0 {
            return dw * self.w_wire;
        }
        let mut dt = 0.0;
        for &c in conns {
            let w = &self.wires[c];
            let v = self.table.get(self.flat.at(w.from), self.flat.at(w.to)) as f64;
            dt += w.crit * (v - w.delay);
            self.new_delay.push(v);
        }
        dw * self.w_wire + dt * self.w_time
    }

    /// 単位の多いネットの移動後の外接矩形。動いた単位の分だけ数の表を直して求め、表は元に戻す
    /// （位置の変化は `pending` に積み、commit で確定する）。
    fn big_net_box(&mut self, b: usize, moved: &[Unit]) -> Box4 {
        let start = self.big.pending.len();
        // `undo` は `moved` と同じ並び
        for (&u, &(id, (ox, oy))) in moved.iter().zip(&self.flat.undo) {
            if let Some(&dx) = self.big.dx.get(&(u, b)) {
                let (x, y) = self.flat.pos[id as usize];
                if (x, y) != (ox, oy) {
                    self.big.pending.push((b, (ox + dx, oy), (x + dx, y)));
                }
            }
        }
        let bg = &mut self.big;
        for k in start..bg.pending.len() {
            let (b, from, to) = bg.pending[k];
            bg.shift(b, from, to);
        }
        let ((x0, x1), (y0, y1)) = (span(&bg.hx[b]), span(&bg.hy[b]));
        for k in start..bg.pending.len() {
            let (b, from, to) = bg.pending[k];
            bg.shift(b, to, from);
        }
        Box4 { x0, x1, y0, y1 }
    }

    /// 単位の位置（ピンごとのずれを足す前）。
    fn unit_base(&self, u: Unit) -> (usize, usize) {
        self.loc((u, 0))
    }

    /// いまの配置から [`Flat`] を作る。
    fn init_flat(&mut self) {
        let mut f = Flat::default();
        let lens = [self.lc_loc.len(), self.chain_loc.len(), self.wide_loc.len(), self.ssram_loc.len(), self.p.dsp.cells.len()];
        let mut at = 0;
        for (b, n) in f.base.iter_mut().zip(lens) {
            *b = at;
            at += n as u32;
        }
        let units = (0..lens[0])
            .map(Unit::Lc)
            .chain((0..lens[1]).map(Unit::Chain))
            .chain((0..lens[2]).map(Unit::Wide))
            .chain((0..lens[3]).map(Unit::Ssram))
            .chain((0..lens[4]).map(Unit::Dsp));
        for u in units {
            let (x, y) = self.unit_base(u);
            f.pos.push((x as u32, y as u32));
        }
        let mut fixed: HashMap<(usize, usize), u32> = HashMap::new();
        let mut id = |f: &mut Flat, u: Unit| match u {
            Unit::Fixed(x, y) => *fixed.entry((x, y)).or_insert_with(|| {
                f.pos.push((x as u32, y as u32));
                f.pos.len() as u32 - 1
            }),
            u => f.id(u),
        };
        f.start.push(0);
        for (n, us) in self.net_units.iter().enumerate() {
            for &u in us {
                let dx = match u {
                    Unit::Chain(i) => self.chain_net_dx.get(&(i, n)).copied().unwrap_or(0),
                    Unit::Dsp(k) => self.dsp_pin_dx.get(&(k, n)).copied().unwrap_or(0),
                    _ => 0,
                };
                let unit = id(&mut f, u);
                f.terms.push(Term { unit, dx: dx as u32 });
            }
            f.start.push(f.terms.len() as u32);
        }
        // `loc` と同じく、チェーン・Wide・DSP だけずれがある
        let off = |(u, o): (Unit, usize)| if matches!(u, Unit::Chain(_) | Unit::Wide(_) | Unit::Dsp(_)) { o as u32 } else { 0 };
        self.wires.clear();
        for c in &self.conns {
            let from = Term { unit: id(&mut f, c.from.0), dx: off(c.from) };
            let to = Term { unit: id(&mut f, c.to.0), dx: off(c.to) };
            self.wires.push(Wire { crit: 0.0, delay: 0.0, from, to });
        }
        self.boxes = (0..self.net_units.len()).map(|n| f.bbox(n)).collect();
        self.flat = f;
    }

    /// 単位の多いネットの数の表を、いまの配置から作る。
    fn init_big_nets(&mut self) {
        let mut big = BigNets { id: vec![u32::MAX; self.net_units.len()], ..Default::default() };
        for n in 0..self.net_units.len() {
            if self.net_units[n].len() <= BIG_NET {
                continue;
            }
            let b = big.hx.len();
            big.id[n] = b as u32;
            let (mut hx, mut hy) = (vec![0u32; self.cols], vec![0u32; self.rows]);
            for &u in &self.net_units[n] {
                let p = self.unit_pos(u, n);
                if !matches!(u, Unit::Fixed(..)) {
                    big.dx.insert((u, b), (p.0 - self.unit_base(u).0) as u32);
                }
                hx[p.0] += 1;
                hy[p.1] += 1;
            }
            big.hx.push(hx);
            big.hy.push(hy);
        }
        self.big = big;
    }

    fn commit(&mut self, nets: &[NetId], conns: &[usize]) {
        self.flat.undo.clear();
        for (&n, &v) in nets.iter().zip(&self.new_box) {
            self.boxes[n] = v;
            self.net_cost[n] = v.half();
        }
        for (&c, &v) in conns.iter().zip(&self.new_delay) {
            self.wires[c].delay = v;
        }
        while let Some((b, from, to)) = self.big.pending.pop() {
            self.big.shift(b, from, to);
        }
    }

    /// 現在の配置で重要度を計算し直し、費用の重みを正規化する。クロックのネットごとの最小周期の見積もりを返す。
    fn update_timing(&mut self, g: &TimingGraph, opts: &PlaceOptions, exp: f64) -> Vec<(NetId, i64)> {
        let mut route = vec![Delay::default(); g.pins.len()];
        for i in 0..self.conns.len() {
            let v = self.conn_delay(i);
            self.wires[i].delay = v;
            route[self.conns[i].pin] = Delay { min: v as i64, max: v as i64 };
        }
        let d = self.d;
        let rel = |a: Domain, b: Domain| {
            let (na, nb) = (&d.nets[a.net].name, &d.nets[b.net].name);
            opts.cross.iter().find(|x| x.1 == a.edge && x.3 == b.edge && &x.0 == na && &x.2 == nb).map(|x| x.4)
        };
        let a = g.analyze(&route, &|_| None, &rel, &|_, _| None);
        let mut tc = 0.0;
        for (c, w) in self.conns.iter().zip(&mut self.wires) {
            w.crit = (a.crit[c.pin] as f64).powf(exp);
            tc += w.crit * w.delay;
        }
        let wc = self.total().max(1.0);
        // 費用全体を配線長の単位（総配線長）にそろえる
        (self.w_wire, self.w_time) = if opts.timing > 0.0 && tc > 0.0 { (1.0 - opts.timing, opts.timing * wc / tc) } else { (1.0, 0.0) };
        self.periods = a.clocks.iter().map(|c| c.min_period).collect();
        self.score = a
            .clocks
            .iter()
            .map(|c| {
                let name = &self.d.nets[c.net].name;
                let limit = opts.clock_periods.iter().find(|x| &x.0 == name).map_or(1_000_000, |x| x.1);
                c.min_period as f64 / limit.max(1) as f64
            })
            .fold(0.0, f64::max);
        a.clocks.iter().map(|c| (c.net, c.min_period)).collect()
    }

    /// `try_move` の番号 `pick` の単位（LC・チェーン・Wide・SSRAM）がつながるネットの、外接矩形の辺の中央値の位置。
    fn median_of(&mut self, pick: usize) -> Option<(usize, usize)> {
        let [mut xs, mut ys] = std::mem::take(&mut self.buf_med);
        xs.clear();
        ys.clear();
        let (nl, nc, nw) = (self.lc_loc.len(), self.chain_loc.len(), self.wide_loc.len());
        let nets: &[usize] = if pick < nl {
            &self.lc_nets[pick]
        } else if pick < nl + nc {
            &self.chain_nets[pick - nl]
        } else if pick < nl + nc + nw {
            &self.wide_nets[pick - nl - nc]
        } else {
            &self.ssram_nets[pick - nl - nc - nw]
        };
        for &n in nets {
            // 端点の多いネットは全体に広がっていて、行き先を決める役に立たない
            if self.flat.start[n + 1] - self.flat.start[n] <= BIG_NET as u32 {
                let b = self.boxes[n];
                xs.extend([b.x0, b.x1]);
                ys.extend([b.y0, b.y1]);
            }
        }
        let k = xs.len() / 2;
        let m = (k > 0).then(|| (*xs.select_nth_unstable(k).1 as usize, *ys.select_nth_unstable(k).1 as usize));
        self.buf_med = [xs, ys];
        m
    }

    /// 単位 `pick` の接続のうち、重要度に比例する確率で選んだ 1 本の、相手の位置。
    fn crit_of(&self, pick: usize, rng: &mut Rng) -> Option<(usize, usize)> {
        let (nl, nc, nw) = (self.lc_loc.len(), self.chain_loc.len(), self.wide_loc.len());
        let (conns, me): (&[usize], u32) = if pick < nl {
            (&self.lc_conns[pick], pick as u32)
        } else if pick < nl + nc {
            (&self.chain_conns[pick - nl], self.flat.base[1] + (pick - nl) as u32)
        } else if pick < nl + nc + nw {
            (&self.wide_conns[pick - nl - nc], self.flat.base[2] + (pick - nl - nc) as u32)
        } else {
            (&self.ssram_conns[pick - nl - nc - nw], self.flat.base[3] + (pick - nl - nc - nw) as u32)
        };
        let sum: f64 = conns.iter().map(|&c| self.wires[c].crit).sum();
        if sum < 0.05 {
            return None;
        }
        let mut k = rng.unit() * sum;
        for &c in conns {
            let w = &self.wires[c];
            k -= w.crit;
            if k <= 0.0 {
                let o = if w.from.unit == me { w.to } else { w.from };
                let (x, y) = self.flat.at(o);
                return Some((x as usize, y as usize));
            }
        }
        None
    }

    fn slice_ok(&self, x: usize, y: usize, z: usize) -> bool {
        match (self.slot_key(x, y, z & !1), self.slot_key(x, y, z | 1)) {
            (0, _) | (_, 0) => true,
            (a, b) => a == b,
        }
    }

    /// その位置の FF の制御信号の組の番号（なければ 0。チェーンは 2 個単位で占めるので見なくてよい）。
    fn slot_key(&self, x: usize, y: usize, z: usize) -> u32 {
        match self.occ[y][x][z] {
            Occ::Lc(i) => self.lc_key[i],
            Occ::Wide(i) => {
                let (wx, _, z0) = self.wide_loc[i];
                self.wide_key[i][(x - wx) * 8 + z - z0]
            }
            _ => 0,
        }
    }

    /// Wide が占める位置（k 順）。
    fn wide_slots(&self, i: usize, (x, y, z0): (usize, usize, usize)) -> Vec<(usize, usize, usize)> {
        (0..self.p.wides[i].luts.len()).map(|k| (x + (z0 + k) / 8, y, (z0 + k) % 8)).collect()
    }

    /// Wide を置ける範囲か（占有は見ない）。
    fn wide_in_range(&self, i: usize, (x, y, z0): (usize, usize, usize)) -> bool {
        let w = &self.p.wides[i];
        x + w.tiles() <= self.cols
            && z0 % w.step() == 0
            && (0..w.tiles()).all(|t| self.logic[y][x + t])
            && w.ffs.iter().enumerate().all(|(k, f)| f.is_none() || ((z0 + k) % 8 < 6 && self.ff_ok(x + (z0 + k) / 8, y, (z0 + k) % 8)))
            && (0..w.tiles()).all(|t| self.reg_ok(self.wide_reg[i], x + t, y))
    }

    /// 領域 r の単位（NONE なら制約なし）をタイル (x, y) に置けるか。
    fn reg_ok(&self, r: u16, x: usize, y: usize) -> bool {
        let e = self.excl[y][x];
        if r == region::NONE { e == region::NONE } else { (e == region::NONE || e == r) && self.p.regions[r as usize].contains(x, y) }
    }

    fn lc_reg_ok(&self, i: usize, x: usize, y: usize) -> bool {
        self.reg_ok(self.lc_reg[i], x, y)
    }

    /// チェーンの全部のタイルを置けるか。領域の幅より長いチェーンは、その行の領域を端から端まで覆えば、はみ出してよい
    /// （ほかの exclusive の領域にははみ出さない）。
    fn chain_reg_ok(&self, i: usize, x: usize, y: usize) -> bool {
        let (r, t) = (self.chain_reg[i], self.p.chains[i].tiles());
        if x + t > self.cols {
            return false;
        }
        if r == region::NONE || t <= self.reg_width[r as usize] {
            return (x..x + t).all(|tx| self.reg_ok(r, tx, y));
        }
        let reg = &self.p.regions[r as usize];
        let row = (0..self.cols).filter(|&tx| reg.contains(tx, y)).count();
        row > 0
            && (x..x + t).filter(|&tx| reg.contains(tx, y)).count() == row
            && (x..x + t).all(|tx| self.excl[y][tx] == region::NONE || self.excl[y][tx] == r)
    }

    fn lc_can_go(&self, i: usize, x: usize, y: usize, z: usize) -> bool {
        self.p.lcs[i].ff.is_none() || (z < 6 && self.ff_ok(x, y, z))
    }

    fn ff_ok(&self, x: usize, y: usize, z: usize) -> bool {
        !self.ff_block.contains(&(x, y, z / 2))
    }

    fn chain_fits(&self, i: usize, x: usize, y: usize) -> bool {
        let ch = &self.p.chains[i];
        let n = ch.alus.len();
        if x + ch.tiles() > self.cols || !self.chain_reg_ok(i, x, y) {
            return false;
        }
        for k in 0..n {
            let (tx, z) = (x + k / 6, k % 6);
            if !self.logic[y][tx] || (ch.ffs.get(k).is_some_and(|f| f.is_some()) && !self.ff_ok(tx, y, z)) {
                return false;
            }
            match self.occ[y][tx][z] {
                Occ::Free => {}
                Occ::Chain(j) if j == i => {}
                _ => return false,
            }
        }
        true
    }

    /// チェーンの FF を (x, y) からの位置に置けるか（GSR のスライス）。
    fn chain_ff_ok(&self, i: usize, x: usize, y: usize) -> bool {
        self.p.chains[i].ffs.iter().enumerate().all(|(k, f)| f.is_none() || self.ff_ok(x + k / 6, y, k % 6))
    }

    fn set_chain(&mut self, i: usize, x: usize, y: usize, occ: Occ) {
        for k in 0..self.p.chains[i].alus.len() {
            self.occ[y][x + k / 6][k % 6] = occ;
        }
    }

    /// 占有の表・単位の位置・FF の組・差分で求めてきた費用が合っているか（移動の処理の誤りを見つけるため、最後に必ず見る）。
    fn verify(&self) -> Result<()> {
        let mut occ = vec![vec![[Occ::Free; 8]; self.cols]; self.rows];
        let mut put = |(x, y, z): (usize, usize, usize), o: Occ| -> Result<()> {
            if x >= self.cols || !self.logic[y][x] || occ[y][x][z] != Occ::Free {
                bail!("配置の誤り: {o:?} を ({x}, {y}, {z}) に置けない");
            }
            occ[y][x][z] = o;
            Ok(())
        };
        for (i, &l) in self.lc_loc.iter().enumerate() {
            put(l, Occ::Lc(i))?;
            if !self.lc_can_go(i, l.0, l.1, l.2) || !self.slice_ok(l.0, l.1, l.2) {
                bail!("配置の誤り: LUT {i} を置けない位置 {l:?} に置いた");
            }
        }
        for (i, &(x, y)) in self.chain_loc.iter().enumerate() {
            for k in 0..self.p.chains[i].alus.len() {
                put((x + k / 6, y, k % 6), Occ::Chain(i))?;
            }
            if !self.chain_ff_ok(i, x, y) {
                bail!("配置の誤り: ALU チェーン {i} の FF を GSR のスライスに置いた（({x}, {y})）");
            }
        }
        for (i, &l) in self.wide_loc.iter().enumerate() {
            for s in self.wide_slots(i, l) {
                put(s, Occ::Wide(i))?;
            }
        }
        for (i, &(x, y)) in self.ssram_loc.iter().enumerate() {
            for z in 0..8 {
                put((x, y, z), Occ::Ssram(i))?;
            }
        }
        if occ != self.occ {
            bail!("配置の誤り: 占有の表が単位の位置と合わない");
        }
        if let Some(n) = (0..self.net_units.len()).find(|&n| self.compute_net(n) != self.net_cost[n]) {
            bail!("配置の誤り: ネット {n} の費用 {} が計算し直すと {}", self.net_cost[n], self.compute_net(n));
        }
        Ok(())
    }

    fn total(&self) -> f64 {
        self.net_cost.iter().sum()
    }
}

pub fn place(d: &mut Design, p: &Packed, arch: &Arch, opts: &PlaceOptions, dm: &DelayModel, table: &DelayTable) -> Result<(f64, Vec<(NetId, i64)>)> {
    let (cols, rows) = (arch.cols, arch.rows);
    let logic: Vec<Vec<bool>> = (0..rows)
        .map(|y| (0..cols).map(|x| arch.tile_class[y][x] == TileClass::Logic && arch.bel(x, y, "LUT0").is_some()).collect())
        .collect();
    let mtile: Vec<Vec<bool>> =
        (0..rows).map(|y| (0..cols).map(|x| logic[y][x] && arch.bel(x, y, "RAM16SDP4").is_some()).collect()).collect();

    // セル → 単位
    let mut unit_of: Vec<Option<Unit>> = vec![None; d.cells.len()];
    for (i, lc) in p.lcs.iter().enumerate() {
        unit_of[lc.lut] = Some(Unit::Lc(i));
        if let Some(f) = lc.ff {
            unit_of[f] = Some(Unit::Lc(i));
        }
    }
    for (i, ch) in p.chains.iter().enumerate() {
        for &a in &ch.alus {
            unit_of[a] = Some(Unit::Chain(i));
        }
        for f in ch.ffs.iter().flatten() {
            unit_of[*f] = Some(Unit::Chain(i));
        }
    }
    for (i, w) in p.wides.iter().enumerate() {
        for c in w.luts.iter().copied().chain(w.ffs.iter().flatten().copied()).chain(w.muxes.iter().map(|m| m.2)) {
            unit_of[c] = Some(Unit::Wide(i));
        }
    }
    for (i, s) in p.ssrams.iter().enumerate() {
        for c in std::iter::once(s.ram).chain(s.luts) {
            unit_of[c] = Some(Unit::Ssram(i));
        }
    }
    for f in &p.fixed {
        unit_of[f.cell] = Some(Unit::Fixed(f.x, f.y));
    }
    for (k, &(c, _)) in p.dsp.cells.iter().enumerate() {
        unit_of[c] = Some(Unit::Dsp(k));
    }
    // クロックのネット（費用から除く）
    let mut skip: HashSet<NetId> = [d.vcc, d.gnd].into_iter().collect();
    for c in &d.cells {
        if (c.typ.starts_with("DFF") || c.typ.starts_with(crate::iologic::OREG) || c.typ.starts_with(crate::iologic::IREG))
            && let Some(n) = c.port("CLK")
        {
            skip.insert(n);
        }
        if matches!(c.typ.as_str(), "rPLL" | "PLLA" | "RAM16SDP4")
            && let Some(n) = c.port(if c.typ == "RAM16SDP4" { "CLK" } else { "CLKIN" })
        {
            skip.insert(n);
        }
    }
    // DSP の演算子の鎖（CASO → CASI）は専用の配線なので、配線長にもタイミングの接続にも入れない
    for c in &d.cells {
        for pt in &c.ports {
            if pt.name.starts_with("CASO")
                && let Some(n) = pt.net
            {
                skip.insert(n);
            }
        }
    }
    let mut net_units: Vec<Vec<Unit>> = vec![Vec::new(); d.nets.len()];
    for (ci, c) in d.cells.iter().enumerate() {
        let Some(u) = unit_of[ci] else { continue };
        for pt in &c.ports {
            if let Some(n) = pt.net
                && !skip.contains(&n)
                && !net_units[n].contains(&u)
            {
                net_units[n].push(u);
            }
        }
    }
    let mut lc_nets = vec![Vec::new(); p.lcs.len()];
    let mut chain_nets = vec![Vec::new(); p.chains.len()];
    let mut wide_nets = vec![Vec::new(); p.wides.len()];
    let mut ssram_nets = vec![Vec::new(); p.ssrams.len()];
    let mut dsp_nets = vec![Vec::new(); p.dsp.cells.len()];
    for (n, us) in net_units.iter().enumerate() {
        if us.len() < 2 {
            continue;
        }
        for u in us {
            match *u {
                Unit::Lc(i) => lc_nets[i].push(n),
                Unit::Chain(i) => chain_nets[i].push(n),
                Unit::Wide(i) => wide_nets[i].push(n),
                Unit::Ssram(i) => ssram_nets[i].push(n),
                Unit::Dsp(i) => dsp_nets[i].push(n),
                Unit::Fixed(..) => {}
            }
        }
    }
    // DSP のピンの位置（サイトの左端からの x のずれ。どのサイトも同じ形）。入力はそのノードへの PIP、出力はノードからの PIP の
    // 位置の最小
    let pin_dx = |c: CellId, port: &str| -> Option<usize> {
        let (x, y, bel) = d.cells[c].bel.as_ref()?;
        // DSP のポート名はパッキングで BEL のピン名にしてある
        let n = arch.bel(*x, *y, bel)?.pin(port)?;
        let pips = if arch.uphill(n).is_empty() { arch.downhill(n) } else { arch.uphill(n) };
        pips.iter().map(|&q| arch.pips[q as usize].x as usize).filter(|&px| px >= *x).map(|px| px - x).min()
    };
    let mut dsp_pin_dx = FastMap::default();
    for (k, &(c, _)) in p.dsp.cells.iter().enumerate() {
        for pt in &d.cells[c].ports {
            if let (Some(n), Some(dx)) = (pt.net, pin_dx(c, &pt.name)) {
                dsp_pin_dx.entry((k, n)).or_insert(dx);
            }
        }
    }
    let ngroups = p.dsp.sites.len();
    let mut dsp_group = vec![Vec::new(); ngroups];
    for (k, &(_, g)) in p.dsp.cells.iter().enumerate() {
        dsp_group[g].push(k);
    }
    let dsp_movable: Vec<usize> = (0..ngroups).filter(|&g| !dsp_group[g].is_empty() && !p.dsp.locked[g]).collect();
    let mut dsp_kind_sites = vec![Vec::new(); 2];
    for s in 0..ngroups {
        dsp_kind_sites[p.dsp.kind_of(s) as usize].push(s);
    }
    let mut key_ids: HashMap<crate::pack::FfKey, u32> = HashMap::new();
    let mut key_of = |f: Option<CellId>| {
        f.map_or(0, |f| {
            let k = key_ids.len() as u32 + 1;
            *key_ids.entry(ff_key(d, f)).or_insert(k)
        })
    };
    let lc_key = p.lcs.iter().map(|lc| key_of(lc.ff)).collect();
    let wide_key = p.wides.iter().map(|w| w.ffs.iter().map(|&f| key_of(f)).collect()).collect();

    // 配置の領域: 単位の領域は、中のセルの領域（違う領域のセルが混ざれば最初のもの）
    let creg = region::cell_regions(d, &p.regions);
    let unit_reg = |cells: &mut dyn Iterator<Item = CellId>| -> u16 { cells.map(|c| creg[c]).find(|&r| r != region::NONE).unwrap_or(region::NONE) };
    let lc_reg: Vec<u16> = p.lcs.iter().map(|l| unit_reg(&mut std::iter::once(l.lut).chain(l.ff))).collect();
    let chain_reg: Vec<u16> = p.chains.iter().map(|c| unit_reg(&mut c.alus.iter().copied().chain(c.ffs.iter().flatten().copied()))).collect();
    let wide_reg: Vec<u16> = p
        .wides
        .iter()
        .map(|w| unit_reg(&mut w.luts.iter().copied().chain(w.ffs.iter().flatten().copied()).chain(w.muxes.iter().map(|m| m.2))))
        .collect();
    let ssram_reg: Vec<u16> = p.ssrams.iter().map(|r| unit_reg(&mut std::iter::once(r.ram).chain(r.luts))).collect();
    let mut excl = vec![vec![region::NONE; cols]; rows];
    let mut in_units = vec![false; d.cells.len()];
    for l in &p.lcs {
        for c in std::iter::once(l.lut).chain(l.ff) {
            in_units[c] = true;
        }
    }
    for c in &p.chains {
        for &a in c.alus.iter().chain(c.ffs.iter().flatten()) {
            in_units[a] = true;
        }
    }
    for w in &p.wides {
        for &a in w.luts.iter().chain(w.ffs.iter().flatten()).chain(w.muxes.iter().map(|m| &m.2)) {
            in_units[a] = true;
        }
    }
    for sr in &p.ssrams {
        for &a in std::iter::once(&sr.ram).chain(&sr.luts) {
            in_units[a] = true;
        }
    }
    for (r, reg) in p.regions.iter().enumerate() {
        let is_bsram = |c: usize| d.cells[c].bel.as_ref().is_some_and(|b| b.2 == "BSRAM");
        let bsram = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && is_bsram(c) && p.regions.iter().position(|q| q.matches(&d.cells[c].name)) == Some(r)).count();
        let fixed = (0..d.cells.len()).filter(|&c| creg[c] == r as u16 && !in_units[c] && !d.cells[c].dead && !is_bsram(c)).count();
        let count = |v: &[u16]| v.iter().filter(|&&x| x == r as u16).count();
        // シードを並行に試すので、1 回だけ出す
        static SHOWN: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());
        let first = {
            let mut shown = SHOWN.lock().unwrap();
            let f = !shown.contains(&reg.name);
            if f {
                shown.push(reg.name.clone());
            }
            f
        };
        if first {
            eprintln!(
                "配置の領域 {}: LC {}、ALU チェーン {}、MUX2_LUT の組 {}、SSRAM {}、BSRAM {bsram}{}",
                reg.name,
                count(&lc_reg),
                count(&chain_reg),
                count(&wide_reg),
                count(&ssram_reg),
                if fixed > 0 { format!("（ほかの {fixed} セル（DSP・IO など）には効かない）") } else { String::new() }
            );
        }
        if reg.exclusive {
            for (y, row) in excl.iter_mut().enumerate() {
                for (x, e) in row.iter_mut().enumerate() {
                    if reg.contains(x, y) {
                        if *e != region::NONE {
                            bail!("配置の領域 {} と {} が重なっている（exclusive）", p.regions[*e as usize].name, reg.name);
                        }
                        *e = r as u16;
                    }
                }
            }
        }
    }
    // GSR の入力が論理タイルの FF の制御信号（CLK・CE・LSR）のワイヤなら、そのスライスに FF を置かない
    let mut ff_block = Vec::new();
    for c in &d.cells {
        if c.typ == "GSR"
            && let Some((x, y, b)) = &c.bel
            && let Some(node) = arch.bel(*x, *y, b).and_then(|ab| ab.pin("GSRI"))
        {
            let name = arch.node_name(node);
            let w = name.rsplit('/').next().unwrap_or("");
            if let Some(k) = ["LSR", "CE", "CLK"].iter().find_map(|p| w.strip_prefix(p)).and_then(|k| k.parse::<usize>().ok())
                && logic.get(*y).and_then(|r| r.get(*x)).copied().unwrap_or(false)
            {
                ff_block.push((*x, *y, k));
            }
        }
    }
    let mut pl = Placer {
        evals: 0,
        median: 0.0,
        crit_move: opts.crit_move,
        buf_med: Default::default(),
        d,
        p,
        cols,
        rows,
        logic,
        ff_block,
        mtile,
        ssram_loc: vec![(0, 0); p.ssrams.len()],
        ssram_nets,
        ssram_conns: vec![Vec::new(); p.ssrams.len()],
        occ: vec![vec![[Occ::Free; 8]; cols]; rows],
        lc_loc: vec![(0, 0, 0); p.lcs.len()],
        chain_loc: vec![(0, 0); p.chains.len()],
        net_units,
        big: BigNets::default(),
        boxes: Vec::new(),
        new_box: Vec::new(),
        new_delay: Vec::new(),
        buf_nets: Vec::new(),
        buf_conns: Vec::new(),
        chain_net_dx: {
            let mut m = FastMap::default();
            for (i, ch) in p.chains.iter().enumerate() {
                for (k, &a) in ch.alus.iter().enumerate() {
                    for c in std::iter::once(a).chain(ch.ffs[k]) {
                        for pt in &d.cells[c].ports {
                            if let Some(n) = pt.net {
                                m.entry((i, n)).or_insert(k / 6);
                            }
                        }
                    }
                }
            }
            m
        },
        lc_nets: Lists::new(&lc_nets),
        chain_nets,
        net_cost: Vec::new(),
        lc_key,
        table,
        cell_unit: Vec::new(),
        conns: Vec::new(),
        wires: Vec::new(),
        flat: Flat::default(),
        wide_loc: vec![(0, 0, 0); p.wides.len()],
        wide_nets: wide_nets.clone(),
        wide_conns: vec![Vec::new(); p.wides.len()],
        wide_key,
        lc_conns: Lists::default(),
        chain_conns: vec![Vec::new(); p.chains.len()],
        w_wire: 1.0,
        w_time: 0.0,
        periods: Vec::new(),
        score: 0.0,
        dsp_site: (0..ngroups).collect(),
        dsp_group,
        dsp_pin_dx,
        dsp_nets,
        dsp_conns: vec![Vec::new(); p.dsp.cells.len()],
        dsp_movable,
        dsp_kind_sites,
        lc_reg,
        chain_reg,
        wide_reg,
        ssram_reg,
        excl,
        reg_width: p.regions.iter().map(|r| r.rects.iter().map(|&(x0, x1, _, _)| x1 - x0 + 1).max().unwrap_or(0)).collect(),
    };
    // タイミングの対象の接続（クロック・定数・キャリー・同じ単位の中の LUT → FF を除く）
    let (mut graph, ids) = build_graph(pl.d, dm);
    pl.cell_unit = unit_of.iter().map(|u| u.map(|u| (u, 0))).collect();
    for ch in &p.chains {
        for (k, &a) in ch.alus.iter().enumerate() {
            for c in std::iter::once(a).chain(ch.ffs[k]) {
                if let Some(u) = &mut pl.cell_unit[c] {
                    u.1 = k / 6;
                }
            }
        }
    }
    for w in &p.wides {
        for (k, &l) in w.luts.iter().enumerate() {
            for c in std::iter::once(l).chain(w.ffs[k]) {
                if let Some(u) = &mut pl.cell_unit[c] {
                    u.1 = k / 8;
                }
            }
        }
        for &(k, lv, m) in &w.muxes {
            if let Some(u) = &mut pl.cell_unit[m] {
                u.1 = crate::pack::Wide::mux_bel(0, k, lv).0;
            }
        }
    }
    let mut lc_conns = vec![Vec::new(); p.lcs.len()];
    for (n, drv) in graph.driver.iter().enumerate() {
        if skip.contains(&n) {
            continue;
        }
        let Some(drv) = *drv else { continue };
        let Some(mut from) = pl.cell_unit[ids[graph.pins[drv].cell]] else { continue };
        // DSP はピンの位置（サイトの左端からのずれ）を使う
        if let Unit::Dsp(k) = from.0 {
            from.1 = pin_dx(ids[graph.pins[drv].cell], &graph.pins[drv].port).unwrap_or(0);
            debug_assert!(k < p.dsp.cells.len());
        }
        for &s in &graph.sinks[n] {
            let Some(mut to) = pl.cell_unit[ids[graph.pins[s].cell]] else { continue };
            if let Unit::Dsp(_) = to.0 {
                to.1 = pin_dx(ids[graph.pins[s].cell], &graph.pins[s].port).unwrap_or(0);
            }
            let port = graph.pins[s].port.as_str();
            let to_mux = graph.cell_types[graph.pins[s].cell].starts_with("MUX2_LUT") && port != "S0";
            if port == "CIN" || to_mux || (port == "D" && from.0 == to.0) {
                continue;
            }
            let i = pl.conns.len();
            pl.conns.push(Conn { pin: s, from, to });
            let mut add = |u: Unit| match u {
                Unit::Lc(k) => lc_conns[k].push(i),
                Unit::Chain(k) => pl.chain_conns[k].push(i),
                Unit::Wide(k) => pl.wide_conns[k].push(i),
                Unit::Ssram(k) => pl.ssram_conns[k].push(i),
                Unit::Dsp(k) => pl.dsp_conns[k].push(i),
                Unit::Fixed(..) => {}
            };
            add(from.0);
            if to.0 != from.0 {
                add(to.0);
            }
        }
    }

    pl.lc_conns = Lists::new(&lc_conns);

    // 初期配置: IO の重心の近くから順に詰める
    let (mut cx, mut cy) = (cols / 2, rows / 2);
    if !p.fixed.is_empty() {
        cx = p.fixed.iter().map(|f| f.x).sum::<usize>() / p.fixed.len();
        cy = p.fixed.iter().map(|f| f.y).sum::<usize>() / p.fixed.len();
    }
    let mut tiles: Vec<(usize, usize)> = (0..rows).flat_map(|y| (0..cols).map(move |x| (x, y))).filter(|&(x, y)| pl.logic[y][x]).collect();
    tiles.sort_by_key(|&(x, y)| (x as i64 - cx as i64).abs() + (y as i64 - cy as i64).abs());
    for i in 0..p.ssrams.len() {
        let Some(&(x, y)) = tiles.iter().find(|&&(x, y)| pl.mtile[y][x] && pl.occ[y][x] == [Occ::Free; 8] && pl.reg_ok(pl.ssram_reg[i], x, y)) else {
            bail!("SSRAM を置ける M タイルが足りない（{} 個目）", i + 1)
        };
        pl.occ[y][x] = [Occ::Ssram(i); 8];
        pl.ssram_loc[i] = (x, y);
    }
    // 領域の単位を先に置く（領域がほかの単位で埋まらないように）
    let mut corder: Vec<usize> = (0..p.chains.len()).collect();
    corder.sort_by_key(|&i| pl.chain_reg[i] == region::NONE);
    for i in corder {
        let Some(&(x, y)) = tiles.iter().find(|&&(x, y)| pl.chain_fits(i, x, y)) else {
            if pl.chain_reg[i] != region::NONE {
                bail!("ALU チェーン {i}（{} タイル）を配置の領域 {} に置ける場所がない", p.chains[i].tiles(), p.regions[pl.chain_reg[i] as usize].name)
            }
            bail!("ALU チェーン {i} を置ける場所がない")
        };
        pl.set_chain(i, x, y, Occ::Chain(i));
        pl.chain_loc[i] = (x, y);
    }
    let mut order: Vec<usize> = (0..p.wides.len()).collect();
    order.sort_by_key(|&i| (pl.wide_reg[i] == region::NONE, std::cmp::Reverse(p.wides[i].luts.len())));
    'wide: for i in order {
        for &(x, y) in &tiles {
            for z0 in (0..8).step_by(p.wides[i].step()) {
                if !pl.wide_in_range(i, (x, y, z0)) {
                    continue;
                }
                let slots = pl.wide_slots(i, (x, y, z0));
                if slots.iter().all(|&(x, y, z)| pl.occ[y][x][z] == Occ::Free) {
                    pl.wide_loc[i] = (x, y, z0);
                    for &(x, y, z) in &slots {
                        pl.occ[y][x][z] = Occ::Wide(i);
                    }
                    continue 'wide;
                }
            }
        }
        if pl.wide_reg[i] != region::NONE {
            bail!("MUX2_LUT の組を配置の領域 {} に置ける場所がない", p.regions[pl.wide_reg[i] as usize].name)
        }
        bail!("MUX2_LUT の組を置ける場所がない");
    }
    let mut lorder: Vec<usize> = (0..p.lcs.len()).collect();
    lorder.sort_by_key(|&i| pl.lc_reg[i] == region::NONE);
    if !place_lcs(&mut pl, &tiles, lorder) {
        // ほとんど埋まる設計: FF は各タイルの 6 か所に、制御信号の組がそろうようにしか置けないので、先に組ごとにまとめて置く
        let mut order: Vec<usize> = (0..p.lcs.len()).collect();
        order.sort_by_key(|&i| (pl.lc_reg[i] == region::NONE, p.lcs[i].ff.is_none(), pl.lc_key[i]));
        if !place_lcs(&mut pl, &tiles, order) {
            for (r, reg) in p.regions.iter().enumerate() {
                let need = (0..p.lcs.len()).filter(|&i| pl.lc_reg[i] == r as u16).count();
                let lc_tiles = (0..rows).flat_map(|y| (0..cols).map(move |x| (x, y))).filter(|&(x, y)| pl.logic[y][x] && reg.contains(x, y)).count();
                if need > 0 {
                    eprintln!("配置の領域 {}: LC {need} 個、領域の論理のタイル {lc_tiles}（{} LC）", reg.name, lc_tiles * 8);
                }
            }
            let free = pl.occ.iter().flatten().flatten().filter(|o| matches!(o, Occ::Free | Occ::Lc(_))).count();
            let usable = free - (cols * rows - tiles.len()) * 8;
            let pass = p.lcs.iter().filter(|l| pl.d.cells[l.lut].name.ends_with(crate::pack::PASSTHROUGH_SUFFIX)).count();
            return Err(NoRoom { lcs: p.lcs.len(), pass, free: usable }.into());
        }
    }
    let nunits = p.lcs.len() + p.chains.len() + p.wides.len() + p.ssrams.len() + pl.dsp_movable.len();
    let hinted = opts.hint.as_ref().is_some_and(|h| global::from_hint(&mut pl, h, opts.seed));
    let global = hinted || (opts.global.unwrap_or(nunits >= GLOBAL_UNITS) && global::place(&mut pl, opts.seed, &opts.global_opts));
    pl.net_cost = (0..pl.d.nets.len()).map(|n| pl.compute_net(n)).collect();
    pl.init_big_nets();
    pl.init_flat();
    log::debug!("焼きなましの前の配線長の費用: {:.0}", pl.total());

    // 焼きなまし
    if nunits > 0 {
        let mut rng = Rng(opts.seed.wrapping_mul(0x9E3779B97F4A7C15) | 1);
        // 大域配置のあとは、配置を壊さないように狭い範囲・低い温度から
        let mut rlim = if hinted {
            (cols.max(rows) as f64 * opts.hint_rlim).max(3.0)
        } else if global {
            (cols.max(rows) as f64 * opts.global_rlim).max(3.0)
        } else {
            cols.max(rows) as f64
        };
        let wide = opts.wide.unwrap_or(nunits > WIDE_UNITS || opts.effort > 1.0);
        pl.median = if wide { MEDIAN_SHARE } else { 0.0 };
        // 広い探索が要るほど大きな設計では、試行を減らすと配線できなくなる
        let cap = if wide { opts.max_moves.max(100_000) } else { opts.max_moves } as f64;
        let cap = cap * opts.effort * (nunits as f64 / SCALE_UNITS).max(1.0).powf(1.5);
        let inner = (opts.inner * (nunits as f64).powf(4.0 / 3.0)).min(cap).max(100.0) as usize;
        let nets_used = pl.net_cost.iter().filter(|&&c| c > 0.0).count().max(1);
        pl.update_timing(&graph, opts, 1.0);
        // 初期温度: ランダムな移動の費用変化の標準偏差 × 20
        let mut t = {
            let mut deltas = Vec::new();
            for _ in 0..nunits.max(50) {
                if let Some(dc) = try_move(&mut pl, &mut rng, rlim, f64::INFINITY) {
                    deltas.push(dc);
                }
            }
            let m = deltas.iter().sum::<f64>() / deltas.len().max(1) as f64;
            let v = deltas.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / deltas.len().max(1) as f64;
            (if hinted {
                opts.hint_t0
            } else if global {
                opts.global_t0
            } else {
                opts.t0_scale
            }) * v.sqrt().max(0.1)
        };
        let rmax = cols.max(rows) as f64;
        let t0 = std::time::Instant::now();
        let mut temps = 0usize;
        // LC の移動を GPU で試す（feature `gpu` と `PlaceOptions::gpu`）
        #[cfg(feature = "gpu")]
        let mut gpu = if opts.gpu { Some(gpu::Gpu::new(&pl, opts.seed)?) } else { None };
        #[cfg(not(feature = "gpu"))]
        if opts.gpu {
            bail!("GPU の配置を使うには feature `gpu` を付けてビルドする");
        }
        loop {
            temps += 1;
            // 探索範囲が狭まるにつれて重要度の指数を上げる（VPR と同じ）
            let exp = 1.0 + (opts.crit_exp - 1.0) * (1.0 - (rlim - 1.0) / (rmax - 1.0));
            pl.update_timing(&graph, opts, exp);
            let mut acc = 0usize;
            pl.evals = 0;
            let (mut cum, mut s1, mut s2) = (0.0f64, 0.0f64, 0.0f64);
            #[allow(unused_mut)]
            let mut tried = inner;
            #[cfg(feature = "gpu")]
            let cpu_moves = match &mut gpu {
                Some(g) => {
                    let st = g.anneal(&mut pl, &mut rng, inner, rlim, t)?;
                    (tried, acc, cum, s1, s2) = (st.n, st.acc, st.cum, st.s1, st.s2);
                    0
                }
                None => inner,
            };
            #[cfg(not(feature = "gpu"))]
            let cpu_moves = inner;
            for _ in 0..cpu_moves {
                if let Some(dc) = try_move(&mut pl, &mut rng, rlim, t) {
                    acc += 1;
                    cum += dc;
                }
                (s1, s2) = (s1 + cum, s2 + cum * cum);
            }
            let sigma = ((s2 - s1 * s1 / tried as f64) / tried as f64).max(0.0).sqrt();
            // 受理率（探索範囲はこの値で決める。0.44 を目標に縮める）。置けない場所への移動も分母に入るので、高温でも 0.45 ほどにしかならない
            let ar = acc as f64 / tried as f64;
            if std::env::var_os("GOWIN_PLACE_TRACE").is_some() {
                eprintln!(
                    "温度 {temps}: t {t:.4} 受理 {ar:.3}（評価した中で {:.3}） rlim {rlim:.1} 費用 {:.0} σ {sigma:.1}",
                    acc as f64 / pl.evals.max(1) as f64,
                    pl.total()
                );
            }
            t *= if ar > 0.15 { (-opts.cooling * t / sigma.max(1e-9)).exp().clamp(0.5, 0.95) } else { 0.8 };
            let rate = if wide { acc as f64 / pl.evals.max(1) as f64 } else { ar };
            rlim = (rlim * (1.0 - 0.44 + rate)).clamp(1.0, cols.max(rows) as f64);
            if t < 0.005 * pl.total() / nets_used as f64 {
                break;
            }
        }
        if std::env::var_os("GOWIN_PLACE_STATS").is_some() {
            let fan: usize = pl.net_units.iter().filter(|u| u.len() >= 2).map(|u| u.len()).max().unwrap_or(0);
            eprintln!(
                "焼きなまし: 単位 {nunits}、温度 {temps}、温度ごとの試行 {inner}、試行 {}、{:.1} 秒、最大ファンアウト（単位） {fan}",
                temps * inner,
                t0.elapsed().as_secs_f64()
            );
        }
        let chains = rescue_chains(&mut pl, &mut rng);
        if chains > 0 {
            log::debug!("取り残されたチェーンを {chains} 個戻した");
        }
        let clusters = rescue_clusters(&mut pl, &mut rng);
        if clusters > 0 {
            log::debug!("取り残された LC の群れを {clusters} 個戻した");
        }
        let strays = rescue_strays(&mut pl, &mut rng, false);
        if strays > 0 {
            log::debug!("取り残された LC を {strays} 個戻した");
        }
        // 最後に貪欲に（温度 0）
        for _ in 0..4 {
            pl.update_timing(&graph, opts, opts.crit_exp);
            #[cfg(feature = "gpu")]
            if let Some(g) = &mut gpu {
                g.anneal(&mut pl, &mut rng, inner, 2.0, 0.0)?;
                continue;
            }
            for _ in 0..inner {
                try_move(&mut pl, &mut rng, 2.0, 0.0);
            }
        }
        #[cfg(feature = "gpu")]
        if let Some(g) = &gpu
            && std::env::var_os("GOWIN_PLACE_STATS").is_some()
        {
            eprintln!("{}\n{}", g.report(), g.load());
        }
        // 貪欲な入れ替えで、そのとき重要でなかった LC が遠くへ追い出されることがある（USB3 の seed 18 で、相手から 77 タイル
        // 離れた LUT が最長経路になった）。重要度を計算し直して、もう一度戻す。接続の多い LC は、相手の中央値が重要な相手の
        // 位置を表さない（seed 9 で、CE の LUT が、重要でない別のクロックのカウンタの方へ 65 タイル動いた）ので動かさない。
        // 重要な接続のない LC も動かさない。戻したあとの見積もりが悪くなれば取り消す。良さは、クロックの制約が分かれば
        // ビルドの STA と同じ尺度（必要な周期 / 制約 の最大）で比べ、分からなければ、どれかのクロックの必要な周期が
        // 延びれば悪いとする（USB3 の seed 9 で、戻すと uclk が 18.9 → 9.1 ns になるのに、制約のない xdrp_clk が
        // 5.1 → 5.4 ns に延びるので取り消し、52.9 MHz のまま残った）
        pl.update_timing(&graph, opts, opts.crit_exp);
        let (before, before_score, saved) = (pl.periods.clone(), pl.score, pl.clone());
        let late = rescue_strays(&mut pl, &mut rng, true);
        if late > 0 {
            pl.update_timing(&graph, opts, opts.crit_exp);
            let worse = if opts.clock_periods.is_empty() {
                pl.periods.iter().zip(&before).any(|(a, b)| a > b)
            } else {
                pl.score > before_score
            };
            if worse {
                log::debug!("貪欲な移動のあとに取り残された LC を {late} 個戻すと見積もりが悪くなる（{before:?} → {:?} ps）ので取り消す", pl.periods);
                pl = saved;
            } else {
                log::debug!("貪欲な移動のあとに取り残された LC を {late} 個戻した（{before:?} → {:?} ps）", pl.periods);
            }
        }
    }

    let t_st = std::time::Instant::now();
    let (tried, kept, before, after) = straighten(&mut pl, &mut graph, &ids, opts, &mut Rng(opts.seed.wrapping_mul(0x9E3779B97F4A7C15) | 1));
    if tried > 0 {
        log::debug!(
            "経路の上の LC を {tried} 回動かして {kept} 回残した（制約に対する割合 {before:.4} → {after:.4}、{:.1} 秒）",
            t_st.elapsed().as_secs_f64()
        );
    }

    pl.verify()?;

    // BEL を書き込む
    let cost = pl.total();
    let est = pl.update_timing(&graph, opts, 1.0);
    let lc_loc = pl.lc_loc.clone();
    let chain_loc = pl.chain_loc.clone();
    let wide_loc = pl.wide_loc.clone();
    let ssram_loc = pl.ssram_loc.clone();
    let dsp_loc: Vec<(usize, usize)> = (0..p.dsp.cells.len()).map(|k| pl.dsp_xy(k)).collect();
    for (i, s) in p.ssrams.iter().enumerate() {
        let (x, y) = ssram_loc[i];
        d.cells[s.ram].bel = Some((x, y, "RAM16SDP4".into()));
        for (k, &l) in s.luts.iter().enumerate() {
            d.cells[l].bel = Some((x, y, format!("LUT{k}")));
        }
    }
    for (i, lc) in p.lcs.iter().enumerate() {
        let (x, y, z) = lc_loc[i];
        d.cells[lc.lut].bel = Some((x, y, format!("LUT{z}")));
        if let Some(f) = lc.ff {
            d.cells[f].bel = Some((x, y, format!("DFF{z}")));
        }
    }
    for (i, w) in p.wides.iter().enumerate() {
        let (x, y, z0) = wide_loc[i];
        for (k, &l) in w.luts.iter().enumerate() {
            let (dx, z) = ((z0 + k) / 8, (z0 + k) % 8);
            d.cells[l].bel = Some((x + dx, y, format!("LUT{z}")));
            if let Some(f) = w.ffs[k] {
                d.cells[f].bel = Some((x + dx, y, format!("DFF{z}")));
            }
        }
        for &(k, lv, m) in &w.muxes {
            let (dx, name) = crate::pack::Wide::mux_bel(z0, k, lv);
            d.cells[m].bel = Some((x + dx, y, name));
        }
    }
    for (k, &(c, _)) in p.dsp.cells.iter().enumerate() {
        let (x, y) = dsp_loc[k];
        if let Some((_, _, bel)) = d.cells[c].bel.clone() {
            d.cells[c].bel = Some((x, y, bel));
        }
    }
    for (i, ch) in p.chains.iter().enumerate() {
        let (x, y) = chain_loc[i];
        for (k, &a) in ch.alus.iter().enumerate() {
            d.cells[a].bel = Some((x + k / 6, y, format!("ALU{}", k % 6)));
            if let Some(f) = ch.ffs[k] {
                d.cells[f].bel = Some((x + k / 6, y, format!("DFF{}", k % 6)));
            }
        }
    }
    Ok((cost, est))
}

/// 1 回の移動を試す。受理したら費用の変化を返す（温度が無限大なら必ず受理）。
/// LUT（と FF）を `order` の順に、空いている最初の場所へ置く。置ききれなければ false（置いた分は残るが、次に呼ぶと片づける）。
/// [`straighten`] で見る、余裕の小さい経路の数。
const STRAIGHTEN_PATHS: usize = 32;
/// [`straighten`] で 1 つの LC について試す行き先の数と、行き先を探す範囲（タイル）。
const STRAIGHTEN_SLOTS: usize = 3;
const STRAIGHTEN_SCAN: i64 = 2;

/// [`straighten`] の評価: クロックの制約で STA をして、制約に対する割合の最大、制約のあるクロックの余裕の負の和（ps）、
/// 余裕の小さい経路を返す。
fn eval_paths(pl: &Placer, g: &TimingGraph, opts: &PlaceOptions) -> (f64, i64, Vec<(Path, i64)>) {
    let mut route = vec![Delay::default(); g.pins.len()];
    for (c, w) in pl.conns.iter().zip(&pl.wires) {
        route[c.pin] = Delay { min: w.delay as i64, max: w.delay as i64 };
    }
    let d = pl.d;
    let limit = |net: usize| opts.clock_periods.iter().find(|x| x.0 == d.nets[net].name).map(|x| x.1);
    let rel = |a: Domain, b: Domain| {
        let (na, nb) = (&d.nets[a.net].name, &d.nets[b.net].name);
        opts.cross.iter().find(|x| x.1 == a.edge && x.3 == b.edge && &x.0 == na && &x.2 == nb).map(|x| x.4)
    };
    let a = g.analyze(&route, &limit, &rel, &|_, _| None);
    let score = a.clocks.iter().map(|c| c.min_period as f64 / limit(c.net).unwrap_or(1_000_000).max(1) as f64).fold(0.0, f64::max);
    let tns = a.clocks.iter().filter(|c| c.period.is_some()).map(|c| c.tns).sum();
    (score, tns, a.top_paths)
}

/// 焼きなましは配線長と「重要度 × 遅延」の和を下げるので、FF と LUT を一緒に持つ LC が、入力側の余裕が大きいのに
/// 出力側の遠い相手から離れたまま残ることがある（60K の USB3 の DDR3 版で、pclk の最長経路の半分が 1 本の 30 タイルの
/// 配線 4.6 ns だった。その FF の入力側の余裕は 2.3 ns、出力側は −2.0 ns）。制約に届かない経路の上の LC を、経路の
/// 前後の相手の中ほどへ動かし、STA で、制約に対する割合の最大が下がるか、同じで余裕の負の和が減るものだけ残す。
/// 試した数・残した数・前後の割合を返す。
fn straighten(pl: &mut Placer, g: &mut TimingGraph, ids: &[CellId], opts: &PlaceOptions, rng: &mut Rng) -> (usize, usize, f64, f64) {
    if opts.straighten <= 0.0 || opts.clock_periods.is_empty() {
        return (0, 0, 0.0, 0.0);
    }
    let start = std::time::Instant::now();
    g.report_paths = STRAIGHTEN_PATHS;
    let (mut score, mut tns, mut paths) = eval_paths(pl, g, opts);
    let first = score;
    let (mut tried, mut kept) = (0usize, 0usize);
    let mut done = HashSet::new();
    // シンクのピン → 接続
    let mut pin_conn = vec![usize::MAX; g.pins.len()];
    for (c, x) in pl.conns.iter().enumerate() {
        pin_conn[x.pin] = c;
    }
    'outer: loop {
        // 経路の上の単位の列（続けて同じ単位のピンは 1 つにまとめる）
        let mut cand = Vec::new();
        for (path, slack) in &paths {
            if *slack >= 0 {
                break;
            }
            // 単位と、経路がそこへ入るピンの接続
            let mut units: Vec<((Unit, usize), usize)> = Vec::new();
            for &(pin, _) in &path.pins {
                let Some(u) = pl.cell_unit[ids[g.pins[pin].cell]] else { continue };
                if units.last().is_none_or(|l| l.0.0 != u.0) {
                    units.push((u, pin_conn[pin]));
                }
            }
            for k in 0..units.len() {
                let Unit::Lc(i) = units[k].0.0 else { continue };
                if done.contains(&i) {
                    continue;
                }
                let prev = (k > 0).then(|| pl.loc(units[k - 1].0));
                let next = units.get(k + 1).map(|&(u, _)| pl.loc(u));
                let on_path: Vec<usize> = [Some(units[k].1), units.get(k + 1).map(|u| u.1)].into_iter().flatten().filter(|&c| c != usize::MAX).collect();
                cand.push((i, prev, next, on_path));
            }
        }
        if cand.is_empty() {
            break;
        }
        let mut progress = false;
        for (i, prev, next, on_path) in cand {
            if !done.insert(i) {
                continue;
            }
            let (x, y, _) = pl.lc_loc[i];
            let mid = |a: (usize, usize), b: (usize, usize)| ((a.0 + b.0) as i64 / 2, (a.1 + b.1) as i64 / 2);
            let (tx, ty) = match (prev, next) {
                (Some(a), Some(b)) => mid(a, b),
                (Some(a), None) | (None, Some(a)) => mid(a, (x, y)),
                (None, None) => continue,
            };
            if (tx - x as i64).abs() + (ty - y as i64).abs() <= 1 {
                continue;
            }
            // 行き先: 中ほどに近い空き、なければ LC と入れ替え
            let (mut free, mut swap) = (Vec::new(), Vec::new());
            for r in 0..=STRAIGHTEN_SCAN {
                for dy in -r..=r {
                    for dx in -r..=r {
                        if dx.abs().max(dy.abs()) != r {
                            continue;
                        }
                        let (nx, ny) = (tx + dx, ty + dy);
                        if nx < 0 || ny < 0 || nx >= pl.cols as i64 || ny >= pl.rows as i64 || !pl.logic[ny as usize][nx as usize] {
                            continue;
                        }
                        let (nx, ny) = (nx as usize, ny as usize);
                        for nz in 0..8 {
                            match pl.occ[ny][nx][nz] {
                                Occ::Free => free.push((nx, ny, nz)),
                                Occ::Lc(_) => swap.push((nx, ny, nz)),
                                _ => {}
                            }
                        }
                    }
                }
            }
            free.truncate(STRAIGHTEN_SLOTS);
            let slots = if free.is_empty() { swap.into_iter().take(STRAIGHTEN_SLOTS).collect() } else { free };
            for slot in slots {
                if start.elapsed().as_secs_f64() > opts.straighten {
                    break 'outer;
                }
                let from = pl.lc_loc[i];
                let path_delay = |pl: &Placer| on_path.iter().map(|&c| pl.wires[c].delay).sum::<f64>();
                let before = path_delay(pl);
                if move_lc(pl, rng, i, slot, f64::INFINITY).is_none() {
                    continue;
                }
                // 経路の上の配線が短くならなければ STA をしない
                if path_delay(pl) >= before {
                    move_lc(pl, rng, i, from, f64::INFINITY).expect("経路の上で動かした LC を元へ戻せない");
                    continue;
                }
                tried += 1;
                let (s2, t2, p2) = eval_paths(pl, g, opts);
                if s2 < score - 1e-9 || (s2 <= score + 1e-9 && t2 > tns) {
                    (score, tns, paths) = (s2, t2, p2);
                    kept += 1;
                    progress = true;
                    break;
                }
                move_lc(pl, rng, i, from, f64::INFINITY).expect("経路の上で動かした LC を元へ戻せない");
            }
        }
        if !progress {
            break;
        }
    }
    g.report_paths = 0;
    (tried, kept, first, score)
}

fn place_lcs(pl: &mut Placer, tiles: &[(usize, usize)], order: Vec<usize>) -> bool {
    for o in pl.occ.iter_mut().flatten().flatten() {
        if matches!(o, Occ::Lc(_)) {
            *o = Occ::Free;
        }
    }
    'lc: for i in order {
        for &(x, y) in tiles {
            for z in 0..8 {
                if pl.occ[y][x][z] == Occ::Free && pl.lc_can_go(i, x, y, z) && pl.lc_reg_ok(i, x, y) {
                    pl.occ[y][x][z] = Occ::Lc(i);
                    if pl.slice_ok(x, y, z) {
                        pl.lc_loc[i] = (x, y, z);
                        continue 'lc;
                    }
                    pl.occ[y][x][z] = Occ::Free;
                }
            }
        }
        return false;
    }
    true
}

/// 取り残された LC を相手の近くへ戻す。大域配置のあとの焼きなましは狭い範囲から始まり、相手の近くは埋まっているので、
/// 遠くに置かれた LC は入れ替えると相手側の LC を同じだけ遠くへ追い出すことになって戻れない（GW5AT-60 の USB3 で、
/// LTSSM の FF 1 個がつながる相手から 80 列離れたまま残り、pclk が 71 MHz になった）。接続の相手の位置の中央値から
/// [`STRAY_DIST`] より離れた LC について、中央値に近い空きの位置から順に、費用が下がる最初の位置へ動かす。どの空きでも
/// 下がらなければ、中央値のすぐ近くの LC を空きへずらして、空いた位置へ入れる（2 つの合計で費用が下がるときだけ）。
/// 動かした数を返す。
fn rescue_strays(pl: &mut Placer, rng: &mut Rng, late: bool) -> usize {
    let mut moved = 0;
    let (mut xs, mut ys) = (Vec::new(), Vec::new());
    for i in 0..pl.lc_loc.len() {
        if late
            && (pl.lc_conns[i].len() > LATE_STRAY_MAX_CONNS
                || !pl.lc_conns[i].iter().any(|&c| pl.wires[c].crit >= CLUSTER_SEED_CRIT))
        {
            continue;
        }
        let Some((mx, my)) = partner_median(pl, i, &mut xs, &mut ys) else { continue };
        let (x, y, _) = pl.lc_loc[i];
        if (x as i64 - mx).abs() + (y as i64 - my).abs() <= if late { LATE_STRAY_DIST } else { STRAY_DIST } {
            continue;
        }
        // 中央値のまわりの LC の位置と空きの位置（近い順）。空きが少なければ、ずらす先の空きが見つかるまで広げる
        let (mut near, mut free) = (Vec::new(), Vec::new());
        for r in 0..=STRAY_SCAN_MAX {
            if r > STRAY_SCAN && free.len() >= STRAY_FREE_TRIES {
                break;
            }
            for dy in -r..=r {
                for dx in -r..=r {
                    if dx.abs().max(dy.abs()) != r {
                        continue;
                    }
                    let (nx, ny) = (mx + dx, my + dy);
                    if nx < 0 || ny < 0 || nx >= pl.cols as i64 || ny >= pl.rows as i64 || !pl.logic[ny as usize][nx as usize] {
                        continue;
                    }
                    let (nx, ny) = (nx as usize, ny as usize);
                    for nz in 0..8 {
                        match pl.occ[ny][nx][nz] {
                            Occ::Free => free.push((nx, ny, nz)),
                            Occ::Lc(j) if r <= STRAY_NEAR => near.push((j, (nx, ny, nz))),
                            _ => {}
                        }
                    }
                }
            }
        }
        // 空きへ直接
        if free.iter().any(|&f| move_lc(pl, rng, i, f, 0.0).is_some()) {
            moved += 1;
            continue;
        }
        // 空きがないか、空きへ動かしても費用が下がらない: 中央値のすぐ近くの LC を空きへずらし、空いた所へ入れる
        let from = pl.lc_loc[i];
        'pair: for &(j, slot) in &near {
            if pl.lc_loc[j] != slot {
                continue;
            }
            for &f in free.iter().take(STRAY_FREE_TRIES) {
                if !matches!(pl.occ[f.1][f.0][f.2], Occ::Free) {
                    continue;
                }
                let Some(dj) = move_lc(pl, rng, j, f, f64::INFINITY) else { continue };
                match move_lc(pl, rng, i, slot, f64::INFINITY) {
                    Some(di) if dj + di < 0.0 => {
                        moved += 1;
                        break 'pair;
                    }
                    Some(_) => {
                        move_lc(pl, rng, i, from, f64::INFINITY).expect("取り残された LC を元へ戻せない");
                    }
                    None => {}
                }
                move_lc(pl, rng, j, slot, f64::INFINITY).expect("ずらした LC を元へ戻せない");
            }
        }
    }
    moved
}

/// 取り残された ALU のチェーンを相手の近くへ戻す（[`rescue_strays`] のチェーン版）。チェーンは長く、行き先の LC を
/// 入れ替える必要があるので、焼きなましの終わりの狭い範囲では遠くから戻れない（USB3 の seed 14 で、32 ビットの
/// カウンタが相手から 70 列離れて残り、pclk が 88 MHz になった）。接続の相手の位置の中央値からチェーンの中ほどまでが
/// [`STRAY_DIST`] より遠ければ、中央値に近い位置から順に、費用が下がる最初の位置へ動かす。動かした数を返す。
fn rescue_chains(pl: &mut Placer, rng: &mut Rng) -> usize {
    let mut moved = 0;
    let (mut xs, mut ys) = (Vec::new(), Vec::new());
    for i in 0..pl.chain_loc.len() {
        let me = pl.flat.base[1] + i as u32;
        xs.clear();
        ys.clear();
        for &c in &pl.chain_conns[i] {
            let w = &pl.wires[c];
            let o = if w.from.unit == me { w.to } else { w.from };
            if o.unit == me {
                continue;
            }
            let (x, y) = pl.flat.at(o);
            xs.push(x as i64);
            ys.push(y as i64);
        }
        if xs.is_empty() {
            continue;
        }
        let k = xs.len() / 2;
        let (mx, my) = (*xs.select_nth_unstable(k).1, *ys.select_nth_unstable(k).1);
        let half = (pl.p.chains[i].tiles() / 2) as i64;
        let (x, y) = pl.chain_loc[i];
        if (x as i64 + half - mx).abs() + (y as i64 - my).abs() <= STRAY_DIST {
            continue;
        }
        let (bx, by) = (mx - half, my);
        'scan: for r in 0..=STRAY_SCAN {
            for dy in -r..=r {
                for dx in -r..=r {
                    if dx.abs().max(dy.abs()) != r {
                        continue;
                    }
                    let (nx, ny) = (bx + dx, by + dy);
                    if nx < 0 || ny < 0 || nx >= pl.cols as i64 || ny >= pl.rows as i64 || (nx as usize, ny as usize) == pl.chain_loc[i] {
                        continue;
                    }
                    if move_chain(pl, rng, i, (nx as usize, ny as usize), 0.0).is_some() {
                        moved += 1;
                        break 'scan;
                    }
                }
            }
        }
    }
    moved
}

/// LC `i` の接続の相手の位置の中央値。
fn partner_median(pl: &Placer, i: usize, xs: &mut Vec<i64>, ys: &mut Vec<i64>) -> Option<(i64, i64)> {
    xs.clear();
    ys.clear();
    for &c in &pl.lc_conns[i] {
        let w = &pl.wires[c];
        let o = if w.from.unit == i as u32 { w.to } else { w.from };
        if o.unit == i as u32 {
            continue;
        }
        let (x, y) = pl.flat.at(o);
        xs.push(x as i64);
        ys.push(y as i64);
    }
    if xs.is_empty() {
        return None;
    }
    let k = xs.len() / 2;
    Some((*xs.select_nth_unstable(k).1, *ys.select_nth_unstable(k).1))
}

/// 塊ごと取り残された LC とチェーンを、塊のまま相手の近くへ平行移動する。[`rescue_strays`]・[`rescue_chains`] は 1 個ずつ
/// 動かすので、互いにつながった群れがまるごと遠くにあると、群れの中の相手に引き止められて戻れない（USB3 の seed 9 で、
/// 相手が x 95〜145 にある LC の群れが x 54〜90 に残った。seed 14 では、32 ビットのカウンタのチェーンとその CE を作る
/// LUT が、CE の入力から 70 列離れて残った）。群れの種は 2 通り: 相手の中央値から [`CLUSTER_DIST`] より離れた LC（群れは
/// そういう LC だけでまとめる）と、[`CLUSTER_SEED_LEN`] より長い重要な接続の両端（群れは近くでつながる LC・チェーン
/// 全部でまとめる）。群れの外の相手の中央値へ向かうずれ（その 1、1/2、1/4 倍）で全員を動かし（行き先の LC とは入れ替える）、
/// 費用が下がった最初のずれを採る。どれも下がらなければ元へ戻す。動かした群れの数を返す。
fn rescue_clusters(pl: &mut Placer, rng: &mut Rng) -> usize {
    let n = pl.lc_loc.len();
    let (b1, b2) = (pl.flat.base[1], pl.flat.base[2]);
    let movable = |u: u32| u < b2;
    let (mut xs, mut ys) = (Vec::new(), Vec::new());
    let mut stray = vec![false; n];
    for i in 0..n {
        let Some((mx, my)) = partner_median(pl, i, &mut xs, &mut ys) else { continue };
        let (x, y, _) = pl.lc_loc[i];
        stray[i] = (mx - x as i64).abs() + (my - y as i64).abs() > CLUSTER_DIST;
    }
    // 種: (単位, 取り残された LC だけでまとめるか)
    let mut seeds: Vec<(u32, bool)> = (0..n).filter(|&i| stray[i]).map(|i| (i as u32, true)).collect();
    let mut long: Vec<(f64, u32)> = Vec::new();
    for w in &pl.wires {
        if w.crit < CLUSTER_SEED_CRIT {
            continue;
        }
        let ((ax, ay), (bx, by)) = (pl.flat.at(w.from), pl.flat.at(w.to));
        if (ax as i64 - bx as i64).abs() + (ay as i64 - by as i64).abs() > CLUSTER_SEED_LEN {
            for u in [w.from.unit, w.to.unit] {
                if movable(u) {
                    long.push((w.crit, u));
                }
            }
        }
    }
    long.sort_by(|a, b| b.0.total_cmp(&a.0));
    seeds.extend(long.iter().map(|&(_, u)| (u, false)));
    let nu = b2 as usize;
    let (mut used, mut inside) = (vec![false; nu], vec![false; nu]);
    let loc = |pl: &Placer, u: u32| -> (i64, i64) {
        if u < b1 {
            let (x, y, _) = pl.lc_loc[u as usize];
            (x as i64, y as i64)
        } else {
            let (x, y) = pl.chain_loc[(u - b1) as usize];
            (x as i64, y as i64)
        }
    };
    let conns_of = |pl: &Placer, u: u32| -> Vec<usize> {
        if u < b1 { pl.lc_conns[u as usize].to_vec() } else { pl.chain_conns[(u - b1) as usize].clone() }
    };
    let mut moved = 0;
    let mut group: Vec<u32> = Vec::new();
    let mut done: Vec<(u32, (usize, usize, usize))> = Vec::new();
    for &(s, only_stray) in &seeds {
        if used[s as usize] {
            continue;
        }
        // 群れ: つながっていて近くにあるもの
        group.clear();
        group.push(s);
        inside[s as usize] = true;
        let mut k = 0;
        while k < group.len() && group.len() < CLUSTER_MAX {
            let u = group[k];
            k += 1;
            let (x, y) = loc(pl, u);
            for c in conns_of(pl, u) {
                let w = &pl.wires[c];
                let o = if w.from.unit == u { w.to } else { w.from };
                let j = o.unit;
                if !movable(j) || inside[j as usize] || used[j as usize] || (only_stray && (j >= b1 || !stray[j as usize])) {
                    continue;
                }
                let (jx, jy) = pl.flat.at(o);
                if (jx as i64 - x).abs() + (jy as i64 - y).abs() > CLUSTER_LINK {
                    continue;
                }
                inside[j as usize] = true;
                group.push(j);
                if group.len() >= CLUSTER_MAX {
                    break;
                }
            }
        }
        // 群れの外の相手の中央値と、群れの位置の中央値
        xs.clear();
        ys.clear();
        for &u in &group {
            for c in conns_of(pl, u) {
                let w = &pl.wires[c];
                let o = if w.from.unit == u { w.to } else { w.from };
                if movable(o.unit) && inside[o.unit as usize] {
                    continue;
                }
                let (x, y) = pl.flat.at(o);
                xs.push(x as i64);
                ys.push(y as i64);
            }
        }
        for &u in &group {
            inside[u as usize] = false;
        }
        if group.len() < 2 || xs.is_empty() || group.len() >= CLUSTER_MAX {
            continue;
        }
        let h = xs.len() / 2;
        let (ox, oy) = (*xs.select_nth_unstable(h).1, *ys.select_nth_unstable(h).1);
        let mut gx: Vec<i64> = group.iter().map(|&u| loc(pl, u).0).collect();
        let mut gy: Vec<i64> = group.iter().map(|&u| loc(pl, u).1).collect();
        let h = gx.len() / 2;
        let (cx, cy) = (*gx.select_nth_unstable(h).1, *gy.select_nth_unstable(h).1);
        let (dx, dy) = (ox - cx, oy - cy);
        if dx.abs() + dy.abs() <= CLUSTER_DIST {
            continue;
        }
        // チェーンを先に（行き先の LC を元の場所へ追い出すので、群れの LC はそのあと自分の行き先へ動く）
        group.sort_by_key(|&u| std::cmp::Reverse(u >= b1));
        let orig: Vec<(usize, usize, usize)> = group
            .iter()
            .map(|&u| if u < b1 { pl.lc_loc[u as usize] } else { let (x, y) = pl.chain_loc[(u - b1) as usize]; (x, y, 0) })
            .collect();
        for div in [1, 2, 4] {
            let (sx, sy) = (dx / div, dy / div);
            done.clear();
            let mut sum = 0.0;
            let mut tiles: Vec<(usize, usize)> = Vec::new();
            for (k, &u) in group.iter().enumerate() {
                let (x, y, _) = orig[k];
                let (nx, ny) = (x as i64 + sx, y as i64 + sy);
                if nx < 0 || ny < 0 || nx >= pl.cols as i64 || ny >= pl.rows as i64 {
                    continue;
                }
                let (nx, ny) = (nx as usize, ny as usize);
                if u < b1 {
                    if !tiles.contains(&(x, y)) {
                        tiles.push((x, y));
                    }
                    continue;
                }
                let (cx, cy) = pl.chain_loc[(u - b1) as usize];
                if let Some(d) = move_chain(pl, rng, (u - b1) as usize, (nx, ny), f64::INFINITY) {
                    sum += d;
                    done.push((u, (cx, cy, 0)));
                }
            }
            {
                if let Some(d) = shift_tiles(pl, &tiles, (sx, sy), sum) {
                    moved += 1;
                    for &u in &group {
                        used[u as usize] = true;
                    }
                    log::trace!("群れ {} 個を ({sx}, {sy}) 動かした（費用 {:.0}）", group.len(), sum + d);
                    break;
                }
            }
            for &(u, (x, y, _)) in done.iter().rev() {
                if move_chain(pl, rng, (u - b1) as usize, (x, y), f64::INFINITY).is_none() {
                    log::warn!("動かしたチェーンを元へ戻せない");
                }
            }
        }
    }
    moved
}

/// タイルの中身（LC）を丸ごと `(sx, sy)` ずらす。行き先のタイルの中身は、行き先から動くタイルの元の位置を逆にたどって、
/// 空いたタイルへ移す（平行移動なら逆向きにずらした位置）。チェーンなど LC 以外が元か行き先にあるタイルは動かさない。
/// 全部を動かしてから正しさと費用を見て、費用の変化と `base` の和が負なら採って変化を返す。LC を 1 個ずつ動かすと、
/// 行き先のスライスで動く LC と残る LC が混ざって FF の制御信号がぶつかる。
fn shift_tiles(pl: &mut Placer, tiles: &[(usize, usize)], (sx, sy): (i64, i64), base: f64) -> Option<f64> {
    pl.move_units(&[]);
    let only_lc = |pl: &Placer, (x, y): (usize, usize)| pl.logic[y][x] && pl.occ[y][x].iter().all(|o| matches!(o, Occ::Free | Occ::Lc(_)));
    let mut dest: FastMap<(usize, usize), (usize, usize)> = FastMap::default();
    let mut pairs: Vec<((usize, usize), (usize, usize))> = Vec::new();
    for &t in tiles {
        let (nx, ny) = (t.0 as i64 + sx, t.1 as i64 + sy);
        if nx < 0 || ny < 0 || nx >= pl.cols as i64 || ny >= pl.rows as i64 {
            continue;
        }
        let d = (nx as usize, ny as usize);
        if dest.contains_key(&d) || !only_lc(pl, t) || !only_lc(pl, d) {
            continue;
        }
        dest.insert(d, t);
        pairs.push((t, d));
    }
    if pairs.is_empty() {
        return None;
    }
    let src: Vec<(usize, usize)> = pairs.iter().map(|p| p.0).collect();
    // 行き先のタイルのうち、自分は動かないもの: 中身を空いたタイルへ
    let n0 = pairs.len();
    for k in 0..n0 {
        let d = pairs[k].1;
        if dest.contains_key(&d) && src.contains(&d) {
            continue;
        }
        let mut t = pairs[k].0;
        while let Some(&p) = dest.get(&t) {
            t = p;
        }
        pairs.push((d, t));
    }
    // (LC, 元, 行き先)
    let mut plan: Vec<(usize, (usize, usize, usize), (usize, usize, usize))> = Vec::new();
    for &(a, b) in &pairs {
        for z in 0..8 {
            if let Occ::Lc(i) = pl.occ[a.1][a.0][z] {
                if !pl.lc_can_go(i, b.0, b.1, z) || !pl.lc_reg_ok(i, b.0, b.1) {
                    return None;
                }
                plan.push((i, (a.0, a.1, z), (b.0, b.1, z)));
            }
        }
    }
    if plan.is_empty() {
        return None;
    }
    let apply = |pl: &mut Placer, fwd: bool| {
        for &(_, p, q) in &plan {
            let a = if fwd { p } else { q };
            pl.occ[a.1][a.0][a.2] = Occ::Free;
        }
        for &(i, p, q) in &plan {
            let b = if fwd { q } else { p };
            pl.occ[b.1][b.0][b.2] = Occ::Lc(i);
            pl.lc_loc[i] = b;
        }
    };
    apply(pl, true);
    if plan.iter().all(|&(_, p, q)| pl.slice_ok(p.0, p.1, p.2) && pl.slice_ok(q.0, q.1, q.2)) {
        let (mut nets, mut conns, mut units) = (Vec::new(), Vec::new(), Vec::new());
        for &(i, _, _) in &plan {
            nets.extend(&pl.lc_nets[i]);
            conns.extend(&pl.lc_conns[i]);
            units.push(Unit::Lc(i));
        }
        nets.sort_unstable();
        nets.dedup();
        conns.sort_unstable();
        conns.dedup();
        let dc = pl.delta(&nets, &conns, &units);
        if dc + base < 0.0 {
            pl.commit(&nets, &conns);
            return Some(dc);
        }
    }
    apply(pl, false);
    pl.move_units(&[]);
    None
}

/// LC `i` を `(nx, ny, nz)` へ動かす（埋まっていれば入れ替える）。温度 `t` で受理したら費用の変化を返す。
fn move_lc(pl: &mut Placer, rng: &mut Rng, i: usize, (nx, ny, nz): (usize, usize, usize), t: f64) -> Option<f64> {
    let (x, y, z) = pl.lc_loc[i];
    if (nx, ny, nz) == (x, y, z) || !pl.lc_can_go(i, nx, ny, nz) || !pl.lc_reg_ok(i, nx, ny) {
        return None;
    }
    let other = pl.occ[ny][nx][nz];
    let j = match other {
        Occ::Chain(_) | Occ::Wide(_) | Occ::Ssram(_) => return None,
        Occ::Lc(j) => {
            if !pl.lc_can_go(j, x, y, z) || !pl.lc_reg_ok(j, x, y) {
                return None;
            }
            Some(j)
        }
        Occ::Free => None,
    };
    // 適用
    pl.occ[y][x][z] = match j {
        Some(j) => Occ::Lc(j),
        None => Occ::Free,
    };
    pl.occ[ny][nx][nz] = Occ::Lc(i);
    pl.lc_loc[i] = (nx, ny, nz);
    if let Some(j) = j {
        pl.lc_loc[j] = (x, y, z);
    }
    let legal = pl.slice_ok(x, y, z) && pl.slice_ok(nx, ny, nz);
    if legal {
        let dc = pl.delta_lc(i, j);
        if dc <= 0.0 || (t > 0.0 && rng.unit() < (-dc / t).exp()) {
            let (nets, conns) = (std::mem::take(&mut pl.buf_nets), std::mem::take(&mut pl.buf_conns));
            pl.commit(&nets, &conns);
            (pl.buf_nets, pl.buf_conns) = (nets, conns);
            return Some(dc);
        }
    }
    // 戻す
    pl.occ[ny][nx][nz] = other;
    pl.occ[y][x][z] = Occ::Lc(i);
    pl.lc_loc[i] = (x, y, z);
    if let Some(j) = j {
        pl.lc_loc[j] = (nx, ny, nz);
    }
    None
}

fn try_move(pl: &mut Placer, rng: &mut Rng, rlim: f64, t: f64) -> Option<f64> {
    let nl = pl.p.lcs.len();
    let nc = pl.p.chains.len();
    let nw = pl.p.wides.len();
    let pick = rng.below(nl + nc + nw + pl.p.ssrams.len() + pl.dsp_movable.len());
    try_pick(pl, rng, pick, rlim, t)
}

/// 番号 `pick` の単位を動かしてみる（[`try_move`] の、単位を選んだあと）。
fn try_pick(pl: &mut Placer, rng: &mut Rng, pick: usize, rlim: f64, t: f64) -> Option<f64> {
    let (nl, nc, nw) = (pl.p.lcs.len(), pl.p.chains.len(), pl.p.wides.len());
    let r = rlim.max(1.0) as i64;
    if pick >= nl + nc + nw + pl.p.ssrams.len() {
        return move_dsp(pl, rng, pick - nl - nc - nw - pl.p.ssrams.len(), t);
    }
    // つながる相手の中央へ向かう移動: 行き先を、ネットの外接矩形の辺の中央値のまわりから選ぶ
    let target = if pl.median > 0.0 && rng.unit() < pl.median {
        pl.median_of(pick)
    } else if pl.crit_move > 0.0 && rng.unit() < pl.crit_move {
        pl.crit_of(pick, rng)
    } else {
        None
    };
    let r = if target.is_some() { r.min(MEDIAN_RANGE) } else { r };
    let jitter = |rng: &mut Rng, v: usize, max: usize| -> usize {
        let d = rng.below((2 * r + 1) as usize) as i64 - r;
        (v as i64 + d).clamp(0, max as i64 - 1) as usize
    };
    if pick < nl {
        let i = pick;
        let (x, y, _) = pl.lc_loc[i];
        let (cx, cy) = target.unwrap_or((x, y));
        let (nx, ny) = (jitter(rng, cx, pl.cols), jitter(rng, cy, pl.rows));
        if !pl.logic[ny][nx] {
            return None;
        }
        let nz = rng.below(8);
        move_lc(pl, rng, i, (nx, ny, nz), t)
    } else if pick < nl + nc {
        let i = pick - nl;
        let (x, y) = pl.chain_loc[i];
        let (cx, cy) = target.unwrap_or((x, y));
        let (nx, ny) = (jitter(rng, cx, pl.cols), jitter(rng, cy, pl.rows));
        if (nx, ny) == (x, y) {
            return None;
        }
        move_chain(pl, rng, i, (nx, ny), t)
    } else if pick >= nl + nc + nw {
        move_ssram(pl, rng, pick - nl - nc - nw, target, &jitter, t)
    } else {
        // MUX2_LUT の組: 行き先にある LC とは位置ごとに入れ替える
        let i = pick - nl - nc;
        let old = pl.wide_loc[i];
        let step = pl.p.wides[i].step();
        let (cx, cy) = target.unwrap_or((old.0, old.1));
        let new = (jitter(rng, cx, pl.cols), jitter(rng, cy, pl.rows), rng.below(8 / step) * step);
        if new == old || !pl.wide_in_range(i, new) {
            return None;
        }
        let (os, ns) = (pl.wide_slots(i, old), pl.wide_slots(i, new));
        if ns.iter().any(|s| os.contains(s)) {
            return None;
        }
        let mut moved: Vec<(usize, usize)> = Vec::new(); // (LC, k)
        for (k, &(x, y, z)) in ns.iter().enumerate() {
            match pl.occ[y][x][z] {
                Occ::Free => {}
                Occ::Lc(j) if pl.lc_can_go(j, os[k].0, os[k].1, os[k].2) && pl.lc_reg_ok(j, os[k].0, os[k].1) => moved.push((j, k)),
                _ => return None,
            }
        }
        let mut nets = pl.wide_nets[i].clone();
        let mut conns = pl.wide_conns[i].clone();
        for &(j, _) in &moved {
            nets.extend(&pl.lc_nets[j]);
            conns.extend(&pl.lc_conns[j]);
        }
        nets.sort();
        nets.dedup();
        conns.sort();
        conns.dedup();
        let apply = |pl: &mut Placer, at: (usize, usize, usize), wide: &[(usize, usize, usize)], other: &[(usize, usize, usize)]| {
            for &(x, y, z) in other {
                pl.occ[y][x][z] = Occ::Free;
            }
            for &(x, y, z) in wide {
                pl.occ[y][x][z] = Occ::Wide(i);
            }
            pl.wide_loc[i] = at;
            for &(j, k) in &moved {
                let (x, y, z) = other[k];
                pl.occ[y][x][z] = Occ::Lc(j);
                pl.lc_loc[j] = (x, y, z);
            }
        };
        apply(pl, new, &ns, &os);
        let legal = os.iter().chain(&ns).all(|&(x, y, z)| pl.slice_ok(x, y, z));
        if legal {
            let dc = pl.delta(&nets, &conns, &std::iter::once(Unit::Wide(i)).chain(moved.iter().map(|&(j, _)| Unit::Lc(j))).collect::<Vec<_>>());
            if dc <= 0.0 || (t > 0.0 && rng.unit() < (-dc / t).exp()) {
                pl.commit(&nets, &conns);
                return Some(dc);
            }
        }
        apply(pl, old, &os, &ns);
        None
    }
}

/// ALU のチェーンを動かす。行き先にある LC と、行き先の範囲に収まるチェーンは、空いた元の場所の同じ位置へ移す
/// （空きへしか動けないと、まわりが LUT で埋まったあとチェーンが動けなくなり、悪い配置に固まる）。
fn move_chain(pl: &mut Placer, rng: &mut Rng, i: usize, (nx, ny): (usize, usize), t: f64) -> Option<f64> {
    let (x, y) = pl.chain_loc[i];
    let ch = &pl.p.chains[i];
    let (n, tiles) = (ch.alus.len(), ch.tiles());
    if nx + tiles > pl.cols || !(nx..nx + tiles).all(|tx| pl.logic[ny][tx]) || !pl.chain_reg_ok(i, nx, ny) || !pl.chain_ff_ok(i, nx, ny) {
        return None;
    }
    let mut lcs: Vec<usize> = Vec::new();
    let mut chains: Vec<usize> = Vec::new();
    for k in 0..n {
        match pl.occ[ny][nx + k / 6][k % 6] {
            Occ::Free => {}
            Occ::Lc(j) if pl.lc_reg_ok(j, x + k / 6, y) && pl.lc_can_go(j, x + k / 6, y, k % 6) => lcs.push(j),
            Occ::Lc(_) => return None,
            Occ::Chain(j) if j == i || chains.last() == Some(&j) => {}
            Occ::Chain(j) => {
                // 行き先の範囲に丸ごと入っているものだけ
                let jx = pl.chain_loc[j].0;
                if jx < nx || (jx - nx) * 6 + pl.p.chains[j].alus.len() > n || !pl.chain_reg_ok(j, jx - nx + x, y) || !pl.chain_ff_ok(j, jx - nx + x, y) {
                    return None;
                }
                chains.push(j);
            }
            _ => return None,
        }
    }
    let swaps = !lcs.is_empty() || !chains.is_empty();
    // 元の場所と行き先が重なるときは、ほかの単位の移る先が空かない
    if swaps && ny == y && nx < x + tiles && x < nx + tiles {
        return None;
    }
    let mut nets = pl.chain_nets[i].clone();
    let mut conns = pl.chain_conns[i].clone();
    let mut units = vec![Unit::Chain(i)];
    for &j in &lcs {
        nets.extend(&pl.lc_nets[j]);
        conns.extend(&pl.lc_conns[j]);
        units.push(Unit::Lc(j));
    }
    for &j in &chains {
        nets.extend(&pl.chain_nets[j]);
        conns.extend(&pl.chain_conns[j]);
        units.push(Unit::Chain(j));
    }
    if swaps {
        nets.sort_unstable();
        nets.dedup();
        conns.sort_unstable();
        conns.dedup();
    }
    // チェーンを from から to へ、ほかの単位を to から from へ
    let apply = |pl: &mut Placer, from: (usize, usize), to: (usize, usize)| {
        pl.set_chain(i, from.0, from.1, Occ::Free);
        for &j in &chains {
            let jx = pl.chain_loc[j].0;
            pl.set_chain(j, jx, to.1, Occ::Free);
        }
        for &j in &lcs {
            let (lx, ly, z) = pl.lc_loc[j];
            pl.occ[ly][lx][z] = Occ::Free;
        }
        pl.set_chain(i, to.0, to.1, Occ::Chain(i));
        pl.chain_loc[i] = to;
        for &j in &chains {
            let jx = pl.chain_loc[j].0 - to.0 + from.0;
            pl.set_chain(j, jx, from.1, Occ::Chain(j));
            pl.chain_loc[j] = (jx, from.1);
        }
        for &j in &lcs {
            let (lx, _, z) = pl.lc_loc[j];
            let lx = lx - to.0 + from.0;
            pl.occ[from.1][lx][z] = Occ::Lc(j);
            pl.lc_loc[j] = (lx, from.1, z);
        }
    };
    apply(pl, (x, y), (nx, ny));
    // 移した LC と隣の LC の FF の制御信号の組
    let legal = lcs.iter().all(|&j| {
        let (lx, ly, z) = pl.lc_loc[j];
        pl.slice_ok(lx, ly, z)
    });
    if legal {
        let dc = pl.delta(&nets, &conns, &units);
        if dc <= 0.0 || (t > 0.0 && rng.unit() < (-dc / t).exp()) {
            pl.commit(&nets, &conns);
            return Some(dc);
        }
    }
    apply(pl, (nx, ny), (x, y));
    None
}

/// SSRAM を別の M タイルへ動かす。行き先の LC は元のタイルの同じ位置へ、行き先の SSRAM とは入れ替える。
fn move_ssram(
    pl: &mut Placer,
    rng: &mut Rng,
    i: usize,
    target: Option<(usize, usize)>,
    jitter: &dyn Fn(&mut Rng, usize, usize) -> usize,
    t: f64,
) -> Option<f64> {
    let (x, y) = pl.ssram_loc[i];
    let (cx, cy) = target.unwrap_or((x, y));
    let (nx, ny) = (jitter(rng, cx, pl.cols), jitter(rng, cy, pl.rows));
    if (nx, ny) == (x, y) || !pl.mtile[ny][nx] {
        return None;
    }
    // タイルの中身を丸ごと入れ替えるので、両方のタイルの単位がそれぞれ相手のタイルに置けなければならない
    for ((fx, fy), (tx, ty)) in [((x, y), (nx, ny)), ((nx, ny), (x, y))] {
        for o in pl.occ[fy][fx] {
            let r = match o {
                Occ::Lc(j) => pl.lc_reg[j],
                Occ::Ssram(j) => pl.ssram_reg[j],
                Occ::Free => continue,
                _ => return None,
            };
            if !pl.reg_ok(r, tx, ty) {
                return None;
            }
        }
    }
    let dest = pl.occ[ny][nx];
    let mut other_ram = None;
    let mut moved = Vec::new(); // LC
    for o in dest {
        match o {
            Occ::Free => {}
            Occ::Lc(j) => moved.push(j),
            Occ::Ssram(j) => other_ram = Some(j),
            _ => return None,
        }
    }
    let mut nets = pl.ssram_nets[i].clone();
    let mut conns = pl.ssram_conns[i].clone();
    if let Some(j) = other_ram {
        nets.extend(&pl.ssram_nets[j]);
        conns.extend(&pl.ssram_conns[j]);
    }
    for &j in &moved {
        nets.extend(&pl.lc_nets[j]);
        conns.extend(&pl.lc_conns[j]);
    }
    nets.sort();
    nets.dedup();
    conns.sort();
    conns.dedup();
    let swap = |pl: &mut Placer| {
        let (a, b) = (pl.occ[y][x], pl.occ[ny][nx]);
        pl.occ[y][x] = b;
        pl.occ[ny][nx] = a;
        for (tx, ty) in [(x, y), (nx, ny)] {
            for z in 0..8 {
                match pl.occ[ty][tx][z] {
                    Occ::Lc(j) => pl.lc_loc[j] = (tx, ty, z),
                    Occ::Ssram(j) => pl.ssram_loc[j] = (tx, ty),
                    _ => {}
                }
            }
        }
    };
    // 両方のタイルの中身（動く単位）
    let mut units: Vec<Unit> = Vec::new();
    for o in pl.occ[y][x].iter().chain(&pl.occ[ny][nx]) {
        let u = match *o {
            Occ::Lc(j) => Unit::Lc(j),
            Occ::Ssram(j) => Unit::Ssram(j),
            _ => continue,
        };
        if !units.contains(&u) {
            units.push(u);
        }
    }
    // タイルの中身を丸ごと入れ替えるので、スライスの FF の組は変わらない
    swap(pl);
    let dc = pl.delta(&nets, &conns, &units);
    if dc <= 0.0 || (t > 0.0 && rng.unit() < (-dc / t).exp()) {
        pl.commit(&nets, &conns);
        return Some(dc);
    }
    swap(pl);
    None
}

/// DSP のサイトの中身を別のサイト（空きでもよい）と入れ替える。サイトをまたぐ鎖を含む組は動かさない。
/// 入れ替えたあと、鎖へ出すマクロのすぐ後ろに鎖から足すマクロが来るなら戻す（[`crate::dsp`] の配置と同じ制約）。
fn move_dsp(pl: &mut Placer, rng: &mut Rng, i: usize, t: f64) -> Option<f64> {
    let n = pl.p.dsp.sites.len();
    let g = pl.dsp_movable[i];
    let a = pl.dsp_site[g];
    // 同じ種類（DSP・BSRAM）のサイトとだけ入れ替える
    let same = &pl.dsp_kind_sites[pl.p.dsp.kind_of(a) as usize];
    let target = same[rng.below(same.len())];
    if target == a {
        return None;
    }
    let h = (0..n).find(|&h| pl.dsp_site[h] == target)?;
    if pl.p.dsp.locked[h] {
        return None;
    }
    let swap = |pl: &mut Placer| {
        let (sa, sb) = (pl.dsp_site[g], pl.dsp_site[h]);
        pl.dsp_site[g] = sb;
        pl.dsp_site[h] = sa;
    };
    swap(pl);
    // いまのサイトの並びでの鎖の向き
    let mut at = vec![0; n];
    for (gg, &s) in pl.dsp_site.iter().enumerate() {
        at[s] = gg;
    }
    let cas = |li: usize| pl.p.dsp.cas[at[li / 2] * 2 + li % 2];
    let ok = (0..2 * n).all(|li| !(cas(li).0 && pl.p.dsp.next_macro(li).is_some_and(|m| cas(m).1)));
    if !ok {
        swap(pl);
        return None;
    }
    let mut nets = Vec::new();
    let mut conns = Vec::new();
    for gg in [g, h] {
        for &k in &pl.dsp_group[gg] {
            nets.extend(&pl.dsp_nets[k]);
            conns.extend(&pl.dsp_conns[k]);
        }
    }
    nets.sort();
    nets.dedup();
    conns.sort();
    conns.dedup();
    let dc = pl.delta(&nets, &conns, &[g, h].iter().flat_map(|&gg| pl.dsp_group[gg].iter().map(|&k| Unit::Dsp(k))).collect::<Vec<_>>());
    if dc <= 0.0 || (t > 0.0 && rng.unit() < (-dc / t).exp()) {
        pl.commit(&nets, &conns);
        return Some(dc);
    }
    swap(pl);
    None
}
