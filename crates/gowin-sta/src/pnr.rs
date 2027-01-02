//! 配置配線済みネットリスト（nextpnr の JSON）の解析。

use std::collections::{HashMap, HashSet};
use std::fmt::Write;

use anyhow::{Result, anyhow};
use gowin_chipdb::arch::{Arch, NodeId, PipId};
use serde_json::Value;

use crate::delay::{Delay, DelayModel, Edge};
use crate::graph::{Analysis, CellIn, Domain, Path, PinId, Rel, TimingGraph};
use crate::sdc::{Object, Sdc};

/// 分数（分子, 分母）。分母は正。
type Frac = (i128, i128);

fn gcd(a: i128, b: i128) -> i128 {
    if b == 0 { a.abs() } else { gcd(b, a % b) }
}

fn frac(n: i128, d: i128) -> Frac {
    let g = gcd(n, d).max(1);
    let s = if d < 0 { -1 } else { 1 };
    (s * n / g, s * d / g)
}

/// 周期 `ta`・位相 `oa` の送り側と、周期 `tb`・位相 `ob` の受け側（源の周期 `p` ps を 1 とした分数）の、
/// (送り側の端から受け側の次の端までの最小, 送り側の端から受け側のそれ以前の端までの最大)（ps）。
fn edge_rel(ta: Frac, oa: Frac, tb: Frac, ob: Frac, p: i128) -> (i64, i64) {
    let l = [ta.1, tb.1, oa.1, ob.1].into_iter().fold(1i128, |l, d| l / gcd(l, d) * d);
    let at = |f: Frac| f.0 * (l / f.1);
    let g = gcd(at(ta), at(tb));
    // 送り側の端 oa + i·ta と受け側の端 ob + j·tb の差は、(ob − oa) を g で割った余りと同じ値をすべてとる
    let r = (at(ob) - at(oa)).rem_euclid(g);
    let s = if r == 0 { g } else { r };
    let ps = |x: i128| ((x * p * 2 + l) / (2 * l)) as i64;
    (ps(s), -ps(g - s))
}

/// クロックの源との関係。周期・位相は源の周期を 1 とした分数。
#[derive(Clone, Copy, Debug)]
struct Base {
    root: usize,
    t: Frac,
    off: Frac,
    /// 端の位置が分かる（位相をずらす PLL の出力・DCS・3.5 分周・向きの分からない LUT を通らない）。
    known: bool,
    /// 源からのクロックの遅延（PLL と 1 入力の LUT を通る分、ps）。
    lat: i64,
}

pub struct PnrTiming {
    pub graph: TimingGraph,
    pub net_names: Vec<String>,
    /// ネットのほかの名前（`wire b = a;` の別名など）。SDC のクロックはどの名前でも当てる。
    pub net_aliases: Vec<Vec<String>>,
    /// ネット → 元の上位ポート（IBUF を通したもの）。
    pub net_port: Vec<Option<String>>,
    /// シンクのピンごとの配線遅延。
    pub route: Vec<Delay>,
    /// 配線のないシンクの数（遅延 0 として扱う）。
    pub unrouted: usize,
    /// ピン → BEL のピンのノード。
    pub nodes: HashMap<PinId, NodeId>,
    /// PLL の出力のクロック: 出力ネット → (入力ネット, 入力の周波数 [MHz]（FCLKIN）, 倍率 = 分子 / 分母)。
    pub derived: HashMap<usize, Derived>,
    /// ネット → 駆動するピンのほかの出発点（象限ごとの DCS の写しの出力。属性 DCS_CLKOUT_NET）。
    pub extra_sources: HashMap<usize, Vec<NodeId>>,
    /// CEN を論理で動かす DHCE が止めるクロックのネット（属性 DHCE_CLK）。
    pub stopped: HashSet<usize>,
    /// DHCE のセル → 止めるクロックのネット。
    pub dhce_clk: HashMap<usize, usize>,
}

/// [`PnrTiming::iologic_spread`] の 1 行。
#[derive(Clone, Debug)]
pub struct IologicSpread {
    pub net: usize,
    /// 届く IO ロジックの入力ピンの数。
    pub pins: usize,
    /// 届く時刻の最小・最大（ps）。
    pub min: i64,
    pub max: i64,
    /// 届く IO ロジックの FCLK の周期（ps）。分からなければ None。
    pub fclk: Option<i64>,
    /// FCLK が、CEN を論理で動かす DHCE を通る（公式の手順どおり、FCLK を止めている間にリセットを解き、それから動かす形）。
    /// そのときは解く時刻に FCLK の端がないので、到着と FCLK の周期の関係は問わない。
    pub stopped: bool,
    /// リセットではなく、クロックを止める DHCE の CEN の到着（`fclk` は止めるクロックの周期）。CEN を解く端が DHCE ごとに
    /// 別の拍に入ると、同じ PLL の FCLK どうし（DDR3 の fclk・fclk90 など）の動き出しがずれる。
    pub dhce: bool,
}

/// IO ロジックのリセットの到着を FCLK の周期の整数倍から離す幅（ps）。
///
/// 実機（Primer 20K の DDR3）では、この見積もりで到着が FCLK の 1 周期（3.367 ns）をまたぐビルド（3.256〜3.413 ns）は
/// 書き込むたびに 11 回中 8 回、少しかかるビルド（3.217〜3.374 ns）は 12 回中 1 回、IO ロジックの一部が 1 拍ずれた。
/// 3.004 ns・3.637〜3.794 ns・2.602 ns・1.494〜1.651 ns のビルドは毎回動いた。
pub const RESET_EDGE_GUARD: i64 = 250;

impl IologicSpread {
    /// 届く時刻の幅 [min, max] と、FCLK の周期の整数倍（1 周期目から）との距離（ps）。またいでいれば 0。
    pub fn edge_margin(&self) -> Option<i64> {
        if self.stopped || self.dhce {
            return None;
        }
        let t = self.fclk.filter(|&t| t > 0)?;
        let k_hi = self.max.div_euclid(t);
        if k_hi >= 1 && k_hi * t >= self.min {
            return Some(0);
        }
        // max より上の最初の倍数と、min より下の最後の倍数（1 周期目から）
        let up = (k_hi + 1).max(1) * t - self.max;
        let k_lo = self.min.div_euclid(t);
        let down = if k_lo >= 1 { self.min - k_lo * t } else { i64::MAX };
        Some(up.min(down))
    }

    /// 届く時刻の幅が、FCLK の周期の倍数を避けられる狭さか（幅と両側の [`RESET_EDGE_GUARD`] が 1 周期に入る）。
    /// 広ければ、配置を変えても倍数をまたぐ。
    pub fn avoidable(&self) -> bool {
        self.fclk.is_some_and(|t| self.max - self.min + 2 * RESET_EDGE_GUARD < t)
    }

    /// FCLK の端に近すぎる（[`RESET_EDGE_GUARD`] より近い）か。
    pub fn near_edge(&self) -> bool {
        self.edge_margin().is_some_and(|m| m < RESET_EDGE_GUARD)
    }
}

#[derive(Clone, Debug)]
pub struct Derived {
    pub clkin: Option<usize>,
    pub fclkin_mhz: f64,
    pub mul: i64,
    pub div: i64,
    /// 出力が入力の反転（1 入力の LUT の NOT）。
    pub invert: bool,
    /// 出力の端が入力の立ち上がりの端にそろう（位相のずらしや、デューティを変える設定がない）。そろわなければ、入力の
    /// クロックとの間の経路は検査しない。
    pub aligned: bool,
    /// 1 入力の LUT で作ったクロック: (入力のピン, 出力のピン)。クロックの遅延にこの LUT までの配線とセルの遅延を足す。
    pub lut: Option<(PinId, PinId)>,
    /// 入力のクロックからの決まった遅れ（PLL の出力、ps）。
    pub lat: i64,
}

impl Derived {
    fn new(clkin: Option<usize>, fclkin_mhz: f64, mul: i64, div: i64) -> Derived {
        Derived { clkin, fclkin_mhz, mul, div, invert: false, aligned: true, lut: None, lat: 0 }
    }
}

/// パラメータの値が 0（なし・`0`・`000…`・`FALSE`）か。
fn zeroish(v: &Value) -> bool {
    match v {
        Value::Null => true,
        Value::String(s) => {
            let s = s.trim();
            s.eq_ignore_ascii_case("false") || s.chars().all(|c| c == '0')
        }
        Value::Number(n) => n.as_f64() == Some(0.0),
        Value::Bool(b) => !b,
        _ => false,
    }
}

/// 1 入力の LUT の INIT: Some(true) = NOT、Some(false) = そのまま、None = 定数。
fn lut1_invert(init: &Value) -> Option<bool> {
    let v = match init {
        Value::String(s) => i64::from_str_radix(s.trim(), 2).ok()?,
        Value::Number(n) => n.as_i64()?,
        _ => return None,
    };
    match v & 3 {
        1 => Some(true),
        2 => Some(false),
        _ => None,
    }
}

/// rPLL のパラメータから、出力ごとの (ポート, 倍率の分子, 分母)。
fn pll_ratios(params: &Value) -> Vec<(&'static str, i64, i64)> {
    let p = |k: &str| params.get(k).map(|v| match v {
        Value::String(s) => s.trim().to_string(),
        other => other.to_string(),
    });
    let bin = |k: &str, d: i64| p(k).and_then(|s| i64::from_str_radix(&s, 2).ok()).unwrap_or(d);
    let t = |k: &str| p(k).is_some_and(|s| s.eq_ignore_ascii_case("true"));
    let (fb, id) = (1 + bin("FBDIV_SEL", 0), 1 + bin("IDIV_SEL", 0));
    let sdiv = bin("DYN_SDIV_SEL", 2).max(1);
    let main = if t("CLKOUT_BYPASS") { (1, 1) } else { (fb, id) };
    let ps = if t("CLKOUTP_BYPASS") { (1, 1) } else { (fb, id) };
    let src = |k: &str| if p(k).as_deref() == Some("CLKOUTP") { ps } else { main };
    let d = if t("CLKOUTD_BYPASS") { (1, 1) } else { src("CLKOUTD_SRC") };
    let d3 = src("CLKOUTD3_SRC");
    vec![("CLKOUT", main.0, main.1), ("CLKOUTP", ps.0, ps.1), ("CLKOUTD", d.0, d.1 * sdiv), ("CLKOUTD3", d3.0, d3.1 * 3)]
}

/// GW5A 系の PLLA の出力ごとの周波数の比（gowin_pack と同じく、分周比のパラメータはそのままの値）。
/// CLKOUTi = FCLKIN / IDIV × FBDIV × (MDIV + MDIV_FRAC/8) / ODIVi（ODIV0 は小数部 ODIV0_FRAC/8 も）。
/// CLKi_OUT_SEL = 1 なら入力をそのまま出す。ほかの出力の分周器から入る出力（CLKi_IN_SEL ≠ 0）は扱わない
fn plla_ratios(params: &Value) -> Vec<(String, i64, i64)> {
    let p = |k: &str| params.get(k).map(|v| match v {
        Value::String(s) => s.trim().to_string(),
        other => other.to_string(),
    });
    let bin = |k: &str, d: i64| p(k).and_then(|s| i64::from_str_radix(&s, 2).ok()).unwrap_or(d);
    let (fb, id) = (bin("FBDIV_SEL", 1).max(1), bin("IDIV_SEL", 1).max(1));
    let m8 = 8 * bin("MDIV_SEL", 8).max(1) + bin("MDIV_FRAC_SEL", 0);
    let mut v = Vec::new();
    for i in 0..7 {
        if bin(&format!("CLK{i}_IN_SEL"), 0) != 0 {
            continue;
        }
        let port = format!("CLKOUT{i}");
        if bin(&format!("CLK{i}_OUT_SEL"), 0) == 1 {
            v.push((port, 1, 1));
            continue;
        }
        let mut o8 = 8 * bin(&format!("ODIV{i}_SEL"), 8).max(1);
        if i == 0 {
            o8 += bin("ODIV0_FRAC_SEL", 0);
        }
        v.push((port, fb * m8, id * o8));
    }
    v
}

fn parse_wire(arch: &Arch, s: &str) -> Option<NodeId> {
    let (xy, name) = s.split_once('/')?;
    let (x, y) = xy.strip_prefix('X')?.split_once('Y')?;
    arch.node(x.parse().ok()?, y.parse().ok()?, name)
}

fn parse_pip(arch: &Arch, s: &str) -> Option<PipId> {
    let mut it = s.splitn(3, '/');
    let (xy, dest, src) = (it.next()?, it.next()?, it.next()?);
    let (x, y) = xy.strip_prefix('X')?.split_once('Y')?;
    arch.find_pip(x.parse().ok()?, y.parse().ok()?, arch.strs.get(src)?, arch.strs.get(dest)?)
}

/// `bel_pin(セルの種類, ポート)` → BEL のピン名（`gowin_route::bel_pin`）。
pub fn load(arch: &Arch, dm: &DelayModel, json: &Value, bel_pin: &dyn for<'a> Fn(&str, &'a str) -> Option<&'a str>) -> Result<PnrTiming> {
    let m = json["modules"].as_object().and_then(|o| o.values().next()).ok_or_else(|| anyhow!("modules がない"))?;
    let mut net_of: HashMap<i64, usize> = HashMap::new();
    let mut net_names: Vec<String> = Vec::new();
    let mut routing: Vec<String> = Vec::new();
    let mut net_aliases: Vec<Vec<String>> = Vec::new();
    // `$` で始まらない短い名前を優先
    let nn = m["netnames"].as_object().ok_or_else(|| anyhow!("netnames がない"))?;
    let mut names: Vec<&String> = nn.keys().collect();
    names.sort_by_key(|n| (n.starts_with('$'), n.len(), n.to_string()));
    for name in names {
        let v = &nn[name];
        let r = v["attributes"]["ROUTING"].as_str().unwrap_or("").trim().to_string();
        for b in v["bits"].as_array().into_iter().flatten().filter_map(|b| b.as_i64()) {
            let mut new = false;
            let n = *net_of.entry(b).or_insert_with(|| {
                new = true;
                net_names.push(name.clone());
                routing.push(String::new());
                net_aliases.push(Vec::new());
                net_names.len() - 1
            });
            if !new && !name.starts_with('$') && net_aliases[n].last() != Some(name) {
                net_aliases[n].push(name.clone());
            }
            if !r.is_empty() {
                routing[n] = r.clone();
            }
        }
    }
    let mut net_port = vec![None; net_names.len()];
    for (pn, p) in m["ports"].as_object().into_iter().flatten() {
        for b in p["bits"].as_array().into_iter().flatten().filter_map(|b| b.as_i64()) {
            if let Some(&n) = net_of.get(&b) {
                net_port[n] = Some(pn.clone());
            }
        }
    }

    let mut cells = Vec::new();
    let mut derived = HashMap::new();
    let mut nodes: HashMap<(usize, String), NodeId> = HashMap::new();
    let mut extra_sources: HashMap<usize, Vec<NodeId>> = HashMap::new();
    // DHCE: (止めるクロックのネット, CEN のネット)
    let mut dhce: Vec<(usize, usize, usize)> = Vec::new();
    // 1 入力の LUT で作ったクロック: (出力のネット, セル, 入力のポート, 出力のポート)
    let mut lut_pins: Vec<(usize, usize, String, String)> = Vec::new();
    for (cname, c) in m["cells"].as_object().into_iter().flatten() {
        let typ = c["type"].as_str().unwrap_or("").to_string();
        if typ == "GOWIN_VCC" || typ == "GOWIN_GND" {
            continue;
        }
        let bel = c["attributes"]["NEXTPNR_BEL"].as_str().and_then(|b| {
            let (xy, name) = b.split_once('/')?;
            let (x, y) = xy.strip_prefix('X')?.split_once('Y')?;
            arch.bel(x.parse().ok()?, y.parse().ok()?, name)
        });
        if typ == "DCS"
            && let Some(net) = c["attributes"]["DCS_CLKOUT_NET"].as_str()
            && let Some(node) = bel.and_then(|b| b.pin("CLKOUT"))
            && let Some(n) = net_names.iter().position(|x| x == net).or_else(|| net_aliases.iter().position(|a| a.iter().any(|x| x == net)))
        {
            extra_sources.entry(n).or_default().push(node);
        }
        if typ == "DHCE"
            && let Some(clk) = c["attributes"]["DHCE_CLK"].as_str().or_else(|| c["parameters"]["DHCE_CLK"].as_str())
            && let Some(n) = net_names.iter().position(|x| x == clk).or_else(|| net_aliases.iter().position(|a| a.iter().any(|x| x == clk)))
            && let Some(&cen) = c["connections"]["CEN"].as_array().and_then(|b| b.first()).and_then(|b| b.as_i64()).and_then(|b| net_of.get(&b))
        {
            dhce.push((n, cen, cells.len()));
        }
        let ci = cells.len();
        let mut ports = Vec::new();
        for (port, bits) in c["connections"].as_object().into_iter().flatten() {
            let bits = bits.as_array().cloned().unwrap_or_default();
            let out = c["port_directions"][port.as_str()] == "output";
            for (i, b) in bits.iter().enumerate() {
                let Some(&n) = b.as_i64().and_then(|b| net_of.get(&b)) else { continue };
                let pname = if bits.len() == 1 { port.clone() } else { format!("{port}[{i}]") };
                // 遅延の表でのポート名（DSP の CE2 → CE など。1 つのセルに同じ名前が 2 つできることはない）
                let tname = crate::delay::timing_port(&typ, &pname);
                if let Some(node) = bel_pin(&typ, &pname).and_then(|p| bel?.pin(p)) {
                    nodes.insert((ci, tname.clone()), node);
                }
                ports.push((tname, out, n));
            }
        }
        if typ == "IBUF" {
            // クロックの制約をポート名で指定できるように
            let find = |p: &str| ports.iter().find(|x| x.0 == p).map(|x| x.2);
            if let (Some(i), Some(o)) = (find("I"), find("O")) {
                net_port[o] = net_port[o].clone().or_else(|| net_port[i].clone()).or_else(|| Some(net_names[i].clone()));
            }
        }
        if typ == "rPLL" {
            let find = |p: &str| ports.iter().find(|x| x.0 == p).map(|x| x.2);
            let fclkin_mhz = match &c["parameters"]["FCLKIN"] {
                Value::String(s) => s.trim().parse().unwrap_or(100.0),
                _ => 100.0,
            };
            for (port, mul, div) in pll_ratios(&c["parameters"]) {
                if let Some(o) = find(port) {
                    let mut d = Derived::new(find("CLKIN"), fclkin_mhz, mul, div);
                    // CLKOUTP は位相をずらせる
                    d.aligned = port != "CLKOUTP" || zeroish(&c["parameters"]["PSDA_SEL"]);
                    d.lat = dm.pll_out;
                    derived.insert(o, d);
                }
            }
        }
        if typ == "PLLA" {
            let find = |p: &str| ports.iter().find(|x| x.0 == p).map(|x| x.2);
            let fclkin_mhz = match &c["parameters"]["FCLKIN"] {
                Value::String(s) => s.trim().parse().unwrap_or(100.0),
                _ => 100.0,
            };
            for (port, mul, div) in plla_ratios(&c["parameters"]) {
                if let Some(o) = find(&port) {
                    let mut d = Derived::new(find("CLKIN").or_else(|| find("CLKIN_PAD")), fclkin_mhz, mul, div);
                    let i = &port["CLKOUT".len()..];
                    let pm = &c["parameters"];
                    d.aligned = zeroish(&pm[format!("CLKOUT{i}_PE_COARSE")]) && zeroish(&pm[format!("CLKOUT{i}_PE_FINE")]) && zeroish(&pm[format!("DE{i}_EN")]);
                    d.lat = dm.pll_out;
                    derived.insert(o, d);
                }
            }
        }
        if typ == "OSCA" {
            // GW5A 系の内蔵発振器。OSCOUT = 210 MHz / FREQ_DIV（gowin_pack と同じく既定は 100）
            let div = match &c["parameters"]["FREQ_DIV"] {
                Value::String(s) => i64::from_str_radix(s.trim(), 2).unwrap_or(100),
                Value::Number(n) => n.as_i64().unwrap_or(100),
                _ => 100,
            };
            if let Some(o) = ports.iter().find(|x| x.0 == "OSCOUT").map(|x| x.2) {
                derived.insert(o, Derived::new(None, 210.0, 1, div.max(1)));
            }
        }
        if typ == "DCS" {
            // 出力 = 選んだ入力。周期は CLK0 のもの（SDC で出力のネットにクロックを与えれば、そちらを使う）
            let find = |p: &str| ports.iter().find(|x| x.0 == p).map(|x| x.2);
            if let Some(o) = find("CLKOUT") {
                // 動作中に入力を切り替えるので、入力のクロックとの間は検査しない
                let mut d = Derived::new(find("CLK0").or_else(|| find("CLK1")), 100.0, 1, 1);
                d.aligned = false;
                derived.insert(o, d);
            }
        }
        if typ == "CLKDIV2"
            && let (Some(o), Some(i)) = (ports.iter().find(|x| x.0 == "CLKOUT").map(|x| x.2), ports.iter().find(|x| x.0 == "HCLKIN").map(|x| x.2))
        {
            // 出力 = 入力（HCLKIN）の 1/2
            derived.insert(o, Derived::new(Some(i), 100.0, 1, 2));
        }
        if typ == "CLKDIV" {
            // 出力 = 入力（HCLKIN）の 1/DIV_MODE
            let find = |p: &str| ports.iter().find(|x| x.0 == p).map(|x| x.2);
            let div = match &c["parameters"]["DIV_MODE"] {
                Value::String(s) => s.trim().parse::<f64>().unwrap_or(2.0),
                Value::Number(n) => n.as_f64().unwrap_or(2.0),
                _ => 2.0,
            };
            if let (Some(o), Some(i)) = (find("CLKOUT"), find("HCLKIN")) {
                // 3.5 分周があるので 2 倍した整数比にする
                let div2 = (div * 2.0).round() as i64;
                let mut d = Derived::new(Some(i), 100.0, 2, div2);
                // 3.5 分周の端は等間隔でない
                d.aligned = div2 % 2 == 0;
                derived.insert(o, d);
            }
        }
        if typ.starts_with("LUT") {
            // 入力が 1 本だけの LUT（GW5A の合成で、立ち下がりエッジの FF のクロックを反転したものなど）の出力は、
            // 入力と同じ周期のクロックとみなす
            let ins: Vec<usize> = ports.iter().filter(|x| !x.1).map(|x| x.2).collect();
            if let ([i], Some(o)) = (ins.as_slice(), ports.iter().find(|x| x.1).map(|x| x.2)) {
                let mut d = Derived::new(Some(*i), 100.0, 1, 1);
                // 向きの分かる LUT1 だけ、入力のクロックとの関係を使う
                let inv = if typ == "LUT1" { lut1_invert(&c["parameters"]["INIT"]) } else { None };
                d.invert = inv == Some(true);
                d.aligned = inv.is_some();
                if inv.is_some()
                    && let (Some(a), Some(b)) = (ports.iter().find(|x| !x.1), ports.iter().find(|x| x.1))
                {
                    lut_pins.push((o, ci, a.0.clone(), b.0.clone()));
                }
                derived.insert(o, d);
            }
        }
        // BSRAM は READ_MODE・RESET_MODE、DSP はレジスタの使い方で遅延の表を選ぶ
        // パラメータになければ属性（前置加算器の PADD など）
        let typ = crate::delay::cell_timing_type(dm, &typ, &|k: &str| {
            let v = if c["parameters"][k].is_null() { &c["attributes"][k] } else { &c["parameters"][k] };
            match v {
                Value::String(s) => Some(s.clone()),
                Value::Number(n) => Some(format!("{:b}", n.as_i64().unwrap_or(0))),
                _ => None,
            }
        });
        let no_launch = !c["attributes"][crate::graph::FALSE_PATH_FROM].is_null();
        let mc = |k: &str| c["attributes"][k].as_str().and_then(crate::graph::Multi::from_attr);
        let (mc_from, mc_to) = (mc(crate::graph::MULTICYCLE_FROM), mc(crate::graph::MULTICYCLE_TO));
        let path_from = c["attributes"][crate::graph::PATH_FROM].as_str().map(crate::graph::parse_path_from).unwrap_or_default();
        let path_to = c["attributes"][crate::graph::PATH_TO].as_str().map(crate::graph::parse_path_to).unwrap_or_default();
        cells.push(CellIn { name: cname.clone(), typ, ports, no_launch, mc_from, mc_to, path_from, path_to });
    }
    let graph = TimingGraph::build(&cells, net_names.len(), dm);
    for (o, ci, a, b) in lut_pins {
        if let (Some(d), Some(&a), Some(&b)) = (derived.get_mut(&o), graph.pin_index.get(&(ci, a)), graph.pin_index.get(&(ci, b))) {
            d.lut = Some((a, b));
        }
    }

    let nodes: HashMap<PinId, NodeId> = nodes.into_iter().map(|(k, v)| (graph.pin_index[&k], v)).collect();
    let route = vec![Delay::default(); graph.pins.len()];
    // CEN が定数（駆動するセルがない）なら止まらない
    let stopped = dhce.iter().filter(|&&(_, cen, _)| graph.driver[cen].is_some()).map(|&(n, _, _)| n).collect();
    let dhce_clk = dhce.iter().map(|&(n, _, c)| (c, n)).collect();
    let mut t = PnrTiming { graph, net_names, net_aliases, net_port, route, unrouted: 0, nodes, derived, extra_sources, stopped, dhce_clk };
    for (n, r) in routing.iter().enumerate() {
        let parts: Vec<&str> = r.split(';').collect();
        let mut pips = Vec::new();
        for t in parts.chunks(3).filter(|t| t.len() >= 2 && !t[1].is_empty()) {
            let p = parse_pip(arch, t[1]).ok_or_else(|| anyhow!("PIP {} がモデルにない", t[1]))?;
            debug_assert!(parse_wire(arch, t[0]).is_some());
            pips.push(p);
        }
        t.set_net_route(arch, dm, n, &pips);
    }
    Ok(t)
}

impl PnrTiming {
    /// ネットの配線遅延を計算し直す。
    pub fn set_net_route(&mut self, arch: &Arch, dm: &DelayModel, net: usize, pips: &[PipId]) {
        let Some(&src) = self.graph.driver[net].and_then(|p| self.nodes.get(&p)) else { return };
        let mut srcs = vec![src];
        srcs.extend(self.extra_sources.get(&net).into_iter().flatten());
        let d = crate::route_delay::tree_delays_from(arch, dm, &srcs, pips);
        for &s in &self.graph.sinks[net] {
            let Some(node) = self.nodes.get(&s) else { continue };
            match d.get(node) {
                Some(&x) => self.route[s] = x,
                None => self.unrouted += 1,
            }
        }
    }

    /// `clocks` = SDC の制約。PLL の出力は、制約がなければ入力の周期（制約、なければ FCLKIN）と分周比から決める。
    /// 関係のあるクロック（源が同じで、端の位置が分かるもの）をまたぐ経路は、端の間隔の最小で検査する。
    pub fn analyze(&self, clocks: &Sdc) -> Analysis {
        let sdcd = self.sdc_derived(clocks);
        let period = |n: usize| self.period_with(clocks, &sdcd, n, 0);
        let rel = |a: Domain, b: Domain| self.relation(clocks, &sdcd, a, b);
        let mc = |a: Domain, b: Domain| clocks.clock_multi(&self.clock_names(clocks, a.net), &self.clock_names(clocks, b.net));
        let mut a = self.graph.analyze(&self.route, &period, &rel, &mc);
        a.iologic = self.iologic_spread(clocks);
        a
    }

    /// SDC の `create_clock` で与えた周期（ps）。
    fn given(&self, clocks: &Sdc, n: usize) -> Option<i64> {
        clocks
            .get(&self.net_names[n])
            .or_else(|| self.net_port[n].as_ref().and_then(|p| clocks.get(p)))
            .or_else(|| self.net_aliases[n].iter().find_map(|a| clocks.get(a)))
            .copied()
    }

    /// SDC の対象に当たるネット。ピン（`inst/sub/PORT`）は、セルの名前（`.` 区切り。合成で付く `$…` は除く）とポートで探す。
    pub fn resolve(&self, o: &Object) -> Vec<usize> {
        let by_name = |k: &str| -> Vec<usize> {
            (0..self.net_names.len()).filter(|&n| self.net_names[n] == k || self.net_aliases[n].iter().any(|a| a == k)).collect()
        };
        let by_port = |k: &str| -> Vec<usize> { (0..self.net_names.len()).filter(|&n| self.net_port[n].as_deref() == Some(k)).collect() };
        match o {
            Object::Port(p) => {
                let v = by_port(p);
                if v.is_empty() { by_name(p) } else { v }
            }
            Object::Net(k) => by_name(k),
            Object::Name(k) => {
                let v = by_port(k);
                if v.is_empty() { by_name(&k.replace('/', ".")) } else { v }
            }
            Object::Pin(p) => {
                let Some((cell, port)) = p.rsplit_once('/') else { return Vec::new() };
                let cell = cell.replace('/', ".");
                let g = &self.graph;
                let cell_ok = |c: &str| {
                    let c = c.split_once('$').map_or(c, |x| x.0);
                    crate::sdc::glob_match(&cell, c)
                };
                let mut v: Vec<usize> = g.pins.iter().filter(|p| p.port == port && cell_ok(&g.cell_names[p.cell])).map(|p| p.net).collect();
                v.sort();
                v.dedup();
                v
            }
        }
    }

    /// SDC の `create_generated_clock` の対象のネット → 周期の関係（合成した PLL などの関係より先に使う）。
    fn sdc_derived(&self, clocks: &Sdc) -> HashMap<usize, Derived> {
        let mut m = HashMap::new();
        for gc in &clocks.generated {
            let Some(&src) = self.resolve(&gc.source).first() else { continue };
            for n in self.resolve(&gc.target) {
                let mut d = Derived::new(Some(src), 100.0, gc.mul, gc.div);
                d.invert = gc.invert;
                // PLL の出力なら、その遅れと位相の設定を引き継ぐ
                if let Some(o) = self.derived.get(&n) {
                    d.lat = o.lat;
                    d.aligned = o.aligned;
                }
                m.insert(n, d);
            }
        }
        m
    }

    /// `create_generated_clock` のうち、源か対象がネットリストに見つからないもの（行, 名前）。
    pub fn unresolved_generated(&self, clocks: &Sdc) -> Vec<(usize, String)> {
        let gs = clocks.generated.iter();
        gs.filter(|g| self.resolve(&g.source).is_empty() || self.resolve(&g.target).is_empty()).map(|g| (g.line, g.name.clone())).collect()
    }

    /// ネットのクロックの周期（ps）。
    pub fn period(&self, clocks: &Sdc, n: usize) -> Option<i64> {
        self.period_with(clocks, &self.sdc_derived(clocks), n, 0)
    }

    fn period_with(&self, clocks: &Sdc, sdcd: &HashMap<usize, Derived>, n: usize, depth: usize) -> Option<i64> {
        self.given(clocks, n).or_else(|| {
            let d = sdcd.get(&n).or_else(|| self.derived.get(&n))?;
            let input = d
                .clkin
                .filter(|_| depth < 32)
                .and_then(|i| self.period_with(clocks, sdcd, i, depth + 1))
                .map(|p| p as f64)
                .unwrap_or(1e6 / d.fclkin_mhz);
            Some((input * d.div as f64 / d.mul as f64).round() as i64)
        })
    }

    fn base(&self, clocks: &Sdc, sdcd: &HashMap<usize, Derived>, n: usize, depth: usize) -> Base {
        let own = Base { root: n, t: (1, 1), off: (0, 1), known: true, lat: 0 };
        if self.given(clocks, n).is_some() || depth >= 32 {
            return own;
        }
        let Some(d) = sdcd.get(&n).or_else(|| self.derived.get(&n)) else { return own };
        let Some(i) = d.clkin else { return own };
        let b = self.base(clocks, sdcd, i, depth + 1);
        let t = frac(b.t.0 * d.div as i128, b.t.1 * d.mul as i128);
        let off = if d.invert { frac(b.off.0 * 2 * t.1 + t.0 * b.off.1, 2 * b.off.1 * t.1) } else { b.off };
        let lat = d.lat + d.lut.map_or(0, |(a, o)| self.route[a].max + self.graph.comb_delay(a, o).map_or(0, |x| x.max));
        Base { root: b.root, t, off, known: b.known && d.aligned, lat: b.lat + lat }
    }

    /// ネットのクロックの名前（SDC の `create_clock`・`create_generated_clock` の名前と、ネット・ポートの名前）。
    pub fn clock_names(&self, clocks: &Sdc, n: usize) -> Vec<String> {
        let mut v = vec![self.net_names[n].clone()];
        v.extend(self.net_aliases[n].iter().cloned());
        v.extend(self.net_port[n].iter().cloned());
        let keys = v.clone();
        v.extend(clocks.names.iter().filter(|(_, k)| keys.contains(k)).map(|(nm, _)| nm.clone()));
        v.extend(clocks.generated.iter().filter(|g| self.resolve(&g.target).contains(&n)).map(|g| g.name.clone()));
        // 公式ツールが PLL などの出力に自動で付ける名前（`u_pll/PLLA_inst/CLKOUT0.default_gen_clk`）
        if self.derived.contains_key(&n)
            && let Some(p) = self.graph.driver[n]
        {
            let cell = &self.graph.cell_names[self.graph.pins[p].cell];
            let cell = cell.split_once('$').map_or(cell.as_str(), |x| x.0).replace('.', "/");
            v.push(format!("{cell}/{}.default_gen_clk", self.graph.pins[p].port));
        }
        v
    }

    /// 領域の組の端の関係。源が違うか、源に `create_clock` がないか、端の位置が分からないか、SDC で切り離していれば None。
    fn relation(&self, clocks: &Sdc, sdcd: &HashMap<usize, Derived>, a: Domain, b: Domain) -> Option<Rel> {
        let (ba, bb) = (self.base(clocks, sdcd, a.net, 0), self.base(clocks, sdcd, b.net, 0));
        if ba.root != bb.root || !ba.known || !bb.known {
            return None;
        }
        // 源の周期を SDC の create_clock で与えたときだけ（制約のない設計では、PLL の FCLKIN から決めた周期でも検査しない）
        let p = self.given(clocks, ba.root)? as i128;
        if clocks.excluded(&self.clock_names(clocks, a.net), &self.clock_names(clocks, b.net)) {
            return None;
        }
        // 端の位置 = 位相 + 立ち下がりなら半周期
        let edge = |b: &Base, e: Edge| if e == Edge::Neg { frac(b.off.0 * 2 * b.t.1 + b.t.0 * b.off.1, 2 * b.off.1 * b.t.1) } else { b.off };
        let (setup, hold) = edge_rel(ba.t, edge(&ba, a.edge), bb.t, edge(&bb, b.edge), p);
        Some(Rel { setup, hold, shift: ba.lat - bb.lat })
    }

    /// 関係のあるクロックの領域の組と端の関係（ネットの名前で。配置を始める前に、合成したネットリストから求めて
    /// 配置に渡す）。
    pub fn relations(&self, clocks: &Sdc) -> Vec<(String, Edge, String, Edge, Rel)> {
        let sdcd = self.sdc_derived(clocks);
        let ds = &self.graph.domains;
        let mut v = Vec::new();
        for &a in ds {
            for &b in ds {
                if a.net != b.net
                    && let Some(r) = self.relation(clocks, &sdcd, a, b)
                {
                    v.push((self.net_names[a.net].clone(), a.edge, self.net_names[b.net].clone(), b.edge, r));
                }
            }
        }
        v
    }

    /// 制約のうち、どのクロックにも当てはまらないもの。
    pub fn unused_constraints<'a>(&self, clocks: &'a Sdc) -> Vec<&'a str> {
        // クロックの領域のネットか、PLL・CLKDIV の入力のネット
        let nets = self.graph.domains.iter().map(|d| d.net).chain(self.derived.values().filter_map(|d| d.clkin));
        let nets: Vec<usize> = nets.collect();
        let used = |k: &str| {
            nets.iter().any(|&n| self.net_names[n] == k || self.net_port[n].as_deref() == Some(k) || self.net_aliases[n].iter().any(|a| a == k))
        };
        let mut v: Vec<&str> = clocks.keys().map(|s| s.as_str()).filter(|k| !used(k)).collect();
        v.sort();
        v
    }

    /// 複数の IO ロジック（シリアライザ・DDR）のリセット（RESET・CLEAR）に届くネットの、届く時刻（送り側のクロックの端から、ps）の幅。
    ///
    /// シリアライザのリセットは FCLK（速いクロック）の側の状態を初期化するので、届く時刻のばらつきが FCLK の 1 周期の境を
    /// またぐと、IO ごとに動き出す拍がずれる（DDR3 の試験回路で、書き込みが一部のピンで 1 拍ずれた）。D・TX などは PCLK で
    /// 取り込むので、普通のタイミング解析で足りる。
    pub fn iologic_spread(&self, clocks: &Sdc) -> Vec<IologicSpread> {
        let g = &self.graph;
        // IO ロジックのセル → FCLK のネット
        let mut fclk_net: HashMap<usize, usize> = HashMap::new();
        for p in &g.pins {
            if p.port == "FCLK" && !p.out {
                fclk_net.insert(p.cell, p.net);
            }
        }
        let is_iol = |t: &str| {
            ["OSER", "IDES", "ODDR", "IDDR", "OVIDEO", "IVIDEO"].iter().any(|p| t.starts_with(p))
        };
        let arr = g.net_arrivals(&self.route);
        let mut out = Vec::new();
        // DHCE の CEN: 同じネットが 2 つ以上の DHCE に届けば、その到着の幅
        for (net, sinks) in g.sinks.iter().enumerate() {
            let pins: Vec<PinId> = sinks.iter().copied().filter(|&p| g.cell_types[g.pins[p].cell] == "DHCE" && g.pins[p].port == "CEN").collect();
            if pins.len() < 2 || g.driver[net].is_none() {
                continue;
            }
            let t: Vec<i64> = pins.iter().map(|&p| arr[net] + self.route[p].max).collect();
            let fclk = self.dhce_clk.get(&g.pins[pins[0]].cell).and_then(|&n| self.period(clocks, n));
            out.push(IologicSpread { net, pins: pins.len(), min: *t.iter().min().unwrap(), max: *t.iter().max().unwrap(), fclk, stopped: false, dhce: true });
        }
        for (net, sinks) in g.sinks.iter().enumerate() {
            let pins: Vec<PinId> = sinks
                .iter()
                .copied()
                .filter(|&p| {
                    let pin = &g.pins[p];
                    is_iol(&g.cell_types[pin.cell]) && matches!(pin.port.as_str(), "RESET" | "CLEAR")
                })
                .collect();
            if pins.len() < 2 || g.driver[net].is_none() {
                continue;
            }
            let t: Vec<i64> = pins.iter().map(|&p| arr[net] + self.route[p].max).collect();
            let fclk_n = pins.iter().find_map(|&p| fclk_net.get(&g.pins[p].cell)).copied();
            let fclk = fclk_n.and_then(|n| self.period(clocks, n));
            let stopped = pins.iter().all(|&p| fclk_net.get(&g.pins[p].cell).is_some_and(|n| self.stopped.contains(n)));
            out.push(IologicSpread { net, pins: pins.len(), min: *t.iter().min().unwrap(), max: *t.iter().max().unwrap(), fclk, stopped, dhce: false });
        }
        out.sort_by_key(|s| std::cmp::Reverse(s.max - s.min));
        out
    }

    fn domain(&self, d: Domain) -> String {
        format!("{} {}", self.net_names[d.net], if d.edge == Edge::Pos { "立ち上がり" } else { "立ち下がり" })
    }

    /// 経路の内訳。`shift` = 源からのクロックの遅延の差（送り側 − 受け側）。
    fn write_path(&self, s: &mut String, path: &Path, shift: i64) {
        let ns = |p: i64| p as f64 / 1000.0;
        let g = &self.graph;
        let mut prev = path.launch_latency;
        let _ = writeln!(s, "    {:>7} {:>7}", "遅延", "合計");
        if shift != 0 {
            let _ = writeln!(s, "    {:>7.3} {:>7.3}  源からのクロックの遅延の差（送り側 − 受け側）", ns(shift), ns(shift));
        }
        let _ = writeln!(s, "    {:>7.3} {:>7.3}  クロックの遅延（送り側）", ns(prev), ns(prev + shift));
        for &(p, t) in &path.pins {
            let pin = &g.pins[p];
            let what = if pin.out {
                if p == path.pins[0].0 { "クロック→Q".to_string() } else { "セル".to_string() }
            } else {
                format!("配線 {}", self.net_names[pin.net])
            };
            let _ = writeln!(
                s,
                "    {:>7.3} {:>7.3}  {}.{}（{}）  {}",
                ns(t - prev),
                ns(t + shift),
                g.cell_names[pin.cell],
                pin.port,
                g.cell_types[pin.cell],
                what
            );
            prev = t;
        }
        let _ = writeln!(s, "    {:>7.3} {:>7.3}  セットアップ", ns(path.setup), ns(prev + shift + path.setup));
        let _ = writeln!(s, "    {:>7.3} {:>7.3}  クロックの遅延（受け側）", -ns(path.capture_latency), ns(prev + shift + path.setup - path.capture_latency));
    }

    pub fn report(&self, a: &Analysis) -> String {
        let mut s = String::new();
        let ns = |p: i64| p as f64 / 1000.0;
        let g = &self.graph;
        for c in &a.clocks {
            let _ = writeln!(s, "クロック {}（終点 {}）", self.net_names[c.net], c.endpoints);
            let _ = writeln!(s, "  最大周波数 {:.2} MHz（最小周期 {:.3} ns）", c.fmax_mhz, ns(c.min_period));
            match c.period {
                Some(p) => {
                    let slack = p - c.min_period;
                    let _ = writeln!(
                        s,
                        "  制約 {:.3} ns（{:.2} MHz）: 余裕 {:.3} ns  {}",
                        ns(p),
                        1e6 / p as f64,
                        ns(slack),
                        if slack >= 0 { "満たす" } else { "違反" }
                    );
                    if c.failing > 0 {
                        let _ = writeln!(s, "  違反した終点 {}、余裕の和 {:.3} ns", c.failing, ns(c.tns));
                    }
                }
                None => {
                    let _ = writeln!(s, "  制約なし");
                }
            }
            if c.hold_slack != i64::MAX {
                let _ = writeln!(s, "  ホールドの余裕 {:.3} ns{}", ns(c.hold_slack), if c.hold_slack < 0 { "  違反" } else { "" });
            }
            let _ = writeln!(s, "  最長経路: {} → {}", self.domain(c.path.from), self.domain(c.path.to));
            self.write_path(&mut s, &c.path, 0);
        }
        for x in a.cross.iter().filter(|x| x.check.is_some()) {
            let Some(k) = &x.check else { continue };
            let _ = writeln!(s, "クロックをまたぐ経路: {} → {}（終点 {}）", self.domain(x.from), self.domain(x.to), x.endpoints);
            let _ = writeln!(
                s,
                "  端の間隔 {:.3} ns: 余裕 {:.3} ns  {}",
                ns(k.rel.setup),
                ns(k.slack),
                if k.slack >= 0 { "満たす" } else { "違反" }
            );
            if k.failing > 0 {
                let _ = writeln!(s, "  違反した終点 {}、余裕の和 {:.3} ns", k.failing, ns(k.tns));
            }
            if k.hold_slack != i64::MAX {
                let _ = writeln!(s, "  ホールドの余裕 {:.3} ns{}", ns(k.hold_slack), if k.hold_slack < 0 { "  違反" } else { "" });
            }
            let _ = writeln!(s, "  最長経路:");
            self.write_path(&mut s, &k.path, k.rel.shift);
        }
        for x in a.cross.iter().filter(|x| x.check.is_none()) {
            let _ = writeln!(
                s,
                "クロックをまたぐ経路（検査しない）: {} → {}  終点 {}、最大 {:.3} ns",
                self.domain(x.from),
                self.domain(x.to),
                x.endpoints,
                ns(x.max_delay)
            );
        }
        for sp in a.iologic.iter().filter(|sp| sp.dhce) {
            let _ = writeln!(
                s,
                "DHCE の CEN の到着: {}（{} 個）{:.3}〜{:.3} ns、ばらつき {:.3} ns{}",
                self.net_names[sp.net],
                sp.pins,
                ns(sp.min),
                ns(sp.max),
                ns(sp.max - sp.min),
                match sp.fclk {
                    Some(t) => format!("（止めるクロックの周期 {:.3} ns）", ns(t)),
                    None => String::new(),
                }
            );
        }
        for sp in a.iologic.iter().filter(|sp| !sp.dhce) {
            let edge = match (sp.fclk, sp.edge_margin()) {
                (Some(t), Some(m)) => format!(
                    "、FCLK（{:.3} ns）の周期の倍数まで {:.3} ns{}",
                    ns(t),
                    ns(m),
                    if sp.near_edge() { format!("  近すぎる（{:.3} ns 未満）", ns(RESET_EDGE_GUARD)) } else { String::new() }
                ),
                _ if sp.stopped => "、FCLK を DHCE で止めている間に解く形なので、FCLK の周期との関係は問わない".to_string(),
                _ => String::new(),
            };
            let _ = writeln!(
                s,
                "IO ロジックのリセットの到着: {}（{} 個）{:.3}〜{:.3} ns、ばらつき {:.3} ns{edge}",
                self.net_names[sp.net],
                sp.pins,
                ns(sp.min),
                ns(sp.max),
                ns(sp.max - sp.min)
            );
        }
        if g.loop_pins > 0 {
            let _ = writeln!(s, "警告: 組み合わせループがあり、{} 個のピンを解析していない", g.loop_pins);
        }
        if self.unrouted > 0 {
            let _ = writeln!(s, "警告: 配線のないシンクが {} 個ある（遅延 0 とした）", self.unrouted);
        }
        s
    }
}

#[cfg(test)]
mod reset_edge_tests {
    use super::IologicSpread;

    fn sp(min: i64, max: i64) -> IologicSpread {
        IologicSpread { net: 0, pins: 2, min, max, fclk: Some(3367), stopped: false, dhce: false }
    }

    #[test]
    fn edge_margin() {
        // 実機で 1 拍ずれたビルド（3.367 ns をまたぐ・かかる）
        assert_eq!(sp(3256, 3413).edge_margin(), Some(0));
        assert_eq!(sp(3217, 3374).edge_margin(), Some(0));
        assert!(sp(3256, 3413).near_edge());
        // 毎回動いたビルド
        assert_eq!(sp(3004, 3004).edge_margin(), Some(363));
        assert_eq!(sp(3637, 3794).edge_margin(), Some(270));
        assert_eq!(sp(1494, 1651).edge_margin(), Some(1716));
        assert!(!sp(3637, 3794).near_edge());
        // 2 周期目
        assert_eq!(sp(6600, 6700).edge_margin(), Some(34));
        // FCLK が分からなければ調べない
        assert_eq!(IologicSpread { fclk: None, ..sp(3300, 3400) }.edge_margin(), None);
        // FCLK を DHCE で止めている間に解くなら調べない
        assert_eq!(IologicSpread { stopped: true, ..sp(3256, 3413) }.edge_margin(), None);
        assert!(!IologicSpread { stopped: true, ..sp(3256, 3413) }.near_edge());
    }
}

#[cfg(test)]
mod edge_rel_tests {
    #[test]
    fn edge_rel() {
        use super::edge_rel;
        let z = (0, 1);
        // 同じ周期: 同じ端なら 1 周期、逆の端なら半周期
        assert_eq!(edge_rel((1, 1), z, (1, 1), z, 10000), (10000, 0));
        assert_eq!(edge_rel((1, 1), z, (1, 1), (1, 2), 10000), (5000, -5000));
        assert_eq!(edge_rel((1, 1), (1, 2), (1, 1), z, 10000), (5000, -5000));
        // 50 MHz → 300 MHz（6 倍）とその逆
        assert_eq!(edge_rel((1, 1), z, (1, 6), z, 20000), (3333, 0));
        assert_eq!(edge_rel((1, 6), z, (1, 1), z, 20000), (3333, 0));
        // 27 MHz → 74.25 MHz（11/4 倍）: 端の間隔の最小は 37.037 / 11
        assert_eq!(edge_rel((1, 1), z, (4, 11), z, 37037), (3367, 0));
        // 2 : 3 の周期（30 ns と 45 ns）: 15 ns ごとに端がそろう
        assert_eq!(edge_rel((2, 3), z, (1, 1), z, 45000), (15000, 0));
        // 片方が 1/4 周期ずれる
        assert_eq!(edge_rel((1, 1), z, (1, 2), (1, 4), 8000), (2000, -2000));
    }
}
