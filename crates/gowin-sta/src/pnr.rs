//! 配置配線済みネットリスト（nextpnr の JSON）の解析。

use std::collections::HashMap;
use std::fmt::Write;

use anyhow::{Result, anyhow};
use gowin_chipdb::arch::{Arch, NodeId, PipId};
use serde_json::Value;

use crate::delay::{Delay, DelayModel, Edge};
use crate::graph::{Analysis, CellIn, Domain, PinId, TimingGraph};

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
                    derived.insert(o, Derived { clkin: find("CLKIN"), fclkin_mhz, mul, div });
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
                    derived.insert(o, Derived { clkin: find("CLKIN").or_else(|| find("CLKIN_PAD")), fclkin_mhz, mul, div });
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
                derived.insert(o, Derived { clkin: None, fclkin_mhz: 210.0, mul: 1, div: div.max(1) });
            }
        }
        if typ == "DCS" {
            // 出力 = 選んだ入力。周期は CLK0 のもの（SDC で出力のネットにクロックを与えれば、そちらを使う）
            let find = |p: &str| ports.iter().find(|x| x.0 == p).map(|x| x.2);
            if let Some(o) = find("CLKOUT") {
                derived.insert(o, Derived { clkin: find("CLK0").or_else(|| find("CLK1")), fclkin_mhz: 100.0, mul: 1, div: 1 });
            }
        }
        if typ == "CLKDIV2"
            && let (Some(o), Some(i)) = (ports.iter().find(|x| x.0 == "CLKOUT").map(|x| x.2), ports.iter().find(|x| x.0 == "HCLKIN").map(|x| x.2))
        {
            // 出力 = 入力（HCLKIN）の 1/2
            derived.insert(o, Derived { clkin: Some(i), fclkin_mhz: 100.0, mul: 1, div: 2 });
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
                derived.insert(o, Derived { clkin: Some(i), fclkin_mhz: 100.0, mul: 2, div: (div * 2.0).round() as i64 });
            }
        }
        if typ.starts_with("LUT") {
            // 入力が 1 本だけの LUT（GW5A の合成で、立ち下がりエッジの FF のクロックを反転したものなど）の出力は、
            // 入力と同じ周期のクロックとみなす
            let ins: Vec<usize> = ports.iter().filter(|x| !x.1).map(|x| x.2).collect();
            if let ([i], Some(o)) = (ins.as_slice(), ports.iter().find(|x| x.1).map(|x| x.2)) {
                derived.insert(o, Derived { clkin: Some(*i), fclkin_mhz: 100.0, mul: 1, div: 1 });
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
        cells.push(CellIn { name: cname.clone(), typ, ports, no_launch });
    }
    let graph = TimingGraph::build(&cells, net_names.len(), dm);

    let nodes: HashMap<PinId, NodeId> = nodes.into_iter().map(|(k, v)| (graph.pin_index[&k], v)).collect();
    let route = vec![Delay::default(); graph.pins.len()];
    let mut t = PnrTiming { graph, net_names, net_aliases, net_port, route, unrouted: 0, nodes, derived, extra_sources };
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

    /// `clocks` = SDC の制約（ポート名またはネット名 → 周期 ps）。
    /// PLL の出力は、制約がなければ入力の周期（制約、なければ FCLKIN）と分周比から決める。
    pub fn analyze(&self, clocks: &HashMap<String, i64>) -> Analysis {
        let period = |n: usize| self.period(clocks, n);
        let mut a = self.graph.analyze(&self.route, &period);
        a.iologic = self.iologic_spread(clocks);
        a
    }

    /// ネットのクロックの周期（ps）。
    pub fn period(&self, clocks: &HashMap<String, i64>, n: usize) -> Option<i64> {
        let given = clocks
            .get(&self.net_names[n])
            .or_else(|| self.net_port[n].as_ref().and_then(|p| clocks.get(p)))
            .or_else(|| self.net_aliases[n].iter().find_map(|a| clocks.get(a)))
            .copied();
        given.or_else(|| {
            let d = self.derived.get(&n)?;
            let input = d.clkin.and_then(|i| self.period(clocks, i)).map(|p| p as f64).unwrap_or(1e6 / d.fclkin_mhz);
            Some((input * d.div as f64 / d.mul as f64).round() as i64)
        })
    }

    /// 制約のうち、どのクロックにも当てはまらないもの。
    pub fn unused_constraints<'a>(&self, clocks: &'a HashMap<String, i64>) -> Vec<&'a str> {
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
    pub fn iologic_spread(&self, clocks: &HashMap<String, i64>) -> Vec<IologicSpread> {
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
            let fclk = pins.iter().find_map(|&p| fclk_net.get(&g.pins[p].cell)).and_then(|&n| self.period(clocks, n));
            out.push(IologicSpread { net, pins: pins.len(), min: *t.iter().min().unwrap(), max: *t.iter().max().unwrap(), fclk });
        }
        out.sort_by_key(|s| std::cmp::Reverse(s.max - s.min));
        out
    }

    fn domain(&self, d: Domain) -> String {
        format!("{} {}", self.net_names[d.net], if d.edge == Edge::Pos { "立ち上がり" } else { "立ち下がり" })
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
            let mut prev = c.path.launch_latency;
            let _ = writeln!(s, "    {:>7} {:>7}", "遅延", "合計");
            let _ = writeln!(s, "    {:>7.3} {:>7.3}  クロックの遅延（送り側）", ns(prev), ns(prev));
            for &(p, t) in &c.path.pins {
                let pin = &g.pins[p];
                let what = if pin.out {
                    if p == c.path.pins[0].0 { "クロック→Q".to_string() } else { "セル".to_string() }
                } else {
                    format!("配線 {}", self.net_names[pin.net])
                };
                let _ = writeln!(
                    s,
                    "    {:>7.3} {:>7.3}  {}.{}（{}）  {}",
                    ns(t - prev),
                    ns(t),
                    g.cell_names[pin.cell],
                    pin.port,
                    g.cell_types[pin.cell],
                    what
                );
                prev = t;
            }
            let _ = writeln!(s, "    {:>7.3} {:>7.3}  セットアップ", ns(c.path.setup), ns(prev + c.path.setup));
            let _ = writeln!(s, "    {:>7.3} {:>7.3}  クロックの遅延（受け側）", -ns(c.path.capture_latency), ns(prev + c.path.setup - c.path.capture_latency));
        }
        for x in &a.cross {
            let _ = writeln!(
                s,
                "クロックをまたぐ経路（検査しない）: {} → {}  終点 {}、最大 {:.3} ns",
                self.domain(x.from),
                self.domain(x.to),
                x.endpoints,
                ns(x.max_delay)
            );
        }
        for sp in &a.iologic {
            let edge = match (sp.fclk, sp.edge_margin()) {
                (Some(t), Some(m)) => format!(
                    "、FCLK（{:.3} ns）の周期の倍数まで {:.3} ns{}",
                    ns(t),
                    ns(m),
                    if sp.near_edge() { format!("  近すぎる（{:.3} ns 未満）", ns(RESET_EDGE_GUARD)) } else { String::new() }
                ),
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
        IologicSpread { net: 0, pins: 2, min, max, fclk: Some(3367) }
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
    }
}
