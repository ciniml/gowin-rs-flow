//! 配置配線をしない見積もり（veryl-gowin estimate）: 合成した設計の、モジュールごとの規模と、遅い経路。
//!
//! 規模は合成の結果そのもの。モジュールごとの内訳は推定で、合成後のセルには階層が残らないので、セルの出力についた
//! 信号の名前（`wir::Design::names`）からモジュールを決め、名前のないセルは使う側のセルのモジュールの共通の親にする。
//! タイミングは配置配線後と同じ STA に、ファンアウトから決めた配線の遅延（[`wire_delay`]）を入れたもの。

use std::collections::{BTreeMap, HashMap};
use std::fmt::Write;

use wir::{CellKind, Design, Net};

/// セルの種類のまとめ方（表の列）。
const COLS: [&str; 8] = ["LUT", "MUX2", "ALU", "FF", "SSRAM", "BSRAM", "DSP", "その他"];

/// プリミティブ → 列（IO と定数は数えない）。
fn column(prim: &str) -> Option<usize> {
    Some(match prim {
        p if p.starts_with("LUT") => 0,
        p if p.starts_with("MUX2") => 1,
        "ALU" => 2,
        p if p.starts_with("DFF") => 3,
        p if p.starts_with("RAM16") => 4,
        "SP" | "SPX9" | "SDP" | "SDPB" | "SDPX9" | "SDPX9B" | "DP" | "DPB" | "DPX9" | "DPX9B" | "ROM" | "ROMX9" | "pROM"
        | "pROMX9" => 5,
        p if p.starts_with("MULT") || p.starts_with("PADD") || p.starts_with("ALU54") => 6,
        "IBUF" | "OBUF" | "TBUF" | "IOBUF" | "GND" | "VCC" | "GOWIN_GND" | "GOWIN_VCC" => return None,
        p if p.starts_with("ELVDS") || p.starts_with("TLVDS") => return None,
        _ => 7,
    })
}

/// シンク 1 本の配線の遅延（ps）の見積もり。配置配線した例（GW1N-9C・GW2A-18C・GW5A-25A の 60 例ほど）の、重要度の高い
/// 経路のシンクに合わせた: LUT・ALU・FF の間はファンアウト 1 で `base`、2 倍になるごとに `per_log2` 増える。BSRAM・DSP
/// などのピンとの間は `hard`（タイルの列が決まっているので遠い）。
/// LUT から 1 本だけの FF の D へは 0（パッキングで同じ CLS に入る）、ALU の桁上げと DSP の鎖も 0（専用の線）。
fn wire_delay(series: &str, fanout: usize, hard: bool) -> i64 {
    let (base, per_log2, hard_ps) = match series {
        s if s.starts_with("GW5A") => (190.0, 120.0, 450.0),
        s if s.starts_with("GW2A") => (380.0, 120.0, 800.0),
        _ => (560.0, 160.0, 1330.0),
    };
    if hard { hard_ps as i64 } else { (base + per_log2 * (fanout.max(1) as f64).log2()).round() as i64 }
}

#[derive(Default, Clone, Copy)]
struct Counts([usize; COLS.len()]);

impl std::ops::AddAssign for Counts {
    fn add_assign(&mut self, o: Counts) {
        for i in 0..COLS.len() {
            self.0[i] += o.0[i];
        }
    }
}

/// 合成した設計の、セルごとのモジュール（インスタンスの階層名。トップは ""）。
fn cell_scopes(d: &Design) -> Vec<String> {
    let n = d.cells.len();
    // 名前 → いちばん深いインスタンス
    let scope_of_name = |name: &str| -> String {
        d.instances
            .keys()
            .filter(|k| name.len() > k.len() && name.starts_with(k.as_str()) && name.as_bytes()[k.len()] == b'.')
            .max_by_key(|k| k.len())
            .cloned()
            .unwrap_or_default()
    };
    let mut scope: Vec<Option<String>> = vec![None; n];
    for (name, v) in &d.names {
        if d.inner_inputs.contains(name) {
            continue;
        }
        let s = scope_of_name(name);
        for net in v.iter() {
            if let Net::Cell(c, _) = net {
                let slot = &mut scope[c.index()];
                if slot.as_ref().is_none_or(|x| x.len() < s.len()) {
                    *slot = Some(s.clone());
                }
            }
        }
    }
    // 使う側のセル
    let mut users: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut to_top = vec![false; n];
    for (i, c) in d.cells.iter().enumerate() {
        c.kind.for_each_input(|net| {
            if let Net::Cell(src, _) = net
                && src.index() != i
            {
                users[src.index()].push(i);
            }
        });
    }
    for v in d.outputs.values() {
        for net in v.iter() {
            if let Net::Cell(c, _) = net {
                to_top[c.index()] = true;
            }
        }
    }
    let parent = |s: &str| -> String {
        d.instances
            .keys()
            .filter(|k| s.len() > k.len() && s.starts_with(k.as_str()) && s.as_bytes()[k.len()] == b'.')
            .max_by_key(|k| k.len())
            .cloned()
            .unwrap_or_default()
    };
    let common = |a: &str, b: &str| -> String {
        let mut a = a.to_string();
        while !(a.is_empty() || b == a || (b.starts_with(&a) && b.as_bytes().get(a.len()) == Some(&b'.'))) {
            a = parent(&a);
        }
        a
    };
    // 使う側がすべて決まったものから決める。進まなくなったら、決まった使う側だけで決める
    let mut partial = false;
    loop {
        let mut changed = false;
        for i in (0..n).rev() {
            if scope[i].is_some() {
                continue;
            }
            let known: Vec<&String> = users[i].iter().filter_map(|&u| scope[u].as_ref()).collect();
            let all = known.len() == users[i].len();
            if known.is_empty() && !to_top[i] || !all && !partial {
                continue;
            }
            let mut s = if to_top[i] { Some(String::new()) } else { None };
            for k in known {
                s = Some(match s {
                    None => k.clone(),
                    Some(x) => common(&x, k),
                });
            }
            scope[i] = s;
            changed = true;
            partial = false;
        }
        if !changed {
            if partial {
                break;
            }
            partial = true;
        }
    }
    scope.into_iter().map(|s| s.unwrap_or_default()).collect()
}

fn prim(c: &wir::Cell) -> Option<&str> {
    match &c.kind {
        CellKind::Target { prim, .. } => Some(prim),
        _ => None,
    }
}

/// 規模の表（モジュールごとの内訳つき）。
/// `cin_mux` は GW5A（鎖の先頭に ALU を足さない。[`gowin_synth::arith::area`]）。
pub fn size_report(d: &Design, cin_mux: bool) -> String {
    let scopes = cell_scopes(d);
    let mut own: BTreeMap<String, Counts> = BTreeMap::new();
    let mut total = Counts::default();
    for (c, s) in d.cells.iter().zip(&scopes) {
        let Some(col) = prim(c).and_then(column) else { continue };
        own.entry(s.clone()).or_default().0[col] += 1;
        total.0[col] += 1;
    }
    let mut s = String::new();
    let row = |s: &mut String, label: &str, c: &Counts| {
        let _ = write!(s, "{label:<40}");
        for v in c.0 {
            let _ = write!(s, " {v:>6}");
        }
        s.push('\n');
    };
    let _ = write!(s, "{:<40}", "規模");
    for c in COLS {
        let _ = write!(s, " {c:>6}");
    }
    s.push('\n');
    row(&mut s, "全体", &total);
    let a = gowin_synth::arith::area(d, cin_mux);
    let _ = writeln!(
        s,
        "  配置の見込み: LUT の位置 {}（論理の LUT {} + ALU {} + 鎖に足す ALU {} + FF への素通し {}）",
        a.total(),
        a.lut,
        a.alu,
        a.chain,
        a.pass
    );
    let others: usize = d.cells.iter().filter_map(prim).filter(|p| column(p) == Some(7)).count();
    if others > 0 {
        let mut m: BTreeMap<&str, usize> = BTreeMap::new();
        for p in d.cells.iter().filter_map(prim).filter(|p| column(p) == Some(7)) {
            *m.entry(p).or_default() += 1;
        }
        let _ = writeln!(s, "  その他: {}", m.iter().map(|(k, v)| format!("{k} {v}")).collect::<Vec<_>>().join("、"));
    }
    if d.instances.is_empty() {
        return s;
    }
    // 下位を含めた数
    let mut sub: BTreeMap<String, Counts> = BTreeMap::new();
    for (scope, c) in &own {
        let mut k = scope.clone();
        loop {
            *sub.entry(k.clone()).or_default() += *c;
            if k.is_empty() {
                break;
            }
            k = d
                .instances
                .keys()
                .filter(|p| k.len() > p.len() && k.starts_with(p.as_str()) && k.as_bytes()[p.len()] == b'.')
                .max_by_key(|p| p.len())
                .cloned()
                .unwrap_or_default();
        }
    }
    let _ = writeln!(s, "モジュールごと（下位を含む。推定: 合成で混ざった論理は使う側のモジュールに数える）");
    let depth = |k: &str| d.instances.keys().filter(|p| k.len() > p.len() && k.starts_with(p.as_str()) && k.as_bytes()[p.len()] == b'.').count();
    row(&mut s, &format!("{}（トップ）", d.top), sub.get("").unwrap_or(&Counts::default()));
    for (k, m) in &d.instances {
        let c = sub.get(k).copied().unwrap_or_default();
        if c.0.iter().all(|&v| v == 0) {
            continue;
        }
        let leaf = k.rsplit('.').next().unwrap_or(k);
        let label = format!("{}{leaf}（{m}）", "  ".repeat(depth(k) + 1));
        row(&mut s, &label, &c);
    }
    s
}

/// 論理の段数（LUT と MUX2_LUT。ALU は 0 段として通す）がいちばん多い経路: (段数, 始点の信号, 終点の信号)。
fn deepest(d: &Design) -> Option<(u32, String, String)> {
    let n = d.cells.len();
    let comb = |i: usize| prim(&d.cells[i]).map(|p| (p.starts_with("LUT") || p.starts_with("MUX2"), p == "ALU"));
    let mut depth: Vec<Option<(u32, Option<usize>)>> = vec![None; n];
    // 入力の駆動元（組み合わせのセルだけ）
    let srcs = |i: usize| {
        let mut v = Vec::new();
        d.cells[i].kind.for_each_input(|net| {
            if let Net::Cell(c, _) = net {
                v.push(c.index());
            }
        });
        v
    };
    let mut onstack = vec![false; n];
    for start in 0..n {
        if depth[start].is_some() || !matches!(comb(start), Some((true, _)) | Some((_, true))) {
            continue;
        }
        let mut stack = vec![(start, false)];
        while let Some((i, done)) = stack.pop() {
            if done {
                onstack[i] = false;
                let (lut, _) = comb(i).unwrap();
                let best = srcs(i)
                    .into_iter()
                    .filter_map(|s| depth[s].map(|(dd, _)| (dd, s)))
                    .max_by_key(|x| x.0);
                depth[i] = Some((best.map_or(0, |b| b.0) + lut as u32, best.map(|b| b.1)));
                continue;
            }
            if depth[i].is_some() || onstack[i] {
                continue;
            }
            onstack[i] = true;
            stack.push((i, true));
            for s in srcs(i) {
                if depth[s].is_none() && !onstack[s] && matches!(comb(s), Some((true, _)) | Some((_, true))) {
                    stack.push((s, false));
                }
            }
        }
    }
    let (end, (lv, _)) = depth.iter().enumerate().filter_map(|(i, x)| x.map(|x| (i, x))).max_by_key(|(i, x)| (x.0, std::cmp::Reverse(*i)))?;
    let mut first = end;
    while let Some((_, Some(p))) = depth[first] {
        first = p;
    }
    // 信号の名前: 始点はいちばん前のセルの入力の駆動元、終点はいちばん後ろのセルを使う側
    let mut name_of: HashMap<Net, &str> = HashMap::new();
    for (k, v) in &d.names {
        for net in v.iter() {
            let e = name_of.entry(*net).or_insert(k);
            if k.len() < e.len() {
                *e = k;
            }
        }
    }
    let label = |c: usize| -> String {
        let w = d.cells[c].output_width(d).max(1);
        (0..w as u32)
            .find_map(|b| name_of.get(&Net::Cell(wir::CellId(c as u32), b)).map(|s| s.to_string()))
            .or_else(|| d.cells[c].name.clone())
            .unwrap_or_else(|| format!("{}（{}）", prim(&d.cells[c]).unwrap_or("?"), c))
    };
    let mut from = None;
    d.cells[first].kind.for_each_input(|net| {
        if from.is_none()
            && let Net::Cell(c, _) = net
        {
            from = Some(label(c.index()));
        }
    });
    let mut to = None;
    for (i, c) in d.cells.iter().enumerate() {
        let mut hit = false;
        c.kind.for_each_input(|net| hit |= matches!(net, Net::Cell(x, _) if x.index() == end));
        if hit && depth[i].is_none() {
            to = Some(label(i));
            break;
        }
    }
    let to = to.unwrap_or_else(|| label(end));
    Some((lv, from.unwrap_or_else(|| "（定数）".into()), to))
}

/// タイミングの見積もり。`clocks` は制約（SDC。`--mhz` の分を足したもの）。
pub fn timing_report(
    d: &Design,
    family: &str,
    arch: &gowin_chipdb::arch::Arch,
    dm: &mut gowin_sta::delay::DelayModel,
    clocks: &gowin_sta::sdc::Sdc,
    default_period: Option<i64>,
    paths: usize,
    false_from: &[(String, usize, String)],
) -> anyhow::Result<String> {
    // LUT の入力は配置配線で入れ替わり、遅い経路の信号は速いピン（I3）に入るので、どの入力もいちばん速いピンの遅延にする
    for (k, ct) in dm.cells.iter_mut() {
        if k.starts_with("LUT")
            && let Some(min) = ct.comb.iter().map(|x| x.2).min_by_key(|d| d.max)
        {
            ct.comb.iter_mut().for_each(|x| x.2 = min);
        }
    }
    let mut json = wir::yosys_json::to_json(d);
    // set_false_path -from の FF から出る経路は見ない（配置配線のあとの STA と同じ）
    crate::tag_false_paths(&mut json, false_from);
    crate::tag_multicycles(&mut json, clocks);
    let mut t = gowin_sta::pnr::load(arch, dm, &json, &|c, p| gowin_route::bel_pin(c, p))?;
    let g = &t.graph;
    let clk_nets: std::collections::HashSet<usize> = g.domains.iter().map(|x| x.net).collect();
    let mut route = vec![gowin_sta::delay::Delay::default(); g.pins.len()];
    for (net, sinks) in g.sinks.iter().enumerate() {
        let Some(drv) = g.driver[net] else { continue };
        if clk_nets.contains(&net) {
            continue;
        }
        let (dt, dp) = (&g.cell_types[g.pins[drv].cell], g.pins[drv].port.as_str());
        let fabric = |t: &str| t.starts_with("LUT") || t.starts_with("MUX2") || t == "ALU" || t.starts_with("DFF");
        let io = |t: &str| matches!(t, "IBUF" | "OBUF" | "TBUF" | "IOBUF");
        for &s in sinks {
            let (st, sp) = (&g.cell_types[g.pins[s].cell], g.pins[s].port.as_str());
            let direct = (dp == "COUT" && sp == "CIN")
                || ["CASI", "SIA", "SIB", "SBI"].iter().any(|x| sp.starts_with(x))
                || (sinks.len() == 1 && st.starts_with("DFF") && sp == "D" && (dt.starts_with("LUT") || dt == "ALU" || dt.starts_with("MUX2")));
            let hard = !(fabric(dt) || io(dt)) || !(fabric(st) || io(st));
            let v = if direct { 0 } else { wire_delay(family, sinks.len(), hard) };
            route[s] = gowin_sta::delay::Delay { min: v, max: v };
        }
    }
    t.route = route;
    let mut clocks = clocks.clone();
    if let Some(p) = default_period {
        for dmn in &t.graph.domains {
            if t.period(&clocks, dmn.net).is_none() {
                clocks.insert(t.net_names[dmn.net].clone(), p);
            }
        }
    }
    // 同じレジスタのビット違いは 1 本にまとめるので、多めに取る
    t.graph.report_paths = paths * 64;
    let a = t.analyze(&clocks);
    let g = &t.graph;
    let ns = |p: i64| p as f64 / 1000.0;
    // セルの見出し: 出力のビットの名前（`name[i]`。`$` で始まらない短い名前）。(名前, ビット)
    let m = json["modules"].as_object().and_then(|o| o.values().next()).cloned().unwrap_or_default();
    let mut bit_name: HashMap<i64, (String, Option<usize>)> = HashMap::new();
    let mut nn: Vec<(&String, &serde_json::Value)> = m["netnames"].as_object().into_iter().flatten().collect();
    nn.sort_by_key(|(n, _)| (n.starts_with('$'), n.len(), n.to_string()));
    for (name, v) in nn {
        let bits = v["bits"].as_array().cloned().unwrap_or_default();
        for (i, b) in bits.iter().enumerate() {
            if let Some(b) = b.as_i64() {
                bit_name.entry(b).or_insert_with(|| (name.clone(), (bits.len() > 1).then_some(i)));
            }
        }
    }
    let label = |cell: usize| -> (String, String) {
        let c = &m["cells"][g.cell_names[cell].as_str()];
        let found = c["connections"].as_object().into_iter().flatten().find_map(|(port, bits)| {
            if c["port_directions"][port.as_str()] != "output" {
                return None;
            }
            bits.as_array()?.iter().find_map(|b| bit_name.get(&b.as_i64()?))
        });
        match found {
            Some((n, Some(i))) => (format!("{n}[{i}]"), n.clone()),
            Some((n, None)) => (n.clone(), n.clone()),
            None => (g.cell_names[cell].clone(), g.cell_names[cell].clone()),
        }
    };
    let mut seen = std::collections::HashSet::new();
    let top: Vec<&(gowin_sta::graph::Path, i64)> = a
        .top_paths
        .iter()
        .filter(|(p, _)| p.pins.last().is_some_and(|&(e, _)| seen.insert(label(g.pins[e].cell).1)))
        .take(paths)
        .collect();
    let mut s = String::new();
    let _ = writeln!(s, "タイミング（見積もり: 配線の遅延はファンアウトから決めた値。配置配線後とは 1〜3 割違うことがある）");
    for c in &a.clocks {
        let p = c.period.map(|p| format!("、制約 {:.2} MHz で余裕 {:.3} ns", 1e6 / p as f64, ns(p - c.min_period))).unwrap_or_default();
        let name = t.net_port[c.net].as_ref().unwrap_or(&t.net_names[c.net]);
        let _ = writeln!(s, "  クロック {name}: 最大 {:.2} MHz（終点 {}{p}）", c.fmax_mhz, c.endpoints);
    }
    if !top.is_empty() {
        let _ = writeln!(s, "遅い経路（余裕の小さい順。終点の信号ごとに 1 本）");
    }
    // 調べもの用: GOWIN_EST_PINS=1 で、遅い経路の最初の 1 本のピンを 1 行ずつ出す（出力のネットの名前つき）
    let pins_dump = std::env::var_os("GOWIN_EST_PINS").is_some();
    for (k, (path, slack)) in top.iter().enumerate() {
        if pins_dump && k == 0 {
            for &(p, at) in &path.pins {
                let pin = &g.pins[p];
                if pin.out {
                    let _ = writeln!(s, "    {:>7.3} ns  {}（{}）.{} → {}", ns(at), g.cell_names[pin.cell], g.cell_types[pin.cell], pin.port, label(pin.cell).0);
                }
            }
        }
        let (mut luts, mut alus, mut wire) = (0, 0, 0i64);
        let mut prev = path.launch_latency;
        for &(p, at) in &path.pins {
            let pin = &g.pins[p];
            let ty = &g.cell_types[pin.cell];
            if pin.out && p != path.pins[0].0 {
                if ty.starts_with("LUT") || ty.starts_with("MUX2") {
                    luts += 1;
                } else if ty == "ALU" {
                    alus += 1;
                }
            }
            if !pin.out {
                wire += t.route[p].max;
            }
            prev = at;
        }
        let first = g.pins[path.pins[0].0].cell;
        let last = &g.pins[path.pins.last().unwrap().0];
        let total = prev + path.setup - path.capture_latency;
        let what = if path.from.edge != path.to.edge { "、逆の端" } else { "" };
        let slack = *slack;
        let _ = writeln!(
            s,
            "  余裕 {:>7.3} ns  {:.3} ns（配線 {:.3}）LUT {luts} 段{}{what}  {} → {}.{}",
            ns(slack),
            ns(total),
            ns(wire),
            if alus > 0 { format!("・ALU {alus}") } else { String::new() },
            label(first).0,
            label(last.cell).0,
            last.port
        );
    }
    if let Some((lv, from, to)) = deepest(d) {
        let _ = writeln!(s, "論理の段数がいちばん多い経路: LUT {lv} 段  {from} → {to}");
    }
    if g.loop_pins > 0 {
        let _ = writeln!(s, "警告: 組み合わせループがあり、{} 個のピンを解析していない", g.loop_pins);
    }
    Ok(s)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// セルのモジュール: 名前のあるものは名前の、ないものは使う側の共通の親。下位の入力ポートの名前は使わない
    #[test]
    fn scopes() {
        let mut d = Design::new("Top");
        for (k, m) in [("u_a", "A"), ("u_a.u_b", "B"), ("u_c", "C")] {
            d.instances.insert(k.into(), m.into());
        }
        let i = d.add_input("i", 1);
        let not = |d: &mut Design, v: &wir::Value, name: Option<&str>| {
            let c = d.add(CellKind::Not(v.clone()));
            let o = d.output(c);
            if let Some(n) = name {
                d.names.insert(n.into(), o.clone());
            }
            o
        };
        let x = not(&mut d, &i, Some("u_a.u_b.x"));
        let shared = not(&mut d, &x, None);
        let y = not(&mut d, &shared, Some("u_a.y"));
        let z = not(&mut d, &shared, Some("u_c.z"));
        let pin = not(&mut d, &i, Some("u_c.i_in"));
        d.inner_inputs.insert("u_c.i_in".into());
        let w = not(&mut d, &pin, Some("u_c.w"));
        let s = cell_scopes(&d);
        let at = |v: &wir::Value| match v.bit(0) {
            Net::Cell(c, _) => s[c.index()].as_str(),
            _ => unreachable!(),
        };
        assert_eq!(at(&x), "u_a.u_b");
        assert_eq!(at(&shared), "");
        assert_eq!(at(&y), "u_a");
        assert_eq!(at(&z), "u_c");
        assert_eq!(at(&pin), "u_c");
        assert_eq!(at(&w), "u_c");
    }
}
