//! 配置配線の結果を見て、ファンアウトの大きいネットの元のセル（FF・LUT）を複製する。
//!
//! タイミング違反の経路の上にある、ファンアウトの大きいネットを選ぶ。その行き先を配置の位置で近いものどうしの組に分け、
//! 組ごとに元のセルの写しをつなぐ。写しは入力も同じなので、論理は変わらない。そのあと配置配線をやり直す。

use std::collections::HashMap;

use gowin_sta::graph::Analysis;
use gowin_sta::pnr::PnrTiming;
use wir::{CellId, CellKind, Design, Net};

/// 複製を考えるファンアウトの下限。
const MIN_FANOUT: usize = 16;
/// 1 つの写しが受け持つ行き先の数の目安。
const GROUP: usize = 16;
/// 1 つのネットあたりの写しの数の上限。
const MAX_COPIES: usize = 8;
/// 複製するネットの数の上限。
const MAX_NETS: usize = 64;
/// 調べる経路の数。
const PATHS: usize = 4000;
/// 違反に近い経路の余裕（ps）。シードが変わると違反する経路も変わるので、違反の経路だけでなく、これより余裕の小さい経路も見る。
const MARGIN: i64 = 500;

/// 複製の結果。
pub struct Replicated {
    pub nets: usize,
    pub copies: usize,
}

fn cell_name(d: &Design, i: usize) -> String {
    d.cells[i].name.clone().map(|n| format!("{n}$c{i}")).unwrap_or_else(|| format!("$c{i}"))
}

/// mapped.json のセル名からセルの番号を取り出す（配置で足したセルは None）。
fn cell_id(name: &str) -> Option<usize> {
    let (_, k) = name.rsplit_once("$c")?;
    k.parse().ok()
}

/// 複製してよい元か（1 ビットの出力の LUT と論理セルの FF）。
fn replicable(d: &Design, i: usize) -> bool {
    match &d.cells[i].kind {
        CellKind::Target { prim, outputs, .. } => {
            outputs.len() == 1 && outputs[0].1 == 1 && (matches!(prim.as_str(), "LUT1" | "LUT2" | "LUT3" | "LUT4") || prim.starts_with("DFF"))
        }
        _ => false,
    }
}

/// 位置の近いものどうしで、`group` 個以下の組に分ける（広い方の軸で半分に分けることを繰り返す）。
fn split(mut items: Vec<(usize, (usize, usize))>, group: usize, out: &mut Vec<Vec<usize>>) {
    if items.len() <= group {
        if !items.is_empty() {
            out.push(items.into_iter().map(|x| x.0).collect());
        }
        return;
    }
    let span = |f: fn(&(usize, usize)) -> usize, it: &[(usize, (usize, usize))]| {
        let v: Vec<usize> = it.iter().map(|x| f(&x.1)).collect();
        v.iter().max().unwrap() - v.iter().min().unwrap()
    };
    if span(|p| p.0, &items) >= span(|p| p.1, &items) {
        items.sort_by_key(|x| (x.1.0, x.1.1));
    } else {
        items.sort_by_key(|x| (x.1.1, x.1.0));
    }
    let right = items.split_off(items.len() / 2);
    split(items, group, out);
    split(right, group, out);
}

/// 違反の経路（と違反に近い経路）の上のファンアウトの大きいネットを複製する。複製しなければ None。
pub fn replicate(d: &mut Design, routed: &serde_json::Value, t: &mut PnrTiming, sdc: &HashMap<String, i64>) -> Option<Replicated> {
    t.graph.report_paths = PATHS;
    let a: Analysis = t.analyze(sdc);
    t.graph.report_paths = 0;
    let g = &t.graph;
    // 元のセル → 通る違反の経路の数
    let mut score: HashMap<usize, usize> = HashMap::new();
    for (path, slack) in &a.top_paths {
        if *slack >= MARGIN {
            continue;
        }
        for &(p, _) in &path.pins {
            let pin = &g.pins[p];
            if !pin.out || g.sinks[pin.net].len() < MIN_FANOUT {
                continue;
            }
            if let Some(i) = cell_id(&g.cell_names[pin.cell])
                && i < d.cells.len()
                && cell_name(d, i) == g.cell_names[pin.cell]
                && replicable(d, i)
            {
                *score.entry(i).or_default() += 1;
            }
        }
    }
    if score.is_empty() {
        return None;
    }
    let mut cands: Vec<(usize, usize)> = score.into_iter().collect();
    cands.sort_by_key(|&(i, n)| (std::cmp::Reverse(n), i));
    cands.truncate(MAX_NETS);
    // 配置の位置
    let cells = routed["modules"].as_object().and_then(|m| m.values().next()).map(|m| &m["cells"]);
    let pos = |name: &str| -> Option<(usize, usize)> {
        let bel = cells?[name]["attributes"]["NEXTPNR_BEL"].as_str()?;
        let (xy, _) = bel.split_once('/')?;
        let (x, y) = xy.strip_prefix('X')?.split_once('Y')?;
        Some((x.parse().ok()?, y.parse().ok()?))
    };
    // 元のセル → 行き先のセル
    let want: HashMap<usize, usize> = cands.iter().enumerate().map(|(k, &(i, _))| (i, k)).collect();
    let mut sinks: Vec<Vec<usize>> = vec![Vec::new(); cands.len()];
    for (j, c) in d.cells.iter().enumerate() {
        let mut seen: Vec<usize> = Vec::new();
        c.kind.for_each_input(|n| {
            if let Net::Cell(id, 0) = n
                && let Some(&k) = want.get(&id.index())
                && id.index() != j
                && !seen.contains(&k)
            {
                seen.push(k);
            }
        });
        for k in seen {
            sinks[k].push(j);
        }
    }
    let (mut nets, mut copies) = (0, 0);
    // 複製にも元の名前から作った名前を付ける（タイミングの報告で名前が消えないように）
    let mut name_of: HashMap<Net, String> = HashMap::new();
    for (k, v) in &d.names {
        for (b, n) in v.iter().enumerate() {
            name_of.entry(*n).or_insert_with(|| if v.width() == 1 { k.clone() } else { format!("{k}[{b}]") });
        }
    }
    for (k, &(i, _)) in cands.iter().enumerate() {
        // 位置の分からない行き先（出力のポートなど）は元のセルに残す
        let placed: Vec<(usize, (usize, usize))> = sinks[k].iter().filter_map(|&j| pos(&cell_name(d, j)).map(|p| (j, p))).collect();
        if placed.len() < MIN_FANOUT {
            continue;
        }
        let group = GROUP.max(placed.len().div_ceil(MAX_COPIES));
        let mut groups = Vec::new();
        split(placed, group, &mut groups);
        if groups.len() < 2 {
            continue;
        }
        nets += 1;
        // 最初の組は元のセルのまま
        let base = name_of.get(&Net::Cell(CellId(i as u32), 0)).cloned();
        for (g, grp) in groups.into_iter().enumerate().skip(1) {
            let kind = d.cells[i].kind.clone();
            let name = d.cells[i].name.clone();
            let id = d.add(kind);
            d.cells[id.index()].name = name;
            copies += 1;
            let (from, to) = (Net::Cell(CellId(i as u32), 0), Net::Cell(id, 0));
            if let Some(b) = &base {
                d.names.insert(format!("{b}$dup{g}"), to.into());
            }
            for j in grp {
                d.cells[j].kind.map_inputs(|n| if n == from { to } else { n });
            }
        }
    }
    (nets > 0).then_some(Replicated { nets, copies })
}
