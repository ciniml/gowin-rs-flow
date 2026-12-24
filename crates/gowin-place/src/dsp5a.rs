//! GW5A 系の DSP（MULT12X12・MULTALU27X18・MULTADDALU12X12）のパッキングと最初の配置。nextpnr の `pack_dsp.cc` に合わせる。
//!
//! - DSP のタイル（`D5A`）ごとに、MULT12X12 が 2 個（`MULT12X1200`・`MULT12X1201`）か、MULTALU27X18・MULTADDALU12X12 の
//!   どちらか 1 個を置く（大きいほうは 2 個の乗算器を使う）。同じタイルの MULT12X12 は CLK・CE・RESET（各 2 本）が同じネット
//!   （nextpnr の `dsp_valid`）
//! - ポートの名前は nextpnr と同じ（バスは `A3`、MULTADDALU12X12 の `A0[3]` は `A03`）。CLK・CE・RESET はそのまま配線する。
//!   ACCSEL は BEL の ACCSEL0・ACCSEL1 の両方につなぐ（配線の側で扱う）
//! - 演算子の鎖（CASO → CASI）は、MULTALU27X18・MULTADDALU12X12 どうしを同じ行の続いたタイル（nextpnr の
//!   `get_dsp_next_in_chain_5a`: 3 列右、中央をまたぐなら 9 列右）に置き、属性 `USE_CASCADE_OUT`・`USE_CASCADE_IN` を書く。
//!   鎖の中は専用の配線で、配線しない。鎖を含むタイルは配置で動かさない（`locked`）
//! - SIA → SOA の鎖と MULT27X36 にはまだ対応しない
//! - タイルの中身を丸ごと入れ替えて動かす配置は GW1N と同じ（[`DspPlan`]）

use std::collections::BTreeMap;

use anyhow::{Result, bail};
use gowin_chipdb::Device;
use serde_json::json;

use crate::design::{CellId, Design, Dir, NetId};
use crate::dsp::DspPlan;

pub fn is_dsp5a(typ: &str) -> bool {
    matches!(typ, "MULT12X12" | "MULTALU27X18" | "MULTADDALU12X12" | "MULT27X36")
}

/// DSP のタイルがあるか（GW5A 系）。
pub fn has_dsp5a(dev: &Device) -> bool {
    dev.tile_types.contains_key("D5A")
}

pub fn pack(d: &mut Design, dev: &Device) -> Result<DspPlan> {
    let cells: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && is_dsp5a(&d.cells[c].typ)).collect();
    if cells.is_empty() {
        return Ok(DspPlan::default());
    }
    let (gnd, vcc) = (d.gnd, d.vcc);
    for &c in &cells {
        let name = d.cells[c].name.clone();
        if d.cells[c].typ == "MULT27X36" {
            bail!("{name}: GW5A の MULT27X36 の配置にはまだ対応していない");
        }
        for p in &d.cells[c].ports {
            if p.name.starts_with("SIA") && p.net.is_some_and(|n| n != gnd && n != vcc) {
                bail!("{name}: GW5A の DSP の SIA → SOA の鎖（{}）にはまだ対応していない", p.name);
            }
        }
    }
    let chain_next = find_chains(d, &cells)?;
    for &c in &cells {
        d.cells[c].ports.retain(|p| !["CASI", "CASO", "SIA", "SOA"].iter().any(|s| p.name.starts_with(s)));
    }

    let sites: Vec<(usize, usize)> = {
        let mut v = Vec::new();
        for y in 0..dev.rows() {
            for x in 0..dev.cols() {
                let t = dev.ttyp(x, y);
                if dev.tile_types.get("D5A").is_some_and(|s| s.contains(&t)) && dev.tile(x, y).bels.contains_key("MULT12X1200") {
                    v.push((x, y));
                }
            }
        }
        v
    };
    let n = sites.len();
    let mut used = vec![false; n];
    let mut locked = vec![false; n];
    let take = |used: &mut Vec<bool>, what: &str| -> Result<usize> {
        let Some(s) = used.iter().position(|u| !u) else { bail!("DSP のタイルが足りない（{n} 個、{what}）") };
        used[s] = true;
        Ok(s)
    };
    let bel_of = |typ: &str| if typ == "MULTALU27X18" { "MULTALU27X1800" } else { "MULTADDALU12X1200" };
    let mut placed: Vec<(CellId, usize)> = Vec::new();
    // 鎖: 先頭から順に、鎖でつながる続いたタイルに
    let has_prev: std::collections::HashSet<CellId> = chain_next.values().copied().collect();
    let mut heads: Vec<CellId> = chain_next.keys().copied().filter(|c| !has_prev.contains(c)).collect();
    heads.sort();
    let mut in_chain: std::collections::HashSet<CellId> = std::collections::HashSet::new();
    for head in heads {
        let mut members = vec![head];
        while let Some(&m) = chain_next.get(members.last().unwrap()) {
            members.push(m);
        }
        let k = members.len();
        let start = (0..n.saturating_sub(k - 1))
            .find(|&s| (s..s + k).all(|t| !used[t]) && (s..s + k - 1).all(|t| next_in_chain(dev, sites[t]) == Some(sites[t + 1])));
        let Some(start) = start else { bail!("DSP の鎖（{k} 個）を置く続いたタイルがない（{}）", d.cells[head].name) };
        for (j, &c) in members.iter().enumerate() {
            let s = start + j;
            used[s] = true;
            locked[s] = true;
            d.cells[c].bel = Some((sites[s].0, sites[s].1, bel_of(&d.cells[c].typ).into()));
            placed.push((c, s));
            in_chain.insert(c);
        }
    }
    // MULTALU27X18・MULTADDALU12X12: 1 タイルに 1 個
    for &c in &cells {
        if !matches!(d.cells[c].typ.as_str(), "MULTALU27X18" | "MULTADDALU12X12") || in_chain.contains(&c) {
            continue;
        }
        let s = take(&mut used, &d.cells[c].name)?;
        d.cells[c].bel = Some((sites[s].0, sites[s].1, bel_of(&d.cells[c].typ).into()));
        placed.push((c, s));
    }
    // MULT12X12: CLK・CE・RESET が同じものを 2 個ずつ同じタイルに
    let key = |d: &Design, c: CellId| -> [Option<NetId>; 6] {
        ["CLK0", "CLK1", "CE0", "CE1", "RESET0", "RESET1"].map(|p| d.cells[c].port(p))
    };
    let mut groups: BTreeMap<[Option<NetId>; 6], Vec<CellId>> = BTreeMap::new();
    for &c in &cells {
        if d.cells[c].typ == "MULT12X12" {
            groups.entry(key(d, c)).or_default().push(c);
        }
    }
    for (_, g) in groups {
        for pair in g.chunks(2) {
            let s = take(&mut used, &d.cells[pair[0]].name)?;
            for (i, &c) in pair.iter().enumerate() {
                d.cells[c].bel = Some((sites[s].0, sites[s].1, format!("MULT12X120{i}")));
                placed.push((c, s));
            }
        }
    }
    Ok(DspPlan { sites, cells: placed, cas: vec![(false, false); 2 * n], locked })
}

/// 鎖でつながる次のタイル（nextpnr の `get_dsp_next_in_chain_5a`）: 同じ行の 3 列右。中央（DSP の並びの切れ目）を
/// またぐときは 9 列右（GW5A-25A では 40 列 → 49 列）。
fn next_in_chain(dev: &Device, (x, y): (usize, usize)) -> Option<(usize, usize)> {
    let dsp = |x: usize| x < dev.cols() && dev.tile(x, y).bels.contains_key("MULT12X1200");
    if dsp(x + 3) {
        Some((x + 3, y))
    } else if dsp(x + 9) && !dsp(x + 6) {
        Some((x + 9, y))
    } else {
        None
    }
}

/// 演算子の鎖（CASO → CASI）のつながりを探し、属性 `USE_CASCADE_OUT`・`USE_CASCADE_IN` を書く。前のセル → 後ろのセル。
/// CASI のビットはすべて 1 つのセルの CASO の同じビットか定数 0（つながっていない）でなければならない。
fn find_chains(d: &mut Design, cells: &[CellId]) -> Result<std::collections::HashMap<CellId, CellId>> {
    let gnd = d.gnd;
    let mut caso: std::collections::HashMap<NetId, (CellId, String)> = std::collections::HashMap::new();
    for &c in cells {
        for p in &d.cells[c].ports {
            if p.dir == Dir::Out && p.name.starts_with("CASO") && let Some(n) = p.net {
                caso.insert(n, (c, p.name[4..].to_string()));
            }
        }
    }
    let mut links = std::collections::HashMap::new();
    for &c in cells {
        let mut from: Option<CellId> = None;
        for p in &d.cells[c].ports {
            if p.dir != Dir::In || !p.name.starts_with("CASI") || p.name.starts_with("CASISEL") {
                continue;
            }
            let Some(n) = p.net.filter(|n| *n != gnd) else { continue };
            match caso.get(&n) {
                Some((src, bit)) if *bit == p.name[4..] && from.is_none_or(|f| f == *src) => from = Some(*src),
                _ => bail!("{}: CASI は別の DSP の CASO の同じビットにつなぐ（{}）", d.cells[c].name, p.name),
            }
        }
        if let Some(f) = from {
            let alu = |t: &str| matches!(t, "MULTALU27X18" | "MULTADDALU12X12");
            if !alu(&d.cells[f].typ) || !alu(&d.cells[c].typ) {
                bail!("{}: GW5A の鎖は MULTALU27X18・MULTADDALU12X12 どうしだけ", d.cells[c].name);
            }
            if links.insert(f, c).is_some() {
                bail!("{}: CASO を 2 つの DSP につないでいる", d.cells[f].name);
            }
            d.cells[f].attrs.insert("USE_CASCADE_OUT".into(), json!("1"));
            d.cells[c].attrs.insert("USE_CASCADE_IN".into(), json!("1"));
        }
    }
    Ok(links)
}
