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
//! - MULT27X36 は nextpnr と同じく、鎖（CASO → CASI）でつないだ 2 個の MULTALU27X18 にする（[`split_mult27x36`]）。
//!   下位（属性 `MULT27X36_MAIN`）は B[17:0] と DOUT[17:0]、上位（`MULT27X36_AUX`）は B[35:18] と DOUT[62:18]。
//!   A・D・PSEL・PADDSUB・CLK・CE・RESET とパラメータは両方に
//! - A のシフトの鎖（MULTALU27X18 の SOA → 次の MULTALU27X18 の SIA）も同じく続いたタイルに置く。CASO → CASI と両方を
//!   使うなら、同じ DSP につなぐ（nextpnr の `make_SIA_CAS_chain`）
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
    let big: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && d.cells[c].typ == "MULT27X36").collect();
    let mut pairs = std::collections::HashMap::new();
    for c in big {
        let (l, h) = split_mult27x36(d, c);
        pairs.insert(l, h);
    }
    let cells: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && is_dsp5a(&d.cells[c].typ)).collect();
    if cells.is_empty() {
        return Ok(DspPlan::default());
    }
    for &c in &cells {
        // SOA の追加のレジスタは AREG と同じクロックで動く（AREG を使わないと prim_sim.v でもクロックが入らない）
        let cell = &d.cells[c];
        let p = |k: &str| cell.params.get(k).and_then(|v| v.as_str()).map(|v| v.trim().to_string());
        if p("SOA_PREG_EN").as_deref() == Some("TRUE") && p("AREG_CLK").is_none_or(|v| v == "BYPASS") {
            bail!("{}: SOA_PREG_EN = \"TRUE\" には AREG（AREG_CLK）が要る", cell.name);
        }
    }
    let mut chain_next = find_chains(d, &cells)?;
    for (l, h) in pairs {
        if chain_next.contains_key(&l) || chain_next.values().any(|&x| x == h) {
            bail!("{}: MULT27X36 は鎖にできない", d.cells[l].name);
        }
        chain_next.insert(l, h);
    }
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
    if n == 0 {
        // GW5AT-60B: Apicula の DB に DSP のタイルの種類（D5A）がなく、gowin_pack も DSP のヒューズを持たない
        bail!("{} の DSP は未対応（Apicula の DB に DSP のタイルの種類がない）: {}", dev.family, d.cells[cells[0]].name);
    }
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

/// MULT27X36 を、鎖でつないだ 2 個の MULTALU27X18（下位・上位）にする（nextpnr の `pack_dsp.cc` と同じ）。(下位, 上位)。
fn split_mult27x36(d: &mut Design, c: CellId) -> (CellId, CellId) {
    let name = d.cells[c].name.clone();
    let params = d.cells[c].params.clone();
    let ports = std::mem::take(&mut d.cells[c].ports);
    d.cells[c].dead = true;
    let l = d.add_cell(&format!("{name}_aux$1"), "MULTALU27X18");
    let h = d.add_cell(&format!("{name}_aux$2"), "MULTALU27X18");
    for x in [l, h] {
        d.cells[x].params = params.clone();
    }
    d.cells[l].attrs.insert("MULT27X36_MAIN".into(), json!("1"));
    d.cells[h].attrs.insert("MULT27X36_AUX".into(), json!("1"));
    d.cells[l].attrs.insert("USE_CASCADE_OUT".into(), json!("1"));
    d.cells[h].attrs.insert("USE_CASCADE_IN".into(), json!("1"));
    for p in ports {
        let Some(n) = p.net else { continue };
        let num = |pre: &str| p.name.strip_prefix(pre).and_then(|r| r.parse::<usize>().ok());
        if let Some(i) = num("B") {
            if i < 18 {
                d.connect(l, &format!("B{i}"), p.dir, n);
            } else {
                d.connect(h, &format!("B{}", i - 18), p.dir, n);
            }
        } else if let Some(i) = num("DOUT") {
            if i < 18 {
                d.connect(l, &format!("DOUT{i}"), p.dir, n);
            } else {
                d.connect(h, &format!("DOUT{}", i - 18), p.dir, n);
            }
        } else {
            // A・D・PSEL・PADDSUB・CLK・CE・RESET は両方に
            d.connect(l, &p.name, p.dir, n);
            d.connect(h, &p.name, p.dir, n);
        }
    }
    (l, h)
}

/// 演算子の鎖（CASO → CASI）のつながりを探し、属性 `USE_CASCADE_OUT`・`USE_CASCADE_IN` を書く。前のセル → 後ろのセル。
/// CASI のビットはすべて 1 つのセルの CASO の同じビットか定数 0（つながっていない）でなければならない。
fn find_chains(d: &mut Design, cells: &[CellId]) -> Result<std::collections::HashMap<CellId, CellId>> {
    let gnd = d.gnd;
    let mut links: std::collections::HashMap<CellId, CellId> = std::collections::HashMap::new();
    // (出力, 入力, 鎖にできる種類): 演算子の鎖と、A のシフトの鎖（MULTALU27X18 どうしで 27 ビット）
    let kinds: [(&str, &str, &[&str]); 2] =
        [("CASO", "CASI", &["MULTALU27X18", "MULTADDALU12X12"]), ("SOA", "SIA", &["MULTALU27X18"])];
    for (out, inp, types) in kinds {
        let mut src: std::collections::HashMap<NetId, (CellId, String)> = std::collections::HashMap::new();
        for &c in cells {
            for p in &d.cells[c].ports {
                if p.dir == Dir::Out && p.name.starts_with(out) && let Some(n) = p.net {
                    src.insert(n, (c, p.name[out.len()..].to_string()));
                }
            }
        }
        for &c in cells {
            let mut from: Option<CellId> = None;
            let mut nbits = 0;
            for p in &d.cells[c].ports {
                if p.dir != Dir::In || !p.name.starts_with(inp) || !p.name[inp.len()..].bytes().all(|b| b.is_ascii_digit()) {
                    continue;
                }
                let Some(n) = p.net.filter(|n| *n != gnd) else { continue };
                nbits += 1;
                match src.get(&n) {
                    Some((s, bit)) if *bit == p.name[inp.len()..] && from.is_none_or(|f| f == *s) => from = Some(*s),
                    _ => bail!("{}: {inp} は別の DSP の {out} の同じビットにつなぐ（{}）", d.cells[c].name, p.name),
                }
            }
            let Some(f) = from else { continue };
            if !types.contains(&d.cells[f].typ.as_str()) || !types.contains(&d.cells[c].typ.as_str()) {
                bail!("{}: GW5A の {out} → {inp} の鎖は {} どうしだけ", d.cells[c].name, types.join("・"));
            }
            if out == "SOA" && nbits != 27 {
                bail!("{}: SIA は 27 ビットとも前の DSP の SOA につなぐ（{nbits} ビット）", d.cells[c].name);
            }
            match links.get(&f) {
                Some(&x) if x != c => bail!("{}: 鎖の次の DSP が 2 つある（{} と {}）", d.cells[f].name, d.cells[x].name, d.cells[c].name),
                Some(_) if out == "CASO" => bail!("{}: CASO を 2 つの DSP につないでいる", d.cells[f].name),
                _ => {}
            }
            if links.iter().any(|(&k, &v)| v == c && k != f) {
                bail!("{}: 鎖の前の DSP が 2 つある", d.cells[c].name);
            }
            links.insert(f, c);
            if out == "CASO" {
                d.cells[f].attrs.insert("USE_CASCADE_OUT".into(), json!("1"));
                d.cells[c].attrs.insert("USE_CASCADE_IN".into(), json!("1"));
            }
        }
    }
    Ok(links)
}
