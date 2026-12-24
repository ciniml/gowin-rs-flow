//! GW5A 系の DSP（MULT12X12・MULTALU27X18・MULTADDALU12X12）のパッキングと最初の配置。nextpnr の `pack_dsp.cc` に合わせる。
//!
//! - DSP のタイル（`D5A`）ごとに、MULT12X12 が 2 個（`MULT12X1200`・`MULT12X1201`）か、MULTALU27X18・MULTADDALU12X12 の
//!   どちらか 1 個を置く（大きいほうは 2 個の乗算器を使う）。同じタイルの MULT12X12 は CLK・CE・RESET（各 2 本）が同じネット
//!   （nextpnr の `dsp_valid`）
//! - ポートの名前は nextpnr と同じ（バスは `A3`、MULTADDALU12X12 の `A0[3]` は `A03`）。CLK・CE・RESET はそのまま配線する。
//!   ACCSEL は BEL の ACCSEL0・ACCSEL1 の両方につなぐ（配線の側で扱う）
//! - 演算子の鎖（CASI・SIA → CASO・SOA）と MULT27X36 にはまだ対応しない
//! - タイルの中身を丸ごと入れ替えて動かす配置は GW1N と同じ（[`DspPlan`]）

use std::collections::BTreeMap;

use anyhow::{Result, bail};
use gowin_chipdb::Device;

use crate::design::{CellId, Design, NetId};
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
        // 演算子の鎖: 入力が定数かつながっていないなら外す
        for p in d.cells[c].ports.clone() {
            if p.name.starts_with("CASI") || p.name.starts_with("SIA") {
                if p.net.is_some_and(|n| n != gnd && n != vcc) {
                    bail!("{name}: GW5A の DSP の演算子の鎖（{}）にはまだ対応していない", p.name);
                }
            }
        }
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
    let mut next = 0usize;
    let mut take = |what: &str| -> Result<usize> {
        if next >= sites.len() {
            bail!("DSP のタイルが足りない（{} 個、{what}）", sites.len());
        }
        next += 1;
        Ok(next - 1)
    };
    let mut placed: Vec<(CellId, usize)> = Vec::new();
    // MULTALU27X18・MULTADDALU12X12: 1 タイルに 1 個
    for &c in &cells {
        let bel = match d.cells[c].typ.as_str() {
            "MULTALU27X18" => "MULTALU27X1800",
            "MULTADDALU12X12" => "MULTADDALU12X1200",
            _ => continue,
        };
        let s = take(&d.cells[c].name)?;
        d.cells[c].bel = Some((sites[s].0, sites[s].1, bel.into()));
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
            let s = take(&d.cells[pair[0]].name)?;
            for (i, &c) in pair.iter().enumerate() {
                d.cells[c].bel = Some((sites[s].0, sites[s].1, format!("MULT12X120{i}")));
                placed.push((c, s));
            }
        }
    }
    let n = sites.len();
    Ok(DspPlan { sites, cells: placed, cas: vec![(false, false); 2 * n], locked: vec![false; n] })
}
