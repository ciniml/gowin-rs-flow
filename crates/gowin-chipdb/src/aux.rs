//! Apicula の DB にない部分を補う、本ツールの補助データ。
//!
//! - GW5AT-60B の HCLK と CLKDIV（`data/gw5at60b_hclk.json`、`scripts/gw5at60b_hclk.py` で作る）。HCLK のブロックの
//!   PIP（`hclk_pips`）、HCLK の線のノード、CLKDIV の BEL、IO ロジックがどの HCLK を使うか（`io2hclk`）。
//!   ベンダーの fse の HCLK の表と、ベンダーのビットストリームとの差分で測った値から作る。
//! - GW5AT-60B の SerDes の GTR12_QUADA・GTR12_UPARA のピン（`data/gw5at60b_gtr.json`、`scripts/gw5at60b_gtr.py` で作る）。
//!   ベンダーのツールに、ポートのビットごとに 0・1 を割り振った試験の回路を通し、配線をたどって測った値。
//! - GW5AT-60B の GW_JTAG（`data/gw5at60b_jtag.json`、`scripts/gw5at60b_jtag.py` で作る）。ワイヤはベンダーの dat の
//!   `JtagIns`・`JtagOuts`、タイルとパッドの IO のビットはベンダーのビットストリームから測った値。

use crate::{Clkdiv5a, Device, Gtr, Jtag};
use anyhow::{Result, anyhow};
use serde_json::Value;
use std::collections::HashMap;

const GW5AT60B_HCLK: &str = include_str!("../data/gw5at60b_hclk.json");
const GW5AT60B_GTR: &str = include_str!("../data/gw5at60b_gtr.json");
const GW5AT60B_JTAG: &str = include_str!("../data/gw5at60b_jtag.json");

fn u(v: &Value) -> Result<u32> {
    v.as_u64().map(|x| x as u32).ok_or_else(|| anyhow!("数でない: {v}"))
}
fn s(v: &Value) -> Result<String> {
    v.as_str().map(|x| x.to_string()).ok_or_else(|| anyhow!("文字列でない: {v}"))
}
fn a(v: &Value) -> Result<&Vec<Value>> {
    v.as_array().ok_or_else(|| anyhow!("配列でない"))
}
fn o(v: &Value) -> Result<&serde_json::Map<String, Value>> {
    v.as_object().ok_or_else(|| anyhow!("辞書でない"))
}

pub fn merge_gw5at60b_hclk(dev: &mut Device) -> Result<()> {
    let top: Value = serde_json::from_str(GW5AT60B_HCLK)?;
    for e in a(&top["hclk_pips"])? {
        let e = a(e)?;
        let t = dev.hclk_pips.entry((u(&e[0])?, u(&e[1])?)).or_default();
        for (dst, srcs) in o(&e[2])? {
            let m = t.entry(dst.clone()).or_default();
            for (src, fz) in o(srcs)? {
                let fz = a(fz)?
                    .iter()
                    .map(|c| {
                        let c = a(c)?;
                        Ok((u(&c[0])? as u16, u(&c[1])? as u16))
                    })
                    .collect::<Result<Vec<_>>>()?;
                m.insert(src.clone(), fz);
            }
        }
    }
    let mut idx: HashMap<String, usize> = dev.nodes.iter().enumerate().map(|(i, (n, _))| (n.clone(), i)).collect();
    for (name, ws) in o(&top["nodes"])? {
        let ws = a(ws)?
            .iter()
            .map(|w| {
                let w = a(w)?;
                Ok((u(&w[0])?, u(&w[1])?, s(&w[2])?))
            })
            .collect::<Result<Vec<_>>>()?;
        match idx.get(name) {
            Some(&i) => {
                let v = &mut dev.nodes[i].1;
                for w in ws {
                    if !v.contains(&w) {
                        v.push(w);
                    }
                }
            }
            None => {
                idx.insert(name.clone(), dev.nodes.len());
                dev.nodes.push((name.clone(), ws));
            }
        }
    }
    for c in a(&top["clkdiv"])? {
        let mut pins: Vec<(String, String)> = o(&c["pins"])?.iter().map(|(k, v)| Ok((k.clone(), s(v)?))).collect::<Result<_>>()?;
        pins.sort();
        dev.clkdiv5a.push(Clkdiv5a { row: u(&c["row"])?, col: u(&c["col"])?, hclk: u(&c["hclk"])? as u8, idx: u(&c["idx"])? as u8, pins });
    }
    dev.clkdiv5a.sort_by_key(|c| (c.row, c.col, c.idx));
    for c in top.get("clkdiv2").map(a).transpose()?.into_iter().flatten() {
        let mut pins: Vec<(String, String)> = o(&c["pins"])?.iter().map(|(k, v)| Ok((k.clone(), s(v)?))).collect::<Result<_>>()?;
        pins.sort();
        dev.clkdiv2_5a.push(Clkdiv5a { row: u(&c["row"])?, col: u(&c["col"])?, hclk: u(&c["hclk"])? as u8, idx: u(&c["idx"])? as u8, pins });
    }
    dev.clkdiv2_5a.sort_by_key(|c| (c.row, c.col, c.idx));
    for e in a(&top["io2hclk"])? {
        let e = a(e)?;
        dev.io2hclk.insert((u(&e[0])?, u(&e[1])?), u(&e[2])? as u8);
    }
    Ok(())
}

/// SerDes の GTR12 のセルを足す。
pub fn merge_gw5at60b_gtr(dev: &mut Device) -> Result<()> {
    let top: Value = serde_json::from_str(GW5AT60B_GTR)?;
    let pins = |v: &Value| -> Result<Vec<(String, (u32, u32, String))>> {
        o(v)?
            .iter()
            .map(|(k, w)| {
                let w = a(w)?;
                Ok((k.clone(), (u(&w[0])?, u(&w[1])?, s(&w[2])?)))
            })
            .collect()
    };
    for c in a(&top["cells"])? {
        dev.gtr.push(Gtr {
            typ: s(&c["type"])?,
            row: u(&c["row"])?,
            col: u(&c["col"])?,
            inputs: pins(&c["inputs"])?,
            outputs: pins(&c["outputs"])?,
            internal: a(&c["internal"])?.iter().map(s).collect::<Result<_>>()?,
        });
    }
    Ok(())
}

/// GW_JTAG のセル。
pub fn gw5at60b_jtag() -> Result<Jtag> {
    let top: Value = serde_json::from_str(GW5AT60B_JTAG)?;
    let pins = |v: &Value| -> Result<Vec<(String, (u32, u32, String))>> {
        let mut v: Vec<_> = o(v)?
            .iter()
            .map(|(k, w)| {
                let w = a(w)?;
                Ok((k.clone(), (u(&w[0])?, u(&w[1])?, s(&w[2])?)))
            })
            .collect::<Result<_>>()?;
        v.sort();
        Ok(v)
    };
    let cfg = a(&top["cfg"])?;
    let pad_bits = a(&top["pad_bits"])?
        .iter()
        .map(|b| {
            let b = a(b)?;
            Ok((u(&b[0])?, u(&b[1])?, u(&b[2])?, u(&b[3])?, u(&b[4])? as u8))
        })
        .collect::<Result<_>>()?;
    Ok(Jtag {
        row: u(&top["row"])?,
        col: u(&top["col"])?,
        inputs: pins(&top["inputs"])?,
        outputs: pins(&top["outputs"])?,
        pads: Vec::new(),
        taps: pins(&top["taps"])?,
        cfg: (u(&cfg[0])?, u(&cfg[1])?),
        pad_bits,
    })
}

/// GW5AT-60B の左下の角のタイル（IOB1A・IOB1B、ttyp 48）に IO ロジックの BEL を足す。Apicula には IOLOGICA・IOLOGICB の
/// ヒューズの表はあるが BEL がない。ベンダーのツールで DDR3 の DQ の形（OSER8・IOBUF・IODELAY・IDES8）を置くと、入力の
/// ワイヤがほかの下の辺の IO のタイル（ttyp 247）と同じだったので、その BEL のピンと、B のピンの別名（`IOLOGIC*` →
/// 隣のタイルのワイヤ）のノードを写す。
pub fn add_gw5at60b_corner_iologic(dev: &mut Device) {
    let (rows, cols) = (dev.rows(), dev.cols());
    let (r, c) = (rows - 1, 0usize);
    let corner = dev.ttyp(c, r);
    // 写し元: 同じ行の、IO ロジックの BEL のある最初の IO のタイル
    let Some(sx) = (1..cols).find(|&x| dev.tile(x, r).bels.get("IOLOGICA").is_some_and(|b| !b.portmap.is_empty())) else { return };
    if dev.tile(c, r).bels.contains_key("IOLOGICA") || dev.tile(c, r).bels.get("IOBB").and_then(|b| b.fuse_cell_offset) != Some((0, 1)) {
        return;
    }
    let src = dev.ttyp(sx, r);
    let copies: Vec<(String, HashMap<String, String>)> =
        ["IOLOGICA", "IOLOGICB"].iter().filter_map(|n| Some((n.to_string(), dev.tiles.get(&src)?.bels.get(*n)?.portmap.clone()))).collect();
    let Some(t) = dev.tiles.get_mut(&corner) else { return };
    for (n, portmap) in copies {
        t.bels.insert(n, crate::Bel { portmap, ..Default::default() });
    }
    // B のピンの別名: 写し元の (r, sx, IOLOGICw) と (r, sx + 1, w) のノード → (r, 0, IOLOGICw) を (r, 1, w) のノードに入れる
    let (r32, sx32) = (r as u32, sx as u32);
    let aliases: Vec<String> = dev
        .nodes
        .iter()
        .flat_map(|(_, ws)| {
            ws.iter()
                .filter(|w| w.0 == r32 && w.1 == sx32 && w.2.starts_with("IOLOGIC"))
                .filter(|w| ws.iter().any(|v| v.0 == r32 && v.1 == sx32 + 1 && Some(v.2.as_str()) == w.2.strip_prefix("IOLOGIC")))
                .map(|w| w.2.clone())
                .collect::<Vec<_>>()
        })
        .collect();
    for a in aliases {
        let w = a.strip_prefix("IOLOGIC").unwrap_or(&a).to_string();
        let own = (r32, 1u32, w.clone());
        let me = (r32, 0u32, a.clone());
        match dev.nodes.iter_mut().find(|(_, ws)| ws.contains(&own)) {
            Some((_, ws)) => {
                if !ws.contains(&me) {
                    ws.push(me);
                }
            }
            None => dev.nodes.push((format!("X{r}Y1/{w}"), vec![own, me])),
        }
    }
}

const GW5AT60B_PLL: &str = include_str!("../data/gw5at60b_pll.json");

/// GW5AT-60B の、Apicula にない 5 つの PLLA（`data/gw5at60b_pll.json`、`scripts/gw5at60b_pll.py` で作る）と、公式ツールの
/// PLL の場所の名前を足す。ポートのワイヤがほかのタイルにあれば、PLL のタイルに別名 `PLLA{ポート}{ワイヤ}` を作ってノードでつなぐ
/// （Apicula の `fse_create_slot_plls` と同じ。出力も同じで、本ツールは PLL の出力を一般配線から出す）。
pub fn merge_gw5at60b_pll(dev: &mut Device) -> Result<()> {
    let top: Value = serde_json::from_str(GW5AT60B_PLL)?;
    for (n, rc) in o(&top["names"])? {
        let rc = a(rc)?;
        dev.plla_names.insert(n.clone(), (u(&rc[0])?, u(&rc[1])?));
    }
    for site in a(&top["sites"])? {
        let (row, col, slot) = (u(&site["row"])?, u(&site["col"])?, u(&site["slot"])? as u8);
        if dev.plla.iter().any(|p| (p.row, p.col) == (row, col)) {
            continue;
        }
        let mut ports = |key: &str| -> Result<Vec<(String, String)>> {
            let mut v = Vec::new();
            for (p, w) in o(&site[key])? {
                let w = a(w)?;
                let (wr, wc, wire) = (u(&w[0])?, u(&w[1])?, s(&w[2])?);
                if (wr, wc) == (row, col) {
                    v.push((p.clone(), wire));
                } else {
                    let alias = format!("PLLA{p}{wire}");
                    dev.nodes.push((format!("X{col}Y{row}/{alias}"), vec![(row, col, alias.clone()), (wr, wc, wire)]));
                    v.push((p.clone(), alias));
                }
            }
            v.sort();
            Ok(v)
        };
        let inputs = ports("inputs")?;
        let outputs = ports("outputs")?;
        dev.pll_slots.insert((row, col), slot);
        dev.plla.push(crate::Plla { row, col, inputs, outputs, aux: true });
    }
    dev.plla.sort_by_key(|p| (p.row, p.col));
    Ok(())
}
