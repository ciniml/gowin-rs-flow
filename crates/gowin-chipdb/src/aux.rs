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
