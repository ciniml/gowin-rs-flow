//! Yosys JSON（`write_json` / `read_json` の形式）への出力。
//!
//! 語レベルのセルは Yosys の内部セル（`$add` など）に、ターゲットセルはプリミティブ名のまま出す。
//! この JSON は Yosys の `read_json` でも nextpnr でも読める（合成の前後の交換点。doc/architecture.md）。

use std::collections::{BTreeMap, HashMap};

use serde_json::{Map, Value as J, json};

use crate::{CellKind, Design, FlipFlop, Net, Param, PortDir, Value};

/// Yosys JSON の文字列を作る。
pub fn to_string(design: &Design) -> String {
    serde_json::to_string_pretty(&to_json(design)).expect("serialize")
}

pub fn to_json(design: &Design) -> J {
    let mut ids: HashMap<Net, i64> = HashMap::new();
    let mut next = 2i64;
    for (i, c) in design.cells.iter().enumerate() {
        for b in 0..c.output_width(design) as u32 {
            ids.insert(Net::Cell(crate::CellId(i as u32), b), next);
            next += 1;
        }
    }
    let bit = |n: &Net| -> J {
        match n {
            Net::Zero => json!("0"),
            Net::One => json!("1"),
            Net::Undef => json!("x"),
            Net::Cell(..) => json!(ids[n]),
        }
    };
    let bits = |v: &Value| -> J { J::Array(v.iter().map(bit).collect()) };

    let mut ports = Map::new();
    let mut cells = Map::new();
    for (pi, p) in design.ports.iter().enumerate() {
        let dir = match p.dir {
            PortDir::Input => "input",
            PortDir::Output => "output",
            PortDir::Inout => "inout",
        };
        let b = if p.tristate {
            // 3 ステート（IO バッファを入れる前）: $tribuf を通してポートにつなぐ。inout はパッドから読む値と同じビット
            let v = &design.outputs[&pi];
            let y: Vec<J> = match p.cell {
                Some(c) => design.output(c).iter().map(bit).collect(),
                None => (0..p.width).map(|_| { next += 1; json!(next - 1) }).collect(),
            };
            // $tribuf の EN は 1 ビットなので、ビットごとに作る
            for i in 0..p.width {
                cells.insert(
                    format!("$tribuf${}[{i}]", p.name),
                    json!({
                        "hide_name": 1, "type": "$tribuf", "parameters": { "WIDTH": 1 }, "attributes": {},
                        "port_directions": { "A": "input", "EN": "input", "Y": "output" },
                        "connections": { "A": [bit(&v.bit(i))], "EN": [bit(&v.bit(p.width + i))], "Y": [y[i].clone()] },
                    }),
                );
            }
            J::Array(y)
        } else {
            match p.dir {
                PortDir::Input => bits(&design.output(p.cell.expect("input cell"))),
                _ => bits(&design.outputs[&pi]),
            }
        };
        ports.insert(p.name.clone(), json!({ "direction": dir, "bits": b }));
    }

    let mut netnames = Map::new();
    for (name, v) in &design.names {
        // ポートと同じ名前はポートのビットにする（3 ステートの出力ポートの名前は、出す値でなくパッドを指す）
        let b = match ports.get(name) {
            Some(p) => p["bits"].clone(),
            None => bits(v),
        };
        netnames.insert(name.clone(), json!({ "hide_name": 0, "bits": b, "attributes": {} }));
    }

    for (i, c) in design.cells.iter().enumerate() {
        let id = crate::CellId(i as u32);
        let y = design.output(id);
        let mut params: BTreeMap<String, J> = BTreeMap::new();
        let mut conns: Vec<(&str, J, &str)> = Vec::new();
        let unary = |t: &str, a: &Value, yw: usize, params: &mut BTreeMap<String, J>| {
            params.insert("A_SIGNED".into(), json!(0));
            params.insert("A_WIDTH".into(), json!(a.width()));
            params.insert("Y_WIDTH".into(), json!(yw));
            t.to_string()
        };
        let binary = |t: &str, a: &Value, b: &Value, signed: bool, yw: usize, params: &mut BTreeMap<String, J>| {
            params.insert("A_SIGNED".into(), json!(signed as i32));
            params.insert("B_SIGNED".into(), json!(signed as i32));
            params.insert("A_WIDTH".into(), json!(a.width()));
            params.insert("B_WIDTH".into(), json!(b.width()));
            params.insert("Y_WIDTH".into(), json!(yw));
            t.to_string()
        };
        let ty: String = match &c.kind {
            CellKind::Input { .. } => continue,
            CellKind::Buf(a) => {
                conns.push(("A", bits(a), "input"));
                unary("$pos", a, a.width(), &mut params)
            }
            CellKind::Not(a) => {
                conns.push(("A", bits(a), "input"));
                unary("$not", a, a.width(), &mut params)
            }
            CellKind::ReduceAnd(a) | CellKind::ReduceOr(a) | CellKind::ReduceXor(a) => {
                conns.push(("A", bits(a), "input"));
                let t = match &c.kind {
                    CellKind::ReduceAnd(_) => "$reduce_and",
                    CellKind::ReduceOr(_) => "$reduce_or",
                    _ => "$reduce_xor",
                };
                unary(t, a, 1, &mut params)
            }
            CellKind::And(a, b) | CellKind::Or(a, b) | CellKind::Xor(a, b) | CellKind::Add(a, b) | CellKind::Sub(a, b) | CellKind::Mul(a, b) => {
                conns.push(("A", bits(a), "input"));
                conns.push(("B", bits(b), "input"));
                let t = match &c.kind {
                    CellKind::And(..) => "$and",
                    CellKind::Or(..) => "$or",
                    CellKind::Xor(..) => "$xor",
                    CellKind::Add(..) => "$add",
                    CellKind::Mul(..) => "$mul",
                    _ => "$sub",
                };
                binary(t, a, b, false, a.width(), &mut params)
            }
            CellKind::Eq(a, b) => {
                conns.push(("A", bits(a), "input"));
                conns.push(("B", bits(b), "input"));
                binary("$eq", a, b, false, 1, &mut params)
            }
            CellKind::Lt { a, b, signed } => {
                conns.push(("A", bits(a), "input"));
                conns.push(("B", bits(b), "input"));
                binary("$lt", a, b, *signed, 1, &mut params)
            }
            CellKind::Mux { sel, f, t } => {
                params.insert("WIDTH".into(), json!(f.width()));
                conns.push(("A", bits(f), "input"));
                conns.push(("B", bits(t), "input"));
                conns.push(("S", bits(&Value::from(*sel)), "input"));
                "$mux".into()
            }
            CellKind::Dff(ff) => dff(ff, &bits, &mut params, &mut conns),
            CellKind::Mem(m) => {
                mem(m, &y, &bits, &mut params, &mut conns);
                "$mem_v2".into()
            }
            CellKind::Lut { table, inputs } => {
                let k = inputs.len();
                params.insert("WIDTH".into(), json!(k));
                let lut: String = (0..(1usize << k)).rev().map(|i| if (table >> i) & 1 == 1 { '1' } else { '0' }).collect();
                params.insert("LUT".into(), json!(lut));
                conns.push(("A", bits(&Value(inputs.clone())), "input"));
                "$lut".into()
            }
            CellKind::Target { prim, params: ps, inputs, outputs } => {
                for (k, v) in ps {
                    params.insert(k.clone(), param_json(v));
                }
                for (k, v) in inputs {
                    conns.push((k.as_str(), bits(v), "input"));
                }
                let mut off = 0;
                for (k, w) in outputs {
                    // IOBUF の IO（パッド）は inout
                    let d = if k == "IO" && prim.ends_with("IOBUF") { "inout" } else { "output" };
                    conns.push((k.as_str(), bits(&y.slice(off, *w)), d));
                    off += w;
                }
                prim.clone()
            }
        };
        match c.kind {
            CellKind::Target { .. } | CellKind::Mem(_) => {}
            CellKind::Dff(_) => conns.push(("Q", bits(&y), "output")),
            _ => conns.push(("Y", bits(&y), "output")),
        }
        let mut pd = Map::new();
        let mut cn = Map::new();
        for (k, b, d) in conns {
            pd.insert(k.to_string(), json!(d));
            cn.insert(k.to_string(), b);
        }
        let cname = c.name.clone().map(|n| format!("{n}$c{i}")).unwrap_or_else(|| format!("$c{i}"));
        cells.insert(
            cname,
            json!({
                "hide_name": if c.name.is_some() { 0 } else { 1 },
                "type": ty,
                "parameters": params,
                "attributes": {},
                "port_directions": pd,
                "connections": cn,
            }),
        );
        if y.width() > 0 {
            netnames.insert(format!("$c{i}$Y"), json!({ "hide_name": 1, "bits": bits(&y), "attributes": {} }));
        }
    }

    json!({
        "creator": "veryl-gowin",
        "modules": {
            design.top.clone(): {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": ports,
                "cells": cells,
                "netnames": netnames,
            }
        }
    })
}

fn dff<'a>(
    ff: &FlipFlop,
    bits: &dyn Fn(&Value) -> J,
    params: &mut BTreeMap<String, J>,
    conns: &mut Vec<(&'a str, J, &'a str)>,
) -> String {
    params.insert("WIDTH".into(), json!(ff.d.width()));
    params.insert("CLK_POLARITY".into(), json!(ff.posedge as i32));
    conns.push(("CLK", bits(&Value::from(ff.clk)), "input"));
    conns.push(("D", bits(&ff.d), "input"));
    let mut t = String::from("$");
    if let Some(r) = &ff.reset {
        let val: String = r.value.iter().rev().map(|b| if *b { '1' } else { '0' }).collect();
        if r.asynchronous {
            t.push('a');
            params.insert("ARST_POLARITY".into(), json!(r.active_high as i32));
            params.insert("ARST_VALUE".into(), json!(val));
            conns.push(("ARST", bits(&Value::from(r.net)), "input"));
        } else {
            t.push('s');
            params.insert("SRST_POLARITY".into(), json!(r.active_high as i32));
            params.insert("SRST_VALUE".into(), json!(val));
            conns.push(("SRST", bits(&Value::from(r.net)), "input"));
        }
    }
    t.push_str("dff");
    if let Some(ce) = ff.ce {
        t.push('e');
        params.insert("EN_POLARITY".into(), json!(1));
        conns.push(("EN", bits(&Value::from(ce)), "input"));
    }
    t
}

/// ビット列の定数（LSB 先頭）を Yosys の定数の文字列（MSB 先頭）にする。
fn rep(c: &str, n: usize) -> String {
    bitstr(c.repeat(n).chars())
}

/// 幅 0（書き込みポートのない ROM の `WR_*` など）は、Yosys の `write_json` と同じく `"0"`（`""` は文字列と読まれ、
/// Yosys がセルの検査で弾く）。
fn bitstr(b: impl DoubleEndedIterator<Item = char>) -> String {
    let s: String = b.rev().collect();
    if s.is_empty() { "0".into() } else { s }
}

/// メモリを `$mem_v2` にする（Yosys の `kernel/mem.cc` の `Mem::emit` と同じパラメータとポート）。
fn mem<'a>(
    m: &crate::Memory,
    y: &Value,
    bits: &dyn Fn(&Value) -> J,
    params: &mut BTreeMap<String, J>,
    conns: &mut Vec<(&'a str, J, &'a str)>,
) {
    let (nr, nw, ab, w) = (m.reads.len(), m.writes.len(), m.abits(), m.width);
    let cat = |vs: Vec<Value>| -> Value { Value(vs.into_iter().flat_map(|v| v.0).collect()) };
    params.insert("MEMID".into(), json!(format!("\\{}", m.name)));
    params.insert("SIZE".into(), json!(m.depth));
    params.insert("OFFSET".into(), json!(0));
    params.insert("ABITS".into(), json!(ab));
    params.insert("WIDTH".into(), json!(w));
    let init: String = match &m.init {
        Some(b) => bitstr(b.iter().map(|x| if *x { '1' } else { '0' })),
        None => "x".repeat(w * m.depth),
    };
    params.insert("INIT".into(), json!(init));
    params.insert("RD_PORTS".into(), json!(nr));
    params.insert("RD_CLK_ENABLE".into(), json!(bitstr(m.reads.iter().map(|r| if r.clk.is_some() { '1' } else { '0' }))));
    params.insert("RD_CLK_POLARITY".into(), json!(bitstr(m.reads.iter().map(|r| if r.posedge { '1' } else { '0' }))));
    let tr = m.reads.iter().flat_map(|r| {
        m.writes.iter().map(move |wp| if r.clk.is_some() && r.transparent && Some(wp.clk) == r.clk { '1' } else { '0' })
    });
    params.insert("RD_TRANSPARENCY_MASK".into(), json!(bitstr(tr.collect::<Vec<_>>().into_iter())));
    params.insert("RD_COLLISION_X_MASK".into(), json!(rep("0", nr * nw)));
    params.insert("RD_WIDE_CONTINUATION".into(), json!(rep("0", nr)));
    params.insert("RD_CE_OVER_SRST".into(), json!(rep("0", nr)));
    let rv = |asy: bool| -> String {
        let b: Vec<char> = m
            .reads
            .iter()
            .flat_map(|r| match &r.reset {
                Some(x) if x.asynchronous == asy => x.value.iter().map(|b| if *b { '1' } else { '0' }).collect::<Vec<_>>(),
                _ => vec!['x'; w],
            })
            .collect();
        bitstr(b.into_iter())
    };
    params.insert("RD_ARST_VALUE".into(), json!(rv(true)));
    params.insert("RD_SRST_VALUE".into(), json!(rv(false)));
    params.insert("RD_INIT_VALUE".into(), json!(rep("x", nr * w)));
    params.insert("WR_PORTS".into(), json!(nw));
    params.insert("WR_CLK_ENABLE".into(), json!(rep("1", nw)));
    params.insert("WR_CLK_POLARITY".into(), json!(bitstr(m.writes.iter().map(|x| if x.posedge { '1' } else { '0' }))));
    // ポート i はそれより前のポート j より優先（ビット i * nw + j）
    let pr = (0..nw).flat_map(|i| (0..nw).map(move |j| if j < i { '1' } else { '0' }));
    params.insert("WR_PRIORITY_MASK".into(), json!(bitstr(pr.collect::<Vec<_>>().into_iter())));
    params.insert("WR_WIDE_CONTINUATION".into(), json!(rep("0", nw)));
    let rd_clk = Value(m.reads.iter().map(|r| r.clk.unwrap_or(Net::Zero)).collect());
    conns.push(("RD_CLK", bits(&rd_clk), "input"));
    conns.push(("RD_EN", bits(&Value(m.reads.iter().map(|r| r.en).collect())), "input"));
    // リセットは正論理にしてつなぐ（負論理なら Yosys 側に Not がないので、ここでは負論理のリセットを持つポートは作らない前提）
    let rst = |asy: bool| -> Value {
        Value(m.reads.iter().map(|r| match &r.reset { Some(x) if x.asynchronous == asy => x.net, _ => Net::Zero }).collect())
    };
    conns.push(("RD_ARST", bits(&rst(true)), "input"));
    conns.push(("RD_SRST", bits(&rst(false)), "input"));
    conns.push(("RD_ADDR", bits(&cat(m.reads.iter().map(|r| r.addr.resize(ab, false)).collect())), "input"));
    conns.push(("RD_DATA", bits(y), "output"));
    conns.push(("WR_CLK", bits(&Value(m.writes.iter().map(|x| x.clk).collect())), "input"));
    conns.push(("WR_EN", bits(&cat(m.writes.iter().map(|x| x.en.clone()).collect())), "input"));
    conns.push(("WR_ADDR", bits(&cat(m.writes.iter().map(|x| x.addr.resize(ab, false)).collect())), "input"));
    conns.push(("WR_DATA", bits(&cat(m.writes.iter().map(|x| x.data.clone()).collect())), "input"));
}

fn param_json(p: &Param) -> J {
    match p {
        Param::Int(i) => json!(i),
        Param::Bits(b) => json!(b.iter().rev().map(|x| if *x { '1' } else { '0' }).collect::<String>()),
        // 0/1 だけの文字列はビット列と解釈されるので、Yosys と同じく末尾に空白を付ける
        Param::Str(s) if s.chars().all(|c| c == '0' || c == '1') => json!(format!("{s} ")),
        Param::Str(s) => json!(s),
    }
}
