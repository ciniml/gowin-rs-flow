//! トップのポートに IO バッファ（IBUF・OBUF・TBUF・IOBUF）を入れる。
//!
//! 3 ステートのポート（`wir::Port::tristate`）は、inout なら IOBUF、出力なら TBUF にする。
//! 出力の許可は Gowin のプリミティブでは負論理（OEN = 0 で出す）なので反転してつなぐ。

use std::collections::{BTreeMap, HashMap};

use wir::{CellKind, Design, Net, PortDir, Value};

use crate::prim;

pub fn insert_io_buffers(d: &mut Design) {
    // 入力: ポートのネット → IBUF.O に付け替える
    let mut map: HashMap<Net, Net> = HashMap::new();
    let mut ibufs = Vec::new();
    let mut pads: Vec<(usize, Value)> = Vec::new();
    for p in 0..d.ports.len() {
        if d.ports[p].tristate {
            // 出す値・出力の許可 → IOBUF（inout）・TBUF（出力）。パッドのネットはポートの値にする
            let w = d.ports[p].width;
            let v = d.outputs[&p].clone();
            let read = d.ports[p].cell.map(|c| d.output(c));
            let mut pad = Vec::new();
            for i in 0..w {
                let oen = d.add_value(CellKind::Not(Value::from(v.bit(w + i)))).bit(0);
                let inputs = vec![("I".to_string(), Value::from(v.bit(i))), ("OEN".to_string(), Value::from(oen))];
                if let Some(read) = &read {
                    let c = d.add_value(CellKind::Target {
                        prim: "IOBUF".into(),
                        params: BTreeMap::new(),
                        inputs,
                        outputs: vec![("O".into(), 1), ("IO".into(), 1)],
                    });
                    map.insert(read.bit(i), c.bit(0));
                    pad.push(c.bit(1));
                } else if v.bit(w + i) == Net::One {
                    // いつも出すビットは OBUF
                    pad.push(prim::add1(d, "OBUF", BTreeMap::new(), vec![("I", v.bit(i))], "O"));
                } else {
                    let c = d.add_value(CellKind::Target { prim: "TBUF".into(), params: BTreeMap::new(), inputs, outputs: vec![("O".into(), 1)] });
                    pad.push(c.bit(0));
                }
            }
            pads.push((p, Value(pad)));
            continue;
        }
        if d.ports[p].dir != PortDir::Input {
            continue;
        }
        let cell = d.ports[p].cell.expect("input cell");
        for n in d.output(cell).iter() {
            let o = prim::add1(d, "IBUF", BTreeMap::new(), vec![("I", *n)], "O");
            map.insert(*n, o);
            ibufs.push(o);
        }
    }
    // 付け替え（IBUF 自身の入力は除く）
    let ibuf_cells: std::collections::HashSet<_> =
        ibufs.iter().filter_map(|n| if let Net::Cell(c, _) = n { Some(*c) } else { None }).collect();
    for (i, c) in d.cells.iter_mut().enumerate() {
        if ibuf_cells.contains(&wir::CellId(i as u32)) {
            continue;
        }
        c.kind.map_inputs(|n| *map.get(&n).unwrap_or(&n));
    }
    for v in d.outputs.values_mut() {
        v.0.iter_mut().for_each(|n| *n = *map.get(n).unwrap_or(n));
    }
    for v in d.names.values_mut() {
        v.0.iter_mut().for_each(|n| *n = *map.get(n).unwrap_or(n));
    }

    // 3 ステートのポートは、パッドのネットをポートの値にする（付け替えのあと。パッドのネットは付け替えない）
    for (p, pad) in pads {
        d.ports[p].tristate = false;
        d.outputs.insert(p, pad);
    }
    // 出力: 値 → OBUF.I、ポートは OBUF.O
    let outs: Vec<(usize, Value)> =
        d.outputs.iter().filter(|(k, _)| d.ports[**k].dir == PortDir::Output && !is_buffered(d, **k)).map(|(k, v)| (*k, v.clone())).collect();
    for (p, v) in outs {
        let mut nv = Vec::new();
        for n in v.iter() {
            nv.push(prim::add1(d, "OBUF", BTreeMap::new(), vec![("I", *n)], "O"));
        }
        d.outputs.insert(p, Value(nv));
    }
    let _ = CellKind::Input { port: 0 };
}

/// 差動のバッファ（ELVDS_OBUF・TLVDS_OBUF・ELVDS_IBUF・TLVDS_IBUF・ELVDS_IOBUF・TLVDS_IOBUF）を、IO バッファを入れたあとの P・N の OBUF・IBUF に
/// まとめる（nextpnr と同じくパラメータ DIFF_TYPE と DIFF = P / N）。差動のバッファはトップのポートに直接つながっていること。
/// N 側の OBUF は入力をつながず、N 側の IBUF の出力は使わない。
pub fn merge_diff_buffers(d: &mut Design) -> Result<(), String> {
    use wir::Param;
    // ネット → それを入力にするセル（ポート名）
    let mut users: HashMap<Net, Vec<(usize, String)>> = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        if let CellKind::Target { inputs, .. } = &c.kind {
            for (k, v) in inputs {
                for n in v.iter() {
                    users.entry(*n).or_default().push((i, k.clone()));
                }
            }
        }
    }
    let used_by_output: std::collections::HashSet<Net> = d.outputs.values().flat_map(|v| v.iter().copied()).collect();
    let mut repl: HashMap<Net, Net> = HashMap::new();
    for c in 0..d.cells.len() {
        let CellKind::Target { prim, inputs, outputs, .. } = d.cells[c].kind.clone() else { continue };
        if !matches!(prim.as_str(), "ELVDS_OBUF" | "TLVDS_OBUF" | "ELVDS_IBUF" | "TLVDS_IBUF" | "ELVDS_IOBUF" | "TLVDS_IOBUF") {
            continue;
        }
        let name = d.cells[c].name.clone().unwrap_or_else(|| format!("${c}"));
        // DIFF_ID は P・N の組の目印（配置で N 側のピンを決めるのに使い、外す）
        let diff = |pn: &str| {
            BTreeMap::from([
                ("DIFF_TYPE".to_string(), Param::Str(prim.clone())),
                ("DIFF".to_string(), Param::Str(pn.into())),
                ("DIFF_ID".to_string(), Param::Int(c as i64)),
            ])
        };
        let one = |port: &str| -> Result<Net, String> {
            let v = inputs.iter().find(|(k, _)| k == port).map(|(_, v)| v.clone()).ok_or(format!("{name}: {port} がない"))?;
            if v.width() != 1 {
                return Err(format!("{name}: {port} の幅が 1 でない"));
            }
            Ok(v.bit(0))
        };
        // 出力のネット（ポート名 → ネット）
        let mut off = 0u32;
        let mut outs = HashMap::new();
        for (k, w) in &outputs {
            outs.insert(k.clone(), Net::Cell(wir::CellId(c as u32), off));
            off += *w as u32;
        }
        if prim.ends_with("IOBUF") {
            // IO・IOB ← P・N の IOBUF の O（フロントエンドがパッドから読む値をつなぎ、パッドを I・OEN の 3 ステートにした）。
            // P 側の IOBUF に I・OEN をじかにつなぎ、N 側の IOBUF は入力をつながない（nextpnr と同じ）
            let (i, oen) = (one("I")?, one("OEN")?);
            for (port, pn) in [("IO", "P"), ("IOB", "N")] {
                let n = one(port)?;
                let iob = match n {
                    Net::Cell(u, 0) if prim_of(d, u.index()) == Some("IOBUF") => u.index(),
                    _ => return Err(format!("{name} の {port} はトップの inout ポートに直接つなぐ")),
                };
                if pn == "N" && users.get(&n).map(|v| v.len()) != Some(1) {
                    return Err(format!("{name} の {port} のポートをほかでも使っている"));
                }
                if let CellKind::Target { params, inputs, .. } = &mut d.cells[iob].kind {
                    *params = diff(pn);
                    if pn == "P" {
                        *inputs = vec![("I".into(), Value::from(i)), ("OEN".into(), Value::from(oen))];
                    } else {
                        inputs.clear();
                    }
                }
                if pn == "P" {
                    repl.insert(outs["O"], n);
                }
            }
        } else if prim.ends_with("OBUF") {
            // O・OB → それぞれただ 1 つの OBUF（IO バッファを入れたもの）の I
            for (port, pn) in [("O", "P"), ("OB", "N")] {
                let n = outs[port];
                let us = users.get(&n).cloned().unwrap_or_default();
                let ob = match us.as_slice() {
                    [(u, k)] if k == "I" && prim_of(d, *u) == Some("OBUF") && !used_by_output.contains(&n) => *u,
                    _ => return Err(format!("{name} の {port} はトップの出力ポートに直接つなぐ")),
                };
                let i = one("I")?;
                if let CellKind::Target { params, inputs, .. } = &mut d.cells[ob].kind {
                    *params = diff(pn);
                    if pn == "P" {
                        inputs[0].1 = Value::from(i);
                    } else {
                        inputs.clear();
                    }
                }
            }
        } else {
            // I・IB ← それぞれ IBUF（IO バッファを入れたもの）の O
            for (port, pn) in [("I", "P"), ("IB", "N")] {
                let n = one(port)?;
                let ib = match n {
                    Net::Cell(u, _) if prim_of(d, u.index()) == Some("IBUF") => u.index(),
                    _ => return Err(format!("{name} の {port} はトップの入力ポートから直接つなぐ")),
                };
                if users.get(&n).map(|v| v.len()) != Some(1) {
                    return Err(format!("{name} の {port} のポートをほかでも使っている"));
                }
                if let CellKind::Target { params, .. } = &mut d.cells[ib].kind {
                    *params = diff(pn);
                }
                if pn == "P" {
                    repl.insert(outs["O"], n);
                }
            }
        }
    }
    if !repl.is_empty() {
        for c in d.cells.iter_mut() {
            c.kind.map_inputs(|n| *repl.get(&n).unwrap_or(&n));
        }
        for v in d.outputs.values_mut() {
            v.0.iter_mut().for_each(|n| *n = *repl.get(n).unwrap_or(n));
        }
        for v in d.names.values_mut() {
            v.0.iter_mut().for_each(|n| *n = *repl.get(n).unwrap_or(n));
        }
    }
    Ok(())
}

/// 3 ステートで IO バッファを入れた出力ポートか（ポートの値が TBUF・OBUF の出力）。
fn is_buffered(d: &Design, p: usize) -> bool {
    d.outputs[&p].iter().any(|n| matches!(n, Net::Cell(c, _) if matches!(prim_of(d, c.index()), Some("TBUF" | "OBUF"))))
}

fn prim_of(d: &Design, c: usize) -> Option<&str> {
    match &d.cells[c].kind {
        CellKind::Target { prim, .. } => Some(prim.as_str()),
        _ => None,
    }
}
