//! FF を Gowin の DFF 系プリミティブに割り当てる（1 ビットずつ）。
//!
//! | リセット | CE なし | CE あり |
//! |---|---|---|
//! | なし | DFF | DFFE |
//! | 非同期・値 0 | DFFC (CLEAR) | DFFCE |
//! | 非同期・値 1 | DFFP (PRESET) | DFFPE |
//! | 同期・値 0 | DFFR (RESET) | DFFRE |
//! | 同期・値 1 | DFFS (SET) | DFFSE |
//!
//! 立ち下がりエッジは `DFFN…`。リセット・CE はプリミティブ側が正論理なので、負論理なら Not を挟む
//! （Not は後の LUT マップで LUT1 などに吸収される）。
//!
//! GW5A（`gw5a`）では、Yosys の `synth_gowin -family gw5a` と同じく DFF・DFFN と、立ち上がりエッジの DFFRE・DFFSE・
//! DFFCE・DFFPE だけを使う（Gowin の UG303 では GW5A の FF はこの 4 種類。公式ツールの出力には DFF もある）。
//! CE のない FF は CE を 1 に、リセットのない CE つきの FF は RESET を 0 にした DFFRE にする。立ち下がりエッジで
//! CE かリセットのある FF は、Yosys の dfflegalize と同じくクロックを Not で反転する。

use std::collections::{BTreeMap, HashMap};

use wir::{CellId, CellKind, Design, Net, Param};

pub fn map_flipflops(d: &mut Design, gw5a: bool) {
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for i in 0..d.cells.len() {
        let CellKind::Dff(ff) = d.cells[i].kind.clone() else { continue };
        let name = d.cells[i].name.clone();
        let (sr_port, rst_net, vals) = match &ff.reset {
            None => (None, Net::Zero, vec![false; ff.d.width()]),
            Some(r) => {
                let net = if r.active_high { r.net } else { d.add_value(CellKind::Not(r.net.into())).bit(0) };
                (Some(r.asynchronous), net, r.value.clone())
            }
        };
        // GW5A: CE かリセットのある FF は、立ち上がりエッジの CE つきの FF にする
        let full = gw5a && (ff.ce.is_some() || sr_port.is_some());
        let (sr_port, rst_net) = if full && sr_port.is_none() { (Some(false), Net::Zero) } else { (sr_port, rst_net) };
        let ce = if full { Some(ff.ce.unwrap_or(Net::One)) } else { ff.ce };
        let (clk, posedge) =
            if full && !ff.posedge { (d.add_value(CellKind::Not(ff.clk.into())).bit(0), true) } else { (ff.clk, ff.posedge) };
        for b in 0..ff.d.width() {
            let v = vals[b];
            let (base, port) = match sr_port {
                None => ("DFF", None),
                Some(true) => if v { ("DFFP", Some("PRESET")) } else { ("DFFC", Some("CLEAR")) },
                Some(false) => if v { ("DFFS", Some("SET")) } else { ("DFFR", Some("RESET")) },
            };
            let mut prim = String::from(base);
            if !posedge {
                prim.insert(3, 'N');
            }
            if ce.is_some() {
                prim.push('E');
            }
            let mut inputs = vec![("CLK".to_string(), wir::Value::from(clk)), ("D".into(), ff.d.bit(b).into())];
            if let Some(ce) = ce {
                inputs.push(("CE".into(), ce.into()));
            }
            if let Some(p) = port {
                inputs.push((p.into(), rst_net.into()));
            }
            let mut params = BTreeMap::new();
            if v {
                params.insert("INIT".into(), Param::Bits(vec![true]));
            }
            let q = d.add_value(CellKind::Target { prim, params, inputs, outputs: vec![("Q".into(), 1)] });
            if let Some(n) = &name {
                let c = match q.bit(0) {
                    Net::Cell(c, _) => c,
                    _ => unreachable!(),
                };
                d.cells[c.index()].name = Some(format!("{n}[{b}]"));
            }
            replace.insert(Net::Cell(CellId(i as u32), b as u32), q.bit(0));
        }
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
}
