//! nextpnr の配線結果をモデルで検査する。

use std::collections::{HashMap, HashSet};

use anyhow::{Result, anyhow};
use gowin_chipdb::arch::{Arch, NodeId};
use serde_json::Value;

#[derive(Default, Debug)]
pub struct Report {
    pub nets: usize,
    pub pips: usize,
    pub errors: Vec<String>,
}

fn parse_wire(arch: &Arch, s: &str) -> Option<NodeId> {
    let (xy, name) = s.split_once('/')?;
    let xy = xy.strip_prefix('X')?;
    let (x, y) = xy.split_once('Y')?;
    arch.node(x.parse().ok()?, y.parse().ok()?, name)
}

pub fn check_routing(arch: &Arch, json: &Value) -> Result<Report> {
    let m = json["modules"].as_object().and_then(|o| o.values().next()).ok_or_else(|| anyhow!("modules がない"))?;
    let mut rep = Report::default();

    // ビット → 配線の付いたネット名
    let mut bit_net: HashMap<i64, String> = HashMap::new();
    for (name, n) in m["netnames"].as_object().unwrap() {
        let r = n["attributes"]["ROUTING"].as_str().unwrap_or("");
        if r.trim().is_empty() {
            continue;
        }
        for b in n["bits"].as_array().unwrap() {
            if let Some(b) = b.as_i64() {
                bit_net.insert(b, name.clone());
            }
        }
    }

    // ネット → (ドライバ, シンク) のノード
    let mut pins: HashMap<String, (Vec<(String, NodeId)>, Vec<(String, NodeId)>)> = HashMap::new();
    for (cname, c) in m["cells"].as_object().unwrap() {
        let typ = c["type"].as_str().unwrap_or("");
        let Some(bel) = c["attributes"]["NEXTPNR_BEL"].as_str() else { continue };
        let Some((xy, belname)) = bel.split_once('/') else { continue };
        let Some((x, y)) = xy.strip_prefix('X').and_then(|s| s.split_once('Y')) else { continue };
        let (x, y): (usize, usize) = (x.parse()?, y.parse()?);
        let Some(ab) = arch.bel(x, y, belname) else {
            if crate::bel_pin(typ, "I0").is_some() || matches!(typ, "IBUF" | "OBUF" | "TBUF" | "IOBUF") {
                rep.errors.push(format!("BEL {bel}（{cname}）がモデルにない"));
            }
            continue;
        };
        for (port, bits) in c["connections"].as_object().unwrap() {
            let bits = bits.as_array().unwrap();
            let out = c["port_directions"][port].as_str() == Some("output");
            for (i, b) in bits.iter().enumerate() {
                let pname = crate::port_bit_name(port, bits.len(), i);
                let Some(pin) = crate::bel_pin(typ, &pname) else { continue };
                let Some(b) = b.as_i64() else { continue };
                let Some(net) = bit_net.get(&b) else { continue };
                let Some(node) = ab.pin(pin) else {
                    if !out {
                        rep.errors.push(format!("{bel} にピン {pin} がない"));
                    }
                    continue;
                };
                let e = pins.entry(net.clone()).or_default();
                if out { e.0.push((format!("{cname}.{pname}"), node)) } else { e.1.push((format!("{cname}.{pname}"), node)) }
            }
        }
    }

    for (name, n) in m["netnames"].as_object().unwrap() {
        let r = n["attributes"]["ROUTING"].as_str().unwrap_or("");
        if r.trim().is_empty() {
            continue;
        }
        rep.nets += 1;
        let parts: Vec<&str> = r.split(';').collect();
        let mut nodes = HashSet::new();
        let mut entries = Vec::new();
        for t in parts.chunks(3) {
            if t.len() < 2 {
                continue;
            }
            let Some(node) = parse_wire(arch, t[0]) else {
                rep.errors.push(format!("{name}: ワイヤ {} がモデルにない", t[0]));
                continue;
            };
            nodes.insert(node);
            entries.push((t[0], t[1], node));
        }
        // 1 つのノードに入る PIP は 1 つまで（2 つあるとマルチプレクサのフューズが混ざる）
        let mut driven: HashMap<NodeId, &str> = HashMap::new();
        for (w, pip, node) in &entries {
            if pip.is_empty() {
                continue;
            }
            if let Some(prev) = driven.insert(*node, pip) {
                rep.errors.push(format!("{name}: ワイヤ {w} に PIP が 2 つ入る（{prev} と {pip}）"));
            }
            rep.pips += 1;
            let mut it = pip.splitn(3, '/');
            let (xy, dest, src) = (it.next().unwrap_or(""), it.next().unwrap_or(""), it.next().unwrap_or(""));
            let Some((x, y)) = xy.strip_prefix('X').and_then(|s| s.split_once('Y')) else {
                rep.errors.push(format!("{name}: PIP の形式 {pip}"));
                continue;
            };
            let (x, y): (u16, u16) = (x.parse()?, y.parse()?);
            let key = (arch.strs.get(src), arch.strs.get(dest));
            let pid = match key {
                (Some(s), Some(d)) => arch.find_pip(x, y, s, d),
                _ => None,
            };
            let Some(pid) = pid else {
                rep.errors.push(format!("{name}: PIP {pip} がモデルにない"));
                continue;
            };
            let p = &arch.pips[pid as usize];
            if p.to != *node {
                rep.errors.push(format!("{name}: PIP {pip} の行き先 {} がワイヤ {w} と違う", arch.node_name(p.to)));
            }
            if !nodes.contains(&p.from) {
                rep.errors.push(format!("{name}: PIP {pip} の元 {} が配線に含まれない", arch.node_name(p.from)));
            }
        }
        if let Some((drv, snk)) = pins.get(name) {
            for (pn, node) in drv.iter().chain(snk) {
                if !nodes.contains(node) {
                    rep.errors.push(format!("{name}: ピン {pn}（{}）が配線に含まれない", arch.node_name(*node)));
                }
            }
        }
    }
    Ok(rep)
}
