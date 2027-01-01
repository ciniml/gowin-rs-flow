//! パッキング・配置用のネットリスト（1 ビットのネット）。Yosys 形式の JSON から読み、配置済みの JSON に書く。

use std::collections::{BTreeMap, HashMap};

use anyhow::{Result, anyhow, bail};
use serde_json::{Map, Value, json};

pub type CellId = usize;
pub type NetId = usize;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dir {
    In,
    Out,
}

#[derive(Clone, Debug)]
pub struct Port {
    pub name: String,
    pub dir: Dir,
    pub net: Option<NetId>,
}

#[derive(Clone, Debug)]
pub struct Cell {
    pub name: String,
    pub typ: String,
    pub params: Map<String, Value>,
    pub attrs: Map<String, Value>,
    pub ports: Vec<Port>,
    /// 配置先の BEL（x, y, BEL 名）。
    pub bel: Option<(usize, usize, String)>,
    /// 削除済み。
    pub dead: bool,
}

impl Cell {
    pub fn port(&self, name: &str) -> Option<NetId> {
        self.ports.iter().find(|p| p.name == name).and_then(|p| p.net)
    }
}

#[derive(Clone, Debug, Default)]
pub struct Net {
    pub name: String,
    /// 上位ポートのビット（名前, ビット）。
    pub top_port: Option<(String, usize)>,
}

#[derive(Default)]
pub struct Design {
    pub top: String,
    pub cells: Vec<Cell>,
    pub nets: Vec<Net>,
    /// 上位ポート: 名前 → (方向, ビットごとのネット)。
    pub ports: BTreeMap<String, (Dir, Vec<NetId>)>,
    pub vcc: NetId,
    pub gnd: NetId,
}

impl Design {
    pub fn add_net(&mut self, name: &str) -> NetId {
        self.nets.push(Net { name: name.to_string(), top_port: None });
        self.nets.len() - 1
    }

    pub fn add_cell(&mut self, name: &str, typ: &str) -> CellId {
        self.cells.push(Cell {
            name: name.to_string(),
            typ: typ.to_string(),
            params: Map::new(),
            attrs: Map::new(),
            ports: Vec::new(),
            bel: None,
            dead: false,
        });
        self.cells.len() - 1
    }

    pub fn connect(&mut self, c: CellId, port: &str, dir: Dir, net: NetId) {
        let cell = &mut self.cells[c];
        if let Some(p) = cell.ports.iter_mut().find(|p| p.name == port) {
            p.net = Some(net);
            p.dir = dir;
        } else {
            cell.ports.push(Port { name: port.to_string(), dir, net: Some(net) });
        }
    }

    /// ネット → (ドライバ, 利用者) の表。
    pub fn net_users(&self) -> (Vec<Option<(CellId, String)>>, Vec<Vec<(CellId, String)>>) {
        let mut drv = vec![None; self.nets.len()];
        let mut users = vec![Vec::new(); self.nets.len()];
        for (i, c) in self.cells.iter().enumerate() {
            if c.dead {
                continue;
            }
            for p in &c.ports {
                let Some(n) = p.net else { continue };
                match p.dir {
                    Dir::Out => drv[n] = Some((i, p.name.clone())),
                    Dir::In => users[n].push((i, p.name.clone())),
                }
            }
        }
        (drv, users)
    }

    /// Yosys 形式の JSON（Gowin のセルからなるネットリスト）を読む。
    pub fn from_json(json: &Value, top: Option<&str>) -> Result<Design> {
        let mods = json["modules"].as_object().ok_or_else(|| anyhow!("modules がない"))?;
        let (top, m) = match top {
            Some(t) => (t.to_string(), mods.get(t).ok_or_else(|| anyhow!("モジュール {t} がない"))?),
            None => {
                let mut tops = mods.iter().filter(|(_, m)| m["attributes"]["top"].is_string() || m["attributes"]["top"].is_number());
                match tops.next() {
                    Some((n, m)) => (n.clone(), m),
                    None if mods.len() == 1 => {
                        let (n, m) = mods.iter().next().unwrap();
                        (n.clone(), m)
                    }
                    None => bail!("トップモジュールが分からない"),
                }
            }
        };
        let mut d = Design { top, ..Default::default() };
        d.vcc = d.add_net("$PACKER_VCC");
        d.gnd = d.add_net("$PACKER_GND");
        let mut bit_net: HashMap<i64, NetId> = HashMap::new();
        // 名前（`$` で始まらない短い名前を優先）
        let mut names: Vec<(&String, &Value)> = m["netnames"].as_object().into_iter().flatten().collect();
        names.sort_by_key(|(n, _)| (n.starts_with('$'), n.len(), n.to_string()));
        for (name, nv) in names {
            let bits = nv["bits"].as_array().cloned().unwrap_or_default();
            let w = bits.len();
            for (i, b) in bits.iter().enumerate() {
                let Some(b) = b.as_i64() else { continue };
                if bit_net.contains_key(&b) {
                    continue;
                }
                let n = d.add_net(&if w == 1 { name.clone() } else { format!("{name}[{i}]") });
                bit_net.insert(b, n);
            }
        }
        let mut net_of = |d: &mut Design, b: &Value| -> NetId {
            match b {
                Value::String(s) if s == "1" => d.vcc,
                Value::String(_) => d.gnd, // 0 と x
                other => {
                    let b = other.as_i64().unwrap_or(-1);
                    *bit_net.entry(b).or_insert_with(|| d.add_net(&format!("$bit{b}")))
                }
            }
        };
        for (pname, p) in m["ports"].as_object().into_iter().flatten() {
            let dir = if p["direction"] == "output" { Dir::Out } else { Dir::In };
            let mut nets = Vec::new();
            for (i, b) in p["bits"].as_array().into_iter().flatten().enumerate() {
                let n = net_of(&mut d, b);
                d.nets[n].top_port = Some((pname.clone(), i));
                nets.push(n);
            }
            d.ports.insert(pname.clone(), (dir, nets));
        }
        for (cname, c) in m["cells"].as_object().into_iter().flatten() {
            let id = d.add_cell(cname, c["type"].as_str().unwrap_or(""));
            d.cells[id].params = c["parameters"].as_object().cloned().unwrap_or_default();
            d.cells[id].attrs = c["attributes"].as_object().cloned().unwrap_or_default();
            for (port, bits) in c["connections"].as_object().into_iter().flatten() {
                let dir = if c["port_directions"][port.as_str()] == "output" { Dir::Out } else { Dir::In };
                let bits = bits.as_array().cloned().unwrap_or_default();
                // 複数ビットのポートは nextpnr と同じく FBDSEL0、FBDSEL1… に分ける
                for (i, b) in bits.iter().enumerate() {
                    // BSRAM の不定（x）の入力は nextpnr と同じくつながない（ほかのセルは 0 にする）
                    if b.as_str() == Some("x") && crate::bsram::is_bsram_prim(&d.cells[id].typ) {
                        continue;
                    }
                    let n = net_of(&mut d, b);
                    // SSRAM は nextpnr の BEL のピン名に合わせて DI[0] の形にする
                    let name = if bits.len() == 1 {
                        port.clone()
                    } else if d.cells[id].typ.starts_with("RAM16SDP") || crate::dsp::is_alu_dsp(&d.cells[id].typ) {
                        // MULTALU18X18・MULTADDALU18X18 は nextpnr と同じく A[3] の形にしてから dsp::pack で名前を変える
                        format!("{port}[{i}]")
                    } else {
                        format!("{port}{i}")
                    };
                    d.connect(id, &name, dir, n);
                }
            }
        }
        // Yosys の hilomap が作る GND・VCC のセルは、nextpnr と同じく定数のネットにまとめる
        let mut remap: HashMap<NetId, NetId> = HashMap::new();
        for c in d.cells.iter_mut() {
            let (port, to) = match c.typ.as_str() {
                "GND" => ("G", d.gnd),
                "VCC" => ("V", d.vcc),
                _ => continue,
            };
            if let Some(n) = c.port(port) {
                remap.insert(n, to);
            }
            c.dead = true;
        }
        // DHCE（HCLK の線のクロックの止め。Apicula の DB には GW5A の DHCEN がない）のクロックは素通しにする。いつも通す
        // もの（CEN = 0）は消し、CEN が信号のものは CEN だけのセルとして残し、パッキングで HCLK の線ごとの
        // DHCE に置く（止めるクロックのネットの名前を DHCE_CLK に持つ）
        let gnd = d.gnd;
        let mut dyn_dhce: Vec<(CellId, NetId)> = Vec::new();
        for (ci, c) in d.cells.iter_mut().enumerate().filter(|(_, c)| !c.dead && c.typ == "DHCE") {
            let off = c.port("CEN").is_none_or(|n| n == gnd || remap.get(&n) == Some(&gnd));
            let (Some(i), Some(o)) = (c.port("CLKIN"), c.port("CLKOUT")) else {
                bail!("DHCE {} の CLKIN か CLKOUT がつながっていない", c.name);
            };
            remap.insert(o, i);
            if off {
                log::info!("DHCE {} は CEN = 0 なので素通しにする", c.name);
                c.dead = true;
            } else {
                c.ports.retain(|p| p.name == "CEN");
                dyn_dhce.push((ci, i));
            }
        }
        for (ci, i) in dyn_dhce {
            let clk = remap.get(&i).copied().unwrap_or(i);
            let name = d.nets[clk].name.clone();
            d.cells[ci].params.insert("DHCE_CLK".into(), Value::String(name));
        }
        if !remap.is_empty() {
            for c in d.cells.iter_mut().filter(|c| !c.dead) {
                for p in c.ports.iter_mut() {
                    if let Some(n) = p.net
                        && let Some(&to) = remap.get(&n)
                    {
                        p.net = Some(to);
                    }
                }
            }
            for (_, nets) in d.ports.values_mut() {
                for n in nets.iter_mut() {
                    if let Some(&to) = remap.get(n) {
                        *n = to;
                    }
                }
            }
        }
        Ok(d)
    }

    /// 配置済みネットリスト（nextpnr の出力と同じ形）として書く。配線は空。
    pub fn to_json(&self, family: &str, partno: &str) -> Value {
        let bit = |n: NetId| -> Value { json!(n as i64 + 2) };
        let mut cells = Map::new();
        for c in self.cells.iter().filter(|c| !c.dead) {
            let mut attrs = c.attrs.clone();
            if let Some((x, y, b)) = &c.bel {
                attrs.insert("NEXTPNR_BEL".into(), json!(format!("X{x}Y{y}/{b}")));
            }
            let mut dirs = Map::new();
            let mut conns = Map::new();
            for p in &c.ports {
                let Some(n) = p.net else { continue };
                let dir = if p.dir == Dir::Out {
                    "output"
                } else if p.name == "IO" && c.typ == "IOBUF" {
                    "inout"
                } else {
                    "input"
                };
                dirs.insert(p.name.clone(), json!(dir));
                conns.insert(p.name.clone(), json!([bit(n)]));
            }
            // GW5A 系: IO ロジックに入る IBUF の O（専用の配線なのでパッキングで外す）も、nextpnr と同じくポートは残す
            // （gowin_pack は GW5A の IBUF の O を必ず読む）
            if family.starts_with("GW5A") && c.typ == "IBUF" && !conns.contains_key("O") {
                dirs.insert("O".into(), json!("output"));
                conns.insert("O".into(), json!([]));
            }
            // 整数のパラメータは Yosys と同じく 32 ビットの 2 進文字列にする（gowin_pack は文字列を前提にしている）
            let params: Map<String, Value> = c
                .params
                .iter()
                .map(|(k, v)| match v.as_i64() {
                    Some(i) => (k.clone(), json!(format!("{:032b}", i as u32))),
                    None => (k.clone(), v.clone()),
                })
                .collect();
            cells.insert(
                c.name.clone(),
                json!({"hide_name": 0, "type": c.typ, "parameters": params, "attributes": attrs,
                       "port_directions": dirs, "connections": conns}),
            );
        }
        let mut netnames = Map::new();
        for (i, n) in self.nets.iter().enumerate() {
            let mut name = n.name.clone();
            if netnames.contains_key(&name) {
                name = format!("{name}$n{i}");
            }
            netnames.insert(name, json!({"hide_name": 0, "bits": [bit(i)], "attributes": {"ROUTING": ""}}));
        }
        let mut ports = Map::new();
        for (name, (dir, nets)) in &self.ports {
            let bits: Vec<Value> = nets.iter().map(|&n| bit(n)).collect();
            ports.insert(name.clone(), json!({"direction": if *dir == Dir::Out { "output" } else { "input" }, "bits": bits}));
        }
        json!({
            "creator": "veryl-gowin",
            "modules": { self.top.clone(): {
                "attributes": {"top": "00000000000000000000000000000001"},
                "settings": {"packer.chipdb": family, "packer.partno": partno},
                "ports": ports, "cells": cells, "netnames": netnames,
            }}
        })
    }
}
