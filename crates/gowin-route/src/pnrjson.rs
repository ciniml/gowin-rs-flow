//! 配置済みネットリスト（Yosys 形式の JSON。セルに NEXTPNR_BEL がある）とのやりとり。

use std::collections::{BTreeMap, HashMap};

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::arch::{Arch, NodeId};
use serde_json::Value;

use crate::router::{NetRoute, RouteNet};

/// 配線するネットと、その名前（netnames のキー）。
pub struct Nets {
    pub nets: Vec<RouteNet>,
}

fn bel_of(c: &Value) -> Option<(usize, usize, String)> {
    let bel = c["attributes"]["NEXTPNR_BEL"].as_str()?;
    let (xy, name) = bel.split_once('/')?;
    let (x, y) = xy.strip_prefix('X')?.split_once('Y')?;
    Some((x.parse().ok()?, y.parse().ok()?, name.to_string()))
}

/// 配置済みのセルからネットを取り出す。
pub fn extract_nets(arch: &Arch, json: &Value) -> Result<Nets> {
    let m = json["modules"].as_object().and_then(|o| o.values().next()).ok_or_else(|| anyhow!("modules がない"))?;
    // ビット → ネット名（`$` で始まらない名前を優先）
    let mut bit_name: HashMap<i64, String> = HashMap::new();
    let mut names: Vec<&String> = m["netnames"].as_object().unwrap().keys().collect();
    names.sort_by_key(|n| (n.starts_with('$'), n.len(), n.to_string()));
    for name in names {
        for b in m["netnames"][name.as_str()]["bits"].as_array().unwrap() {
            if let Some(b) = b.as_i64() {
                bit_name.entry(b).or_insert_with(|| name.clone());
            }
        }
    }
    let vcc: Vec<NodeId> = arch.const_nodes.iter().filter(|c| c.1).map(|c| c.0).collect();
    let gnd: Vec<NodeId> = arch.const_nodes.iter().filter(|c| !c.1).map(|c| c.0).collect();

    let mut drv: BTreeMap<String, Vec<NodeId>> = BTreeMap::new();
    let mut snk: BTreeMap<String, Vec<NodeId>> = BTreeMap::new();
    let mut clock: std::collections::HashSet<String> = Default::default();
    // 定数（VCC・GND）のネット。CLK・PLL の CLKFB などにつながっても、クロックの扱いにしない（グローバル網の線を 1 本
    // 取ってしまう。SLogic32U3 で、4 つの PLLA の CLKFB の GND が PCLK を 1 本使い、ref_clk が一般配線になった）
    let mut constant: std::collections::HashSet<String> = Default::default();
    // ネット → 使わせない PIP（FCLK は IOLOGIC_FCLK の HCLK_OUT からだけ取る）
    let mut forbid: HashMap<String, Vec<gowin_chipdb::arch::PipId>> = HashMap::new();
    // IO ロジック（シリアライザなど）のリセットの終点（LW に載せるネットを選ぶのに使う）
    let mut iol_reset: std::collections::HashSet<NodeId> = Default::default();
    let mut sink_owner: HashMap<NodeId, (String, String, String)> = HashMap::new();
    for (cname, c) in m["cells"].as_object().unwrap() {
        let typ = c["type"].as_str().unwrap_or("");
        let conns = c["connections"].as_object().unwrap();
        let net_of = |port: &str| -> Vec<String> {
            conns.get(port).and_then(|v| v.as_array()).into_iter().flatten().filter_map(|b| b.as_i64()).filter_map(|b| bit_name.get(&b).cloned()).collect()
        };
        // ビットごとの (ピン名, ネット)
        let bits_of = |port: &str| -> Vec<(String, Option<String>)> {
            let bits = conns.get(port).and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let w = bits.len();
            bits.iter().enumerate().map(|(i, b)| (crate::port_bit_name(port, w, i), b.as_i64().and_then(|b| bit_name.get(&b).cloned()))).collect()
        };
        match typ {
            "GOWIN_VCC" => {
                for n in net_of("V") {
                    constant.insert(n.clone());
                    drv.entry(n).or_default().extend(&vcc);
                }
                continue;
            }
            "GOWIN_GND" => {
                for n in net_of("G") {
                    constant.insert(n.clone());
                    drv.entry(n).or_default().extend(&gnd);
                }
                continue;
            }
            _ => {}
        }
        let Some((x, y, belname)) = bel_of(c) else { continue };
        let Some(ab) = arch.bel(x, y, &belname) else {
            if typ == "BUFG" {
                continue;
            }
            bail!("セル {cname}（{typ}）の BEL X{x}Y{y}/{belname} がモデルにない");
        };
        // DHCE（GW5AT-60B）: 止めるクロックに、その HCLK のほかの線を使わせない（線 k の DHCE は線 k だけを止める）
        if typ == "DHCE"
            && let (Some(clk), Some(h), Some(k)) =
                (c["attributes"]["DHCE_CLK"].as_str(), c["attributes"]["DHCE_HCLK"].as_u64(), c["attributes"]["DHCE_LINE"].as_u64())
        {
            for other in (0..4).filter(|&o| o != k) {
                let node = arch.node(x, y, &format!("HCLK{h}{other}")).ok_or_else(|| anyhow!("X{x}Y{y} に HCLK{h}{other} がない"))?;
                forbid.entry(clk.to_string()).or_default().extend(arch.uphill(node).iter().copied());
            }
        }
        // DCS の写し: 出力のスパインを、元の DCS の CLKOUT のネットの出発点に足す
        if typ == "DCS"
            && let Some(n) = c["attributes"]["DCS_CLKOUT_NET"].as_str()
            && let Some(node) = ab.pin("CLKOUT")
        {
            drv.entry(n.to_string()).or_default().push(node);
        }
        for port in conns.keys() {
            let out = c["port_directions"][port.as_str()].as_str() == Some("output");
            for (pname, n) in bits_of(port) {
                let Some(pin) = crate::bel_pin(typ, &pname) else { continue };
                // つながっていないポートと出力は、BEL にピンがなくてもよい（GW5AT-60B の PLL には MDRDO0〜3 がない。
                // ラッパーは使わない出力にもネットをつなぐ。行き先があれば、出元のないネットとして配線で止まる）
                let Some(n) = n else { continue };
                let Some(node) = ab.pin(pin) else {
                    if out {
                        continue;
                    }
                    bail!("{belname} にピン {pin} がない");
                };
                let bsram_clk = matches!(typ, "SP" | "SDP" | "DP" | "ROM") && matches!(port.as_str(), "CLK" | "CLKA" | "CLKB");
                let ssram_clk = typ.starts_with("RAM16SDP") && port == "CLK";
                let iol_clk = crate::is_iologic(typ) && matches!(port.as_str(), "FCLK" | "PCLK" | "CLK");
                let div_clk = matches!(typ, "CLKDIV" | "CLKDIV2") && port == "HCLKIN";
                if crate::is_iologic(typ) && matches!(port.as_str(), "RESET" | "CLEAR") {
                    iol_reset.insert(node);
                }
                if ((typ.starts_with("DFF") || crate::io_ff(typ).is_some()) && port == "CLK")
                    || (matches!(typ, "rPLL" | "PLLA") && (port == "CLKIN" || port == "CLKFB"))
                    || bsram_clk
                    || ssram_clk
                    || iol_clk
                    || div_clk
                {
                    clock.insert(n.clone());
                }
                if iol_clk
                    && port == "FCLK"
                    && let Some(want) = c["attributes"]["IOLOGIC_FCLK"].as_str()
                {
                    for &q in arch.uphill(node) {
                        let src = arch.strs.name(arch.pips[q as usize].src);
                        if src.starts_with("HCLK_OUT") && src != want {
                            forbid.entry(n.clone()).or_default().push(q);
                        }
                    }
                }
                if matches!(typ, "MULTALU27X18" | "MULTADDALU12X12")
                    && port == "ACCSEL"
                    && let Some(n2) = ab.pin("ACCSEL1")
                {
                    snk.entry(n.clone()).or_default().push(n2);
                }
                if !out
                    && let Some((oc, on, ob)) = sink_owner.insert(node, (cname.clone(), n.clone(), format!("X{x}Y{y}/{belname}")))
                    && on != n
                {
                    bail!(
                        "{} のピンに 2 つのネットがつながる: {oc}（{ob}）の {on} と {cname}（X{x}Y{y}/{belname}）の {n}（配置の誤り）",
                        arch.node_name(node)
                    );
                }
                if out { drv.entry(n).or_default().push(node) } else { snk.entry(n).or_default().push(node) }
            }
        }
    }
    let mut nets = Vec::new();
    for (name, sinks) in snk {
        // 行き先があるのに出どころのピンがないネットは、セルの出力のポートを `bel_pin` が知らない（配線されずに残る）
        let Some(sources) = drv.get(&name) else { bail!("ネット {name} の出どころのピンがない（bel_pin が知らないセルの出力か）") };
        let is_clock = clock.contains(&name) && !constant.contains(&name);
        let forbid = forbid.remove(&name).unwrap_or_default();
        nets.push(RouteNet { name, sources: sources.clone(), sinks, is_clock, forbid, lw: None });
    }
    if std::env::var_os("GOWIN_NO_LW").is_none() {
        crate::lw::plan(arch, &mut nets, &iol_reset);
    }
    Ok(Nets { nets })
}

/// 配線結果を netnames の ROUTING 属性に書く（他の名前の ROUTING は空にする）。
pub fn write_routing(arch: &Arch, json: &mut Value, nets: &[RouteNet], routes: &[NetRoute]) {
    let m = json["modules"].as_object_mut().and_then(|o| o.values_mut().next()).unwrap();
    let nn = m["netnames"].as_object_mut().unwrap();
    for (_, v) in nn.iter_mut() {
        if let Some(a) = v["attributes"].as_object_mut() {
            a.insert("ROUTING".into(), Value::String(String::new()));
            a.remove("SEG_WIRES_TO_ISOLATE");
        }
    }
    for (net, r) in nets.iter().zip(routes) {
        let mut s = String::new();
        for &src in &r.used_sources {
            s.push_str(&format!("{};;1;", arch.node_name(src)));
        }
        for &p in &r.pips {
            s.push_str(&format!("{};{};1;", arch.node_name(arch.pips[p as usize].to), arch.pip_name(p)));
        }
        if let Some(a) = nn.get_mut(&net.name).and_then(|v| v["attributes"].as_object_mut()) {
            a.insert("ROUTING".into(), Value::String(s));
        }
    }
    // DCS: 出力のスパインを配線で使わなかった DCS（終点のない象限の写し）は、DCS_MODE を外して使わないことにする
    // （公式ツールと同じく、使う象限の DCS だけを設定する）
    let used: std::collections::HashSet<NodeId> = routes.iter().flat_map(|r| r.used_sources.iter().copied()).collect();
    if let Some(cells) = m["cells"].as_object_mut() {
        for (_, c) in cells.iter_mut().filter(|(_, c)| c["type"] == "DCS") {
            let node = c["attributes"]["NEXTPNR_BEL"].as_str().and_then(|b| {
                let (xy, name) = b.split_once('/')?;
                let (x, y) = xy.strip_prefix('X')?.split_once('Y')?;
                arch.bel(x.parse().ok()?, y.parse().ok()?, name)?.pin("CLKOUT")
            });
            if node.is_some_and(|n| !used.contains(&n))
                && let Some(a) = c["attributes"].as_object_mut()
            {
                a.remove("DCS_MODE");
            }
        }
    }
    // GW5A 系: IO ロジックの FCLK がどの HCLK の線（HCLK{辺}{j}）から来たかを IOLOGIC_FCLK = HCLK_OUT{j} に書く
    // （nextpnr の postRoute と同じ。ほかのファミリでは配置で決めてある）
    let up: HashMap<NodeId, &str> = routes
        .iter()
        .flat_map(|r| &r.pips)
        .map(|&p| (arch.pips[p as usize].to, arch.strs.name(arch.pips[p as usize].src)))
        .collect();
    for (_, c) in m["cells"].as_object_mut().unwrap().iter_mut() {
        let typ = c["type"].as_str().unwrap_or("").to_string();
        if !crate::is_iologic(&typ) || c["connections"].get("FCLK").is_none() || c["attributes"].get("IOLOGIC_FCLK").is_some() {
            continue;
        }
        let Some((x, y, b)) = bel_of(c) else { continue };
        let Some(node) = arch.bel(x, y, &b).and_then(|ab| ab.pin(crate::bel_pin(&typ, "FCLK")?)) else { continue };
        if let Some(src) = up.get(&node)
            && let Some(j) = src.strip_prefix("HCLK").filter(|r| r.len() == 2 && r.bytes().all(|b| b.is_ascii_digit()))
            && let Some(a) = c["attributes"].as_object_mut()
        {
            a.insert("IOLOGIC_FCLK".into(), Value::String(format!("HCLK_OUT{}", &j[1..])));
        }
    }
}
