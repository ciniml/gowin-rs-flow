//! 配置配線済みネットリスト（nextpnr-himbaechel が `--write` で出す Yosys 形式の JSON）。

use std::collections::{BTreeMap, BTreeSet, HashSet};

use anyhow::{Context, Result, anyhow, bail};
use regex::Regex;
use serde_json::Value;

/// 配置済みのセル 1 個。
#[derive(Debug, Clone)]
pub struct PlacedCell {
    pub name: String,
    pub typ: String,
    /// パラメータ（名前・値とも大文字にしたもの。gowin_pack と同じ）。
    pub params: BTreeMap<String, String>,
    pub attrs: BTreeMap<String, String>,
    /// GND / VCC のネット（`$PACKER_GND`・`$PACKER_VCC`）につながっているポート。
    pub const_ports: BTreeSet<String>,
    /// ネットにつながっているポート。
    pub ports: BTreeSet<String>,
    /// BEL の位置（x = 列, y = 行）と BEL 名の添字部分（`LUT3` なら `3`、`IOBA` なら `A`）。
    pub x: usize,
    pub y: usize,
    pub idx: String,
    /// 出力 O のネットが HCLK_GCLK を通る（GW5A-25A の、クロックのピンと対になる IO の扱いに使う）。
    pub o_via_hclk_gclk: bool,
    /// RESET・CLEAR の全ビットが GND（ポートがなければ真）。GW5A の IO ロジックの `iologic_lsr`。
    pub reset_gnd: bool,
}

impl PlacedCell {
    pub fn idx_int(&self) -> Result<usize> {
        self.idx.parse().with_context(|| format!("{}: BEL の番号が数でない: {}", self.name, self.idx))
    }
}

/// 配線に使った PIP（タイル (x, y) の `src → dest`）。
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct Pip {
    pub x: usize,
    pub y: usize,
    pub src: String,
    pub dest: String,
}

pub struct PnrNetlist {
    pub chipdb: String,
    /// デバイス名（`packer.partno`。veryl-gowin の配置と nextpnr が書く。ないときは空）。
    pub partno: String,
    /// 普通の IO に使う兼用ピンの種類（`packer.gpio_pins`。`SSPI,READY,DONE` など）。
    pub gpio_pins: Vec<String>,
    /// CST の USE_VREF_DRIVER のピン（IO の名前。`packer.vref_drivers`）。
    pub vref_drivers: Vec<String>,
    pub cells: Vec<PlacedCell>,
    pub pips: Vec<Pip>,
    /// クロックの分割列で切り離すワイヤ (x, y, 名前)。
    pub isolate: Vec<(usize, usize, String)>,
}

fn s(v: &Value) -> String {
    match v {
        Value::String(x) => x.clone(),
        other => other.to_string(),
    }
}

impl PnrNetlist {
    pub fn parse(json: &Value) -> Result<PnrNetlist> {
        let mods = json["modules"].as_object().ok_or_else(|| anyhow!("modules がない"))?;
        if mods.len() != 1 {
            bail!("モジュールが 1 個でない（{} 個）", mods.len());
        }
        let m = mods.values().next().unwrap();
        let chipdb = m["settings"]["packer.chipdb"].as_str().unwrap_or_default().to_string();
        let partno = m["settings"]["packer.partno"].as_str().unwrap_or_default().to_string();
        let gpio_pins = m["settings"]["packer.gpio_pins"]
            .as_str()
            .map(|s| s.split(',').filter(|x| !x.is_empty()).map(String::from).collect())
            .unwrap_or_default();
        let vref_drivers = m["settings"]["packer.vref_drivers"]
            .as_str()
            .map(|s| s.split(',').filter(|x| !x.is_empty()).map(String::from).collect())
            .unwrap_or_default();

        let belre = Regex::new(
            r"^X(\d+)Y(\d+)/(?:GSR|LUT|DFF|IOB|MUX|ALU|ODDR|OSC[ZFHWOA]?|BUF[GS]|RAM16SDP4|RAM16SDP2|RAM16SDP1|PLL|IOLOGIC|CLKDIV2|CLKDIV|BSRAM|ALU|MULTALU18X18|MULTALU27X18|MULTALU36X18|MULTADDALU18X18|MULTADDALU12X12|MULT36X36|MULT18X18|MULT12X12|MULT9X9|PADD18|PADD9|BANDGAP|DQCE|DCS|USERFLASH|EMCU|DHCEN|DHCE|MIPI_OBUF|MIPI_IBUF|DLLDLY|PINCFG|PLLA|ADC|GW_JTAG|GTR12_QUADA|GTR12_UPARA)(\w*)",
        )
        .unwrap();
        let mut const_bits: HashSet<i64> = HashSet::new();
        let mut gnd_bits: HashSet<i64> = HashSet::new();
        for n in ["$PACKER_GND", "$PACKER_VCC"] {
            if let Some(b) = m["netnames"][n]["bits"].as_array() {
                const_bits.extend(b.iter().filter_map(|v| v.as_i64()));
                if n == "$PACKER_GND" {
                    gnd_bits.extend(b.iter().filter_map(|v| v.as_i64()));
                }
            }
        }
        // 配線に HCLK_GCLK を含むネットのビット
        let mut hclk_gclk_bits: HashSet<i64> = HashSet::new();
        for net in m["netnames"].as_object().into_iter().flat_map(|o| o.values()) {
            if net["attributes"]["ROUTING"].as_str().is_some_and(|r| r.contains("HCLK_GCLK")) {
                hclk_gclk_bits.extend(net["bits"].as_array().into_iter().flatten().filter_map(|v| v.as_i64()));
            }
        }
        let mut cells = Vec::new();
        let mut later = Vec::new();
        for (name, c) in m["cells"].as_object().ok_or_else(|| anyhow!("cells がない"))? {
            let typ = c["type"].as_str().unwrap_or_default().to_string();
            let params: BTreeMap<String, String> = c["parameters"]
                .as_object()
                .map(|o| o.iter().map(|(k, v)| (k.to_uppercase(), s(v).to_uppercase())).collect())
                .unwrap_or_default();
            let attrs: BTreeMap<String, String> =
                c["attributes"].as_object().map(|o| o.iter().map(|(k, v)| (k.clone(), s(v))).collect()).unwrap_or_default();
            let Some(bel) = attrs.get("NEXTPNR_BEL").cloned() else { continue };
            let const_ports: BTreeSet<String> = c["connections"]
                .as_object()
                .map(|o| {
                    o.iter()
                        .filter(|(_, v)| v[0].as_i64().is_some_and(|b| const_bits.contains(&b)))
                        .map(|(k, _)| k.clone())
                        .collect()
                })
                .unwrap_or_default();
            if bel == "VCC" || bel == "GND" || bel.ends_with("/GND") || bel.ends_with("/VCC") || typ == "OSER16" || typ == "IDES16" {
                continue;
            }
            let g = belre.captures(&bel).ok_or_else(|| anyhow!("未知の BEL {bel}（セル {name}）"))?;
            let cell = PlacedCell {
                name: name.clone(),
                typ,
                params,
                x: g[1].parse()?,
                y: g[2].parse()?,
                idx: g[3].to_string(),
                reset_gnd: ["RESET", "CLEAR"].iter().all(|p| {
                    c["connections"][*p].as_array().is_none_or(|b| b.iter().all(|v| v.as_i64().is_some_and(|b| gnd_bits.contains(&b))))
                }),
                o_via_hclk_gclk: c["connections"]["O"].as_array().is_some_and(|b| b.iter().filter_map(|v| v.as_i64()).any(|b| hclk_gclk_bits.contains(&b))),
                attrs,
                const_ports,
                ports: c["connections"].as_object().map(|o| o.iter().filter(|(_, v)| !v[0].is_null()).map(|(k, _)| k.clone()).collect()).unwrap_or_default(),
            };
            if cell.attrs.contains_key("DIFF") { later.push(cell) } else { cells.push(cell) }
        }
        cells.extend(later);

        let pipre = Regex::new(r"^X(\d+)Y(\d+)/(\w+)/(\w+)$").unwrap();
        let wirere = Regex::new(r"^X(\d+)Y(\d+)/(\w+)$").unwrap();
        let mut pips = Vec::new();
        let mut isolate = Vec::new();
        for (nname, net) in m["netnames"].as_object().ok_or_else(|| anyhow!("netnames がない"))? {
            let attrs = &net["attributes"];
            let routing = attrs["ROUTING"].as_str().ok_or_else(|| anyhow!("ネット {nname} に ROUTING がない"))?;
            for pip in routing.split(';').skip(1).step_by(3) {
                if let Some(g) = pipre.captures(pip) {
                    let (dest, src) = (&g[3], &g[4]);
                    // nextpnr が自分で作る素通し LUT の PIP は飛ばす
                    if dest.starts_with("XD") && src.starts_with('F') {
                        continue;
                    }
                    if pip.contains("DUMMY") {
                        continue;
                    }
                    pips.push(Pip { x: g[1].parse()?, y: g[2].parse()?, src: src.into(), dest: dest.into() });
                } else if !pip.is_empty() && !pip.contains("DUMMY") {
                    bail!("PIP の形式が不正: {pip}");
                }
            }
            if let Some(val) = attrs["SEG_WIRES_TO_ISOLATE"].as_str() {
                for w in val.split(';').filter(|w| !w.is_empty()) {
                    let g = wirere.captures(w).ok_or_else(|| anyhow!("切り離すワイヤの形式が不正: {w}"))?;
                    isolate.push((g[1].parse()?, g[2].parse()?, g[3].to_string()));
                }
            }
        }
        Ok(PnrNetlist { chipdb, partno, gpio_pins, vref_drivers, cells, pips, isolate })
    }
}
