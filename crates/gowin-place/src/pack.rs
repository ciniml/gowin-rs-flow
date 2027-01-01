//! パッキング: セルを配置の単位（ALU チェーン、LUT + FF の組）にまとめる。
//!
//! nextpnr の `himbaechel/uarch/gowin`（pack_luts.cc の pack_alus、gowin.cc の slice_valid / create_passthrough_luts）と
//! 同じ規則に従う。
//! - ALU チェーン: 先頭にキャリー生成のセル（CIN = 0 なら C2L、1 なら ONE2C。GW5A は代わりにスライス 0 の CIN のマルチプレクサ）を置き、
//!   タイルの ALU0 から x 方向に 6 個ずつ並べる。
//!   末尾の COUT を論理で使うなら C2L のセルで取り出す。長さは偶数にそろえる（奇数の鎖には C2L の詰め物を足す）。
//!   すべての ALU の I2（C 入力）は VCC
//! - FF の D は同じ位置の LUT の F（ALU なら SUM）か、SEL（CLS の REGn_SD。LUT は別の論理に使える）から入る。
//!   SEL から取る FF は関係のある LUT だけの LC に相乗りさせ、相手がいなければ素通しの LUT（I3 → F、INIT = 0xFF00）を付ける
//! - 同じスライスの FF 2 個は CLK・CE・LSR のネットが同じで、種類が同じか SET/RESET（PRESET/CLEAR）だけが違うこと

use std::collections::{HashMap, HashSet};

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::Device;
use serde_json::json;

use crate::cst::Cst;
use crate::design::{CellId, Design, Dir, NetId};

/// FF の D に入れるための素通しの LUT の名前の末尾。
pub const PASSTHROUGH_SUFFIX: &str = "_passthrough_lut$";

/// D を同じ位置の LUT でなく SEL から取る FF（LC の LUT とは関係のない FF）に付ける属性。
pub const FF_SEL_ATTR: &str = "FF_SEL";

/// SEL から D を取る FF の相手の LUT を探す段数と、たどるネットのファンアウトの上限。
const SEL_HOPS: usize = 3;
const SEL_FANOUT: usize = 32;

/// ALU チェーン。位置 k はタイル (x + k/6) の ALU(k%6)。
#[derive(Debug, Clone)]
pub struct Chain {
    pub alus: Vec<CellId>,
    /// 各位置の FF（D = その ALU の SUM）。
    pub ffs: Vec<Option<CellId>>,
}

impl Chain {
    pub fn tiles(&self) -> usize {
        self.alus.len().div_ceil(6)
    }
}

/// LUT と、その出力を D に受ける FF の組。
#[derive(Debug, Clone)]
pub struct Lc {
    pub lut: CellId,
    pub ff: Option<CellId>,
}

/// MUX2_LUT5〜8 と、それに入る LUT の組。`luts[k]` は基準の位置 z0 から数えて k 番目の LUT
/// （MUX2_LUT8 では k = 8〜15 が右隣のタイル）。
#[derive(Debug, Clone)]
pub struct Wide {
    pub luts: Vec<CellId>,
    pub ffs: Vec<Option<CellId>>,
    /// (基準からの番号 k, 段（5〜8）, セル)。k はその MUX の下の LUT の先頭。
    pub muxes: Vec<(usize, usize, CellId)>,
}

impl Wide {
    pub fn tiles(&self) -> usize {
        self.luts.len().div_ceil(8)
    }
    /// 基準の位置 z0 の刻み（2、4、8）。
    pub fn step(&self) -> usize {
        self.luts.len().min(8)
    }
    /// (k, 段) の MUX のタイルのずれと BEL 名。
    pub fn mux_bel(z0: usize, k: usize, level: usize) -> (usize, String) {
        let z = z0 + k;
        let (dx, z) = (z / 8, z % 8);
        match level {
            5 => (dx, format!("MUX{z}")),
            6 => (dx, format!("MUX{}", z + 1)),
            7 => (dx, "MUX3".into()),
            _ => (dx, "MUX7".into()),
        }
    }
}

/// 位置が決まっているセル（IO、GSR、PLL、定数の駆動元）。
#[derive(Debug, Clone)]
pub struct Fixed {
    pub cell: CellId,
    pub x: usize,
    pub y: usize,
}

/// SSRAM（M タイルを丸ごと使う）。`luts[i]` は LUTi に置く記憶の LUT のセル。
#[derive(Debug, Clone)]
pub struct Ssram {
    pub ram: CellId,
    pub luts: [CellId; 4],
}

pub struct Packed {
    pub ssrams: Vec<Ssram>,
    pub chains: Vec<Chain>,
    pub lcs: Vec<Lc>,
    pub wides: Vec<Wide>,
    /// 固定の配置のセル（DSP も含む。DSP は焼きなましで `dsp` に従って動かす）。
    pub fixed: Vec<Fixed>,
    pub dsp: crate::dsp::DspPlan,
    /// 配置の領域の制約（.cst の GRP_LOC）。
    pub regions: Vec<crate::cst::Region>,
}

/// FF の制御信号の組。同じスライスに置けるのはこれが等しい FF どうし。
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct FfKey {
    /// 種類（SET→RESET、PRESET→CLEAR に寄せたもの）。
    pub class: String,
    pub clk: Option<NetId>,
    pub ce: Option<NetId>,
    pub lsr: Option<NetId>,
}

pub fn ff_key(d: &Design, c: CellId) -> FfKey {
    let cell = &d.cells[c];
    let class: String = cell
        .typ
        .chars()
        .enumerate()
        .map(|(i, ch)| if i >= 3 && ch == 'S' { 'R' } else if i >= 3 && ch == 'P' { 'C' } else { ch })
        .collect();
    let lsr = ["SET", "RESET", "PRESET", "CLEAR"].iter().find_map(|p| cell.port(p));
    FfKey { class, clk: cell.port("CLK"), ce: cell.port("CE"), lsr }
}

/// rPLL の入力ピン（CLKIN を除く）。
static PLL_INPUTS: std::sync::LazyLock<Vec<String>> = std::sync::LazyLock::new(|| {
    let mut v: Vec<String> = ["RESET", "RESET_P", "CLKFB"].iter().map(|s| s.to_string()).collect();
    for (bus, w) in [("FBDSEL", 6), ("IDSEL", 6), ("ODSEL", 6), ("PSDA", 4), ("DUTYDA", 4), ("FDLY", 4)] {
        v.extend((0..w).map(|i| format!("{bus}{i}")));
    }
    v
});

fn bin16(v: u16) -> serde_json::Value {
    json!(format!("{v:016b}"))
}

/// GW1NR-9 の内蔵の SDRAM（SDRAM 版の QN88。QN88P は PSRAM）のポートの IO (x, y, A/B)。公式ツールは上位のポートの名前
/// （O_sdram_clk・IO_sdram_dq など）で、パッケージに出ていない決まった IO に置く。位置は Apicula の doc/sdram.md
/// （公式ツールに名前を渡して配置を見たもの）。
fn sdram_io(partno: &str, port: &str, bit: usize) -> Option<(usize, usize, &'static str)> {
    if !(partno.starts_with("GW1NR-") && partno.contains("9QN88") && !partno.contains("QN88P")) {
        return None;
    }
    const DQ: [(usize, usize, &str); 16] = [
        (29, 26, "A"), (29, 27, "A"), (29, 35, "A"), (29, 36, "A"), (29, 37, "A"), (29, 38, "A"), (29, 39, "A"), (29, 40, "A"),
        (29, 16, "B"), (29, 17, "B"), (29, 18, "A"), (29, 18, "B"), (29, 19, "B"), (29, 20, "B"), (29, 21, "B"), (29, 22, "B"),
    ];
    const ADDR: [(usize, usize, &str); 12] = [
        (1, 31, "A"), (1, 28, "A"), (1, 27, "A"), (1, 26, "A"), (1, 22, "B"), (1, 21, "B"),
        (1, 18, "B"), (1, 18, "A"), (1, 14, "B"), (1, 14, "A"), (1, 31, "B"), (1, 9, "B"),
    ];
    let (r, c, i) = match (port, bit) {
        ("IO_sdram_dq", b) if b < 16 => DQ[b],
        ("O_sdram_addr", b) if b < 12 => ADDR[b],
        ("O_sdram_clk", 0) => (1, 4, "B"),
        ("O_sdram_cke", 0) => (1, 9, "A"),
        ("O_sdram_cs_n", 0) => (1, 35, "B"),
        ("O_sdram_cas_n", 0) => (1, 40, "B"),
        ("O_sdram_ras_n", 0) => (1, 40, "A"),
        ("O_sdram_wen_n", 0) => (1, 44, "A"),
        ("O_sdram_dqm", 0) => (1, 44, "B"),
        ("O_sdram_dqm", 1) => (1, 4, "A"),
        ("O_sdram_ba", 0) => (1, 35, "A"),
        ("O_sdram_ba", 1) => (1, 32, "A"),
        _ => return None,
    };
    Some((c - 1, r - 1, i))
}

/// DCS 1 個の CLKOUT のネットを、写しの DCS の出力として配線の出発点に足すための属性（値はネットの名前）。
pub const DCS_CLKOUT_NET: &str = "DCS_CLKOUT_NET";

/// DCS（クロックの切り替え器）を置く。ハードウェアの DCS 1 個は 1 つの象限のスパイン 1 本だけを駆動するので、nextpnr の
/// route_dcs_net と同じく、論理の DCS 1 個を象限ごとの DCS で作る（入力はすべて同じネット）。元のセルを最初の象限に置き、
/// ほかの象限には写しを置いて、CLKOUT のネットの名前を [`DCS_CLKOUT_NET`] に入れる（配線は、どの写しの出力のスパインからも
/// 出発できる）。DCS_MODE（既定 RISING）は属性にする（gowin_pack と同じ）。定数の CLK 入力はつながない。
fn pack_dcs(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>) -> Result<()> {
    let cells: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && d.cells[c].typ == "DCS").collect();
    if cells.is_empty() {
        return Ok(());
    }
    let mut quads: Vec<u8> = dev.dcs.iter().filter_map(|c| c.quadrant().map(|q| q.0)).collect();
    quads.sort();
    quads.dedup();
    if quads.is_empty() {
        bail!("このデバイスには DCS がない");
    }
    let mut used = vec![false; dev.dcs.len()];
    for c in cells {
        let name = d.cells[c].name.clone();
        let mode = d.cells[c].params.get("DCS_MODE").and_then(|v| v.as_str()).unwrap_or("RISING").trim_matches('"').to_string();
        for i in 0..4 {
            let p = format!("CLK{i}");
            if d.cells[c].port(&p).is_some_and(|n| n == d.gnd || n == d.vcc) {
                d.cells[c].ports.retain(|q| q.name != p);
            }
        }
        let out = d.cells[c].port("CLKOUT").ok_or_else(|| anyhow!("DCS {name} の CLKOUT がつながっていない"))?;
        let inputs: Vec<(String, NetId)> = d.cells[c].ports.iter().filter(|p| p.name != "CLKOUT").filter_map(|p| Some((p.name.clone(), p.net?))).collect();
        for (k, &q) in quads.iter().enumerate() {
            // 象限ごとに、空いている DCS（DCS6 の側を先に）
            let pick = (0..dev.dcs.len())
                .filter(|&i| !used[i] && dev.dcs[i].quadrant().is_some_and(|x| x.0 == q))
                .min_by_key(|&i| dev.dcs[i].quadrant().map(|x| x.1));
            let Some(i) = pick else { bail!("象限 {q} の DCS が足りない（{name}）") };
            used[i] = true;
            let h = &dev.dcs[i];
            let (x, y) = (h.col as usize, h.row as usize);
            let cell = if k == 0 {
                c
            } else {
                let n = d.add_cell(&format!("{name}$q{q}"), "DCS");
                for (p, net) in &inputs {
                    d.connect(n, p, Dir::In, *net);
                }
                let out_name = d.nets[out].name.clone();
                d.cells[n].attrs.insert(DCS_CLKOUT_NET.into(), json!(out_name));
                n
            };
            d.cells[cell].attrs.insert("DCS_MODE".into(), json!(mode));
            d.cells[cell].bel = Some((x, y, format!("DCS{}", h.idx)));
            fixed.push(Fixed { cell, x, y });
        }
    }
    Ok(())
}

pub fn pack(d: &mut Design, dev: &Device, cst: &Cst, partno: &str, io_ff: bool, gpio_pins: &[String]) -> Result<Packed> {
    let mut fixed = Vec::new();

    // 定数の駆動元と GSR
    let vcc_drv = d.add_cell("$PACKER_VCC_DRV", "GOWIN_VCC");
    let vcc = d.vcc;
    d.connect(vcc_drv, "V", Dir::Out, vcc);
    d.cells[vcc_drv].bel = Some((0, 0, "VCC".into()));
    let gnd_drv = d.add_cell("$PACKER_GND_DRV", "GOWIN_GND");
    let gnd = d.gnd;
    d.connect(gnd_drv, "G", Dir::Out, gnd);
    d.cells[gnd_drv].bel = Some((0, 0, "GND".into()));
    if let Some(((gy, gx), _)) = &dev.gsr_wire {
        let gsr = d.add_cell("GSR", "GSR");
        d.connect(gsr, "GSRI", Dir::In, vcc);
        d.cells[gsr].bel = Some((*gx as usize, *gy as usize, "GSR".into()));
        fixed.push(Fixed { cell: gsr, x: *gx as usize, y: *gy as usize });
    }

    // GW_JTAG のパッドのポート（tck_pad_i など。JTAG のピンは専用なので配線しない）: つないだ IBUF・OBUF を外し、
    // セルに JTAG_PADS を付ける（GW5AT-60B では Gowin EDA と同じく JTAG のピンの IO のビットを立てる）。
    // pause_dr_o はファブリックにつながっていない（Gowin EDA も配線しない。配線のない入力は 1 になる）ので、利用者は VCC にする
    jtag_pads(d, dev)?;

    // IO
    for c in 0..d.cells.len() {
        if d.cells[c].dead {
            continue;
        }
        let typ = d.cells[c].typ.clone();
        let pad_port = match typ.as_str() {
            "IBUF" => "I",
            "OBUF" | "TBUF" => "O",
            "IOBUF" => "IO",
            _ => continue,
        };
        let pad = d.cells[c].port(pad_port).ok_or_else(|| anyhow!("{} にパッドがない", d.cells[c].name))?;
        let (pname, bit) = d.nets[pad].top_port.clone().ok_or_else(|| anyhow!("{} が上位ポートにつながっていない", d.cells[c].name))?;
        let width = d.ports[&pname].1.len();
        let bitname = if width == 1 { pname.clone() } else { format!("{pname}[{bit}]") };
        for (k, v) in cst.attrs.get(&bitname).into_iter().flatten() {
            d.cells[c].attrs.insert(k.clone(), json!(v));
        }
        let Some(pin) = cst.loc.get(&bitname) else {
            // 差動の N 側は、ピンの指定がなければ P 側と同じタイルの B 側にする（下で決める）
            if crate::iologic::param_str(&d.cells[c], "DIFF").as_deref() == Some("N") {
                continue;
            }
            // 内蔵の SDRAM のポート: 公式ツールと同じく名前で決まった IO に置く（パッケージのピンではないので CST に書けない）
            if let Some((x, y, idx)) = sdram_io(partno, &pname, bit) {
                d.cells[c].attrs.entry(String::from("IO_TYPE")).or_insert_with(|| json!("LVCMOS33"));
                d.cells[c].bel = Some((x, y, format!("IOB{idx}")));
                fixed.push(Fixed { cell: c, x, y });
                continue;
            }
            bail!("IO {bitname} のピンが CST にない");
        };
        let loc = dev.pin_location(partno, pin)?;
        if let Some(kind) = dev.dedicated_pin(partno, pin)
            && !gpio_pins.iter().any(|g| g == kind)
        {
            bail!(
                "{bitname} をピン {pin} に置けない: 兼用ピン（{kind}）で、既定では普通の IO に使えない（公式ツールの PR2017。\
                 Veryl.toml の [metadata.gowin] gpio_pins に \"{kind}\" を足すと使える）"
            );
        }
        let (x, y, idx) = dev.io_loc_to_xy(&loc)?;
        d.cells[c].bel = Some((x, y, format!("IOB{idx}")));
        fixed.push(Fixed { cell: c, x, y });
    }
    crate::iologic::pair_diff_io(d, &mut fixed)?;
    crate::iologic::pseudo_diff_io(d, dev, &mut fixed)?;
    // TBUF・IOBUF: nextpnr と同じく、各ポートのつながりをパラメータ NET_<ポート>（GND・VCC・NET）にする
    // （ビットストリームで OEN が定数かを見る。`set_iobuf_attrs`）
    for c in 0..d.cells.len() {
        if !matches!(d.cells[c].typ.as_str(), "TBUF" | "IOBUF") {
            continue;
        }
        let ps: Vec<(String, NetId)> = d.cells[c].ports.iter().filter_map(|p| p.net.map(|n| (p.name.clone(), n))).collect();
        for (name, n) in ps {
            let v = if n == d.gnd { "GND" } else if n == d.vcc { "VCC" } else { "NET" };
            d.cells[c].params.insert(format!("NET_{name}"), json!(v));
        }
    }
    // ボトムの IO の出力: BOTTOM_IO_PORT_A・B を GND にする（nextpnr と同じ。タイルの A・B で共有のワイヤなので 1 つのセルにだけ）
    let mut bottom_done = std::collections::HashSet::new();
    for c in 0..d.cells.len() {
        if !matches!(d.cells[c].typ.as_str(), "OBUF" | "TBUF" | "IOBUF") {
            continue;
        }
        let Some((x, y, b)) = d.cells[c].bel.clone() else { continue };
        let has = dev.tile(x, y).bels.get(&b).is_some_and(|bel| bel.portmap.get("BOTTOM_IO_PORT_A").is_some_and(|w| !w.is_empty()));
        if has && bottom_done.insert((x, y)) {
            d.connect(c, "BOTTOM_IO_PORT_A", Dir::In, gnd);
            d.connect(c, "BOTTOM_IO_PORT_B", Dir::In, gnd);
        }
    }
    // IO ロジック（パッドのバッファの隣）と CLKDIV（HCLK）
    crate::iologic::pack(d, dev, &mut fixed)?;
    crate::iologic::place_dhce(d, dev, &mut fixed)?;
    if io_ff {
        // 入力と出力の両方に入れられる FF（パッドからパッドへ）は、公式ツールと同じく、D が双方向のピンなら入力の側、
        // 入力だけのピンなら出力の側に入れる
        crate::iologic::pack_in_ffs(d, dev, &mut fixed, "IOBUF");
        crate::iologic::pack_out_ffs(d, dev, &mut fixed);
        crate::iologic::pack_in_ffs(d, dev, &mut fixed, "IBUF");
    }
    crate::iologic::absorb_inverters(d);

    // PLL: CST の INS_LOC で場所を決めたものを先に置き、残りは空いている PLL の BEL に順に置く。
    // Apicula の DB で使えないことになっている場所（GW2A-18C の上の 2 つ）は、INS_LOC で指したときだけ使う
    // （公式ツールはそこにも置く）。つながっていない入力は GND にする
    let mut all_sites: Vec<(usize, usize)> = Vec::new();
    for x in 0..dev.cols() {
        for y in 0..dev.rows() {
            let t = dev.ttyp(x, y);
            if dev.tile_types.get("P").is_some_and(|v| v.contains(&t)) && dev.tile(x, y).bels.contains_key("RPLLA") {
                all_sites.push((x, y));
            }
        }
    }
    let disabled = |&(x, y): &(usize, usize)| dev.disabled_pll.contains(&(y as u32, x as u32));
    let plls: Vec<CellId> = (0..d.cells.len()).filter(|&c| d.cells[c].typ == "rPLL").collect();
    let base = |n: &str| n.split('$').next().unwrap_or(n).to_string();
    let mut pll_at: HashMap<CellId, (usize, usize)> = HashMap::new();
    for (pat, loc) in &cst.ins_loc {
        let hits: Vec<CellId> = plls.iter().copied().filter(|&c| crate::cst::glob(pat.as_bytes(), base(&d.cells[c].name).as_bytes())).collect();
        if hits.is_empty() {
            if d.cells.iter().any(|c| c.typ == "PLLA" && crate::cst::glob(pat.as_bytes(), base(&c.name).as_bytes())) {
                continue;
            }
            log::warn!("CST の INS_LOC \"{pat}\" に合う PLL がない（INS_LOC は PLL だけに効く）");
            continue;
        }
        let site = crate::cst::parse_rect(loc).filter(|&(x0, x1, y0, y1)| x0 == x1 && y0 == y1).map(|(x, _, y, _)| (x, y));
        let Some(site) = site.filter(|s| all_sites.contains(s)) else {
            let names: Vec<String> = all_sites.iter().map(|&(x, y)| format!("R{}C{}", y + 1, x + 1)).collect();
            bail!("CST の INS_LOC \"{pat}\" {loc} は PLL の場所ではない（{}）", names.join("・"));
        };
        if disabled(&site) {
            log::warn!("PLL {} を、Apicula の DB では使えないことになっている {loc} に置く（INS_LOC）", base(&d.cells[hits[0]].name));
        }
        for c in hits {
            if let Some((&o, _)) = pll_at.iter().find(|&(&o, &s)| s == site && o != c) {
                bail!("PLL {} と {} を同じ場所 {loc} に置けない", d.cells[o].name, d.cells[c].name);
            }
            pll_at.insert(c, site);
        }
    }
    let mut free: Vec<(usize, usize)> = all_sites.iter().copied().filter(|s| !disabled(s) && !pll_at.values().any(|v| v == s)).collect();
    free.reverse();
    for &c in &plls {
        let (x, y) = match pll_at.get(&c) {
            Some(&s) => s,
            None => free.pop().ok_or_else(|| anyhow!("PLL が足りない（{} 個）", all_sites.iter().filter(|s| !disabled(s)).count()))?,
        };
        for p in PLL_INPUTS.iter() {
            if d.cells[c].port(p).is_none() {
                d.connect(c, p, Dir::In, gnd);
            }
        }
        d.cells[c].bel = Some((x, y, "PLL".into()));
        fixed.push(Fixed { cell: c, x, y });
    }

    pack_dcs(d, dev, &mut fixed)?;

    // GW5A 系の PLLA: CST の INS_LOC があればその場所、なければ DB の extra_func の場所に (row, col) の順に置く。
    // つながっていない入力は GND にする
    let pllas: Vec<CellId> = (0..d.cells.len()).filter(|&c| d.cells[c].typ == "PLLA").collect();
    let mut plla_at: HashMap<CellId, usize> = HashMap::new();
    for (pat, loc) in &cst.ins_loc {
        let hits: Vec<CellId> = pllas.iter().copied().filter(|&c| crate::cst::glob(pat.as_bytes(), base(&d.cells[c].name).as_bytes())).collect();
        if hits.is_empty() {
            continue;
        }
        // R10C56 の形か、公式ツールの名前（GW5AT-60B の PLL_T[0] など）
        let site = crate::cst::parse_rect(loc)
            .filter(|&(x0, x1, y0, y1)| x0 == x1 && y0 == y1)
            .map(|(x, _, y, _)| (x, y))
            .or_else(|| dev.plla_names.get(loc.trim()).map(|&(r, c)| (c as usize, r as usize)));
        let Some(i) = site.and_then(|(x, y)| dev.plla.iter().position(|p| (p.col as usize, p.row as usize) == (x, y))) else {
            let mut names: Vec<String> = dev.plla.iter().map(|p| format!("R{}C{}", p.row + 1, p.col + 1)).collect();
            let mut named: Vec<&String> = dev.plla_names.keys().collect();
            named.sort();
            names.extend(named.into_iter().cloned());
            bail!("CST の INS_LOC \"{pat}\" {loc} は PLLA の場所ではない（{}）", names.join("・"));
        };
        for c in hits {
            if let Some((&o, _)) = plla_at.iter().find(|&(&o, &j)| j == i && o != c) {
                bail!("PLLA {} と {} を同じ場所 {loc} に置けない", d.cells[o].name, d.cells[c].name);
            }
            plla_at.insert(c, i);
        }
    }
    // CLKIN がピンから直接来ていて、そのピンが PLLA の専用の入力なら、INS_LOC がなければその PLLA に置く
    let (drv, _) = d.net_users();
    let pin_input = |d: &Design, c: CellId| -> Option<(String, gowin_chipdb::PllaPinInput)> {
        let (b, port) = drv[d.cells[c].port("CLKIN")?].clone()?;
        let cell = &d.cells[b];
        if cell.typ != "IBUF" || port != "O" {
            return None;
        }
        let (x, y, bel) = cell.bel.clone()?;
        let idx = bel.strip_prefix("IOB")?;
        let io = dev.io_cfg.iter().find(|n| dev.io_loc_to_xy(n).is_ok_and(|(ix, iy, ii)| (ix, iy) == (x, y) && ii == idx))?;
        Some((io.clone(), dev.plla_pin_input(io)?))
    };
    let usable = |i: usize| !dev.disabled_pll.contains(&(dev.plla[i].row, dev.plla[i].col));
    for &c in &pllas {
        if plla_at.contains_key(&c) {
            continue;
        }
        let Some((_, pi)) = pin_input(d, c) else { continue };
        if let Some(i) = (0..dev.plla.len()).find(|&i| (dev.plla[i].row, dev.plla[i].col) == pi.site)
            && usable(i)
            && !plla_at.values().any(|&j| j == i)
        {
            plla_at.insert(c, i);
        }
    }
    // 残りは中央の列の PLL（上・下）から、四隅の PLL は後に使う。Primer 25K の DisplayPort（OSER10 の FCLK をこの PLL から
    // 左と上のバンクに配る）では、上の中央（R1C46）に置くと動き、左上（R1C1）・右上（R1C92）では誤りが増えてリンクを保てなかった
    let taken: Vec<usize> = plla_at.values().copied().collect();
    let mid = dev.cols() as i64 / 2;
    let mut order: Vec<usize> = (0..dev.plla.len()).filter(|&i| usable(i) && !taken.contains(&i)).collect();
    // 本ツールの補助データで足した場所（GW5AT-60B）は、Apicula の DB の場所を使い切ってから
    order.sort_by_key(|&i| (dev.plla[i].aux, (dev.plla[i].col as i64 - mid).abs(), dev.plla[i].row, dev.plla[i].col));
    let mut plla_sites = order.into_iter();
    for &c in &pllas {
        let i = match plla_at.get(&c) {
            Some(&i) => i,
            None => plla_sites.next().ok_or_else(|| anyhow!("PLLA が足りない（{} 個）", dev.plla.len()))?,
        };
        let p = &dev.plla[i];
        // 専用の入力: CLKIN を配線しないポート CLKIN_PAD に付け替え、bitgen が A_CLKIN_SEL と追加のヒューズを書く
        if let Some((io, pi)) = pin_input(d, c)
            && pi.site == (p.row, p.col)
            && let Some(n) = d.cells[c].port("CLKIN")
        {
            log::info!("PLLA {} の CLKIN はピン {io} からの専用の入力（CLKIN{}）", d.cells[c].name, pi.clkin_sel);
            d.cells[c].ports.retain(|q| q.name != "CLKIN");
            d.connect(c, "CLKIN_PAD", Dir::In, n);
            d.cells[c].params.insert("GOWIN_CLKIN_IO".into(), json!(io));
        }
        for (pin, _) in &p.inputs {
            if d.cells[c].port(pin).is_none() && !(pin == "CLKIN" && d.cells[c].port("CLKIN_PAD").is_some()) {
                d.connect(c, pin, Dir::In, gnd);
            }
        }
        let (x, y) = (p.col as usize, p.row as usize);
        d.cells[c].bel = Some((x, y, "PLL".into()));
        fixed.push(Fixed { cell: c, x, y });
    }

    // 内蔵発振器（GW5A 系の OSCA。場所は 1 か所）。OSCEN がなければ VCC（止めない）
    let mut n_osc = 0;
    for c in 0..d.cells.len() {
        if d.cells[c].typ != "OSCA" {
            continue;
        }
        let (row, col, t) = dev.osc.as_ref().ok_or_else(|| anyhow!("このデバイスには OSCA がない"))?;
        if t != "OSCA" {
            bail!("このデバイスの内蔵発振器は {t}（OSCA ではない）");
        }
        n_osc += 1;
        if n_osc > 1 {
            bail!("OSCA は 1 個しか置けない");
        }
        if d.cells[c].port("OSCEN").is_none() {
            d.connect(c, "OSCEN", Dir::In, vcc);
        }
        let (x, y) = (*col as usize, *row as usize);
        d.cells[c].bel = Some((x, y, "OSCA".into()));
        fixed.push(Fixed { cell: c, x, y });
    }

    // SerDes の GTR12_QUADA・GTR12_UPARA（場所は 1 か所。GW5AT-60B の補助データ）。つないでいない入力は GND（公式ツールと同じ）。
    // 中でつながっているピン（GTR12_QUADA の AHB_RSTN と GTR12_UPARA の AHB_RSTN_O など）は配線しないので、ポートを外す。
    // 組のピンが同じネットでないといけないのは公式ツールの決まり（PR1112）
    let mut gtr_cells: HashMap<String, usize> = HashMap::new();
    for c in 0..d.cells.len() {
        let Some(g) = dev.gtr.iter().find(|g| g.typ == d.cells[c].typ) else {
            if d.cells[c].typ.starts_with("GTR12_") {
                bail!("{} は使えない（GW5AT-60B の GTR12_QUADA・GTR12_UPARA だけ）", d.cells[c].typ);
            }
            continue;
        };
        if gtr_cells.insert(g.typ.clone(), c).is_some() {
            bail!("{} は 1 個しか置けない", g.typ);
        }
        let known: std::collections::HashSet<&str> =
            g.inputs.iter().chain(&g.outputs).map(|(p, _)| p.as_str()).chain(g.internal.iter().map(|p| p.as_str())).collect();
        let (_, users) = d.net_users();
        let mut unused = Vec::new();
        for p in &d.cells[c].ports {
            let Some(net) = p.net else { continue };
            if known.contains(p.name.as_str()) {
                continue;
            }
            // 定数にしかできないもの（ファブリックからのつながりを測っていない）と、アナログのピン（専用のパッドにつながっていて、
            // 公式ツールの IP は GND にする）は、定数なら外す
            if (GTR_CONST_ONLY.contains(&gtr_base(&p.name)) || gtr_analog(&p.name)) && (net == gnd || net == vcc) {
                unused.push(p.name.clone());
                continue;
            }
            // 測っていない出力（CKP_MIPI_0 など）も、どこにもつながっていなければ外す
            if p.dir == Dir::Out && users[net].is_empty() {
                unused.push(p.name.clone());
                continue;
            }
            bail!("{} のピン {} はファブリックにつなげない（補助データにない）", g.typ, p.name);
        }
        d.cells[c].ports.retain(|p| !unused.contains(&p.name));
        for (pin, _) in &g.inputs {
            if d.cells[c].port(pin).is_none() {
                d.connect(c, pin, Dir::In, gnd);
            }
        }
        let (x, y) = (g.col as usize, g.row as usize);
        d.cells[c].bel = Some((x, y, g.typ.clone()));
        fixed.push(Fixed { cell: c, x, y });
    }
    if let (Some(&q), Some(&u)) = (gtr_cells.get("GTR12_QUADA"), gtr_cells.get("GTR12_UPARA")) {
        for (a, b) in [("CK_AHB_I", "UPAR_CLK"), ("AHB_RSTN", "AHB_RSTN_O"), ("TEST_DEC_EN", "QUAD_CFG_TEST_DEC_EN")] {
            let (na, nb) = (d.cells[q].port(a), d.cells[u].port(b));
            if na.is_none() || na != nb {
                bail!("GTR12_QUADA の {a} と GTR12_UPARA の {b} は同じネットにつなぐ");
            }
        }
    } else if !gtr_cells.is_empty() {
        bail!("GTR12_QUADA と GTR12_UPARA は組で使う");
    }
    for &c in gtr_cells.values() {
        let g = dev.gtr.iter().find(|g| g.typ == d.cells[c].typ).unwrap();
        d.cells[c].ports.retain(|p| !g.internal.contains(&p.name));
    }

    // GW_JTAG（場所は 1 か所）
    let mut n_jtag = 0;
    for c in 0..d.cells.len() {
        if d.cells[c].typ != "GW_JTAG" {
            continue;
        }
        let j = dev.jtag.as_ref().ok_or_else(|| anyhow!("このデバイスでは GW_JTAG を使えない（Apicula の DB にない）"))?;
        n_jtag += 1;
        if n_jtag > 1 {
            bail!("GW_JTAG は 1 個しか置けない");
        }
        for (p, _) in &j.inputs {
            if d.cells[c].port(p).is_none() {
                d.connect(c, p, Dir::In, gnd);
            }
        }
        let (x, y) = (j.col as usize, j.row as usize);
        d.cells[c].bel = Some((x, y, "GW_JTAG".into()));
        fixed.push(Fixed { cell: c, x, y });
    }

    // BSRAM（出力レジスタの手当てで FF、BLKSEL の手当てで LUT を足すので、LUT・FF のパッキングより前）
    let bsram = crate::bsram::pack(d, dev, &cst.regions)?;

    // DSP の乗算器（最初の配置。焼きなましでサイトの中身を入れ替える）。BSRAM も同じく入れ替える
    let mut dsp = crate::dsp::pack(d, dev)?;
    dsp.add_bsram(bsram);
    for &(c, s) in &dsp.cells {
        let (x, y) = dsp.sites[s];
        fixed.push(Fixed { cell: c, x, y });
    }

    let ssrams = pack_ssram(d)?;

    // ALU チェーン
    let cin_mux = dev.chip_flags.iter().any(|f| f == "HAS_CIN_MUX");
    let (drv, users) = d.net_users();
    let is_alu = |d: &Design, c: CellId| d.cells[c].typ == "ALU";
    let mut chains = Vec::new();
    let mut in_chain = vec![false; d.cells.len()];
    for c in 0..d.cells.len() {
        if !is_alu(d, c) || in_chain[c] {
            continue;
        }
        let cin = d.cells[c].port("CIN").ok_or_else(|| anyhow!("ALU {} の CIN がない", d.cells[c].name))?;
        let from_alu = drv[cin].as_ref().is_some_and(|(dc, p)| is_alu(d, *dc) && p == "COUT") && users[cin].len() == 1;
        if from_alu {
            continue; // 先頭ではない
        }
        let name = d.cells[c].name.clone();
        if cin != gnd && cin != vcc {
            bail!("ALU {name} の CIN が論理から来る場合は未対応");
        }
        let mut alus = Vec::new();
        if cin_mux {
            // GW5A: スライス 0 の CIN のマルチプレクサで 0 か 1 を入れる（nextpnr の pack_alus と同じ。鎖は ALU0 から）
            d.cells[c].params.insert("CIN_NETTYPE".into(), json!(if cin == vcc { "VCC" } else { "GND" }));
            d.cells[c].ports.retain(|p| p.name != "CIN");
        } else {
            // 先頭のキャリー生成
            let head = d.add_cell(&format!("{name}_HEAD_ALULC"), "ALU");
            let hn = d.add_net(&format!("{name}_HEAD_ALULC"));
            d.connect(head, "COUT", Dir::Out, hn);
            d.connect(head, "I2", Dir::In, vcc);
            d.cells[head].params.insert("ALU_MODE".into(), json!(if cin == gnd { "C2L" } else { "ONE2C" }));
            d.connect(c, "CIN", Dir::In, hn);
            alus.push(head);
        }
        let mut cur = c;
        loop {
            in_chain[cur] = true;
            d.connect(cur, "I2", Dir::In, vcc);
            alus.push(cur);
            let Some(cout) = d.cells[cur].port("COUT") else { break };
            let us = &users[cout];
            if us.is_empty() {
                break;
            }
            if us.len() == 1 && us[0].1 == "CIN" && is_alu(d, us[0].0) {
                cur = us[0].0;
                continue;
            }
            // 末尾の COUT を論理で使う
            let cname = d.cells[cur].name.clone();
            let tail = d.add_cell(&format!("{cname}_TAIL_ALULC"), "ALU");
            let tn = d.add_net(&format!("{cname}_TAIL_ALULC"));
            d.connect(cur, "COUT", Dir::Out, tn);
            d.connect(tail, "CIN", Dir::In, tn);
            d.connect(tail, "SUM", Dir::Out, cout);
            d.connect(tail, "I2", Dir::In, vcc);
            d.cells[tail].params.insert("ALU_MODE".into(), json!("C2L"));
            alus.push(tail);
            break;
        }
        chains.push(alus);
    }
    // 奇数の長さの鎖は、末尾に埋め草を足して偶数にする（ALU は 2 個ずつ組になる）。奇数の鎖を 2 本ずつ続けると埋め草は
    // 減るが、関係のない 2 つの加算器が 1 つの単位になって一緒にしか動けず、片方が相手から遠くに残る（GW5AT-60B の
    // USB3 で、32 ビットのカウンタが別のカウンタの後ろにつながり、リセットや CE の入力から 70 列離れたままになった）
    let merged: Vec<Vec<CellId>> = chains
        .into_iter()
        .map(|mut alus| {
            if alus.len() % 2 == 1 {
                let dummy = d.add_cell(&format!("{}_DUMMY_ALULC", d.cells[*alus.last().unwrap()].name.clone()), "ALU");
                d.cells[dummy].params.insert("ALU_MODE".into(), json!("C2L"));
                alus.push(dummy);
            }
            alus
        })
        .collect();
    let mut chains: Vec<Chain> = merged.into_iter().map(|alus| Chain { ffs: vec![None; alus.len()], alus }).collect();

    // MUX2_LUT5〜8
    let (drv, users) = d.net_users();
    let mux_level = |d: &Design, c: CellId| d.cells[c].typ.strip_prefix("MUX2_LUT").and_then(|s| s.parse::<usize>().ok());
    let mut wides: Vec<Wide> = Vec::new();
    let mut wide_pos: HashMap<CellId, (usize, usize)> = HashMap::new();
    for c in 0..d.cells.len() {
        let Some(level) = mux_level(d, c) else { continue };
        let name = d.cells[c].name.clone();
        let out = d.cells[c].port("O").ok_or_else(|| anyhow!("{name} の O がない"))?;
        let in_mux = users[out].iter().any(|(u, p)| (p == "I0" || p == "I1") && mux_level(d, *u).is_some());
        if in_mux {
            continue; // 上の段の組に入る
        }
        let mut w = Wide { luts: vec![usize::MAX; 1 << (level - 4)], ffs: vec![None; 1 << (level - 4)], muxes: Vec::new() };
        // (セル, 段, k)。I0 と I1 のどちらが先頭側かは段による（MUX2_LUT5 だけ I0 が先頭）
        let mut stack = vec![(c, level, 0usize)];
        while let Some((m, lv, k)) = stack.pop() {
            w.muxes.push((k, lv, m));
            let half = 1 << (lv - 5);
            for (port, at) in if lv == 5 { [("I0", k), ("I1", k + half)] } else { [("I1", k), ("I0", k + half)] } {
                let child = d.cells[m].port(port).and_then(|n| drv[n].as_ref()).map(|x| x.0);
                let child = child.ok_or_else(|| anyhow!("{} の {port} の駆動元がない", d.cells[m].name))?;
                if lv == 5 && d.cells[child].typ.starts_with("LUT") && wide_pos.insert(child, (wides.len(), at)).is_none() {
                    w.luts[at] = child;
                } else if lv > 5 && mux_level(d, child) == Some(lv - 1) && !w.muxes.iter().any(|x| x.2 == child) {
                    stack.push((child, lv - 1, at));
                } else {
                    bail!("{} の {port} は専用の LUT{} から駆動されていない", d.cells[m].name, lv - 1);
                }
            }
        }
        wides.push(w);
    }
    if wides.iter().flat_map(|w| &w.muxes).count() != (0..d.cells.len()).filter(|&c| mux_level(d, c).is_some()).count() {
        bail!("MUX2_LUT の組み方が木になっていない");
    }

    // LUT + FF
    let (drv, _) = d.net_users();
    let mut lcs: Vec<Lc> = Vec::new();
    let mut lc_of_lut: HashMap<CellId, usize> = HashMap::new();
    let mut chain_pos: HashMap<CellId, (usize, usize)> = HashMap::new();
    for (ci, ch) in chains.iter().enumerate() {
        for (k, &a) in ch.alus.iter().enumerate() {
            chain_pos.insert(a, (ci, k));
        }
    }
    for c in 0..d.cells.len() {
        if d.cells[c].typ.starts_with("LUT") && !d.cells[c].dead && !wide_pos.contains_key(&c) && !is_ssram_lut(&d.cells[c]) {
            lc_of_lut.insert(c, lcs.len());
            lcs.push(Lc { lut: c, ff: None });
        }
    }
    let ffs: Vec<CellId> = (0..d.cells.len()).filter(|&c| d.cells[c].typ.starts_with("DFF")).collect();
    let mut pending = Vec::new();
    for ff in ffs {
        let dnet = d.cells[ff].port("D").ok_or_else(|| anyhow!("FF {} の D がない", d.cells[ff].name))?;
        let mut placed = false;
        if let Some((dc, port)) = &drv[dnet] {
            if port == "F" && let Some(&l) = lc_of_lut.get(dc) && lcs[l].ff.is_none() {
                lcs[l].ff = Some(ff);
                placed = true;
            } else if port == "F"
                && let Some(&(wi, k)) = wide_pos.get(dc)
                && wides[wi].ffs[k].is_none()
                // LUT6・LUT7 の位置に FF はない
                && !(wides[wi].luts.len() >= 8 && k % 8 >= 6)
                && wides[wi].ffs.get(k ^ 1).copied().flatten().is_none_or(|o| ff_key(d, o) == ff_key(d, ff))
            {
                wides[wi].ffs[k] = Some(ff);
                placed = true;
            } else if port == "SUM" && let Some(&(ci, k)) = chain_pos.get(dc) && chains[ci].ffs[k].is_none() {
                // 同じスライスの相手と両立するか
                let ok = match chains[ci].ffs.get(k ^ 1).copied().flatten() {
                    Some(other) => ff_key(d, other) == ff_key(d, ff),
                    None => true,
                };
                if ok {
                    chains[ci].ffs[k] = Some(ff);
                    placed = true;
                }
            }
        }
        if !placed {
            pending.push(ff);
        }
    }
    // D を LUT から取れない FF: D を SEL から取り（CLS の REGn_SD）、関係のある LUT（Q を読む、D と同じネットを読む、
    // CE・LSR を作る）だけの LC に相乗りさせる。相手がいなければ素通しの LUT を付ける
    let ff_sel = !dev.ff_sel_ttypes().is_empty() && std::env::var_os("GOWIN_NO_FF_SEL").is_none();
    let (_, users) = d.net_users();
    for ff in pending {
        let dnet = d.cells[ff].port("D").expect("D は上で確かめた");
        if ff_sel && dnet != vcc && dnet != gnd {
            let free = |c: &CellId| lc_of_lut.get(c).copied().filter(|&l| lcs[l].ff.is_none());
            let reads = |n: NetId| users[n].iter().filter(|(_, p)| p.starts_with('I')).find_map(|(c, _)| free(c));
            let ctrl = ["CE", "SET", "RESET", "PRESET", "CLEAR"]
                .iter()
                .filter_map(|p| d.cells[ff].port(p))
                .find_map(|n| drv[n].as_ref().filter(|(_, p)| p == "F").and_then(|(c, _)| free(c)));
            // 直接の相手がいなければ、ネットリストで近い（FF から SEL_HOPS 段以内の）LUT。ファンアウトの大きいネットとクロックはたどらない
            let near = || {
                let mut seen: HashSet<CellId> = HashSet::from([ff]);
                let mut front = vec![ff];
                for _ in 0..SEL_HOPS {
                    let mut next = Vec::new();
                    for &c in &front {
                        for pt in &d.cells[c].ports {
                            let Some(n) = pt.net else { continue };
                            // 素通しの LUT のネット（このループで足したもの）は表にない
                            if n >= drv.len() || n >= users.len() || n == vcc || n == gnd || pt.name == "CLK" || users[n].len() > SEL_FANOUT {
                                continue;
                            }
                            for &x in drv[n].iter().map(|(c, _)| c).chain(users[n].iter().map(|(c, _)| c)) {
                                if seen.insert(x) {
                                    if let Some(l) = free(&x) {
                                        return Some(l);
                                    }
                                    next.push(x);
                                }
                            }
                        }
                    }
                    front = next;
                }
                None
            };
            if let Some(l) = d.cells[ff].port("Q").and_then(reads).or_else(|| reads(dnet)).or(ctrl).or_else(near) {
                lcs[l].ff = Some(ff);
                d.cells[ff].attrs.insert(FF_SEL_ATTR.into(), json!("1"));
                continue;
            }
        }
        {
            // 素通しの LUT（定数なら定数の LUT）
            let name = d.cells[ff].name.clone();
            let lut = d.add_cell(&format!("{name}{PASSTHROUGH_SUFFIX}"), "LUT4");
            let out = d.add_net(&format!("{name}_passthrough_lut$"));
            if dnet == vcc || dnet == gnd {
                d.cells[lut].params.insert("INIT".into(), bin16(if dnet == vcc { 0xffff } else { 0 }));
            } else {
                d.connect(lut, "I3", Dir::In, dnet);
                d.cells[lut].params.insert("INIT".into(), bin16(0xff00));
            }
            d.connect(lut, "F", Dir::Out, out);
            d.connect(ff, "D", Dir::In, out);
            lcs.push(Lc { lut, ff: Some(ff) });
        }
    }
    Ok(Packed { ssrams, chains, lcs, wides, fixed, dsp, regions: cst.regions.clone() })
}

/// SSRAM の記憶の LUT（ピンの入れ替えをしない）。
pub fn is_ssram_lut(c: &crate::design::Cell) -> bool {
    c.attrs.contains_key("SSRAM_LUT")
}

/// SSRAM（nextpnr の pack_luts.cc の pack_ssram）。RAM16SDP1/2 も RAM16SDP4 にそろえ、CE は VCC にする。
/// 記憶の LUT0〜3 のセルを作り（INIT = INIT_i）、LUT1〜3 の I0〜I3 を読み出しの番地 RAD[0]〜[3] につなぐ
/// （LUT0 の入力は RAM の BEL のピン RAD[i] そのもの）。LUT4〜7 と FF は使えない。
fn pack_ssram(d: &mut Design) -> Result<Vec<Ssram>> {
    let mut out = Vec::new();
    for c in 0..d.cells.len() {
        let typ = d.cells[c].typ.clone();
        if d.cells[c].dead || !matches!(typ.as_str(), "RAM16SDP1" | "RAM16SDP2" | "RAM16SDP4") {
            continue;
        }
        let name = d.cells[c].name.clone();
        for p in d.cells[c].ports.iter_mut() {
            if p.name == "DI" || p.name == "DO" {
                p.name = format!("{}[0]", p.name);
            }
        }
        d.cells[c].typ = "RAM16SDP4".into();
        let vcc = d.vcc;
        d.connect(c, "CE", Dir::In, vcc);
        let rad: Vec<Option<NetId>> = (0..4).map(|i| d.cells[c].port(&format!("RAD[{i}]"))).collect();
        let mut luts = [0; 4];
        for (i, l) in luts.iter_mut().enumerate() {
            let lut = d.add_cell(&format!("{name}_LUT{i}"), "LUT4");
            let init = d.cells[c].params.get(&format!("INIT_{i}")).cloned().unwrap_or_else(|| json!("0".repeat(16)));
            d.cells[lut].params.insert("INIT".into(), init);
            d.cells[lut].attrs.insert("SSRAM_LUT".into(), json!("1"));
            if i > 0 {
                for (j, n) in rad.iter().enumerate() {
                    if let Some(n) = n {
                        d.connect(lut, &format!("I{j}"), Dir::In, *n);
                    }
                }
            }
            *l = lut;
        }
        out.push(Ssram { ram: c, luts });
    }
    Ok(out)
}

/// GTR12_QUADA の入力のうち、定数にしかできないもの（ファブリックからのつながりを測っていない）
const GTR_CONST_ONLY: [&str; 5] = ["CLK_VIQ_I", "QUAD_PCIE_CLK", "PCIE_DIV2_REG", "PCIE_DIV4_REG", "PMAC_LN_RSTN"];

/// GTR12_QUADA のアナログのピン（LN0_RXM_I、LN0_TXP_O、REFCLKP0_I など。専用のパッドにつながる）
fn gtr_analog(name: &str) -> bool {
    let lane = name.len() == 9
        && name.starts_with("LN")
        && name.as_bytes()[2].is_ascii_digit()
        && ["_RXM_I", "_RXP_I", "_TXM_O", "_TXP_O"].contains(&&name[3..]);
    let refclk = name.len() == 10 && (name.starts_with("REFCLKM") || name.starts_with("REFCLKP")) && name.as_bytes()[7].is_ascii_digit() && name.ends_with("_I");
    lane || refclk
}

/// バスのビットのピンの名前（CLK_VIQ_I0、CLK_VIQ_I[0]）からバスの名前を取る
fn gtr_base(name: &str) -> &str {
    let n = name.split('[').next().unwrap_or(name);
    if GTR_CONST_ONLY.contains(&n) {
        n
    } else {
        n.trim_end_matches(|c: char| c.is_ascii_digit())
    }
}

/// GW_JTAG のパッドのポートと pause_dr_o の始末（上を参照）。パッドを GW_JTAG とロジックの両方につないだとき
/// （JTAG のピンをロジックでも見る）は、ロジックを GW_JTAG のピン `tck_pad_fabric` など（ピンからファブリックへの
/// ワイヤ。GW5AT-60B の補助データ）から受けるようにする。
fn jtag_pads(d: &mut Design, dev: &Device) -> Result<()> {
    let Some(j) = (0..d.cells.len()).find(|&c| !d.cells[c].dead && d.cells[c].typ == "GW_JTAG") else { return Ok(()) };
    let (drv, users) = d.net_users();
    let only_pins = |p: &str| anyhow!("GW_JTAG の {p} は JTAG のピン（上位のポート）にだけつなぐ（IBUF・OBUF を挟んでよい）");
    let mut pads = false;
    for p in ["tck_pad_i", "tms_pad_i", "tdi_pad_i", "tdo_pad_o"] {
        let Some(net) = d.cells[j].port(p) else { continue };
        pads = true;
        // パッドと GW_JTAG の間の IBUF・OBUF（重なっていればすべて）を外す。途中のネットのほかの利用者（ロジック）は、
        // 入力のパッドならピンからファブリックへのワイヤにつなぎ替える
        let mut chain = vec![j];
        let mut fabric: Vec<(CellId, String)> = Vec::new();
        let mut n = net;
        loop {
            if p == "tdo_pad_o" {
                let us = &users[n];
                if us.len() > 1 || us.iter().any(|(c, _)| d.cells[*c].typ != "OBUF") {
                    return Err(only_pins(p));
                }
                let Some(&(c, _)) = us.first() else { break };
                d.cells[c].dead = true;
                match d.cells[c].port("O") {
                    Some(nn) => n = nn,
                    None => break,
                }
            } else {
                fabric.extend(users[n].iter().filter(|(c, _)| !chain.contains(c)).cloned());
                match &drv[n] {
                    Some((c, q)) if q == "O" && d.cells[*c].typ == "IBUF" => {
                        let c = *c;
                        d.cells[c].dead = true;
                        chain.push(c);
                        match d.cells[c].port("I") {
                            Some(nn) => n = nn,
                            None => break,
                        }
                    }
                    Some(_) => return Err(only_pins(p)),
                    None => break,
                }
            }
        }
        if fabric.is_empty() {
            continue;
        }
        let tap = dev.jtag.as_ref().and_then(|jt| jt.taps.iter().find(|(q, _)| q == p));
        if tap.is_none() {
            bail!("このデバイスでは GW_JTAG の {p} をロジックにもつなげない（ピンからファブリックへのワイヤがわからない）");
        }
        let pin = gowin_chipdb::jtag_tap_pin(p);
        let tn = d.add_net(&format!("$JTAG_{pin}"));
        d.connect(j, &pin, Dir::Out, tn);
        for (c, q) in fabric {
            if let Some(port) = d.cells[c].ports.iter_mut().find(|x| x.name == q) {
                port.net = Some(tn);
            }
        }
    }
    d.cells[j].ports.retain(|p| !p.name.ends_with("_pad_i") && p.name != "tdo_pad_o");
    if pads {
        d.cells[j].params.insert("JTAG_PADS".into(), json!("1"));
    }
    if let Some(net) = d.cells[j].port("pause_dr_o") {
        if !users[net].is_empty() {
            log::warn!("GW_JTAG の pause_dr_o はファブリックにつながっていない（Gowin EDA も配線しない）ので 1 にする");
            let vcc = d.vcc;
            for (c, q) in &users[net] {
                if let Some(port) = d.cells[*c].ports.iter_mut().find(|x| &x.name == q) {
                    port.net = Some(vcc);
                }
            }
        }
        d.cells[j].ports.retain(|p| p.name != "pause_dr_o");
    }
    Ok(())
}
