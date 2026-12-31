//! 配線の遅延とセルの遅延（Apicula の `timing` と `wire_delay`。規則は nextpnr の gowin_arch_gen.py と同じ）。
//!
//! 遅延は整数の ps。DB の値は [FF, FR, RR, RF] の 4 つで、立ち上がり・立ち下がりは区別せず最小と最大だけを使う。

use std::collections::HashMap;

use anyhow::{Result, anyhow};
use gowin_chipdb::Device;
use gowin_chipdb::arch::{Arch, FANOUT_CLASSES, PipId, Sym};

/// 最小・最大の遅延（ps）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Delay {
    pub min: i64,
    pub max: i64,
}

impl std::ops::Add for Delay {
    type Output = Delay;
    fn add(self, o: Delay) -> Delay {
        Delay { min: self.min + o.min, max: self.max + o.max }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct PipClass {
    delay: Delay,
    /// この PIP を使うことで元のノードに加わる負荷（ファンアウト遅延）。
    load: Delay,
}

/// クロックの立ち上がり・立ち下がり。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Edge {
    Pos,
    Neg,
}

/// セルの種類ごとの遅延。
#[derive(Clone, Debug, Default)]
pub struct CellTiming {
    /// (入力, 出力, 遅延)
    pub comb: Vec<(String, String, Delay)>,
    /// (出力, クロック, 端, 遅延)
    pub clk_to_q: Vec<(String, String, Edge, Delay)>,
    /// (入力, クロック, 端, セットアップ, ホールド)
    pub setup_hold: Vec<(String, String, Edge, i64, i64)>,
    pub clocks: Vec<String>,
}

pub struct DelayModel {
    pub speed: String,
    /// ワイヤ名（PIP の元）→ PIP の遅延。
    pip_class: HashMap<Sym, PipClass>,
    /// ノードの種類 → 1 負荷あたりの係数の分母（ファンアウト数）。
    node_num: HashMap<Sym, u64>,
    pub cells: HashMap<String, CellTiming>,
    /// BSRAM の遅延を READ_MODE・RESET_MODE ごとの表（`SDP/r1/sync` など）で引く。false なら nextpnr と同じ
    /// （常にバイパスの遅延、ROM は解析しない。種類名 `SP`・`SDP`・`DP` の表）。
    pub bsram_exact: bool,
    /// MULTALU18X18・MULTADDALU18X18 の遅延の元になる値（[`alu_dsp_base`]）。空なら DSP の ALU を解析しない
    /// （nextpnr は DSP の遅延を持たない）。
    pub dsp_alu: HashMap<&'static str, Delay>,
    /// PLL の出力のクロックの、入力のクロックのネット（入力バッファの出力）からの遅れ（ps）。関係のあるクロックを
    /// またぐ経路で使う（[`pll_out_latency`]）。
    pub pll_out: i64,
}

/// PLL の出力のクロックの、入力のクロックのネットからの遅れ（ps）。公式ツールのタイミングの報告の、PLL の出力の
/// クロックの遅延（tCL）− 入力バッファの遅延（tINS）（遅い側の条件）。50 MHz を入れ、6 倍の出力で測った
/// （GW1N-9C 52 番ピン、GW2A-18C H11、GW5A-25A E2・H11（1.311・1.349）、GW5AT-60B V22）。ピンや PLL の場所で少し変わる
pub fn pll_out_latency(family: &str) -> i64 {
    match family {
        "GW2A-18" | "GW2A-18C" => 1540,
        "GW5A-25A" => 1330,
        "GW5AT-60B" => 2912,
        _ => 196,
    }
}

/// 型番の速度グレード（`GW1NR-LV9QN88PC6/I5` → `C6/I5`）。
pub fn speed_of(dev: &Device, partno: &str) -> Result<String> {
    dev.packages.get(partno).map(|p| p.2.clone()).ok_or_else(|| anyhow!("型番 {partno} が DB にない"))
}

fn ps(v: f64) -> i64 {
    (v * 1000.0) as i64
}

type Groups = HashMap<String, HashMap<String, Vec<f64>>>;

fn table_value(t: &Groups, g: &str, k: &str) -> Option<Delay> {
    let v = t.get(g)?.get(k)?;
    let i: Vec<i64> = v.iter().map(|&x| ps(x)).collect();
    Some(Delay { min: *i.iter().min()?, max: *i.iter().max()? })
}

/// セルの遅延の表。[`Arch`] によらないので、その組み立てと並行して作れる（BSRAM・DSP の設定ごとの表が多く、時間がかかる）。
pub struct CellTables {
    cells: HashMap<String, CellTiming>,
    dsp_alu: HashMap<&'static str, Delay>,
}

pub fn cell_tables(dev: &Device, speed: &str) -> Result<CellTables> {
    let t = dev.timing.get(speed).ok_or_else(|| anyhow!("速度グレード {speed} の遅延が DB にない"))?;
    let val = |g: &str, k: &str| table_value(t, g, k);
    let mut cells = cell_timings(&|g, k| val(g, k))?;
    // MUX2_LUT5 のデータは LUT から入り、A→OFX と A→F の差だけかかる。その上の段は FX→OFX1
    let raw = |k: &str| t.get("lut").and_then(|m| m.get(k)).ok_or_else(|| anyhow!("timing の lut/{k} がない"));
    let diff: Vec<i64> = raw("a_ofx")?.iter().zip(raw("a_f")?).map(|(o, f)| ps(o - f)).collect();
    let lut_ofx = Delay { min: diff.iter().copied().min().unwrap_or(0), max: diff.iter().copied().max().unwrap_or(0) };
    let need = |k: &str| val("lut", k).ok_or_else(|| anyhow!("timing の lut/{k} がない"));
    let fx = need("fx_ofx1")?;
    for (name, data, sel) in [
        ("MUX2_LUT5", lut_ofx, "m0_ofx0"),
        ("MUX2_LUT6", fx, "m1_ofx1"),
        ("MUX2_LUT7", fx, "m1_ofx1"),
        ("MUX2_LUT8", fx, "m1_ofx1"),
    ] {
        let mut c = CellTiming::default();
        for (p, d) in [("I0", data), ("I1", data), ("S0", need(sel)?)] {
            c.comb.push((p.to_string(), "O".to_string(), d));
        }
        cells.insert(name.to_string(), c);
    }
    bsram_timings(&|g, k| val(g, k), &mut cells)?;
    bsram_timings_nextpnr(&|g, k| val(g, k), &mut cells)?;
    ssram_timings(&|g, k| val(g, k), &mut cells)?;
    // GW5A の DB には DSP の表（mult・padd・alu54）がない。そのときは DSP を解析しない（nextpnr と同じ）
    let dsp_alu = if t.contains_key("mult") {
        dsp_timings(&|g, k| val(g, k), &mut cells)?;
        alu_dsp_base(&|g, k| val(g, k))?
    } else {
        HashMap::new()
    };
    Ok(CellTables { cells, dsp_alu })
}

impl DelayModel {
    pub fn new(dev: &Device, arch: &Arch, speed: &str) -> Result<DelayModel> {
        DelayModel::with_cells(dev, arch, speed, cell_tables(dev, speed)?)
    }

    /// セルの遅延の表（[`cell_tables`]）を別に作っておいたものから組み立てる。
    pub fn with_cells(dev: &Device, arch: &Arch, speed: &str, cells: CellTables) -> Result<DelayModel> {
        let t = dev.timing.get(speed).ok_or_else(|| anyhow!("速度グレード {speed} の遅延が DB にない"))?;
        let val = |g: &str, k: &str| table_value(t, g, k);
        let mut class: HashMap<String, PipClass> = HashMap::new();
        let mut node_num = HashMap::new();
        let mut set = |name: &str, c: PipClass| {
            class.insert(name.to_string(), c);
        };
        for (name, fan) in FANOUT_CLASSES {
            set(name, PipClass { delay: val("wire", name).unwrap_or_default(), load: val("fanout", fan).unwrap_or_default() });
            if let (Some(s), Some(n)) = (arch.strs.get(name), t.get("fanout").and_then(|f| f.get(&format!("{fan}Num"))).and_then(|v| v.first())) {
                node_num.insert(s, *n as u64);
            }
        }
        let mut fixed = |names: &[&str], group: &str, key: Option<&str>| {
            for n in names {
                set(n, PipClass { delay: val(group, key.unwrap_or(n)).unwrap_or_default(), load: Delay::default() });
            }
        };
        fixed(&["X0CTL", "X0CLK"], "wire", None);
        // 遅延の分かっていないもの（0 とする）
        fixed(&["LUT_IN", "DI", "SEL", "CIN", "COUT", "VCC", "VSS", "LW_TAP", "LW_TAP_0", "LW_BRANCH", "ISB"], "", None);
        // 長配線（LW）: 公式ツールのタイミングの報告では、入口から終点まで 0.6 ns ほど（中心とスパインの PIP は種類が分からず
        // 100 ps ずつなので、スパインのタップ → 区間を 0.4 ns とする。下で入れる）

        fixed(&["CENT_SPINE_PCLK", "SPINE_TAP_PCLK", "TAP_BRANCH_PCLK", "BRANCH_PCLK"], "glbsrc", None);
        fixed(&["GCLK_BRANCH"], "glbsrc", Some("BRANCH_PCLK"));
        fixed(&["HclkInMux", "HclkHbrgMux", "HclkOutMux", "HclkDivMux"], "hclk", None);

        class.insert("LW_SPAN".into(), PipClass { delay: Delay { min: 400, max: 400 }, load: Delay::default() });

        let mut pip_class: HashMap<_, _> =
            dev.wire_delay.iter().filter_map(|(w, c)| Some((arch.strs.get(w)?, *class.get(c)?))).collect();
        // LW の中心とスパイン（Apicula では X8 の種類でファンアウトの遅延がつくが、専用の網なので 100 ps ずつに固定する）
        if let Some(lw) = &arch.lw {
            let fixed = PipClass { delay: Delay { min: 100, max: 100 }, load: Delay::default() };
            let names = lw.entries.iter().map(|e| e.2.clone()).chain((0..8).flat_map(|k| [format!("LWT{k}"), format!("LWB{k}")]));
            for n in names {
                if let Some(sy) = arch.strs.get(&n) {
                    pip_class.insert(sy, fixed);
                }
            }
            // GW5AT-60B: スパインのタップ → 区間（Apicula では X8 の種類で、タップの数だけファンアウトの遅延がつく）。
            // 公式ツールの報告では出発点から終点まで 2.2 ns ほど（入口までの一般配線を含む）
            if lw.g5.is_some() {
                let span = class["LW_SPAN"];
                for n in ["SPCLK_0", "SPCLK_1"] {
                    if let Some(sy) = arch.strs.get(n) {
                        pip_class.insert(sy, span);
                    }
                }
            }
        }
        let CellTables { cells, dsp_alu } = cells;
        let pll_out = pll_out_latency(&dev.family);
        Ok(DelayModel { speed: speed.to_string(), pip_class, node_num, cells, bsram_exact: true, dsp_alu, pll_out })
    }

    fn class(&self, arch: &Arch, p: PipId) -> Option<&PipClass> {
        self.pip_class.get(&arch.pips[p as usize].src)
    }

    /// PIP 自体の遅延（ファンアウト分を除く）。
    pub fn pip_base(&self, arch: &Arch, p: PipId) -> Delay {
        // 種類の分からない PIP は nextpnr と同じく 100 ps
        self.class(arch, p).map_or(Delay { min: 100, max: 100 }, |c| c.delay)
    }

    /// この PIP を 1 本使うときに、元のノードから出る全 PIP に加わる遅延。
    pub fn pip_load(&self, arch: &Arch, p: PipId) -> Delay {
        self.class(arch, p).map_or(Delay::default(), |c| c.load)
    }

    /// 元のノードの負荷の合計が `load` のときの遅延。
    pub fn fanout_delay(&self, arch: &Arch, p: PipId, load: Delay) -> Delay {
        let Some(&num) = self.node_num.get(&arch.node_class[arch.pips[p as usize].from as usize]) else {
            return Delay::default();
        };
        // nextpnr: 抵抗 = round(2e6 / 数) / 2、遅延 = 抵抗 × 負荷 / 1e6（切り捨て）
        let res = (2e6 / num as f64).round() as i64 / 2;
        Delay { min: res * load.min / 1_000_000, max: res * load.max / 1_000_000 }
    }
}

fn cell_timings(val: &dyn Fn(&str, &str) -> Option<Delay>) -> Result<HashMap<String, CellTiming>> {
    let get = |g: &str, k: &str| val(g, k).ok_or_else(|| anyhow!("timing の {g}/{k} がない"));
    let mut cells = HashMap::new();
    let arc = |a: &str, b: &str, d: Delay| (a.to_string(), b.to_string(), d);

    let lut_in = [("I0", "a_f"), ("I1", "b_f"), ("I2", "c_f"), ("I3", "d_f")];
    for n in 1..=4 {
        let mut c = CellTiming::default();
        for (p, k) in &lut_in[..n] {
            c.comb.push(arc(p, "F", get("lut", k)?));
        }
        cells.insert(format!("LUT{n}"), c);
    }
    let mut alu = CellTiming::default();
    for (a, b, k) in [
        ("I0", "SUM", "a_f"),
        ("I1", "SUM", "b_f"),
        ("I3", "SUM", "d_f"),
        ("CIN", "SUM", "fci_f0"),
        ("I0", "COUT", "a0_fco"),
        ("I1", "COUT", "b0_fco"),
        ("I3", "COUT", "d0_fco"),
        ("CIN", "COUT", "fci_fco"),
    ] {
        alu.comb.push(arc(a, b, get("alu", k)?));
    }
    cells.insert("ALU".into(), alu);

    for (neg, edge) in [("", Edge::Pos), ("N", Edge::Neg)] {
        let sfx = if edge == Edge::Pos { "pos" } else { "neg" };
        // DB の綴りの誤り（ce_clksteneg）に合わせる
        let ce_set = if edge == Edge::Pos { "ce_clksetpos" } else { "ce_clksteneg" };
        for rst in ["", "P", "C", "S", "R"] {
            for ce in ["", "E"] {
                let clk = || "CLK".to_string();
                let mut c = CellTiming { clocks: vec![clk()], ..Default::default() };
                let mut sh = |port: &str, s: &str, h: &str| -> Result<()> {
                    c.setup_hold.push((port.to_string(), clk(), edge, get("dff", s)?.max, get("dff", h)?.max));
                    Ok(())
                };
                sh("D", &format!("di_clkset{sfx}"), &format!("di_clkhold{sfx}"))?;
                sh("CE", ce_set, &format!("ce_clkhold{sfx}"))?;
                let port = match rst {
                    "S" => Some(("SET", "syn")),
                    "R" => Some(("RESET", "syn")),
                    "P" => Some(("PRESET", "asyn")),
                    "C" => Some(("CLEAR", "asyn")),
                    _ => None,
                };
                if let Some((p, kind)) = port {
                    // 非同期のクリア・プリセットはリカバリ・リムーバルの検査だけ（公式ツールと同じく CLEAR → Q を経路に入れない。
                    // 入れると、リセットの FF から CLEAR → Q を通ってその先の論理までが 1 本の経路になる）
                    sh(p, &format!("lsr_clkset{sfx}_{kind}"), &format!("lsr_clkhold{sfx}_{kind}"))?;
                }
                c.clk_to_q.push(("Q".into(), clk(), edge, get("dff", &format!("clk_q{sfx}"))?));
                cells.insert(format!("DFF{neg}{rst}{ce}"), c);
            }
        }
    }

    // IO ロジックのシリアライザ・デシリアライザ（Apicula の timing の iddroddr）。ファブリックとのあいだは PCLK
    // （ODDR・IDDR は CLK）で受け渡す: 出力側は D・TX を PCLK の立ち上がりで取り込み（clk_oposs・clk_oposh）、
    // 入力側は Q を PCLK から出す（iclk_q0）。FCLK 側（パッドまで）は IO の中なので見ない
    // GW5A の DB には iddroddr の表がない。そのときはスライスの FF の値で近似する（解析しないと、ファブリックから
    // OSER10 などへの経路が見えず、配置で遠くに置かれてビット誤りになる。Primer 25K の DisplayPort で起きた）
    let has_io = val("iddroddr", "clk_oposs").is_some();
    let io = |name: &str, dff: &str| -> Result<Delay> { if has_io { get("iddroddr", name) } else { get("dff", dff) } };
    let oser = |clk: &str, ins: &[String]| -> Result<CellTiming> {
        let mut c = CellTiming { clocks: vec![clk.to_string()], ..Default::default() };
        for p in ins {
            c.setup_hold.push((p.clone(), clk.to_string(), Edge::Pos, io("clk_oposs", "di_clksetpos")?.max, io("clk_oposh", "di_clkholdpos")?.max));
        }
        Ok(c)
    };
    let ides = |clk: &str, outs: &[String]| -> Result<CellTiming> {
        let mut c = CellTiming { clocks: vec![clk.to_string()], ..Default::default() };
        for p in outs {
            c.clk_to_q.push((p.clone(), clk.to_string(), Edge::Pos, io("iclk_q0", "clk_qpos")?));
        }
        Ok(c)
    };
    let names = |pfx: &str, r: std::ops::Range<usize>| -> Vec<String> { r.map(|i| format!("{pfx}{i}")).collect() };
    for (typ, n, tx) in [("OSER4", 4, 2), ("OSER8", 8, 4), ("OSER10", 10, 0), ("OVIDEO", 7, 0)] {
        let mut ins = names("D", 0..n);
        ins.extend(names("TX", 0..tx));
        cells.insert(typ.into(), oser("PCLK", &ins)?);
    }
    cells.insert("ODDR".into(), oser("CLK", &["D0".into(), "D1".into(), "TX".into()])?);
    cells.insert("ODDRC".into(), oser("CLK", &["D0".into(), "D1".into(), "TX".into()])?);
    // 配置後のネットリスト（nextpnr と同じ）では IDES の Q は Q2〜Q9 などに付け替わっている。どちらの名前も入れておく
    for (typ, n) in [("IDES4", 4), ("IDES8", 8), ("IDES10", 10), ("IVIDEO", 7)] {
        cells.insert(typ.into(), ides("PCLK", &names("Q", 0..n + 2))?);
    }
    cells.insert("IDDR".into(), ides("CLK", &["Q0".into(), "Q1".into()])?);
    cells.insert("IDDRC".into(), ides("CLK", &["Q0".into(), "Q1".into()])?);
    Ok(cells)
}

/// BSRAM のセルの遅延の表の名前（`SDP/r1/sync` など）。パラメータは nextpnr のパッキング後の値
/// （READ_MODE・READ_MODE0/1 と RESET_MODE）。BSRAM でない、または nextpnr と同じ扱いのときは `None`。
pub fn bsram_timing_type(dm: &DelayModel, typ: &str, param: &dyn Fn(&str) -> Option<String>) -> Option<String> {
    if !dm.bsram_exact || !matches!(typ, "SP" | "SDP" | "DP" | "ROM") {
        return None;
    }
    let bit = |k: &str| param(k).and_then(|v| i64::from_str_radix(v.trim(), 2).ok()).unwrap_or(0) != 0;
    let rm = if typ == "DP" {
        format!("r{}{}", bit("READ_MODE0") as u8, bit("READ_MODE1") as u8)
    } else {
        format!("r{}", bit("READ_MODE") as u8)
    };
    let rst = if param("RESET_MODE").is_some_and(|v| v.trim() == "ASYNC") { "async" } else { "sync" };
    Some(format!("{typ}/{rm}/{rst}"))
}

/// BSRAM の遅延（Apicula の timing の `bram`）。nextpnr は BSRAM の遅延を扱わない（経路は解析されない）。
/// 出力は READ_MODE = 1（出力レジスタ）なら `clk*_do*`、0（バイパス）なら `clk*_do*_bypass`。
/// 入力はそのポートのクロックに対するセットアップ・ホールド（同期リセットは `*_syn`）。
fn bsram_timings(val: &dyn Fn(&str, &str) -> Option<Delay>, cells: &mut HashMap<String, CellTiming>) -> Result<()> {
    let get = |k: &str| val("bram", k).ok_or_else(|| anyhow!("timing の bram/{k} がない"));
    // (ポートの接頭辞, クロック, 遅延の名前の接頭辞, 出力, 出力の遅延の名前, 入力の (ピンの接頭辞, 本数, 遅延の名前))
    struct Side {
        clk: &'static str,
        key: &'static str,
        outs: Vec<(String, &'static str)>,
        ins: Vec<(String, &'static str)>,
        reset: &'static str,
    }
    let bus = |p: &str, n: usize| -> Vec<String> { (0..n).map(|i| format!("{p}{i}")).collect() };
    let side_a = |data_in: &str, ins_extra: bool| -> Vec<(String, &'static str)> {
        let mut v: Vec<(String, &'static str)> = Vec::new();
        v.extend(bus("ADA", 14).into_iter().map(|p| (p, "ada")));
        v.extend(bus(data_in, if data_in == "DI" { 36 } else { 18 }).into_iter().map(|p| (p, "dia")));
        v.extend(bus("BLKSELA", 3).into_iter().map(|p| (p, "blksel")));
        v.push(("WREA".into(), "wrea"));
        v.push(("CEA".into(), "cea"));
        if ins_extra {
            v.push(("OCEA".into(), "ocea"));
        }
        v
    };
    let side_b = |data_in: Option<&str>| -> Vec<(String, &'static str)> {
        let mut v: Vec<(String, &'static str)> = Vec::new();
        v.extend(bus("ADB", 14).into_iter().map(|p| (p, "adb")));
        if let Some(d) = data_in {
            v.extend(bus(d, 18).into_iter().map(|p| (p, "dib")));
        }
        v.extend(bus("BLKSELB", 3).into_iter().map(|p| (p, "blksel")));
        v.push(("WREB".into(), "wreb"));
        v.push(("CEB".into(), "ceb"));
        v.push(("OCEB".into(), "oceb"));
        v.push(("OCE".into(), "oce"));
        v
    };
    for typ in ["SP", "SDP", "DP", "ROM"] {
        let modes: &[(bool, bool)] =
            if typ == "DP" { &[(false, false), (false, true), (true, false), (true, true)] } else { &[(false, false), (true, false)] };
        for &(ra, rb) in modes {
            for sync in [true, false] {
                let do_key = |base: &'static str, reg: bool| if reg { base.to_string() } else { format!("{base}_bypass") };
                let mut sides: Vec<(Side, bool)> = Vec::new();
                match typ {
                    "SP" => {
                        let mut ins: Vec<(String, &'static str)> = Vec::new();
                        ins.extend(bus("AD", 14).into_iter().map(|p| (p, "ad")));
                        ins.extend(bus("DI", 36).into_iter().map(|p| (p, "di")));
                        ins.extend(bus("BLKSEL", 3).into_iter().map(|p| (p, "blksel")));
                        for (p, k) in [("WRE", "wre"), ("CE", "ce"), ("OCE", "oce")] {
                            ins.push((p.into(), k));
                        }
                        let outs = bus("DO", 36).into_iter().map(|p| (p, "clk_do")).collect();
                        sides.push((Side { clk: "CLK", key: "clk", outs, ins, reset: "RESET" }, ra));
                        // 32/36 ビットではポート B の側にも同じ信号をつなぐ
                        sides.push((Side { clk: "CLKB", key: "clkb", outs: Vec::new(), ins: side_b(None), reset: "RESETB" }, ra));
                    }
                    "SDP" => {
                        sides.push((Side { clk: "CLKA", key: "clka", outs: Vec::new(), ins: side_a("DI", false), reset: "RESETA" }, ra));
                        let outs = bus("DO", 36).into_iter().map(|p| (p, "clkb_do")).collect();
                        sides.push((Side { clk: "CLKB", key: "clkb", outs, ins: side_b(None), reset: "RESETB" }, ra));
                    }
                    "ROM" => {
                        sides.push((Side { clk: "CLKA", key: "clka", outs: Vec::new(), ins: side_a("DIA", true), reset: "RESETA" }, ra));
                        let outs = bus("DO", 36).into_iter().map(|p| (p, "clkb_do")).collect();
                        sides.push((Side { clk: "CLKB", key: "clkb", outs, ins: side_b(None), reset: "RESETB" }, ra));
                    }
                    _ => {
                        let outs = bus("DOA", 18).into_iter().map(|p| (p, "clka_doa")).collect();
                        sides.push((Side { clk: "CLKA", key: "clka", outs, ins: side_a("DIA", true), reset: "RESETA" }, ra));
                        let outs = bus("DOB", 18).into_iter().map(|p| (p, "clkb_dob")).collect();
                        sides.push((Side { clk: "CLKB", key: "clkb", outs, ins: side_b(Some("DIB")), reset: "RESETB" }, rb));
                    }
                }
                let mut c = CellTiming::default();
                for (side, reg) in &sides {
                    c.clocks.push(side.clk.to_string());
                    for (pin, k) in &side.outs {
                        c.clk_to_q.push((pin.clone(), side.clk.to_string(), Edge::Pos, get(&do_key(k, *reg))?));
                    }
                    let mut ins = side.ins.clone();
                    let rk: &'static str = match side.key {
                        "clk" => "reset",
                        "clka" => "reseta",
                        _ => "resetb",
                    };
                    ins.push((side.reset.to_string(), rk));
                    for (pin, k) in ins {
                        let syn = if k.starts_with("reset") && sync { "_syn" } else { "" };
                        let (st, hd) = (format!("{}_{k}_set{syn}", side.key), format!("{}_{k}_hold{syn}", side.key));
                        // 表にない組（clka_ada の代わりに clk_ad など）はポート A の値で代える
                        let pick = |name: &str| get(name).or_else(|_| get(&name.replacen(side.key, "clka", 1)));
                        let (st, hd) = match (pick(&st), pick(&hd)) {
                            (Ok(a), Ok(b)) => (a, b),
                            _ => continue,
                        };
                        c.setup_hold.push((pin, side.clk.to_string(), Edge::Pos, st.max, hd.max));
                    }
                }
                let mode = if typ == "DP" { format!("r{}{}", ra as u8, rb as u8) } else { format!("r{}", ra as u8) };
                cells.insert(format!("{typ}/{mode}/{}", if sync { "sync" } else { "async" }), c);
            }
        }
    }
    Ok(())
}

/// nextpnr（gowin_arch_gen.py の `group == "bram"`）と同じ BSRAM の遅延。出力は常にバイパスの値、ROM は表がない。
fn bsram_timings_nextpnr(val: &dyn Fn(&str, &str) -> Option<Delay>, cells: &mut HashMap<String, CellTiming>) -> Result<()> {
    let get = |k: &str| val("bram", k).ok_or_else(|| anyhow!("timing の bram/{k} がない"));
    let out = |c: &mut CellTiming, clk: &str, bus: &str, n: usize, k: &str| -> Result<()> {
        for i in 0..n {
            c.clk_to_q.push((format!("{bus}{i}"), clk.to_string(), Edge::Pos, get(k)?));
        }
        Ok(())
    };
    let sh = |c: &mut CellTiming, clk: &str, pin: String, k: &str| -> Result<()> {
        c.setup_hold.push((pin, clk.to_string(), Edge::Pos, get(&format!("{k}_set"))?.max, get(&format!("{k}_hold"))?.max));
        Ok(())
    };
    let bus_in = |c: &mut CellTiming, clk: &str, bus: &str, n: usize, k: &str| -> Result<()> {
        for i in 0..n {
            sh(c, clk, format!("{bus}{i}"), k)?;
        }
        Ok(())
    };
    let mut sp = CellTiming { clocks: vec!["CLK".into()], ..Default::default() };
    out(&mut sp, "CLK", "DO", 36, "clk_do_bypass")?;
    bus_in(&mut sp, "CLK", "DI", 36, "clk_di")?;
    bus_in(&mut sp, "CLK", "AD", 14, "clk_ad")?;
    bus_in(&mut sp, "CLK", "BLKSEL", 3, "clk_blksel")?;
    for sig in ["CE", "WRE", "OCE", "RESET"] {
        sh(&mut sp, "CLK", sig.into(), &format!("clk_{}", sig.to_lowercase()))?;
    }
    cells.insert("SP".into(), sp);

    let mut sdp = CellTiming { clocks: vec!["CLKA".into(), "CLKB".into()], ..Default::default() };
    out(&mut sdp, "CLKB", "DO", 36, "clkb_do_bypass")?;
    bus_in(&mut sdp, "CLKA", "DI", 36, "clka_di")?;
    bus_in(&mut sdp, "CLKA", "ADA", 14, "clka_ada")?;
    bus_in(&mut sdp, "CLKB", "ADB", 14, "clkb_adb")?;
    bus_in(&mut sdp, "CLKA", "BLKSELA", 3, "clka_blksel")?;
    bus_in(&mut sdp, "CLKB", "BLKSELB", 3, "clkb_blksel")?;
    for sig in ["CEA", "WREA", "RESETA"] {
        sh(&mut sdp, "CLKA", sig.into(), &format!("clka_{}", sig.to_lowercase()))?;
    }
    for sig in ["CEB", "OCEB", "RESETB"] {
        sh(&mut sdp, "CLKB", sig.into(), &format!("clkb_{}", sig.to_lowercase()))?;
    }
    cells.insert("SDP".into(), sdp);

    let mut dp = CellTiming { clocks: vec!["CLKA".into(), "CLKB".into()], ..Default::default() };
    out(&mut dp, "CLKA", "DOA", 36, "clka_doa_bypass")?;
    out(&mut dp, "CLKB", "DOB", 36, "clkb_dob_bypass")?;
    bus_in(&mut dp, "CLKA", "DIA", 36, "clka_dia")?;
    bus_in(&mut dp, "CLKB", "DIB", 36, "clkb_dib")?;
    bus_in(&mut dp, "CLKA", "ADA", 14, "clka_ada")?;
    bus_in(&mut dp, "CLKB", "ADB", 14, "clkb_adb")?;
    bus_in(&mut dp, "CLKA", "BLKSELA", 3, "clka_blksel")?;
    bus_in(&mut dp, "CLKB", "BLKSELB", 3, "clkb_blksel")?;
    for sig in ["CEA", "OCEA", "WREA", "RESETA"] {
        sh(&mut dp, "CLKA", sig.into(), &format!("clka_{}", sig.to_lowercase()))?;
    }
    for sig in ["CEB", "OCEB", "WREB", "RESETB"] {
        sh(&mut dp, "CLKB", sig.into(), &format!("clkb_{}", sig.to_lowercase()))?;
    }
    cells.insert("DP".into(), dp);
    Ok(())
}

/// SSRAM の遅延（gowin_arch_gen.py の `group == "sram"`）。読み出しは RAD → DO の組み合わせ回路、書き込みは CLK に同期。
/// nextpnr は CLK → DO も持つ（書いた値がそのまま読めるため）。ピン名は nextpnr と同じ DI[0] など。
fn ssram_timings(val: &dyn Fn(&str, &str) -> Option<Delay>, cells: &mut HashMap<String, CellTiming>) -> Result<()> {
    let get = |k: &str| val("sram", k).ok_or_else(|| anyhow!("timing の sram/{k} がない"));
    let mut c = CellTiming { clocks: vec!["CLK".into()], ..Default::default() };
    for d in 0..4 {
        for r in 0..4 {
            c.comb.push((format!("RAD[{r}]"), format!("DO[{d}]"), get(&format!("rad{r}_do"))?));
        }
        c.clk_to_q.push((format!("DO[{d}]"), "CLK".into(), Edge::Pos, get("clk_do")?));
    }
    let mut sh = |pin: String, k: &str| -> Result<()> {
        c.setup_hold.push((pin, "CLK".into(), Edge::Pos, get(&format!("{k}_set"))?.max, get(&format!("{k}_hold"))?.max));
        Ok(())
    };
    for i in 0..4 {
        sh(format!("DI[{i}]"), "clk_di")?;
    }
    sh("WRE".into(), "clk_wre")?;
    for i in 0..4 {
        sh(format!("WAD[{i}]"), &format!("clk_wad{i}"))?;
    }
    cells.insert("RAM16SDP4".into(), c);
    Ok(())
}

/// DSP の乗算器。Apicula の timing の `mult` から作る。nextpnr は DSP の遅延を持たない（DSP を通る経路を解析しない）。
/// 値の意味は Gowin の資料で確かめていないので、名前からの推定:
/// - レジスタなし: すべての入力ビットからすべての出力ビットへ `mdia_mout`（A）・`mdib_mout`（B）・`asign_mout` など
/// - 出力のレジスタ（OUT_REG か PIPE_REG）: DOUT はクロックから `clk_mout_1`。なければ（入力のレジスタだけ）`clk_mout_0`
///   （乗算器を通る分を含むとみる）
/// - 入力のレジスタ（AREG・BREG）: A・B のセットアップ・ホールドは `clk_mdias_0`・`clk_mdiah_0`（B は `clk_mdib*`）。
///   入力のレジスタがなく後ろにレジスタがあれば、セットアップは組合せの遅延（`mdia_mout`）を足したもの
/// - CE・RESET のセットアップ・ホールドは `clk_ces`・`clk_ceh`・`clk_resets`・`clk_reseth`
///
/// 表の名前はレジスタなしなら `MULT9X9`・`MULT18X18`、あれば `MULT18X18/r<AREG><BREG><PIPE_REG><OUT_REG>`（[`cell_timing_type`]）。
/// ポート名は CE・CLK・RESET（配置で付く番号は [`timing_port`] で外す）。
fn dsp_timings(val: &dyn Fn(&str, &str) -> Option<Delay>, cells: &mut HashMap<String, CellTiming>) -> Result<()> {
    let get = |k: &str| val("mult", k).ok_or_else(|| anyhow!("timing の mult/{k} がない"));
    let pget = |k: &str| val("padd", k).ok_or_else(|| anyhow!("timing の padd/{k} がない"));
    let mx = |a: Delay, b: Delay| Delay { min: a.min.max(b.min), max: a.max.max(b.max) };
    // 前置加算器を使う乗算器（配置で PADD の BEL に置いたもの、表の名前の末尾 `+padd`）: A・B は前置加算器を通って乗算器の A へ、
    // C は乗算器の B、ADDSUB は前置加算器の制御
    let pd = mx(pget("pdia_pout")?, pget("pdib_pout")?);
    for padd in [false, true] {
        let sfx = if padd { "+padd" } else { "" };
        let (da, db, dc, ds) = if padd {
            (get("mdia_mout")? + pd, get("mdia_mout")? + pd, get("mdib_mout")?, get("mdia_mout")? + pget("addsub_pout")?)
        } else {
            (get("mdia_mout")?, get("mdib_mout")?, get("mdib_mout")?, get("mdia_mout")?)
        };
        for (name, w, wo) in [("MULT9X9", 9, 18), ("MULT18X18", 18, 36)] {
            for r in 0..16u8 {
                let (ar, br, pr, or) = (r & 8 != 0, r & 4 != 0, r & 2 != 0, r & 1 != 0);
                let mut c = CellTiming::default();
                // (ポート, レジスタ, セットアップの名前, 組合せの遅延)
                let buses = [("A", ar, "mdia", da), ("B", br, "mdib", db), ("C", br, "mdib", dc), ("ADDSUB", ar, "mdia", ds)];
                if r == 0 {
                    let mut ins: Vec<(String, Delay)> = Vec::new();
                    for (bus, _, _, d) in buses {
                        if bus == "ADDSUB" {
                            ins.push((bus.into(), d));
                        } else {
                            ins.extend((0..w).map(|i| (format!("{bus}{i}"), d)));
                        }
                    }
                    for (p, k) in [("ASIGN", "asign_mout"), ("BSIGN", "bsign_mout"), ("ASEL", "asel_mout"), ("BSEL", "bsel_mout")] {
                        ins.push((p.to_string(), get(k)?));
                    }
                    for (p, d) in &ins {
                        for o in 0..wo {
                            c.comb.push((p.clone(), format!("DOUT{o}"), *d));
                        }
                    }
                    cells.insert(format!("{name}{sfx}"), c);
                    continue;
                }
                let clk = "CLK".to_string();
                c.clocks.push(clk.clone());
                let out_reg = pr || or;
                let q = get(if out_reg { "clk_mout_1" } else { "clk_mout_0" })?;
                for o in 0..wo {
                    c.clk_to_q.push((format!("DOUT{o}"), clk.clone(), Edge::Pos, q));
                }
                for (bus, reg, k, comb) in buses {
                    let names: Vec<String> = if bus == "ADDSUB" { vec![bus.to_string()] } else { (0..w).map(|i| format!("{bus}{i}")).collect() };
                    let (st, hd) = if reg {
                        (get(&format!("clk_{k}s_0"))?.max, get(&format!("clk_{k}h_0"))?.max)
                    } else if out_reg {
                        (comb.max + get(&format!("clk_{k}s_0"))?.max, get(&format!("clk_{k}h_0"))?.max)
                    } else {
                        // このポートはレジスタを通らず、出力もレジスタでない: 組合せ
                        for n in &names {
                            for o in 0..wo {
                                c.comb.push((n.clone(), format!("DOUT{o}"), comb));
                            }
                        }
                        continue;
                    };
                    for n in &names {
                        c.setup_hold.push((n.clone(), clk.clone(), Edge::Pos, st, hd));
                    }
                }
                for (p, k) in [("CE", "ce"), ("RESET", "reset")] {
                    c.setup_hold.push((p.into(), clk.clone(), Edge::Pos, get(&format!("clk_{k}s"))?.max, get(&format!("clk_{k}h"))?.max));
                }
                cells.insert(format!("{name}/r{}{}{}{}{sfx}", ar as u8, br as u8, pr as u8, or as u8), c);
            }
        }
    }
    Ok(())
}

/// 遅延の表の名前。BSRAM は [`bsram_timing_type`]、DSP の乗算器はレジスタを使えば `MULT18X18/r1101` など。
/// それ以外はセルの種類のまま。
pub fn cell_timing_type(dm: &DelayModel, typ: &str, param: &dyn Fn(&str) -> Option<String>) -> String {
    // IO の中の FF。公式ツールのタイミング解析と同じく、論理セルの FF と同じ値を使う
    if let Some(t) = typ.strip_prefix("OREG_").or_else(|| typ.strip_prefix("IREG_")) {
        return t.to_string();
    }
    if let Some(t) = bsram_timing_type(dm, typ, param) {
        return t;
    }
    if matches!(typ, "MULTALU18X18" | "MULTADDALU18X18" | "MULTALU36X18" | "MULT36X36") {
        // レジスタを使う段の名前を並べる（`MULTALU18X18/AREG,OUT_REG` など）。表は [`DelayModel::cell_timing`] で作る
        let regs: Vec<&str> = ALU_DSP_REGS.iter().copied().filter(|k| param(k).is_some_and(|v| v.chars().any(|c| c == '1'))).collect();
        return format!("{typ}/{}", regs.join(","));
    }
    if matches!(typ, "MULT9X9" | "MULT18X18") {
        let bit = |k: &str| param(k).is_some_and(|v| v.chars().any(|c| c == '1')) as u8;
        let r = [bit("AREG"), bit("BREG"), bit("PIPE_REG"), bit("OUT_REG")];
        // 前置加算器を使うもの（属性 PADD）
        let sfx = if bit("PADD") != 0 { "+padd" } else { "" };
        if r.iter().any(|b| *b != 0) {
            return format!("{typ}/r{}{}{}{}{sfx}", r[0], r[1], r[2], r[3]);
        }
        return format!("{typ}{sfx}");
    }
    typ.to_string()
}

/// 遅延の表でのポート名。DSP の乗算器の CE・CLK・RESET は配置で共有の入力の番号が付く（CE2 など）ので外す。
pub fn timing_port(typ: &str, port: &str) -> String {
    if typ.starts_with("MULT") {
        for p in ["CE", "CLK", "RESET"] {
            if let Some(rest) = port.strip_prefix(p)
                && !rest.is_empty()
                && rest.chars().all(|c| c.is_ascii_digit())
            {
                return p.to_string();
            }
        }
    }
    port.to_string()
}

const ALU_DSP_REGS: &[&str] = &[
    "OUT0_REG", "OUT1_REG", "AREG", "BREG", "CREG", "DREG", "A0REG", "A1REG", "B0REG", "B1REG", "ASIGN_REG", "BSIGN_REG", "DSIGN_REG", "ASIGN0_REG",
    "ASIGN1_REG", "BSIGN0_REG", "BSIGN1_REG", "ACCLOAD_REG0", "ACCLOAD_REG1", "PIPE_REG", "PIPE0_REG", "PIPE1_REG", "OUT_REG",
];

/// MULTALU18X18・MULTADDALU18X18 の遅延の元。Apicula の timing の `mult`・`multadd`（乗算器）と `alu54`（54 ビットの ALU）
/// から取る。値の意味は Gowin の資料で確かめていないので、大きめに見積もる（乗算器と ALU の遅延の和など）。
fn alu_dsp_base(val: &dyn Fn(&str, &str) -> Option<Delay>) -> Result<HashMap<&'static str, Delay>> {
    let get = |g: &str, k: &str| val(g, k).ok_or_else(|| anyhow!("timing の {g}/{k} がない"));
    let mx = |a: Delay, b: Delay| Delay { min: a.min.max(b.min), max: a.max.max(b.max) };
    let sh = |g: &str, k: &str| -> Result<Delay> { Ok(Delay { min: 0, max: get(g, k)?.max }) };
    let mut m = HashMap::new();
    let mul = mx(mx(get("mult", "mdia_mout")?, get("mult", "mdib_mout")?), mx(get("multadd", "mdia0_mout")?, get("multadd", "mdib1_mout")?));
    let sign = mx(mx(get("mult", "asign_mout")?, get("mult", "bsign_mout")?), mx(get("multadd", "asign0_mout")?, get("multadd", "bsign1_mout")?));
    let alu_m = mx(get("alu54", "md0_dout")?, get("alu54", "md1_dout")?);
    m.insert("mul", mx(mul, sign) + alu_m); // A・B・符号 → DOUT
    m.insert("mul_pipe", mx(mul, sign)); // A・B・符号 → 乗算器の出力（PIPE のレジスタ）
    m.insert("alu_m", alu_m); // 乗算器の出力 → DOUT
    m.insert("add", mx(mx(get("alu54", "inc_dout")?, get("alu54", "ina_dout")?), get("alu54", "inb_dout")?)); // C・D → DOUT
    m.insert("ctl", mx(get("alu54", "alusel_dout")?, get("alu54", "alumode_dout")?)); // ACCLOAD → DOUT
    m.insert("cas", get("alu54", "cin_dout")?); // 鎖の入力 CASI → DOUT
    // MULT36X36（Apicula の timing の `mult36x36`）
    // Apicula の値は mult（18x18）と同じで、2 つのマクロの ALU を鎖で通る分が入っていないとみて、ALU の遅延を 2 回足す
    let m36 = mx(mx(get("mult36x36", "mdia_mout")?, get("mult36x36", "mdib_mout")?), mx(get("mult36x36", "asign_mout")?, get("mult36x36", "bsign_mout")?));
    m.insert("m36", m36 + alu_m + alu_m);
    m.insert("m36_clk_in", get("mult36x36", "clk_mout_0")? + alu_m + alu_m);
    m.insert("m36_clk_out", get("mult36x36", "clk_mout_1")?);
    m.insert("m36_setup", mx(sh("mult36x36", "clk_mdias_0")?, sh("mult36x36", "clk_mdibs_0")?));
    m.insert("m36_hold", mx(sh("mult36x36", "clk_mdiah_0")?, sh("mult36x36", "clk_mdibh_0")?));
    m.insert("clk_mul_in", mx(get("mult", "clk_mout_0")?, get("mult", "clk_mout_1")?)); // 入力・PIPE のレジスタ → 乗算器の出力
    m.insert("clk_dout", mx(get("alu54", "clk_dout_pos_0")?, get("alu54", "clk_dout_pos_1")?)); // 出力のレジスタ → DOUT
    m.insert("setup_mul", mx(sh("mult", "clk_mdias_0")?, sh("mult", "clk_mdibs_0")?));
    m.insert("hold_mul", mx(sh("mult", "clk_mdiah_0")?, sh("mult", "clk_mdibh_0")?));
    m.insert("setup_add", mx(sh("alu54", "clk_incs_pos_0")?, sh("alu54", "clk_incs_pos_1")?));
    m.insert("hold_add", mx(sh("alu54", "clk_inch_pos_0")?, sh("alu54", "clk_inch_pos_1")?));
    m.insert("setup_out", mx(sh("alu54", "clk_md0s_pos")?, sh("alu54", "clk_md1s_pos")?));
    m.insert("hold_out", mx(sh("alu54", "clk_md0h_pos")?, sh("alu54", "clk_md1h_pos")?));
    m.insert("setup_ctl", mx(sh("alu54", "clk_alusels_pos_0")?, sh("alu54", "clk_alusels_pos_1")?));
    m.insert("hold_ctl", mx(sh("alu54", "clk_aluselh_pos_0")?, sh("alu54", "clk_aluselh_pos_1")?));
    m.insert("setup_ce", sh("mult", "clk_ces")?);
    m.insert("hold_ce", sh("mult", "clk_ceh")?);
    m.insert("setup_rst", sh("mult", "clk_resets")?);
    m.insert("hold_rst", sh("mult", "clk_reseth")?);
    Ok(m)
}

impl DelayModel {
    /// セルの種類（[`cell_timing_type`] の名前）の遅延の表。MULTALU18X18・MULTADDALU18X18 はレジスタの組ごとにここで作る。
    pub fn cell_timing(&self, typ: &str) -> Option<std::borrow::Cow<'_, CellTiming>> {
        if let Some(t) = self.cells.get(typ) {
            return Some(std::borrow::Cow::Borrowed(t));
        }
        let (kind, regs) = typ.split_once('/')?;
        if !matches!(kind, "MULTALU18X18" | "MULTADDALU18X18" | "MULTALU36X18" | "MULT36X36") || self.dsp_alu.is_empty() {
            return None;
        }
        let regs: Vec<&str> = regs.split(',').filter(|r| !r.is_empty()).collect();
        Some(std::borrow::Cow::Owned(match kind {
            "MULTALU36X18" | "MULT36X36" => wide_dsp_timing(&self.dsp_alu, kind == "MULT36X36", &regs),
            _ => alu_dsp_timing(&self.dsp_alu, kind == "MULTALU18X18", &regs),
        }))
    }
}

/// MULTALU18X18・MULTADDALU18X18 の遅延の表（ピン名は nextpnr のパッキング後の A01、C5、ACCLOAD0、ALUSEL4 など）。
/// 入力ごとに、その入力のレジスタ → PIPE のレジスタ（A・B・符号だけ）→ 出力のレジスタ → DOUT の順に、最初にあるレジスタで
/// 止まる（セットアップ）。どれもなければ DOUT への組合せの遅延。DOUT は出力のレジスタがあればそこから、なければ途中の
/// レジスタ（入力か PIPE）から乗算器と ALU を通る遅延（大きめ）。
fn alu_dsp_timing(b: &HashMap<&'static str, Delay>, alu: bool, regs: &[&str]) -> CellTiming {
    let r = |k: &str| regs.contains(&k);
    let d = |k: &str| b[k];
    let clk = "CLK".to_string();
    let mut c = CellTiming::default();
    let out_reg = r("OUT_REG");
    // (ポート名, 種類, そのポートのレジスタ, PIPE のレジスタ)
    let mut ins: Vec<(String, &str, bool, bool)> = Vec::new();
    let pipe_any = r("PIPE_REG") || r("PIPE0_REG") || r("PIPE1_REG");
    for k in 0..2 {
        let (ar, br, pr) = if alu {
            (r("AREG"), r("BREG"), r("PIPE_REG"))
        } else {
            (r(&format!("A{k}REG")), r(&format!("B{k}REG")), r(&format!("PIPE{k}_REG")))
        };
        for i in 0..18 {
            ins.push((format!("A{i}{k}"), "mul", ar, pr));
            ins.push((format!("B{i}{k}"), "mul", br, pr));
        }
        let (asr, bsr) = if alu {
            (r("ASIGN_REG"), r("BSIGN_REG"))
        } else {
            (r(&format!("ASIGN{k}_REG")), r(&format!("BSIGN{k}_REG")))
        };
        ins.push((format!("ASIGN{k}"), "mul", asr, if alu { r("PIPE_REG") } else { r(&format!("PIPE{k}_REG")) }));
        ins.push((format!("BSIGN{k}"), "mul", bsr, if alu { r("PIPE_REG") } else { r(&format!("PIPE{k}_REG")) }));
        if !alu {
            ins.push((format!("ASEL{k}"), "mul", false, r(&format!("PIPE{k}_REG"))));
            ins.push((format!("BSEL{k}"), "mul", false, r(&format!("PIPE{k}_REG"))));
        }
    }
    for i in 0..54 {
        ins.push((format!("C{i}"), "add", r("CREG"), false));
        if alu {
            ins.push((format!("D{i}"), "add", r("DREG"), false));
        }
    }
    // 鎖の入力（CASI）。鎖でつないだものだけポートが残る（`gowin-place` の dsp.rs）
    for i in 0..55 {
        ins.push((format!("CASI[{i}]"), "cas", false, false));
    }
    if alu {
        ins.push(("DSIGN".into(), "add", r("DSIGN_REG"), false));
        ins.push(("ACCLOAD0".into(), "ctl", r("ACCLOAD_REG0"), false));
        ins.push(("ACCLOAD1".into(), "ctl", r("ACCLOAD_REG0"), false));
    } else {
        ins.push(("ALUSEL4".into(), "ctl", r("ACCLOAD_REG0"), false));
        ins.push(("ALUSEL6".into(), "ctl", r("ACCLOAD_REG0"), false));
    }
    let any_reg = !regs.is_empty();
    // 出力: DOUT と鎖の出力 CASO（DOUT と同じ値）
    let outs: Vec<String> = (0..54).map(|o| format!("DOUT{o}")).chain((0..55).map(|o| format!("CASO[{o}]"))).collect();
    for (p, kind, in_reg, pipe) in &ins {
        let comb = d(kind);
        if *in_reg {
            let (s, h) = match *kind {
                "mul" => ("setup_mul", "hold_mul"),
                "add" => ("setup_add", "hold_add"),
                _ => ("setup_ctl", "hold_ctl"),
            };
            c.setup_hold.push((p.clone(), clk.clone(), Edge::Pos, d(s).max, d(h).max));
        } else if *kind == "mul" && *pipe {
            c.setup_hold.push((p.clone(), clk.clone(), Edge::Pos, d("mul_pipe").max + d("setup_mul").max, d("hold_mul").max));
        } else if out_reg {
            c.setup_hold.push((p.clone(), clk.clone(), Edge::Pos, comb.max + d("setup_out").max, d("hold_out").max));
        } else {
            for o in &outs {
                c.comb.push((p.clone(), o.clone(), comb));
            }
        }
    }
    if any_reg {
        c.clocks.push(clk.clone());
        let q = if out_reg { d("clk_dout") } else if pipe_any { d("clk_mul_in") + d("alu_m") } else { d("clk_mul_in") + d("alu_m") };
        for o in &outs {
            c.clk_to_q.push((o.clone(), clk.clone(), Edge::Pos, q));
        }
        c.setup_hold.push(("CE".into(), clk.clone(), Edge::Pos, d("setup_ce").max, d("hold_ce").max));
        c.setup_hold.push(("RESET".into(), clk.clone(), Edge::Pos, d("setup_rst").max, d("hold_rst").max));
    }
    c
}

/// MULTALU36X18・MULT36X36 の遅延の表（ピン名は [`alu_dsp_timing`] と同じくパッキング後のもの）。
/// MULTALU36X18 は 2 つの乗算器の積を ALU で足す（MULTALU18X18 と同じ遅延とみる）。MULT36X36 は Apicula の timing の
/// `mult36x36` の値に、ALU の遅延を 2 回足したもの（Apicula の値は 18x18 の `mult` と同じで、マクロ 0 の ALU から鎖で
/// マクロ 1 の ALU に渡す分が入っていないとみる）。レジスタは入力（AREG・BREG・CREG・符号）・PIPE・出力（OUT_REG、
/// MULT36X36 は OUT0_REG・OUT1_REG のどちらか）を見る（出力のレジスタは両方そろっているときだけ出力のレジスタとして扱う）。
fn wide_dsp_timing(b: &HashMap<&'static str, Delay>, m36: bool, regs: &[&str]) -> CellTiming {
    let r = |k: &str| regs.contains(&k);
    let d = |k: &str| b[k];
    let clk = "CLK".to_string();
    let mut c = CellTiming::default();
    let alu2 = Delay { min: 0, max: 0 };
    let out_reg = if m36 { r("OUT0_REG") && r("OUT1_REG") } else { r("OUT_REG") };
    let nout = if m36 { 72 } else { 54 };
    let mut ins: Vec<(String, &str, bool)> = Vec::new();
    for k in 0..2 {
        for i in 0..if m36 { 36 } else { 18 } {
            ins.push((format!("A{i}{k}"), "mul", r("AREG")));
            if m36 {
                ins.push((format!("B{i}{k}"), "mul", r("BREG")));
            }
        }
        ins.push((format!("ASIGN{k}"), "mul", r("ASIGN_REG")));
        ins.push((format!("BSIGN{k}"), "mul", r("BSIGN_REG")));
    }
    if !m36 {
        for i in 0..36 {
            ins.push((format!("B{i}"), "mul", r("BREG")));
        }
        for i in 0..54 {
            ins.push((format!("C{i}"), "add", r("CREG")));
        }
        ins.push(("ALUSEL4".into(), "ctl", r("ACCLOAD_REG0")));
        ins.push(("ALUSEL6".into(), "ctl", r("ACCLOAD_REG0")));
    }
    let pipe = r("PIPE_REG");
    for (p, kind, in_reg) in &ins {
        // MULT36X36 は Apicula の `mult36x36` の値
        let comb = if m36 { d("m36") } else { d(kind) + alu2 };
        if *in_reg {
            let (s, h) = match *kind {
                _ if m36 => ("m36_setup", "m36_hold"),
                "mul" => ("setup_mul", "hold_mul"),
                "add" => ("setup_add", "hold_add"),
                _ => ("setup_ctl", "hold_ctl"),
            };
            c.setup_hold.push((p.clone(), clk.clone(), Edge::Pos, d(s).max, d(h).max));
        } else if *kind == "mul" && pipe && !m36 {
            c.setup_hold.push((p.clone(), clk.clone(), Edge::Pos, d("mul_pipe").max + d("setup_mul").max, d("hold_mul").max));
        } else if out_reg {
            let (st, hd) = if m36 { ("m36_setup", "m36_hold") } else { ("setup_out", "hold_out") };
            c.setup_hold.push((p.clone(), clk.clone(), Edge::Pos, comb.max + d(st).max, d(hd).max));
        } else {
            for o in 0..nout {
                c.comb.push((p.clone(), format!("DOUT{o}"), comb));
            }
        }
    }
    if !regs.is_empty() {
        c.clocks.push(clk.clone());
        let q = match (m36, out_reg) {
            (true, true) => d("m36_clk_out"),
            (true, false) => d("m36_clk_in"),
            (false, true) => d("clk_dout"),
            (false, false) => d("clk_mul_in") + d("alu_m"),
        };
        for o in 0..nout {
            c.clk_to_q.push((format!("DOUT{o}"), clk.clone(), Edge::Pos, q));
        }
        c.setup_hold.push(("CE".into(), clk.clone(), Edge::Pos, d("setup_ce").max, d("hold_ce").max));
        c.setup_hold.push(("RESET".into(), clk.clone(), Edge::Pos, d("setup_rst").max, d("hold_rst").max));
    }
    c
}
