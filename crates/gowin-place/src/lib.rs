//! パッキングと配置。
//!
//! 入力は Gowin のセル（IBUF/OBUF、LUT1〜4、ALU、DFF 系）からなる Yosys 形式の JSON（`veryl-gowin synth` の出力）。
//! 出力は nextpnr の `--write` と同じ形の配置済みネットリスト（セルに NEXTPNR_BEL。配線は空）で、
//! `gowin_route` で配線し、`gowin_bitgen` でビットストリームにする。

pub mod bsram;
pub mod dsp;
pub mod dsp5a;
pub mod iologic;
pub mod cst;
pub mod design;
pub mod pack;
pub mod lutpins;
pub mod place;
pub mod region;
pub mod timing;

use anyhow::Result;
use gowin_chipdb::arch::Arch;
use gowin_chipdb::Device;
use gowin_sta::delay::DelayModel;

pub use place::{NoRoom, PlaceOptions};

pub struct PlaceResult {
    pub json: serde_json::Value,
    /// 配置の費用（HPWL の和）。
    pub cost: f64,
    pub luts: usize,
    /// `luts` のうち、FF の D に入れるための素通しの LUT（公式ツールは LUT として数えない）。
    pub pass_luts: usize,
    pub alus: usize,
    pub ffs: usize,
    /// IO の中に入れた FF（`ffs` には数えない）。
    pub io_ffs: usize,
    /// 配置から見積もった最小周期（ps）。クロックがなければ 0。
    pub est_period: i64,
    /// 同じく、クロックのネットの名前ごとの最小周期（ps）。
    pub est_clocks: Vec<(String, i64)>,
}

/// ネットリストをパッキングして配置する。
pub fn place_netlist(
    dev: &Device,
    arch: &Arch,
    netlist: &serde_json::Value,
    top: Option<&str>,
    cst_src: &str,
    partno: &str,
    opts: &PlaceOptions,
    dm: &DelayModel,
    table: &timing::DelayTable,
) -> Result<PlaceResult> {
    let mut d = design::Design::from_json(netlist, top)?;
    let cst = cst::Cst::parse(cst_src)?;
    let packed = pack::pack(&mut d, dev, &cst, partno, opts.io_ff, &opts.gpio_pins)?;
    lutpins::assign(&mut d, dm, None);
    let (cost, est) = place::place(&mut d, &packed, arch, opts, dm, table)?;
    // 位置が決まったので、実際の距離で決め直す
    lutpins::assign(&mut d, dm, Some(table));
    let count = |p: &str| d.cells.iter().filter(|c| !c.dead && c.typ.starts_with(p)).count();
    let (luts, alus, ffs, io_ffs) = (count("LUT"), count("ALU"), count("DFF"), count(iologic::OREG) + count(iologic::IREG));
    let pass_luts = d.cells.iter().filter(|c| !c.dead && c.typ.starts_with("LUT") && c.name.ends_with(pack::PASSTHROUGH_SUFFIX)).count();
    let mut json = d.to_json(&dev.family, partno);
    if !opts.gpio_pins.is_empty() {
        json["modules"][&d.top]["settings"]["packer.gpio_pins"] = serde_json::Value::String(opts.gpio_pins.join(","));
    }
    let est_period = est.iter().map(|c| c.1).max().unwrap_or(0);
    let est_clocks = est.into_iter().map(|(n, p)| (d.nets[n].name.clone(), p)).collect();
    Ok(PlaceResult { json, cost, luts, pass_luts, alus, ffs, io_ffs, est_period, est_clocks })
}
