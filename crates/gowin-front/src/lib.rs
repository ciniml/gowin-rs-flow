//! Veryl の解析 IR を WIR に下ろすフロントエンド。
//! Veryl のクレートへの依存はこのクレートに閉じ込める（解析 IR は Veryl の内部 API で、版ごとに変わるため）。

pub mod analyze;
pub mod lower;

pub use analyze::{Analyzed, analyze_project};
pub use lower::{lower, lower_in};

use anyhow::Context as _;

use std::path::Path;

/// `Veryl.toml` の `[metadata.gowin]` 表から読む設定。
#[derive(Debug, Clone, Default)]
pub struct GowinConfig {
    pub top: Option<String>,
    pub device: Option<String>,
    pub family: Option<String>,
    pub constraints: Vec<String>,
    /// SystemVerilog で書かれた IP のファイル（Yosys で合成して取り込む）。
    pub sv_sources: Vec<String>,
    /// 普通の IO に使う兼用ピンの種類（`gpio_pins = ["SSPI", "READY", "DONE"]`。公式ツールの use_sspi_as_gpio など）。
    pub gpio_pins: Vec<String>,
    /// SerDes の CSR ファイル（`serdes_csr = "serdes.csr"`。公式ツールの SerDes の IP が出す `.csr`。プロジェクトからの相対パス）。
    /// ビットストリームに CSR の書き込みとして入れる。
    pub serdes_csr: Option<String>,
    /// 読み書きのクロックが同じ SDPB で、同じ番地への読み書きが同時に起きたときの扱い（`bsram_collision`）:
    /// `"forward"` なら書き込む前の値を正しく出す論理を足す（Yosys と同じ）。既定（`"undefined"`）は足さない（公式ツールと同じ）。
    pub bsram_collision_forward: bool,
}

impl GowinConfig {
    /// プロジェクトの Veryl.toml だけを読む。Veryl.toml がなく gowin.toml があれば、そちら（SV だけのプロジェクト）。
    pub fn read(dir: &Path) -> anyhow::Result<Self> {
        if let Some(c) = Self::read_sv_project(dir)? {
            return Ok(c);
        }
        let toml = veryl_metadata::Metadata::search_from(dir)
            .with_context(|| format!("Veryl.toml も gowin.toml も見つからない: {}", dir.display()))?;
        let m = veryl_metadata::Metadata::load(&toml).with_context(|| format!("読み込めない: {}", toml.display()))?;
        Ok(GowinConfig::from_metadata(&m))
    }

    /// SV だけのプロジェクトの設定 `<dir>/gowin.toml`（キーは `[metadata.gowin]` と同じものを最上位に書く。
    /// `sv_sources` はトップを含むすべての SV のファイル）。`dir` に Veryl.toml があるか gowin.toml がなければ None。
    pub fn read_sv_project(dir: &Path) -> anyhow::Result<Option<Self>> {
        let path = dir.join("gowin.toml");
        if dir.join("Veryl.toml").exists() || !path.exists() {
            return Ok(None);
        }
        let txt = std::fs::read_to_string(&path).with_context(|| format!("読み込めない: {}", path.display()))?;
        let t: toml::Table = txt.parse().with_context(|| format!("TOML として読めない: {}", path.display()))?;
        Ok(Some(Self::from_table(&t)))
    }

    pub fn from_metadata(m: &veryl_metadata::Metadata) -> Self {
        match m.metadata.get("gowin").and_then(|v| v.as_table()) {
            Some(t) => Self::from_table(t),
            None => GowinConfig::default(),
        }
    }

    fn from_table(t: &toml::Table) -> Self {
        let mut c = GowinConfig::default();
        {
            let s = |k: &str| t.get(k).and_then(|v| v.as_str()).map(String::from);
            c.top = s("top");
            c.device = s("device");
            c.family = s("family");
            c.serdes_csr = s("serdes_csr");
            match s("bsram_collision").as_deref() {
                None | Some("undefined") => {}
                Some("forward") => c.bsram_collision_forward = true,
                Some(v) => eprintln!("警告: bsram_collision = \"{v}\" は知らない値（\"undefined\" か \"forward\"）。\"undefined\" とする"),
            }
            if let Some(a) = t.get("constraints").and_then(|v| v.as_array()) {
                c.constraints = a.iter().filter_map(|v| v.as_str().map(String::from)).collect();
            }
            if let Some(a) = t.get("sv_sources").and_then(|v| v.as_array()) {
                c.sv_sources = a.iter().filter_map(|v| v.as_str().map(String::from)).collect();
            }
            if let Some(a) = t.get("gpio_pins").and_then(|v| v.as_array()) {
                c.gpio_pins = a.iter().filter_map(|v| v.as_str().map(String::from)).collect();
            }
        }
        c
    }
}

/// プロジェクトを解析して WIR に下ろす。`top` を省くと `[metadata.gowin] top` を使う。
pub fn lower_project(dir: &Path, top: Option<&str>) -> anyhow::Result<(wir::Design, GowinConfig, Analyzed)> {
    let a = analyze_project(dir)?;
    let cfg = GowinConfig::from_metadata(&a.metadata);
    let top = top
        .map(String::from)
        .or_else(|| cfg.top.clone())
        .ok_or_else(|| anyhow::anyhow!("トップモジュールを --top か [metadata.gowin] top で指定する"))?;
    let d = lower_in(&a.ir, &top, &a.metadata.build, dir)?;
    Ok((d, cfg, a))
}
