//! Veryl プロジェクトを解析して、elaborate 済みの解析 IR を得る。
//!
//! `veryl` クレートの `pipeline::analyze()` と同じ手順を、重い依存（mdbook・tokio・
//! シミュレータなど）を持つ `veryl` クレートを使わずに `veryl-parser` /
//! `veryl-analyzer` / `veryl-metadata` だけで行う。増分キャッシュは使わない。

use std::fs;
use std::path::{Path, PathBuf};

use anyhow::{Context as _, Result, bail};
use veryl_analyzer::ir::Ir;
use veryl_analyzer::{Analyzer, AnalyzerError};
use veryl_metadata::Metadata;
use veryl_parser::Parser;

/// 解析の結果。
pub struct Analyzed {
    pub metadata: Metadata,
    pub ir: Ir,
    /// エラーではない診断（警告）。
    pub warnings: Vec<AnalyzerError>,
}

/// `dir` から上にたどって見つかる `Veryl.toml` のプロジェクトを解析する。
pub fn analyze_project(dir: &Path) -> Result<Analyzed> {
    let toml = Metadata::search_from(dir)
        .with_context(|| format!("Veryl.toml が見つからない: {}", dir.display()))?;
    let mut metadata =
        Metadata::load(&toml).with_context(|| format!("読み込めない: {}", toml.display()))?;
    let paths = metadata
        .paths::<PathBuf>(&[], true, true)
        .context("ソースファイルの列挙に失敗")?;

    let analyzer = Analyzer::new(&metadata);
    let mut warnings = Vec::new();
    let mut errors = Vec::new();

    let mut parsed = Vec::new();
    for path in &paths {
        let input = fs::read_to_string(&path.src)
            .with_context(|| format!("読み込めない: {}", path.src.display()))?;
        // 埋め込みの SystemVerilog は合成で読まない。そこにメモリの初期値があると、黙って消える
        if input.contains("embed") && input.contains("$readmem") {
            log::warn!(
                "{}: 埋め込みの SystemVerilog（embed）の中の $readmemh などは読まない（メモリの初期値は Veryl の initial に書く。always_ff でも書くメモリには #[allow(initial_assign)] を付ける）",
                path.src.display()
            );
        }
        let parser = Parser::parse(&input, &path.src)
            .map_err(|e| anyhow::anyhow!("{}: 構文エラー: {e}", path.src.display()))?;
        split(analyzer.analyze_pass1(&path.prj, &parser.veryl), &mut errors, &mut warnings);
        parsed.push((path.prj.clone(), parser));
    }
    split(Analyzer::analyze_post_pass1(), &mut errors, &mut warnings);

    let mut ir = Ir::default();
    let mut context = veryl_analyzer::Context::default();
    for (prj, parser) in &parsed {
        context.set_project_name(prj);
        split(
            analyzer.analyze_pass2(&parser.veryl, &mut context, Some(&mut ir)),
            &mut errors,
            &mut warnings,
        );
    }
    split(Analyzer::analyze_post_pass2(&ir), &mut errors, &mut warnings);

    if !errors.is_empty() {
        let mut msg = String::new();
        for e in &errors {
            msg.push_str(&format!("{e}\n"));
        }
        bail!("Veryl の解析エラー（{} 件）:\n{msg}", errors.len());
    }

    Ok(Analyzed {
        metadata,
        ir,
        warnings,
    })
}

fn split(xs: Vec<AnalyzerError>, errors: &mut Vec<AnalyzerError>, warnings: &mut Vec<AnalyzerError>) {
    for x in xs {
        if x.is_error() {
            errors.push(x);
        } else {
            warnings.push(x);
        }
    }
}
