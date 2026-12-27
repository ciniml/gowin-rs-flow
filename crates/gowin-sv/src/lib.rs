//! SystemVerilog（合成できる部分）を WIR に下ろすフロントエンド。
//!
//! 1. [`pp`]: 前処理（`define・`include・`ifdef。全部のファイルを 1 つのコンパイル単位にする）
//! 2. [`lex`]・[`parse`]: 字句解析と再帰下降の構文解析（[`ast`]）
//! 3. [`elab`]: 階層の展開（パラメータ・generate・パッケージ・インターフェース）。信号ごとに仮配線（Buf）を置く
//! 4. [`expr`]・[`process`]: 式と文を記号実行して語レベルのセルにする。always は最後の値を FF の D か配線の駆動にする
//! 5. [`usage`]: 配列の使われ方を調べ、メモリ（RAM・ROM）にするか、レジスタにするかを決める
//! 6. [`finish`]: 定数の畳み込み、ラッチ・多重駆動の検出
//!
//! 出力の形は Veryl のフロントエンド（gowin-front）にそろえてある。FF のイネーブル・同期リセットの取り出し、読み出しの FF の
//! 取り込み、BSRAM・DSP の割り当ては gowin-synth が行う。

mod ast;
mod build;
mod elab;
mod expr;
mod finish;
mod lex;
mod parse;
mod pp;
mod process;
mod types;
mod usage;

use std::collections::{BTreeMap, HashSet};
use std::path::{Path, PathBuf};

use anyhow::{Result, anyhow};
use wir::{Design, Param};

/// 読んだ SV のファイル（構文木まで）。
pub struct Sources {
    src: pp::Source,
    unit: parse::Unit,
    /// `$readmemh` の相対パスを探す場所。
    dirs: Vec<PathBuf>,
}

impl Sources {
    /// `files` を順に読む。`prims` は Gowin のプリミティブの宣言（中身のないモジュール）。
    pub fn read(files: &[PathBuf], prims: &str, dir: &Path) -> Result<Sources> {
        let mut dirs = vec![dir.to_path_buf()];
        for f in files {
            let d = f.parent().unwrap_or(Path::new("")).to_path_buf();
            if !dirs.contains(&d) {
                dirs.push(d);
            }
        }
        Self::parse(pp::preprocess(files, &[])?, prims, dirs)
    }

    /// 文字列から読む（テスト用）。
    pub fn from_text(text: &str, prims: &str) -> Result<Sources> {
        Self::parse(pp::preprocess_str("text.sv", text)?, prims, vec![])
    }

    fn parse(mut src: pp::Source, prims: &str, dirs: Vec<PathBuf>) -> Result<Sources> {
        let start = src.append("gowin_prims.v", prims)?;
        let at = |src: &pp::Source, (pos, m): (u32, String)| {
            let (f, l) = src.locate(pos);
            anyhow!("{}:{l}: {m}", f.display())
        };
        let toks = lex::lex(&src.text).map_err(|e| at(&src, e))?;
        let mut unit = parse::Parser::new(toks).unit().map_err(|e| at(&src, e))?;
        let prims: HashSet<ast::Name> = unit.modules.iter().filter(|m| m.pos >= start).map(|m| m.name.clone()).collect();
        for m in &mut unit.modules {
            // 使う側のファイルにある、プリミティブと同じ名前で中身のない宣言（Gowin EDA の gw_jtag.v など）もプリミティブ
            m.prim = m.pos >= start || prims.contains(&m.name) && m.is_empty();
        }
        Ok(Sources { src, unit, dirs })
    }

    /// ファイルで定義されているモジュールの名前（プリミティブの宣言は除く）。
    pub fn module_names(&self) -> impl Iterator<Item = &str> {
        self.unit.modules.iter().filter(|m| !m.prim && m.kind == ast::MK::Module).map(|m| &*m.name)
    }

    /// `top` を平らにした WIR にする。`params` はトップのパラメータの上書き。
    pub fn elaborate(&self, top: &str, params: &BTreeMap<String, Param>) -> Result<Design> {
        elab::elaborate(&self.src, &self.unit, &self.dirs, top, params)
    }
}

#[cfg(test)]
mod tests;
