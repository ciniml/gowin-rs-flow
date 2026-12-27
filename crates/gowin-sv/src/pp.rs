//! 前処理: コメントの除去、`define・`include・`ifdef など。
//!
//! 全部のファイルを 1 つのコンパイル単位にする（前のファイルの `define を後のファイルで使える。公式ツールと同じ）。
//! 出力は 1 本の文字列と、その位置から元のファイル・行への対応。

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};

/// 前処理した結果。
#[derive(Default)]
pub struct Source {
    pub text: String,
    /// 元のファイルの名前。
    pub files: Vec<PathBuf>,
    /// (出力の位置, ファイル, 行)。位置の順。
    map: Vec<(u32, u32, u32)>,
    /// `default_nettype の変わった位置と、暗黙の配線を許すか。
    nettype: Vec<(u32, bool)>,
}

impl Source {
    /// 出力の位置の、元のファイルと行。
    pub fn locate(&self, pos: u32) -> (&Path, u32) {
        let i = self.map.partition_point(|m| m.0 <= pos);
        match i.checked_sub(1).map(|i| self.map[i]) {
            Some((_, f, l)) => (&self.files[f as usize], l),
            None => (Path::new("?"), 0),
        }
    }

    /// その位置で、宣言のない名前を 1 ビットの配線とみなすか（`default_nettype none でないか）。
    pub fn implicit_nets(&self, pos: u32) -> bool {
        let i = self.nettype.partition_point(|m| m.0 <= pos);
        i.checked_sub(1).is_none_or(|i| self.nettype[i].1)
    }

    /// 別の文字列を、マクロの定義を引き継がずに後ろに足す。足した位置を返す。
    pub fn append(&mut self, name: &str, text: &str) -> Result<u32> {
        let (start, f) = (self.text.len() as u32, self.files.len() as u32);
        self.files.push(name.into());
        self.nettype.push((start, true));
        let mut p = Pp { src: std::mem::take(self), macros: HashMap::new(), conds: Vec::new(), inc_dirs: vec![] };
        p.run(text, f, 1, false, 0)?;
        *self = p.src;
        Ok(start)
    }
}

#[derive(Clone)]
struct Macro {
    /// 引数（名前, 既定値）。None なら引数なし。
    params: Option<Vec<(String, Option<String>)>>,
    body: String,
}

/// `ifdef の段。
struct Cond {
    /// 外側が有効か。
    outer: bool,
    /// どれかの枝を取ったか。
    taken: bool,
    active: bool,
}

struct Pp {
    src: Source,
    macros: HashMap<String, Macro>,
    conds: Vec<Cond>,
    inc_dirs: Vec<PathBuf>,
}

/// ファイルを順に前処理する。
pub fn preprocess(files: &[PathBuf], defines: &[(String, String)]) -> Result<Source> {
    let mut inc_dirs: Vec<PathBuf> = Vec::new();
    for f in files {
        let d = f.parent().unwrap_or(Path::new("")).to_path_buf();
        if !inc_dirs.contains(&d) {
            inc_dirs.push(d);
        }
    }
    let mut p = Pp { src: Source::default(), macros: HashMap::new(), conds: Vec::new(), inc_dirs };
    for (k, v) in defines {
        p.macros.insert(k.clone(), Macro { params: None, body: v.clone() });
    }
    for f in files {
        p.file(f, 0)?;
    }
    Ok(p.src)
}

/// 文字列を 1 つのファイルとして前処理する（同梱の宣言・テスト用）。
pub fn preprocess_str(name: &str, text: &str) -> Result<Source> {
    let mut p = Pp { src: Source::default(), macros: HashMap::new(), conds: Vec::new(), inc_dirs: vec![] };
    p.src.files.push(name.into());
    p.run(text, 0, 1, false, 0)?;
    p.src.text.push('\n');
    Ok(p.src)
}

fn is_id(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'_' || c == b'$'
}

/// `i` から始まる識別子の終わり。
fn id_end(b: &[u8], mut i: usize) -> usize {
    while i < b.len() && is_id(b[i]) {
        i += 1;
    }
    i
}

/// `i` の `"` から始まる文字列の終わり（閉じの次）。
fn str_end(b: &[u8], mut i: usize) -> usize {
    i += 1;
    while i < b.len() {
        match b[i] {
            b'\\' => i += 2,
            b'"' => return i + 1,
            _ => i += 1,
        }
    }
    b.len()
}

/// コメントなら終わりの位置（行コメントは改行の手前）。
fn comment_end(b: &[u8], i: usize) -> Option<usize> {
    if b[i] != b'/' {
        return None;
    }
    match b.get(i + 1)? {
        b'/' => Some(b[i..].iter().position(|c| *c == b'\n').map_or(b.len(), |k| i + k)),
        b'*' => Some(b[i + 2..].windows(2).position(|w| w == b"*/").map_or(b.len(), |k| i + 2 + k + 2)),
        _ => None,
    }
}

/// 合成しない部分の印のコメント（`// synthesis translate_off` など）か。
fn translate(b: &[u8], i: usize, e: usize, what: &str) -> bool {
    let t = String::from_utf8_lossy(&b[i + 2..e]);
    let mut w = t.split_whitespace();
    matches!(w.next(), Some("synthesis" | "synopsys" | "pragma")) && w.next().is_some_and(|x| x.trim_end_matches("*/") == what)
}

impl Pp {
    fn active(&self) -> bool {
        self.conds.last().is_none_or(|c| c.active)
    }

    fn mark(&mut self, file: u32, line: u32) {
        let pos = self.src.text.len() as u32;
        match self.src.map.last_mut() {
            Some(m) if m.0 == pos => *m = (pos, file, line),
            _ => self.src.map.push((pos, file, line)),
        }
    }

    fn file(&mut self, path: &Path, depth: usize) -> Result<()> {
        if depth > 64 {
            bail!("{}: `include が深すぎる", path.display());
        }
        let raw = std::fs::read(path).with_context(|| format!("{} が読めない", path.display()))?;
        let text = String::from_utf8_lossy(&raw).into_owned();
        let f = self.src.files.len() as u32;
        self.src.files.push(path.to_path_buf());
        let n = self.conds.len();
        self.run(&text, f, 1, false, depth)?;
        if self.conds.len() != n {
            bail!("{}: `ifdef に対する `endif がない", path.display());
        }
        self.src.text.push('\n');
        Ok(())
    }

    /// `text` を処理して出力に足す。`fixed` ならマクロの展開の中（行は使った場所のまま）。
    fn run(&mut self, text: &str, file: u32, mut line: u32, fixed: bool, depth: usize) -> Result<()> {
        if depth > 200 {
            bail!("{}:{line}: マクロの展開が深すぎる（再帰）", self.src.files[file as usize].display());
        }
        let b = text.as_bytes();
        let mut i = 0;
        self.mark(file, line);
        while i < b.len() {
            let c = b[i];
            if c == b'\n' {
                self.src.text.push('\n');
                i += 1;
                if !fixed {
                    line += 1;
                    self.mark(file, line);
                }
                continue;
            }
            if let Some(mut e) = comment_end(b, i) {
                if self.active() && translate(b, i, e, "translate_off") {
                    // translate_on まで（なければ終わりまで）飛ばす
                    let mut j = e;
                    e = loop {
                        match b.get(j) {
                            None => break b.len(),
                            Some(b'/') => match comment_end(b, j) {
                                Some(k) if translate(b, j, k, "translate_on") => break k,
                                Some(k) => j = k,
                                None => j += 1,
                            },
                            Some(_) => j += 1,
                        }
                    };
                }
                let nl = b[i..e].iter().filter(|c| **c == b'\n').count() as u32;
                self.src.text.push(' ');
                if !fixed && nl > 0 {
                    line += nl;
                    self.mark(file, line);
                }
                i = e;
                continue;
            }
            if c == b'`' {
                i = self.directive(text, i, file, &mut line, fixed, depth)?;
                continue;
            }
            if !self.active() {
                i += 1;
                continue;
            }
            let e = if c == b'"' {
                let e = str_end(b, i);
                if !fixed {
                    line += b[i..e.min(b.len())].iter().filter(|c| **c == b'\n').count() as u32;
                }
                e.min(b.len())
            } else if c == b'\\' {
                // エスケープした識別子
                b[i..].iter().position(|c| c.is_ascii_whitespace()).map_or(b.len(), |k| i + k)
            } else if is_id(c) {
                id_end(b, i)
            } else {
                // UTF-8 の文字の途中で切らない
                let mut e = i + 1;
                while e < b.len() && b[e] & 0xc0 == 0x80 {
                    e += 1;
                }
                e
            };
            self.src.text.push_str(&text[i..e]);
            i = e;
        }
        Ok(())
    }

    /// `i` の「`」から始まる指示かマクロを処理し、次の位置を返す。
    fn directive(&mut self, text: &str, i: usize, file: u32, line: &mut u32, fixed: bool, depth: usize) -> Result<usize> {
        let b = text.as_bytes();
        let e = id_end(b, i + 1);
        let name = &text[i + 1..e];
        let here = format!("{}:{line}", self.src.files[file as usize].display());
        let word = |mut j: usize| {
            while j < b.len() && (b[j] == b' ' || b[j] == b'\t') {
                j += 1;
            }
            if b.get(j) == Some(&b'\\') {
                let k = b[j..].iter().position(|c| c.is_ascii_whitespace()).map_or(b.len(), |k| j + k);
                return (text[j + 1..k].to_string(), k);
            }
            let k = id_end(b, j);
            (text[j..k].to_string(), k)
        };
        let eol = |j: usize| b[j..].iter().position(|c| *c == b'\n').map_or(b.len(), |k| j + k);
        // 条件の指示は、無効な枝の中でも見る
        match name {
            "ifdef" | "ifndef" => {
                let (w, j) = word(e);
                let outer = self.active();
                let on = self.macros.contains_key(&w) == (name == "ifdef");
                self.conds.push(Cond { outer, taken: on, active: outer && on });
                return Ok(j);
            }
            "elsif" => {
                let (w, j) = word(e);
                let def = self.macros.contains_key(&w);
                let Some(c) = self.conds.last_mut() else { bail!("{here}: 対になる `ifdef のない `elsif") };
                let on = !c.taken && def;
                c.taken |= on;
                c.active = c.outer && on;
                return Ok(j);
            }
            "else" => {
                let Some(c) = self.conds.last_mut() else { bail!("{here}: 対になる `ifdef のない `else") };
                c.active = c.outer && !c.taken;
                c.taken = true;
                return Ok(e);
            }
            "endif" => {
                if self.conds.pop().is_none() {
                    bail!("{here}: 対になる `ifdef のない `endif");
                }
                return Ok(e);
            }
            _ => {}
        }
        if !self.active() {
            return Ok(e.max(i + 1));
        }
        match name {
            "define" => {
                let (n, mut j) = word(e);
                if n.is_empty() {
                    bail!("{here}: `define に名前がない");
                }
                let mut params = None;
                if b.get(j) == Some(&b'(') {
                    let (args, k) = split_args(text, j).with_context(|| format!("{here}: `define {n} の引数"))?;
                    j = k;
                    params = Some(
                        args.iter()
                            .filter(|a| !a.trim().is_empty())
                            .map(|a| match a.split_once('=') {
                                Some((n, d)) => (n.trim().to_string(), Some(d.trim().to_string())),
                                None => (a.trim().to_string(), None),
                            })
                            .collect(),
                    );
                }
                // 本体: 行の終わりまで（`\` の改行で続く）
                let mut body = String::new();
                while j < b.len() {
                    if b[j] == b'\n' {
                        break;
                    }
                    if b[j] == b'\\' && matches!(b.get(j + 1), Some(b'\n')) || b[j] == b'\\' && b[j + 1..].starts_with(b"\r\n") {
                        body.push('\n');
                        j += if b[j + 1] == b'\r' { 3 } else { 2 };
                        *line += 1;
                        continue;
                    }
                    if let Some(k) = comment_end(b, j) {
                        // 行コメントの終わりの `\` は続きの印
                        if b[j + 1] == b'/' && text[j..k].trim_end().ends_with('\\') {
                            body.push('\n');
                            j = k + 1;
                            *line += 1;
                            continue;
                        }
                        *line += b[j..k].iter().filter(|c| **c == b'\n').count() as u32;
                        body.push(' ');
                        j = k;
                        continue;
                    }
                    let k = if b[j] == b'"' { str_end(b, j).min(b.len()) } else { j + text[j..].chars().next().map_or(1, |c| c.len_utf8()) };
                    body.push_str(&text[j..k]);
                    j = k;
                }
                self.macros.insert(n, Macro { params, body: body.trim().to_string() });
                self.mark(file, *line);
                Ok(j)
            }
            "undef" => {
                let (n, j) = word(e);
                self.macros.remove(&n);
                Ok(j)
            }
            "undefineall" => {
                self.macros.clear();
                Ok(e)
            }
            "include" => {
                let j = eol(e);
                let mut arg = text[e..j].trim().to_string();
                if arg.starts_with('`') {
                    // マクロで書いたファイル名
                    let keep = (std::mem::take(&mut self.src.text), std::mem::take(&mut self.src.map));
                    self.run(&arg, file, *line, true, depth + 1)?;
                    arg = self.src.text.trim().to_string();
                    (self.src.text, self.src.map) = keep;
                }
                let close = if arg.starts_with('<') { '>' } else { '"' };
                let Some(name) = arg.get(1..).and_then(|a| a.split(close).next()).filter(|_| arg.starts_with(['"', '<'])) else {
                    bail!("{here}: `include のファイル名が読めない: {arg}");
                };
                let own = self.src.files[file as usize].parent().unwrap_or(Path::new("")).to_path_buf();
                let path = std::iter::once(&own)
                    .chain(&self.inc_dirs)
                    .map(|d| d.join(name))
                    .find(|p| p.is_file())
                    .with_context(|| format!("{here}: `include のファイル {name} がない"))?;
                self.file(&path, depth + 1)?;
                self.mark(file, *line);
                Ok(j)
            }
            "default_nettype" => {
                let (w, j) = word(e);
                self.src.nettype.push((self.src.text.len() as u32, w != "none"));
                Ok(j)
            }
            "timescale" | "line" | "pragma" | "unconnected_drive" | "begin_keywords" => Ok(eol(e)),
            "resetall" | "celldefine" | "endcelldefine" | "nounconnected_drive" | "end_keywords" => Ok(e),
            "__FILE__" => {
                let f = self.src.files[file as usize].display().to_string();
                self.src.text.push_str(&format!("{f:?}"));
                Ok(e)
            }
            "__LINE__" => {
                self.src.text.push_str(&line.to_string());
                Ok(e)
            }
            _ => {
                let Some(m) = self.macros.get(name).cloned() else { bail!("{here}: 定義されていないマクロ `{name}") };
                let mut j = e;
                let body = match &m.params {
                    None => paste(&m.body, &HashMap::new()),
                    Some(ps) => {
                        while j < b.len() && b[j].is_ascii_whitespace() {
                            j += 1;
                        }
                        if b.get(j) != Some(&b'(') {
                            bail!("{here}: マクロ `{name} に引数がない");
                        }
                        let (args, k) = split_args(text, j).with_context(|| format!("{here}: マクロ `{name} の引数"))?;
                        if !fixed {
                            *line += b[e..k].iter().filter(|c| **c == b'\n').count() as u32;
                        }
                        j = k;
                        if args.len() > ps.len() && !(ps.is_empty() && args.len() == 1 && args[0].trim().is_empty()) {
                            bail!("{here}: マクロ `{name} の引数が多い");
                        }
                        let mut map = HashMap::new();
                        for (n, (p, d)) in ps.iter().enumerate() {
                            let a = args.get(n).map(|a| a.trim().to_string());
                            let v = match (a, d) {
                                (Some(a), Some(d)) if a.is_empty() => d.clone(),
                                (Some(a), _) => a,
                                (None, Some(d)) => d.clone(),
                                (None, None) => bail!("{here}: マクロ `{name} の引数 {p} がない"),
                            };
                            map.insert(p.clone(), v);
                        }
                        paste(&m.body, &map)
                    }
                };
                self.run(&body, file, *line, true, depth + 1)?;
                self.mark(file, *line);
                Ok(j)
            }
        }
    }
}

/// `i` の `(` から対の `)` までを、いちばん外の `,` で分ける。
fn split_args(text: &str, i: usize) -> Result<(Vec<String>, usize)> {
    let b = text.as_bytes();
    let (mut depth, mut start, mut j) = (0, i + 1, i);
    let mut out = Vec::new();
    while j < b.len() {
        match b[j] {
            b'"' => {
                j = str_end(b, j);
                continue;
            }
            b'(' | b'[' | b'{' => depth += 1,
            b')' | b']' | b'}' => {
                depth -= 1;
                if depth == 0 {
                    out.push(text[start..j].to_string());
                    return Ok((out, j + 1));
                }
            }
            b',' if depth == 1 => {
                out.push(text[start..j].to_string());
                start = j + 1;
            }
            _ => {}
        }
        j += 1;
    }
    bail!("括弧が閉じていない")
}

/// マクロの本体の引数を置き換え、「``」（つなぐ）と「`"」（文字列にする）を処理する。
fn paste(body: &str, args: &HashMap<String, String>) -> String {
    let b = body.as_bytes();
    let mut out = String::new();
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'`' {
            if b[i + 1..].starts_with(b"`") {
                i += 2;
                continue;
            }
            if b[i + 1..].starts_with(b"\"") {
                out.push('"');
                i += 2;
                continue;
            }
            if b[i + 1..].starts_with(b"\\`\"") {
                out.push_str("\\\"");
                i += 4;
                continue;
            }
            let e = id_end(b, i + 1);
            out.push_str(&body[i..e.max(i + 1)]);
            i = e.max(i + 1);
            continue;
        }
        let e = if b[i] == b'"' {
            str_end(b, i).min(b.len())
        } else if is_id(b[i]) {
            let e = id_end(b, i);
            if let Some(v) = args.get(&body[i..e]) {
                out.push_str(v);
                i = e;
                continue;
            }
            e
        } else {
            i + body[i..].chars().next().map_or(1, |c| c.len_utf8())
        };
        out.push_str(&body[i..e]);
        i = e;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pp(s: &str) -> String {
        preprocess_str("t", s).unwrap().text.split_whitespace().collect::<Vec<_>>().join(" ")
    }

    #[test]
    fn macros() {
        assert_eq!(pp("`define W 8\n`define ADD(a, b=1) (a + b)\nx = `ADD(`W); y = `ADD(p[1,2], {3,4});"), "x = (8 + 1); y = (p[1,2] + {3,4});");
        assert_eq!(pp("`define CAT(a,b) a``_``b\n`define S(x) `\"x`\"\n`CAT(foo,bar) `S(hi)"), "foo_bar \"hi\"");
        assert_eq!(pp("`define M a \\\n  b // c\n`M // d\ne"), "a b e");
    }

    #[test]
    fn conditions() {
        assert_eq!(pp("`define A\n`ifdef B\n b `undefined_macro\n`elsif A\n a\n`else\n c\n`endif\n`ifndef A\n x\n`ifdef A\n y\n`endif\n`else z `endif"), "a z");
        assert!(preprocess_str("t", "`nothing").is_err());
    }

    #[test]
    fn translate_off() {
        let s = preprocess_str("t", "a // synthesis translate_off\n b \" // c\n /* synthesis translate_on */ d\n/* synthesis syn_keep=1 */ e").unwrap();
        assert_eq!(s.text.split_whitespace().collect::<Vec<_>>(), ["a", "d", "e"]);
        assert_eq!(s.locate(s.text.find('d').unwrap() as u32).1, 3);
    }

    #[test]
    fn locations() {
        let s = preprocess_str("t", "a\n`define X p \\\n q\n/* c\n */ b `X\nc").unwrap();
        let at = |w: &str| s.locate(s.text.find(w).unwrap() as u32).1;
        assert_eq!((at("a"), at("b"), at("q"), at("c")), (1, 5, 5, 6));
    }
}
