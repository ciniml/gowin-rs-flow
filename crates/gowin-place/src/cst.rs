//! 物理制約ファイル（.cst）。`IO_LOC "名前" ピン;` と `IO_PORT "名前" 属性=値 ...;` だけを扱う。

use std::collections::BTreeMap;

use anyhow::{Result, bail};

#[derive(Debug, Default)]
pub struct Cst {
    /// ポートのビット名（`o_led[0]`、`i_clk`）→ ピン番号。
    pub loc: BTreeMap<String, String>,
    /// ポートのビット名 → 属性。
    pub attrs: BTreeMap<String, Vec<(String, String)>>,
}

impl Cst {
    pub fn parse(src: &str) -> Result<Cst> {
        let mut cst = Cst::default();
        // コメントを除き、`;` と行末で区切る（公式ツールは行末の `;` のない行も読む）
        for stmt in src.lines().flat_map(|l| l.split("//").next().unwrap_or("").split(';')) {
            let stmt = stmt.trim();
            if stmt.is_empty() {
                continue;
            }
            let (kw, rest) = stmt.split_once(char::is_whitespace).unwrap_or((stmt, ""));
            let rest = rest.trim();
            let Some(r) = rest.strip_prefix('"') else { bail!("CST の形式が不正: {stmt}") };
            let Some((name, args)) = r.split_once('"') else { bail!("CST の形式が不正: {stmt}") };
            let args = args.trim();
            match kw {
                "IO_LOC" => {
                    // 差動の `52,53` は先頭だけ使う
                    let pin = args.split(',').next().unwrap_or("").trim().to_string();
                    cst.loc.insert(name.to_string(), pin);
                }
                "IO_PORT" => {
                    let e = cst.attrs.entry(name.to_string()).or_default();
                    for kv in args.split_whitespace() {
                        if let Some((k, v)) = kv.split_once('=') {
                            e.push((k.to_string(), v.to_string()));
                        }
                    }
                }
                _ => {} // 他の制約は今は無視する
            }
        }
        Ok(cst)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse() {
        let c = Cst::parse("// c\nIO_LOC \"clk\" 52;\nIO_PORT \"clk\" IO_TYPE=LVCMOS33 PULL_MODE=UP;\nIO_LOC \"o[1]\" 11;\nIO_LOC \"a\" J14\nIO_LOC \"b\" E15").unwrap();
        assert_eq!(c.loc["clk"], "52");
        assert_eq!(c.loc["o[1]"], "11");
        assert_eq!((c.loc["a"].as_str(), c.loc["b"].as_str()), ("J14", "E15"));
        assert_eq!(c.attrs["clk"][1], ("PULL_MODE".to_string(), "UP".to_string()));
    }
}
