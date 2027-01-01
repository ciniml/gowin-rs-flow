//! 物理制約ファイル（.cst）。`IO_LOC "名前" ピン;`・`IO_PORT "名前" 属性=値 ...;` と、配置の領域の制約
//! `GROUP 名前 = { "パターン" ... };`・`GRP_LOC 名前 R[a:b]C[c:d] ... [exclusive];`、PLL の場所 `INS_LOC "インスタンス" R10C56;`
//! を扱う。ほかの文は警告を出して読み飛ばす。

use std::collections::BTreeMap;

use anyhow::{Result, bail};

#[derive(Debug, Default)]
pub struct Cst {
    /// ポートのビット名（`o_led[0]`、`i_clk`）→ ピン番号。
    pub loc: BTreeMap<String, String>,
    /// ポートのビット名 → 属性。
    pub attrs: BTreeMap<String, Vec<(String, String)>>,
    /// 配置の領域（GRP_LOC のある GROUP）。
    pub regions: Vec<Region>,
    /// INS_LOC: インスタンスのパターン → 場所（`R10C56` など）。
    pub ins_loc: Vec<(String, String)>,
    /// USE_VREF_DRIVER: 基準電圧の名前 → それを入れるピン（外から SSTL・HSTL の入力の基準電圧を入れる）。
    pub vref_drivers: BTreeMap<String, String>,
}

/// 配置の領域の制約。パターンに合うセルを矩形のどれかの中に置く。`exclusive` なら、ほかのセルを矩形の中に置かない。
#[derive(Debug, Clone, Default)]
pub struct Region {
    pub name: String,
    /// セルの名前のパターン（`*` は任意の文字列。公式ツールの階層の区切り `/` は `.` に読み替える）。
    pub patterns: Vec<String>,
    /// (x0, x1, y0, y1)（0 始まり、両端を含む。`R[a:b]C[c:d]` の行が y、列が x）。
    pub rects: Vec<(usize, usize, usize, usize)>,
    pub exclusive: bool,
}

impl Region {
    pub fn contains(&self, x: usize, y: usize) -> bool {
        self.rects.iter().any(|&(x0, x1, y0, y1)| (x0..=x1).contains(&x) && (y0..=y1).contains(&y))
    }

    /// 名前がパターンのどれかに合うか。
    pub fn matches(&self, name: &str) -> bool {
        self.patterns.iter().any(|p| glob(p.as_bytes(), name.as_bytes()))
    }
}

/// `*` だけのワイルドカード（`/` と `.` は同じとみなす）。
pub fn glob(p: &[u8], s: &[u8]) -> bool {
    let eq = |a: u8, b: u8| a == b || (matches!(a, b'/' | b'.') && matches!(b, b'/' | b'.'));
    let (mut pi, mut si, mut star, mut mark) = (0, 0, None, 0);
    while si < s.len() {
        if pi < p.len() && p[pi] == b'*' {
            star = Some(pi);
            mark = si;
            pi += 1;
        } else if pi < p.len() && eq(p[pi], s[si]) {
            pi += 1;
            si += 1;
        } else if let Some(st) = star {
            pi = st + 1;
            mark += 1;
            si = mark;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == b'*' {
        pi += 1;
    }
    pi == p.len()
}

/// `R[2:18]C[40:55]`・`R5C7`・`R[3]C[4:6]` → (x0, x1, y0, y1)。
pub fn parse_rect(s: &str) -> Option<(usize, usize, usize, usize)> {
    let s = s.strip_prefix('R')?;
    let (r, c) = s.split_once('C')?;
    let range = |t: &str| -> Option<(usize, usize)> {
        let t = t.strip_prefix('[').and_then(|t| t.strip_suffix(']')).unwrap_or(t);
        let (a, b) = t.split_once(':').unwrap_or((t, t));
        let (a, b): (usize, usize) = (a.trim().parse().ok()?, b.trim().parse().ok()?);
        (a >= 1 && b >= 1).then_some((a.min(b) - 1, a.max(b) - 1))
    };
    let ((y0, y1), (x0, x1)) = (range(r)?, range(c)?);
    Some((x0, x1, y0, y1))
}

impl Cst {
    pub fn parse(src: &str) -> Result<Cst> {
        let mut cst = Cst::default();
        let mut groups: BTreeMap<String, Vec<String>> = BTreeMap::new();
        let mut locs: Vec<Region> = Vec::new();
        // コメントを除き、`;` と行末で区切る（公式ツールは行末の `;` のない行も読む）
        for stmt in src.lines().flat_map(|l| l.split("//").next().unwrap_or("").split(';')) {
            let stmt = stmt.trim();
            if stmt.is_empty() {
                continue;
            }
            let (kw, rest) = stmt.split_once(char::is_whitespace).unwrap_or((stmt, ""));
            let rest = rest.trim();
            match kw {
                "GROUP" => {
                    let Some((name, body)) = rest.split_once('=') else { bail!("CST の形式が不正: {stmt}") };
                    let name = name.trim().trim_matches('"').to_string();
                    let body = body.trim().trim_start_matches('{').trim_end_matches('}');
                    let patterns: Vec<String> = body
                        .split(|c: char| c == ',' || c.is_whitespace())
                        .map(|t| t.trim().trim_matches('"'))
                        .filter(|t| !t.is_empty())
                        .map(String::from)
                        .collect();
                    groups.insert(name, patterns);
                    continue;
                }
                "GRP_LOC" => {
                    let mut it = rest.split(|c: char| c == ',' || c.is_whitespace()).filter(|t| !t.is_empty());
                    let name = it.next().unwrap_or("").trim_matches('"').to_string();
                    let mut r = Region { name: name.clone(), ..Default::default() };
                    for t in it {
                        if t.eq_ignore_ascii_case("exclusive") {
                            r.exclusive = true;
                        } else if let Some(rect) = parse_rect(t) {
                            r.rects.push(rect);
                        } else {
                            bail!("CST の GRP_LOC の領域が読めない: {t}（{stmt}）");
                        }
                    }
                    if r.rects.is_empty() {
                        bail!("CST の GRP_LOC に領域がない: {stmt}");
                    }
                    locs.push(r);
                    continue;
                }
                "USE_VREF_DRIVER" => {
                    let mut it = rest.split_whitespace().map(|t| t.trim_matches('"'));
                    let (Some(name), Some(pin), None) = (it.next(), it.next(), it.next()) else {
                        bail!("CST の USE_VREF_DRIVER の形式が不正（名前とピン）: {stmt}");
                    };
                    cst.vref_drivers.insert(name.to_string(), pin.to_string());
                    continue;
                }
                "IO_LOC" | "IO_PORT" | "INS_LOC" => {}
                _ => {
                    log::warn!("CST の {kw} にはまだ対応していないので読み飛ばす: {stmt}");
                    continue;
                }
            }
            let Some(r) = rest.strip_prefix('"') else { bail!("CST の形式が不正: {stmt}") };
            let Some((name, args)) = r.split_once('"') else { bail!("CST の形式が不正: {stmt}") };
            let args = args.trim();
            match kw {
                "IO_LOC" => {
                    // 差動の `52,53` は先頭だけ使う
                    let pin = args.split(',').next().unwrap_or("").trim().to_string();
                    cst.loc.insert(name.to_string(), pin);
                }
                "INS_LOC" => cst.ins_loc.push((name.to_string(), args.to_string())),
                "IO_PORT" => {
                    let e = cst.attrs.entry(name.to_string()).or_default();
                    for kv in args.split_whitespace() {
                        if let Some((k, v)) = kv.split_once('=') {
                            e.push((k.to_string(), v.to_string()));
                        }
                    }
                }
                _ => {}
            }
        }
        for mut r in locs {
            let Some(p) = groups.get(&r.name) else { bail!("CST の GRP_LOC の GROUP {} がない", r.name) };
            r.patterns = p.iter().map(|p| p.replace('/', ".")).collect();
            cst.regions.push(r);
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

    #[test]
    fn region() {
        let c = Cst::parse("GROUP g = { \"*u_trace_tx/u_*\" };\nGRP_LOC g R[2:18]C[40:55] R5C7 exclusive;\nINS_LOC \"x\" R1C1;\nUSE_VREF_DRIVER vref_b1 E5;").unwrap();
        let r = &c.regions[0];
        assert_eq!(r.rects, vec![(39, 54, 1, 17), (6, 6, 4, 4)]);
        assert!(r.exclusive);
        assert!(r.matches("u_top.u_trace_tx.u_fifo.wptr[3]"));
        assert!(!r.matches("u_trace_tx.enc_ent[0]"));
        assert!(r.contains(40, 2) && !r.contains(38, 2));
        assert_eq!(c.ins_loc, vec![("x".to_string(), "R1C1".to_string())]);
        assert_eq!(c.vref_drivers["vref_b1"], "E5");
    }
}
