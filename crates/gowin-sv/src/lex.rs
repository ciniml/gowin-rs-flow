//! 字句解析。

use std::rc::Rc;

use crate::ast::{Name, NumLit, Pos};

#[derive(Clone, Debug, PartialEq)]
pub enum Tok {
    Id(Name),
    Kw(&'static str),
    /// `$clog2` など（`$` を除いた名前）。
    Sys(Name),
    Num(NumLit),
    /// `'0`・`'1`・`'x`・`'z`。
    Unbased(u8),
    Real(f64),
    Str(Rc<str>),
    P(&'static str),
    Eof,
}

const KEYWORDS: &[&str] = &[
    "alias", "always", "always_comb", "always_ff", "always_latch", "and", "assert", "assign", "assume", "automatic", "begin", "bind", "bit",
    "break", "buf", "bufif0", "bufif1", "byte", "case", "casex", "casez", "chandle", "checker", "class", "clocking", "const", "constraint",
    "continue", "cover", "covergroup", "deassign", "default", "defparam", "disable", "do", "edge", "else", "end", "endcase", "endchecker",
    "endclass", "endclocking", "endfunction", "endgenerate", "endgroup", "endinterface", "endmodule", "endpackage", "endprimitive",
    "endprogram", "endproperty", "endsequence", "endspecify", "endtable", "endtask", "enum", "event", "export", "extends", "extern",
    "final", "for", "force", "foreach", "forever", "fork", "function", "generate", "genvar", "if", "iff", "import", "initial", "inout",
    "input", "inside", "int", "integer", "interface", "join", "join_any", "join_none", "let", "localparam", "logic", "longint",
    "macromodule", "modport", "module", "nand", "negedge", "new", "nor", "not", "notif0", "notif1", "null", "or", "output", "package",
    "packed", "parameter", "posedge", "primitive", "priority", "program", "property", "real", "realtime", "ref", "reg", "release",
    "repeat", "restrict", "return", "sequence", "shortint", "shortreal", "signed", "specify", "specparam", "static", "string", "struct",
    "supply0", "supply1", "table", "tagged", "task", "time", "timeprecision", "timeunit", "tri", "tri0", "tri1", "triand", "trior",
    "type", "typedef", "union", "unique", "unique0", "unsigned", "uwire", "var", "virtual", "void", "wait", "wand", "while", "wire",
    "wor", "xnor", "xor",
];

/// 長いものから順に。
const PUNCT: &[&str] = &[
    "<<<=", ">>>=", "===", "!==", "==?", "!=?", "<<<", ">>>", "<<=", ">>=", "<->", "->>", "&&&", "**", "+:", "-:", "==", "!=", "<=", ">=",
    "&&", "||", "<<", ">>", "->", "=>", "::", "++", "--", "+=", "-=", "*=", "/=", "%=", "&=", "|=", "^=", "~&", "~|", "~^", "^~", ".*",
    "@@", "##", "'{", "(", ")", "[", "]", "{", "}", ";", ",", ".", ":", "?", "=", "+", "-", "*", "/", "%", "&", "|", "^", "~", "!", "<",
    ">", "@", "#", "'", "$",
];

/// 字句の列（最後は Eof）。失敗したら位置と理由。
pub fn lex(s: &str) -> Result<Vec<(Tok, Pos)>, (Pos, String)> {
    let b = s.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    let id = |mut j: usize| {
        while j < b.len() && (b[j].is_ascii_alphanumeric() || b[j] == b'_' || b[j] == b'$') {
            j += 1;
        }
        j
    };
    while i < b.len() {
        let c = b[i];
        let pos = i as Pos;
        if c.is_ascii_whitespace() {
            i += 1;
        } else if c.is_ascii_alphabetic() || c == b'_' {
            let e = id(i);
            let w = &s[i..e];
            out.push((KEYWORDS.binary_search(&w).map_or_else(|_| Tok::Id(w.into()), |k| Tok::Kw(KEYWORDS[k])), pos));
            i = e;
        } else if c == b'\\' {
            let e = b[i..].iter().position(|c| c.is_ascii_whitespace()).map_or(b.len(), |k| i + k);
            out.push((Tok::Id(s[i + 1..e].into()), pos));
            i = e;
        } else if c == b'$' && b.get(i + 1).is_some_and(|c| c.is_ascii_alphabetic() || *c == b'_') {
            let e = id(i + 1);
            out.push((Tok::Sys(s[i + 1..e].into()), pos));
            i = e;
        } else if c == b'"' {
            let (t, e) = string(s, i).ok_or((pos, "文字列が閉じていない".to_string()))?;
            out.push((Tok::Str(t.into()), pos));
            i = e;
        } else if c.is_ascii_digit() || c == b'\'' && based(b, i + 1).is_some() {
            let (t, e) = number(s, i).map_err(|m| (pos, m))?;
            out.push((t, pos));
            i = e;
        } else if c == b'\'' && matches!(b.get(i + 1), Some(b'0' | b'1' | b'x' | b'X' | b'z' | b'Z' | b'?')) {
            let v = match b[i + 1] {
                b'0' => 0,
                b'1' => 1,
                b'x' | b'X' => 2,
                _ => 3,
            };
            out.push((Tok::Unbased(v), pos));
            i += 2;
        } else if s[i..].starts_with("(*") && !s[i + 2..].trim_start().starts_with(')') {
            // 属性 (* … *) は読み飛ばす
            let e = s[i + 2..].find("*)").ok_or((pos, "属性 (* が閉じていない".to_string()))?;
            i += 2 + e + 2;
        } else if let Some(p) = PUNCT.iter().find(|p| s[i..].starts_with(**p)) {
            out.push((Tok::P(p), pos));
            i += p.len();
        } else {
            return Err((pos, format!("読めない文字 {:?}", s[i..].chars().next().unwrap())));
        }
    }
    out.push((Tok::Eof, b.len() as Pos));
    Ok(out)
}

fn string(s: &str, i: usize) -> Option<(String, usize)> {
    let mut out = String::new();
    let mut it = s[i + 1..].char_indices();
    while let Some((k, c)) = it.next() {
        match c {
            '"' => return Some((out, i + 1 + k + 1)),
            '\\' => match it.next()?.1 {
                'n' => out.push('\n'),
                't' => out.push('\t'),
                '\n' => {}
                c => out.push(c),
            },
            c => out.push(c),
        }
    }
    None
}

/// `'` の次（i）が基数なら (符号つきか, 基数, 数字の始まり)。
fn based(b: &[u8], mut i: usize) -> Option<(bool, u8, usize)> {
    let sg = matches!(b.get(i), Some(b's' | b'S'));
    if sg {
        i += 1;
    }
    let base = match b.get(i)?.to_ascii_lowercase() {
        b'b' => 2,
        b'o' => 8,
        b'd' => 10,
        b'h' => 16,
        _ => return None,
    };
    Some((sg, base, i + 1))
}

fn number(s: &str, i: usize) -> Result<(Tok, usize), String> {
    let b = s.as_bytes();
    let digits = |mut j: usize| {
        while j < b.len() && (b[j].is_ascii_digit() || b[j] == b'_') {
            j += 1;
        }
        j
    };
    let ws = |mut j: usize| {
        while j < b.len() && b[j].is_ascii_whitespace() {
            j += 1;
        }
        j
    };
    let mut size = None;
    let mut j = i;
    if b[i] != b'\'' {
        j = digits(i);
        let txt: String = s[i..j].chars().filter(|c| *c != '_').collect();
        // 実数
        let frac = b.get(j) == Some(&b'.') && b.get(j + 1).is_some_and(|c| c.is_ascii_digit());
        let mut k = if frac { digits(j + 1) } else { j };
        let exp = matches!(b.get(k), Some(b'e' | b'E'))
            && (b.get(k + 1).is_some_and(|c| c.is_ascii_digit())
                || matches!(b.get(k + 1), Some(b'+' | b'-')) && b.get(k + 2).is_some_and(|c| c.is_ascii_digit()));
        if exp {
            k = digits(k + 2);
        }
        // 時間の単位
        let unit = ["fs", "ps", "ns", "us", "ms", "s"]
            .iter()
            .find(|u| s[k..].starts_with(**u) && !b.get(k + u.len()).is_some_and(|c| c.is_ascii_alphanumeric() || *c == b'_'));
        if frac || exp || unit.is_some() {
            let t: String = s[i..k].chars().filter(|c| *c != '_').collect();
            return Ok((Tok::Real(t.parse().map_err(|_| format!("実数 {t} が読めない"))?), k + unit.map_or(0, |u| u.len())));
        }
        let q = ws(j);
        if b.get(q) != Some(&b'\'') || based(b, q + 1).is_none() {
            // 基数のない 10 進数: 符号つき 32 ビット（入らなければ広げる）
            let mut bits = decimal(&txt)?;
            let n = (bits.len() + 1).max(32);
            bits.resize(n, 0);
            return Ok((Tok::Num(NumLit { bits, signed: true, sized: false }), j));
        }
        size = Some(txt.parse::<usize>().ok().filter(|n| (1..=1 << 24).contains(n)).ok_or(format!("数の幅 {txt} が正しくない"))?);
        j = q;
    }
    let (signed, base, k) = based(b, j + 1).ok_or("数の基数がない")?;
    let k = ws(k);
    let mut e = k;
    while e < b.len() && (b[e].is_ascii_alphanumeric() || b[e] == b'_' || b[e] == b'?') {
        e += 1;
    }
    let txt: String = s[k..e].chars().filter(|c| *c != '_').map(|c| c.to_ascii_lowercase()).collect();
    if txt.is_empty() {
        return Err("数字がない".into());
    }
    let mut bits: Vec<u8> = Vec::new();
    if base == 10 {
        match txt.as_str() {
            "x" => bits.push(2),
            "z" | "?" => bits.push(3),
            _ => bits = decimal(&txt)?,
        }
    } else {
        let n = match base {
            2 => 1,
            8 => 3,
            _ => 4,
        };
        for c in txt.chars().rev() {
            match c {
                'x' => bits.extend(vec![2; n]),
                'z' | '?' => bits.extend(vec![3; n]),
                _ => {
                    let d = c.to_digit(base as u32).ok_or(format!("{base} 進数に使えない数字 {c}"))?;
                    bits.extend((0..n).map(|i| (d >> i & 1) as u8));
                }
            }
        }
    }
    let w = size.unwrap_or(bits.len().max(32));
    let fill = bits.last().copied().filter(|b| *b >= 2).unwrap_or(0);
    bits.resize(w, fill);
    Ok((Tok::Num(NumLit { bits, signed, sized: size.is_some() }), e))
}

/// 10 進の文字列をビット列（LSB 先頭、上位の 0 なし）にする。
fn decimal(t: &str) -> Result<Vec<u8>, String> {
    let mut limbs: Vec<u32> = Vec::new();
    for c in t.chars() {
        let mut carry = c.to_digit(10).ok_or(format!("10 進数に使えない数字 {c}"))? as u64;
        for l in limbs.iter_mut() {
            let v = *l as u64 * 10 + carry;
            *l = v as u32;
            carry = v >> 32;
        }
        if carry > 0 {
            limbs.push(carry as u32);
        }
    }
    let mut bits: Vec<u8> = limbs.iter().flat_map(|l| (0..32).map(move |i| (l >> i & 1) as u8)).collect();
    while bits.last() == Some(&0) {
        bits.pop();
    }
    Ok(bits)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn num(s: &str) -> (Vec<u8>, bool, bool) {
        match lex(s).unwrap()[0].0.clone() {
            Tok::Num(n) => (n.bits, n.signed, n.sized),
            t => panic!("{t:?}"),
        }
    }

    #[test]
    fn keywords_sorted() {
        assert!(KEYWORDS.windows(2).all(|w| w[0] < w[1]));
    }

    #[test]
    fn numbers() {
        assert_eq!(num("4'b1?0x"), (vec![2, 0, 3, 1], false, true));
        assert_eq!(num("6'sd 5"), (vec![1, 0, 1, 0, 0, 0], true, true));
        assert_eq!(num("8'hx").0, vec![2; 8]);
        let (b, s, z) = num("4294967296");
        assert_eq!((b.len(), b[32], s, z), (34, 1, true, false));
        assert_eq!(lex("1.5e2 10ns").unwrap()[0].0, Tok::Real(150.0));
    }

    #[test]
    fn punctuation() {
        let t: Vec<Tok> = lex("@(*) (* keep *) a[3+:2] '{ x'(1) .*").unwrap().into_iter().map(|t| t.0).collect();
        assert_eq!(t[..4], [Tok::P("@"), Tok::P("("), Tok::P("*"), Tok::P(")")]);
        assert_eq!(t[4], Tok::Id("a".into()));
        assert!(t.contains(&Tok::P("+:")) && t.contains(&Tok::P("'{")) && t.contains(&Tok::P("'")) && t.contains(&Tok::P(".*")));
    }
}
