//! 構文解析（再帰下降）。
//!
//! 型の名前かどうかの表は持たず、並びで見分ける（`a b;`・`a::b c;`・`a [3:0] b;` は宣言）。検証用の構文（アサーション・
//! プロパティ・specify など）は読み飛ばす。

use std::collections::HashMap;
use std::rc::Rc;

use crate::ast::*;
use crate::lex::Tok;

type R<T> = Result<T, (Pos, String)>;

pub struct Parser {
    t: Vec<(Tok, Pos)>,
    i: usize,
}

/// コンパイル単位の中身。
#[derive(Default)]
pub struct Unit {
    pub modules: Vec<Module>,
    /// モジュールの外の宣言。
    pub items: Vec<Item>,
}

/// 二項演算子の優先順位（大きいほど強い）。
fn prec(op: &str) -> Option<u8> {
    Some(match op {
        "->" | "<->" => 1,
        "||" => 3,
        "&&" => 4,
        "|" => 5,
        "^" | "~^" | "^~" => 6,
        "&" => 7,
        "==" | "!=" | "===" | "!==" | "==?" | "!=?" => 8,
        "<" | "<=" | ">" | ">=" => 9,
        "<<" | ">>" | "<<<" | ">>>" => 10,
        "+" | "-" => 11,
        "*" | "/" | "%" => 12,
        "**" => 13,
        _ => return None,
    })
}

const INSIDE_PREC: u8 = 9;

const NETS: &[&str] = &["wire", "tri", "tri0", "tri1", "wand", "wor", "triand", "trior", "uwire", "supply0", "supply1"];

const GATES: &[&str] = &["and", "nand", "or", "nor", "xor", "xnor", "buf", "not"];

impl Parser {
    pub fn new(t: Vec<(Tok, Pos)>) -> Self {
        Parser { t, i: 0 }
    }

    fn tok(&self) -> &Tok {
        &self.t[self.i].0
    }

    fn at(&self, n: usize) -> &Tok {
        &self.t[(self.i + n).min(self.t.len() - 1)].0
    }

    fn pos(&self) -> Pos {
        self.t[self.i].1
    }

    fn next(&mut self) -> Tok {
        let t = self.t[self.i].0.clone();
        if self.i + 1 < self.t.len() {
            self.i += 1;
        }
        t
    }

    fn err<T>(&self, m: impl Into<String>) -> R<T> {
        let found = match self.tok() {
            Tok::Id(n) => n.to_string(),
            Tok::Kw(k) => k.to_string(),
            Tok::Sys(n) => format!("${n}"),
            Tok::P(p) => p.to_string(),
            Tok::Eof => "ファイルの終わり".into(),
            Tok::Str(s) => format!("{s:?}"),
            _ => "数".into(),
        };
        Err((self.pos(), format!("{}（「{found}」のところ）", m.into())))
    }

    fn is(&self, p: &str) -> bool {
        matches!(self.tok(), Tok::P(q) if *q == p)
    }

    fn is_at(&self, n: usize, p: &str) -> bool {
        matches!(self.at(n), Tok::P(q) if *q == p)
    }

    fn kw(&self, k: &str) -> bool {
        matches!(self.tok(), Tok::Kw(q) if *q == k)
    }

    fn eat(&mut self, p: &str) -> bool {
        let r = self.is(p);
        if r {
            self.i += 1;
        }
        r
    }

    fn eat_kw(&mut self, k: &str) -> bool {
        let r = self.kw(k);
        if r {
            self.i += 1;
        }
        r
    }

    fn need(&mut self, p: &str) -> R<()> {
        if self.eat(p) { Ok(()) } else { self.err(format!("「{p}」がない")) }
    }

    fn need_kw(&mut self, k: &str) -> R<()> {
        if self.eat_kw(k) { Ok(()) } else { self.err(format!("「{k}」がない")) }
    }

    fn ident(&mut self) -> R<Name> {
        match self.tok().clone() {
            Tok::Id(n) => {
                self.i += 1;
                Ok(n)
            }
            _ => self.err("名前がない"),
        }
    }

    /// `n` から始まる `[…]` の並びの次の位置（相対）。
    fn skip_brackets(&self, mut n: usize) -> usize {
        while self.is_at(n, "[") {
            let mut d = 0;
            loop {
                match self.at(n) {
                    Tok::P("[") => d += 1,
                    Tok::P("]") => d -= 1,
                    Tok::Eof => return n,
                    _ => {}
                }
                n += 1;
                if d == 0 {
                    break;
                }
            }
        }
        n
    }

    /// 今の位置が `型の名前 名前` の形か（`a b`・`p::a b`・`a [3:0] b`）。
    fn named_decl(&self) -> bool {
        if !matches!(self.tok(), Tok::Id(_)) {
            return false;
        }
        let mut n = 1;
        if self.is_at(n, "::") {
            n += 2;
        }
        let n = self.skip_brackets(n);
        matches!(self.at(n), Tok::Id(_))
    }

    /// 型のキーワードで始まるか。
    fn type_kw(&self) -> bool {
        matches!(
            self.tok(),
            Tok::Kw(
                "logic" | "reg" | "bit" | "byte" | "shortint" | "int" | "longint" | "integer" | "time" | "real" | "realtime" | "shortreal"
                    | "string" | "enum" | "struct" | "union" | "void" | "chandle" | "event" | "signed" | "unsigned"
            )
        ) || self.kw("type") && self.is_at(1, "(")
    }

    fn skip_to(&mut self, end: &str) -> R<()> {
        while !self.kw(end) {
            if *self.tok() == Tok::Eof {
                return self.err(format!("「{end}」がない"));
            }
            self.i += 1;
        }
        self.i += 1;
        if self.eat(":") {
            self.next();
        }
        Ok(())
    }

    fn skip_semi(&mut self) -> R<()> {
        let mut d = 0;
        loop {
            match self.tok() {
                Tok::P("(" | "[" | "{" | "'{") => d += 1,
                Tok::P(")" | "]" | "}") => d -= 1,
                Tok::P(";") if d <= 0 => break,
                Tok::Eof => return self.err("「;」がない"),
                _ => {}
            }
            self.i += 1;
        }
        self.i += 1;
        Ok(())
    }

    fn end_label(&mut self) {
        if self.eat(":") {
            self.next();
        }
    }

    // ---- 全体 ----

    pub fn unit(&mut self) -> R<Unit> {
        let mut u = Unit::default();
        while *self.tok() != Tok::Eof {
            match self.tok() {
                Tok::Kw("module" | "macromodule") => {
                    let m = self.module(MK::Module, "endmodule")?;
                    u.modules.push(m);
                }
                Tok::Kw("interface") => {
                    let m = self.module(MK::Interface, "endinterface")?;
                    u.modules.push(m);
                }
                Tok::Kw("package") => {
                    let m = self.module(MK::Package, "endpackage")?;
                    u.modules.push(m);
                }
                Tok::Kw("program") => self.skip_to("endprogram")?,
                Tok::Kw("primitive") => self.skip_to("endprimitive")?,
                Tok::Kw("class") => self.skip_to("endclass")?,
                Tok::Kw("bind") => return self.err("bind は使えない"),
                _ => {
                    let it = self.item()?;
                    u.items.extend(it);
                }
            }
        }
        Ok(u)
    }

    fn module(&mut self, kind: MK, end: &'static str) -> R<Module> {
        let pos = self.pos();
        self.i += 1;
        let _ = self.eat_kw("automatic") || self.eat_kw("static");
        let name = self.ident()?;
        let mut items = Vec::new();
        while self.kw("import") {
            items.extend(self.item()?);
        }
        let mut params = Vec::new();
        if self.eat("#") {
            self.need("(")?;
            params = self.param_ports()?;
        }
        let mut ports = Vec::new();
        let mut names: Option<Vec<(Name, Pos)>> = None;
        if self.eat("(") {
            if matches!(self.tok(), Tok::Id(_)) && (self.is_at(1, ",") || self.is_at(1, ")")) {
                // 名前だけを並べる書き方
                let mut v = Vec::new();
                loop {
                    let p = self.pos();
                    v.push((self.ident()?, p));
                    if !self.eat(",") {
                        break;
                    }
                }
                self.need(")")?;
                names = Some(v);
            } else {
                ports = self.port_list()?;
            }
        }
        self.need(";")?;
        while !self.kw(end) {
            if *self.tok() == Tok::Eof {
                return Err((pos, format!("{name} に「{end}」がない")));
            }
            items.extend(self.item()?);
        }
        self.i += 1;
        self.end_label();
        if let Some(names) = names {
            ports = nonansi(&names, &mut items)?;
        }
        Ok(Module { kind, name, params, ports, items, pos, prim: false })
    }

    /// `#(` の後のパラメータの並び（`)` まで）。
    fn param_ports(&mut self) -> R<Vec<ParamDecl>> {
        let mut out: Vec<ParamDecl> = Vec::new();
        let mut local = false;
        if self.eat(")") {
            return Ok(out);
        }
        loop {
            let fresh = match self.tok() {
                Tok::Kw("parameter") => {
                    local = false;
                    self.i += 1;
                    true
                }
                Tok::Kw("localparam") => {
                    local = true;
                    self.i += 1;
                    true
                }
                _ => false,
            };
            // 型を省いたら前のパラメータと同じ型（`parameter int A = 1, B = 2`）
            let bare = matches!(self.tok(), Tok::Id(_)) && !self.named_decl();
            if !fresh && bare && !out.is_empty() {
                let at = self.i;
                let start = self.param_type_start(at);
                self.i = start;
                let (is_type, ty) = self.param_type()?;
                self.i = at;
                let d = self.param_decl(is_type)?;
                out.push(ParamDecl { local, is_type, ty, d });
            } else {
                let (is_type, ty) = self.param_type()?;
                let d = self.param_decl(is_type)?;
                out.push(ParamDecl { local, is_type, ty, d });
            }
            if !self.eat(",") {
                break;
            }
        }
        self.need(")")?;
        Ok(out)
    }

    /// 型を省いたパラメータの、直前の parameter・localparam の次の位置。
    fn param_type_start(&self, mut i: usize) -> usize {
        while !matches!(self.t[i].0, Tok::Kw("parameter" | "localparam")) {
            if i == 0 || self.t[i].0 == Tok::P("#") {
                // `#(A = 1, B = 2)`: 型なし（名前のところに戻り、型は空になる）
                return self.i;
            }
            i -= 1;
        }
        i + 1
    }

    fn param_type(&mut self) -> R<(bool, DataType)> {
        if self.kw("type") && !self.is_at(1, "(") {
            self.i += 1;
            return Ok((true, self.implicit()));
        }
        Ok((false, self.data_type_or_implicit()?))
    }

    fn param_decl(&mut self, is_type: bool) -> R<Decl> {
        let pos = self.pos();
        let name = self.ident()?;
        let dims = self.dims()?;
        let init = if self.eat("=") { Some(if is_type { self.type_expr()? } else { self.expr()? }) } else { None };
        Ok(Decl { name, dims, init, pos })
    }

    fn implicit(&self) -> DataType {
        DataType { k: DK::Implicit, packed: vec![], signed: None, pos: self.pos() }
    }

    fn port_list(&mut self) -> R<Vec<Port>> {
        let mut out: Vec<Port> = Vec::new();
        if self.eat(")") {
            return Ok(out);
        }
        let mut dir = Dir::Inout;
        let mut ty = Rc::new(self.implicit());
        loop {
            let mut explicit = false;
            match self.tok() {
                Tok::Kw(k @ ("input" | "output" | "inout" | "ref")) => {
                    dir = match *k {
                        "input" => Dir::In,
                        "output" => Dir::Out,
                        "inout" => Dir::Inout,
                        _ => Dir::Ref,
                    };
                    explicit = true;
                    self.i += 1;
                }
                Tok::Kw("const") => self.i += 1,
                _ => {}
            }
            if let Tok::Kw(k) = self.tok()
                && (NETS.contains(k) || *k == "var")
            {
                // `var tri logic` は規格では誤りだが、Veryl が 3 ステートの出力に出すので受け付ける
                explicit = true;
                let var = *k == "var";
                self.i += 1;
                if var && matches!(self.tok(), Tok::Kw(k) if NETS.contains(k)) {
                    self.i += 1;
                }
            }
            let iface = self.kw("interface") || matches!(self.tok(), Tok::Id(_)) && self.is_at(1, ".");
            if iface {
                let p = self.pos();
                // インターフェースと modport の名前は調べない（つないだものをそのまま使う）
                if !self.eat_kw("interface") {
                    self.ident()?;
                }
                if self.eat(".") {
                    self.ident()?;
                }
                ty = Rc::new(DataType { k: DK::Iface, packed: vec![], signed: None, pos: p });
            } else if explicit || self.type_kw() || self.named_decl() || self.is("[") {
                ty = Rc::new(self.data_type_or_implicit()?);
            }
            let pos = self.pos();
            let name = self.ident()?;
            let dims = self.dims()?;
            let init = if self.eat("=") { Some(self.expr()?) } else { None };
            out.push(Port { dir, ty: ty.clone(), d: Decl { name, dims, init, pos } });
            if !self.eat(",") {
                break;
            }
        }
        self.need(")")?;
        Ok(out)
    }

    // ---- 型 ----

    fn dims(&mut self) -> R<Vec<Dim>> {
        let mut out = Vec::new();
        while self.eat("[") {
            if self.eat("]") {
                out.push(Dim::Dynamic);
                continue;
            }
            if self.is("$") || self.is("*") || self.type_kw() {
                while !self.is("]") {
                    self.i += 1;
                }
                self.i += 1;
                out.push(Dim::Dynamic);
                continue;
            }
            let a = self.expr()?;
            out.push(if self.eat(":") { Dim::Range(a, self.expr()?) } else { Dim::Size(a) });
            self.need("]")?;
        }
        Ok(out)
    }

    fn packed(&mut self) -> R<Vec<(Expr, Option<Expr>)>> {
        let mut out = Vec::new();
        while self.eat("[") {
            let a = self.expr()?;
            let b = if self.eat(":") { Some(self.expr()?) } else { None };
            self.need("]")?;
            out.push((a, b));
        }
        Ok(out)
    }

    fn signing(&mut self) -> Option<bool> {
        if self.eat_kw("signed") {
            Some(true)
        } else if self.eat_kw("unsigned") {
            Some(false)
        } else {
            None
        }
    }

    fn data_type_or_implicit(&mut self) -> R<DataType> {
        if self.type_kw() && !self.kw("signed") && !self.kw("unsigned") || self.named_decl() {
            return self.data_type();
        }
        let pos = self.pos();
        let signed = self.signing();
        let packed = self.packed()?;
        Ok(DataType { k: DK::Implicit, packed, signed, pos })
    }

    fn data_type(&mut self) -> R<DataType> {
        let pos = self.pos();
        let k = match self.next() {
            Tok::Kw("logic" | "reg" | "bit") => DK::Logic,
            Tok::Kw("byte") => DK::Atom(8, true),
            Tok::Kw("shortint") => DK::Atom(16, true),
            Tok::Kw("int" | "integer") => DK::Atom(32, true),
            Tok::Kw("longint") => DK::Atom(64, true),
            Tok::Kw("time") => DK::Atom(64, false),
            Tok::Kw("real" | "realtime" | "shortreal") => DK::Real,
            Tok::Kw("string") => DK::Str,
            Tok::Kw("void" | "event" | "chandle") => DK::Void,
            Tok::Kw("type") => {
                self.need("(")?;
                let e = self.type_expr()?;
                self.need(")")?;
                DK::TypeOf(Box::new(e))
            }
            Tok::Kw("enum") => {
                let base = if self.is("{") { None } else { Some(Box::new(self.data_type_or_implicit()?)) };
                self.need("{")?;
                let mut items = Vec::new();
                while !self.is("}") {
                    let pos = self.pos();
                    let name = self.ident()?;
                    let range = if self.eat("[") {
                        let a = self.expr()?;
                        let b = if self.eat(":") { Some(self.expr()?) } else { None };
                        self.need("]")?;
                        Some((a, b))
                    } else {
                        None
                    };
                    let val = if self.eat("=") { Some(self.expr()?) } else { None };
                    items.push(EnumItem { name, range, val, pos });
                    if !self.eat(",") {
                        break;
                    }
                }
                self.need("}")?;
                DK::Enum(base, items)
            }
            Tok::Kw(k @ ("struct" | "union")) => {
                self.eat_kw("tagged");
                let packed = self.eat_kw("packed");
                let signed = self.signing();
                self.need("{")?;
                let mut fields = Vec::new();
                while !self.eat("}") {
                    let ty = self.data_type_or_implicit()?;
                    let d = self.decls()?;
                    self.need(";")?;
                    fields.push((ty, d));
                }
                let packed_dims = self.packed()?;
                return Ok(DataType { k: DK::Struct { union: k == "union", packed, fields }, packed: packed_dims, signed, pos });
            }
            Tok::Id(n) => {
                if self.eat("::") {
                    DK::Named(Some(n), self.ident()?)
                } else {
                    DK::Named(None, n)
                }
            }
            _ => {
                self.i -= 1;
                return self.err("型がない");
            }
        };
        let signed = self.signing();
        let packed = self.packed()?;
        Ok(DataType { k, packed, signed, pos })
    }

    /// 型か式（型のパラメータの値、`$bits` の引数）。
    fn type_expr(&mut self) -> R<Expr> {
        let pos = self.pos();
        // `int'(x)` は式
        if self.type_kw() && !self.is_at(1, "'") {
            let t = self.data_type()?;
            return Ok(Expr { k: EK::Type(Box::new(t)), pos });
        }
        self.expr()
    }

    fn decls(&mut self) -> R<Vec<Decl>> {
        let mut out = Vec::new();
        loop {
            let pos = self.pos();
            let name = self.ident()?;
            let dims = self.dims()?;
            let init = if self.eat("=") { Some(self.expr()?) } else { None };
            out.push(Decl { name, dims, init, pos });
            if !self.eat(",") {
                return Ok(out);
            }
        }
    }

    // ---- モジュールの中 ----

    fn item(&mut self) -> R<Vec<Item>> {
        let pos = self.pos();
        let one = |k: IK| Ok(vec![Item { k, pos }]);
        match self.tok().clone() {
            Tok::P(";") => {
                self.i += 1;
                Ok(vec![])
            }
            Tok::Kw(k) => match k {
                "parameter" | "localparam" => {
                    let v = self.param_stmt()?;
                    Ok(v.into_iter().map(|p| Item { pos: p.d.pos, k: IK::Param(p) }).collect())
                }
                "typedef" => {
                    self.i += 1;
                    // 前方宣言 `typedef enum foo;`
                    if matches!(self.tok(), Tok::Kw("enum" | "struct" | "union" | "class")) && matches!(self.at(1), Tok::Id(_)) && self.is_at(2, ";") {
                        self.i += 3;
                        return Ok(vec![]);
                    }
                    let ty = self.data_type_or_implicit()?;
                    let p = self.pos();
                    let name = self.ident()?;
                    let dims = self.dims()?;
                    self.need(";")?;
                    one(IK::Typedef(ty, Decl { name, dims, init: None, pos: p }))
                }
                "import" => {
                    self.i += 1;
                    if matches!(self.tok(), Tok::Str(_)) {
                        self.skip_semi()?;
                        return Ok(vec![]);
                    }
                    let mut out = Vec::new();
                    loop {
                        let p = self.ident()?;
                        self.need("::")?;
                        let n = if self.eat("*") { None } else { Some(self.ident()?) };
                        out.push(Item { k: IK::Import(p, n), pos });
                        if !self.eat(",") {
                            break;
                        }
                    }
                    self.need(";")?;
                    Ok(out)
                }
                "export" | "timeunit" | "timeprecision" | "specparam" => {
                    self.skip_semi()?;
                    Ok(vec![])
                }
                "let" => {
                    let f = self.let_decl()?;
                    one(IK::Func(f))
                }
                "input" | "output" | "inout" => {
                    self.i += 1;
                    let dir = match k {
                        "input" => Dir::In,
                        "output" => Dir::Out,
                        _ => Dir::Inout,
                    };
                    if let Tok::Kw(k) = self.tok()
                        && (NETS.contains(k) || *k == "var")
                    {
                        self.i += 1;
                    }
                    let ty = Rc::new(self.data_type_or_implicit()?);
                    let d = self.decls()?;
                    self.need(";")?;
                    one(IK::PortDecl(dir, ty, d))
                }
                _ if NETS.contains(&k) => {
                    self.i += 1;
                    if self.eat("(") {
                        // 駆動の強さ
                        while !self.eat(")") {
                            self.i += 1;
                        }
                    }
                    let ty = Rc::new(self.data_type_or_implicit()?);
                    self.delay()?;
                    let decls = self.decls()?;
                    self.need(";")?;
                    let supply = match k {
                        "supply0" => Some(false),
                        "supply1" => Some(true),
                        _ => None,
                    };
                    one(IK::Var { ty, net: true, supply, decls })
                }
                "var" | "const" | "static" | "automatic" => {
                    self.i += 1;
                    if matches!(self.tok(), Tok::Kw("function" | "task")) {
                        return self.item();
                    }
                    while self.eat_kw("var") || self.eat_kw("static") || self.eat_kw("automatic") {}
                    let ty = Rc::new(self.data_type_or_implicit()?);
                    let decls = self.decls()?;
                    self.need(";")?;
                    one(IK::Var { ty, net: false, supply: None, decls })
                }
                "genvar" => {
                    self.skip_semi()?;
                    Ok(vec![])
                }
                "function" | "task" => {
                    let f = self.func(k == "task")?;
                    one(IK::Func(f))
                }
                "assign" => {
                    self.i += 1;
                    if self.is("(") && matches!(self.at(1), Tok::Kw(_) | Tok::Id(_)) && self.is_at(2, ",") {
                        while !self.eat(")") {
                            self.i += 1;
                        }
                    }
                    self.delay()?;
                    let mut v = Vec::new();
                    loop {
                        let l = self.postfix()?;
                        self.need("=")?;
                        v.push((l, self.expr()?));
                        if !self.eat(",") {
                            break;
                        }
                    }
                    self.need(";")?;
                    one(IK::Assign(v))
                }
                "always" | "always_comb" | "always_ff" | "always_latch" => {
                    self.i += 1;
                    let ak = match k {
                        "always" => AK::Always,
                        "always_comb" => AK::Comb,
                        "always_ff" => AK::Ff,
                        _ => AK::Latch,
                    };
                    let s = self.stmt()?;
                    one(IK::Always(ak, s))
                }
                "initial" => {
                    self.i += 1;
                    let s = self.stmt()?;
                    one(IK::Initial(s))
                }
                "final" => {
                    self.i += 1;
                    self.stmt()?;
                    Ok(vec![])
                }
                "generate" => {
                    self.i += 1;
                    let mut v = Vec::new();
                    while !self.eat_kw("endgenerate") {
                        if *self.tok() == Tok::Eof {
                            return self.err("「endgenerate」がない");
                        }
                        v.extend(self.item()?);
                    }
                    Ok(v)
                }
                "for" => {
                    self.i += 1;
                    self.need("(")?;
                    self.eat_kw("genvar");
                    let var = self.ident()?;
                    self.need("=")?;
                    let init = self.expr()?;
                    self.need(";")?;
                    let cond = self.expr()?;
                    self.need(";")?;
                    let step = Box::new(self.simple_stmt()?);
                    self.need(")")?;
                    let body = Box::new(self.gen_body()?);
                    one(IK::GenFor { var, init, cond, step, body })
                }
                "if" => {
                    self.i += 1;
                    self.need("(")?;
                    let c = self.expr()?;
                    self.need(")")?;
                    let t = Box::new(self.gen_body()?);
                    let e = if self.eat_kw("else") { Some(Box::new(self.gen_body()?)) } else { None };
                    one(IK::GenIf(c, t, e))
                }
                "case" => {
                    self.i += 1;
                    self.need("(")?;
                    let e = self.expr()?;
                    self.need(")")?;
                    let (mut arms, mut def) = (Vec::new(), None);
                    while !self.eat_kw("endcase") {
                        if self.eat_kw("default") {
                            self.eat(":");
                            def = Some(Box::new(self.gen_body()?));
                            continue;
                        }
                        let mut ls = vec![self.type_expr()?];
                        while self.eat(",") {
                            ls.push(self.type_expr()?);
                        }
                        self.need(":")?;
                        arms.push((ls, self.gen_body()?));
                    }
                    one(IK::GenCase(e, arms, def))
                }
                "begin" => Ok(vec![self.gen_body()?]),
                "modport" => {
                    // 向きは調べない（インターフェースの信号はそのまま別名になる）
                    self.skip_semi()?;
                    Ok(vec![])
                }
                "defparam" => {
                    self.i += 1;
                    let mut v = Vec::new();
                    loop {
                        let l = self.postfix()?;
                        self.need("=")?;
                        v.push((l, self.expr()?));
                        if !self.eat(",") {
                            break;
                        }
                    }
                    self.need(";")?;
                    one(IK::Defparam(v))
                }
                _ if GATES.contains(&k) => {
                    self.i += 1;
                    self.delay()?;
                    let mut out = Vec::new();
                    loop {
                        let mut dim = None;
                        if matches!(self.tok(), Tok::Id(_)) {
                            self.i += 1;
                            dim = self.dims()?.into_iter().next();
                        }
                        self.need("(")?;
                        let a = self.args()?;
                        out.push(Item { k: IK::Gate(k, dim, a), pos });
                        if !self.eat(",") {
                            break;
                        }
                    }
                    self.need(";")?;
                    Ok(out)
                }
                "assert" | "assume" | "cover" | "restrict" => {
                    self.assertion()?;
                    Ok(vec![])
                }
                "specify" => self.skip_to("endspecify").map(|_| vec![]),
                "property" => self.skip_to("endproperty").map(|_| vec![]),
                "sequence" => self.skip_to("endsequence").map(|_| vec![]),
                "covergroup" => self.skip_to("endgroup").map(|_| vec![]),
                "clocking" => self.skip_to("endclocking").map(|_| vec![]),
                "class" => self.skip_to("endclass").map(|_| vec![]),
                "default" => {
                    self.skip_semi()?;
                    Ok(vec![])
                }
                "bind" | "alias" => self.err(format!("{k} は使えない")),
                "extern" | "virtual" => self.err(format!("{k} は使えない")),
                _ if self.type_kw() => {
                    let ty = Rc::new(self.data_type()?);
                    let decls = self.decls()?;
                    self.need(";")?;
                    one(IK::Var { ty, net: false, supply: None, decls })
                }
                _ => self.err("モジュールの中に置けない構文"),
            },
            Tok::Sys(n) => {
                self.i += 1;
                let a = if self.eat("(") { self.args()? } else { vec![] };
                self.need(";")?;
                one(IK::ElabTask(n, a))
            }
            Tok::Id(_) => {
                // ラベルの付いたアサーション
                if self.is_at(1, ":") {
                    self.i += 2;
                    return self.item();
                }
                let inst = self.is_at(1, "#") || matches!(self.at(1), Tok::Id(_)) && self.is_at(self.skip_brackets(2), "(");
                if inst {
                    return Ok(vec![self.inst()?]);
                }
                if !self.named_decl() {
                    return self.err("モジュールの中に置けない構文");
                }
                let ty = Rc::new(self.data_type()?);
                let decls = self.decls()?;
                self.need(";")?;
                one(IK::Var { ty, net: false, supply: None, decls })
            }
            _ => self.err("モジュールの中に置けない構文"),
        }
    }

    fn param_stmt(&mut self) -> R<Vec<ParamDecl>> {
        let local = self.kw("localparam");
        self.i += 1;
        let start = self.i;
        let mut out = Vec::new();
        loop {
            let at = self.i;
            self.i = start;
            let (is_type, ty) = self.param_type()?;
            if !out.is_empty() {
                self.i = at;
            }
            let d = self.param_decl(is_type)?;
            out.push(ParamDecl { local, is_type, ty, d });
            if !self.eat(",") {
                break;
            }
        }
        self.need(";")?;
        Ok(out)
    }

    /// `#10`・`#(1, 2)` を読み飛ばす。
    fn delay(&mut self) -> R<()> {
        if self.eat("#") {
            if self.eat("(") {
                self.args()?;
            } else {
                self.primary()?;
            }
        }
        Ok(())
    }

    fn gen_body(&mut self) -> R<Item> {
        let pos = self.pos();
        let mut label = None;
        if matches!(self.tok(), Tok::Id(_)) && self.is_at(1, ":") && matches!(self.at(2), Tok::Kw("begin")) {
            label = Some(self.ident()?);
            self.i += 1;
        }
        if self.eat_kw("begin") {
            if self.eat(":") {
                label = Some(self.ident()?);
            }
            let mut v = Vec::new();
            while !self.eat_kw("end") {
                if *self.tok() == Tok::Eof {
                    return Err((pos, "「end」がない".into()));
                }
                v.extend(self.item()?);
            }
            self.end_label();
            return Ok(Item { k: IK::GenBlock(label, v), pos });
        }
        let mut v = self.item()?;
        // `else if` の連なりは入れ子の名前にしない
        if v.len() == 1 && matches!(v[0].k, IK::GenIf(..) | IK::GenCase(..)) {
            return Ok(v.pop().unwrap());
        }
        Ok(Item { k: IK::GenBlock(None, v), pos })
    }

    fn inst(&mut self) -> R<Item> {
        let pos = self.pos();
        let module = self.ident()?;
        let mut params = Vec::new();
        if self.eat("#") {
            if self.eat("(") {
                params = self.args()?;
            } else {
                let p = self.pos();
                params.push(Arg { name: None, e: Some(self.primary()?), pos: p });
            }
        }
        let mut insts = Vec::new();
        loop {
            let pos = self.pos();
            let name = self.ident()?;
            let dims = self.dims()?;
            self.need("(")?;
            let mut wild = false;
            let conns = self.args_wild(&mut wild)?;
            insts.push(Inst { name, dims, conns, wild, pos });
            if !self.eat(",") {
                break;
            }
        }
        self.need(";")?;
        Ok(Item { k: IK::Inst { module, params, insts }, pos })
    }

    fn args(&mut self) -> R<Vec<Arg>> {
        let mut w = false;
        self.args_wild(&mut w)
    }

    /// `(` の後の引数の並び（`)` まで）。
    fn args_wild(&mut self, wild: &mut bool) -> R<Vec<Arg>> {
        let mut out = Vec::new();
        if self.eat(")") {
            return Ok(out);
        }
        loop {
            let pos = self.pos();
            if self.eat(".*") {
                *wild = true;
            } else if self.eat(".") {
                let name = self.ident()?;
                let e = if self.eat("(") {
                    if self.eat(")") {
                        None
                    } else {
                        let e = self.type_expr()?;
                        self.need(")")?;
                        Some(e)
                    }
                } else {
                    Some(Expr { k: EK::Id(name.clone()), pos })
                };
                out.push(Arg { name: Some(name), e, pos });
            } else if self.is(",") || self.is(")") {
                out.push(Arg { name: None, e: None, pos });
            } else {
                let e = self.type_expr()?;
                out.push(Arg { name: None, e: Some(e), pos });
            }
            if !self.eat(",") {
                break;
            }
        }
        self.need(")")?;
        Ok(out)
    }

    fn func(&mut self, task: bool) -> R<Func> {
        let end = if task { "endtask" } else { "endfunction" };
        self.i += 1;
        let _ = self.eat_kw("automatic") || self.eat_kw("static");
        let pos = self.pos();
        let ret = if task {
            DataType { k: DK::Void, packed: vec![], signed: None, pos }
        } else {
            self.data_type_or_implicit()?
        };
        let name = self.ident()?;
        let mut args = Vec::new();
        if self.eat("(") {
            // 引数の向きを省くと input
            let mut v = self.port_list_fn()?;
            args.append(&mut v);
        }
        self.need(";")?;
        let mut body = Vec::new();
        while !self.eat_kw(end) {
            if *self.tok() == Tok::Eof {
                return Err((pos, format!("{name} に「{end}」がない")));
            }
            // 本体の中での引数の宣言
            if matches!(self.tok(), Tok::Kw("input" | "output" | "inout")) {
                for it in self.item()? {
                    if let IK::PortDecl(dir, ty, ds) = it.k {
                        args.extend(ds.into_iter().map(|d| Port { dir, ty: ty.clone(), d }));
                    }
                }
                continue;
            }
            body.push(self.stmt()?);
        }
        self.end_label();
        Ok(Func { name, ret, args, body, is_let: false, pos })
    }

    /// `let 名前(引数, …) = 式;`
    fn let_decl(&mut self) -> R<Func> {
        self.i += 1;
        let pos = self.pos();
        let name = self.ident()?;
        let args = if self.eat("(") { self.port_list_fn()? } else { vec![] };
        self.need("=")?;
        let e = self.expr()?;
        self.need(";")?;
        let mut own = false;
        crate::process::visit(&e, &mut |x| own |= matches!(&x.k, EK::Id(n) if *n == name));
        if own {
            return Err((pos, format!("let {name} が自分を使っている")));
        }
        let ret = DataType { k: DK::Implicit, packed: vec![], signed: None, pos };
        Ok(Func { name, ret, args, body: vec![Stmt { k: SK::Return(Some(e)), pos }], is_let: true, pos })
    }

    fn port_list_fn(&mut self) -> R<Vec<Port>> {
        let explicit = matches!(self.tok(), Tok::Kw("input" | "output" | "inout" | "ref" | "const"));
        let mut v = self.port_list()?;
        if !explicit {
            // 最初の向きが省かれているあいだは input（port_list は inout から始める）
            for p in v.iter_mut().take_while(|p| p.dir == Dir::Inout) {
                p.dir = Dir::In;
            }
        }
        Ok(v)
    }

    /// assert・assume・cover。中身は見ずに読み飛ばす。
    fn assertion(&mut self) -> R<()> {
        self.i += 1;
        while matches!(self.tok(), Tok::Kw("property" | "sequence" | "final")) || self.is("#") || matches!(self.tok(), Tok::Num(_)) {
            self.i += 1;
        }
        self.need("(")?;
        let mut d = 1;
        while d > 0 {
            match self.next() {
                Tok::P("(") => d += 1,
                Tok::P(")") => d -= 1,
                Tok::Eof => return self.err("括弧が閉じていない"),
                _ => {}
            }
        }
        if !self.eat(";") && !self.kw("else") {
            self.stmt()?;
        }
        if self.eat_kw("else") {
            self.stmt()?;
        }
        Ok(())
    }

    // ---- 文 ----

    fn stmt(&mut self) -> R<Stmt> {
        let pos = self.pos();
        let st = |k: SK| Ok(Stmt { k, pos });
        if matches!(self.tok(), Tok::Id(_)) && self.is_at(1, ":") {
            // ラベル
            let l = self.ident()?;
            self.i += 1;
            let mut s = self.stmt()?;
            if let SK::Block(n @ None, _) = &mut s.k {
                *n = Some(l);
            }
            return Ok(s);
        }
        match self.tok().clone() {
            Tok::P(";") => {
                self.i += 1;
                st(SK::Null)
            }
            Tok::P("#") => {
                self.delay()?;
                self.stmt()
            }
            Tok::P("@") => {
                self.i += 1;
                let ev = self.events()?;
                let s = self.stmt()?;
                st(SK::Event(ev, Box::new(s)))
            }
            Tok::P("->") => {
                self.skip_semi()?;
                st(SK::Null)
            }
            Tok::Kw(k) => match k {
                "begin" | "fork" => {
                    self.i += 1;
                    if k == "fork" {
                        return self.err("fork は使えない");
                    }
                    let name = if self.eat(":") { Some(self.ident()?) } else { None };
                    let mut v = Vec::new();
                    while !self.eat_kw("end") {
                        if *self.tok() == Tok::Eof {
                            return Err((pos, "「end」がない".into()));
                        }
                        v.push(self.stmt()?);
                    }
                    self.end_label();
                    st(SK::Block(name, v))
                }
                "unique" | "unique0" | "priority" => {
                    self.i += 1;
                    let mut s = self.stmt()?;
                    if let SK::Case { uniq, .. } = &mut s.k {
                        *uniq = k != "unique0";
                    }
                    Ok(s)
                }
                "if" => {
                    self.i += 1;
                    self.need("(")?;
                    let c = self.expr()?;
                    self.need(")")?;
                    let t = Box::new(self.stmt()?);
                    let e = if self.eat_kw("else") { Some(Box::new(self.stmt()?)) } else { None };
                    st(SK::If(c, t, e))
                }
                "case" | "casez" | "casex" => {
                    self.i += 1;
                    self.need("(")?;
                    let e = self.expr()?;
                    self.need(")")?;
                    let mut kind = match k {
                        "case" => CK::Case,
                        "casez" => CK::Casez,
                        _ => CK::Casex,
                    };
                    if self.eat_kw("inside") {
                        kind = CK::Inside;
                    }
                    let (mut arms, mut default) = (Vec::new(), None);
                    while !self.eat_kw("endcase") {
                        if *self.tok() == Tok::Eof {
                            return Err((pos, "「endcase」がない".into()));
                        }
                        if self.eat_kw("default") {
                            self.eat(":");
                            default = Some(Box::new(self.stmt()?));
                            continue;
                        }
                        let mut ls = vec![self.range_item()?];
                        while self.eat(",") {
                            ls.push(self.range_item()?);
                        }
                        self.need(":")?;
                        arms.push((ls, self.stmt()?));
                    }
                    st(SK::Case { kind, uniq: false, e, arms, default })
                }
                "for" => {
                    self.i += 1;
                    self.need("(")?;
                    let mut init = Vec::new();
                    if !self.is(";") {
                        let p = self.pos();
                        self.eat_kw("var");
                        if self.type_kw() || self.named_decl() {
                            // `int i = 0, j = 0`（後の変数の型は省ける）
                            let ty = self.data_type()?;
                            let d = self.decls_for()?;
                            init.push(Stmt { k: SK::Var(ty, d, true), pos: p });
                        } else {
                            init.push(self.simple_stmt()?);
                            while self.eat(",") {
                                init.push(self.simple_stmt()?);
                            }
                        }
                    }
                    self.need(";")?;
                    let cond = if self.is(";") { None } else { Some(self.expr()?) };
                    self.need(";")?;
                    let mut step = Vec::new();
                    if !self.is(")") {
                        step.push(self.simple_stmt()?);
                        while self.eat(",") {
                            step.push(self.simple_stmt()?);
                        }
                    }
                    self.need(")")?;
                    let body = Box::new(self.stmt()?);
                    st(SK::For { init, cond, step, body })
                }
                "while" | "repeat" => {
                    self.i += 1;
                    self.need("(")?;
                    let c = self.expr()?;
                    self.need(")")?;
                    let b = Box::new(self.stmt()?);
                    st(if k == "while" { SK::While(c, b) } else { SK::Repeat(c, b) })
                }
                "do" => {
                    self.i += 1;
                    let b = Box::new(self.stmt()?);
                    self.need_kw("while")?;
                    self.need("(")?;
                    let c = self.expr()?;
                    self.need(")")?;
                    self.need(";")?;
                    st(SK::DoWhile(b, c))
                }
                "forever" => {
                    self.i += 1;
                    self.stmt()?;
                    st(SK::Unsupported("forever"))
                }
                "foreach" => {
                    self.i += 1;
                    self.need("(")?;
                    // 最後の `[i, j]` が変数の並び
                    let mut e = Expr { pos: self.pos(), k: EK::Id(self.ident()?) };
                    loop {
                        if self.eat(".") {
                            let n = self.ident()?;
                            e = Expr { pos: e.pos, k: EK::Dot(Box::new(e), n) };
                        } else if self.is("[") && !self.is_at(self.skip_brackets_one(), ")") {
                            self.i += 1;
                            let i = self.expr()?;
                            self.need("]")?;
                            e = Expr { pos: e.pos, k: EK::Index(Box::new(e), Box::new(i)) };
                        } else {
                            break;
                        }
                    }
                    self.need("[")?;
                    let mut vars = Vec::new();
                    loop {
                        vars.push(if matches!(self.tok(), Tok::Id(_)) { Some(self.ident()?) } else { None });
                        if !self.eat(",") {
                            break;
                        }
                    }
                    self.need("]")?;
                    self.need(")")?;
                    let b = Box::new(self.stmt()?);
                    st(SK::Foreach(e, vars, b))
                }
                "return" => {
                    self.i += 1;
                    let e = if self.is(";") { None } else { Some(self.expr()?) };
                    self.need(";")?;
                    st(SK::Return(e))
                }
                "break" | "continue" => {
                    self.i += 1;
                    self.need(";")?;
                    st(if k == "break" { SK::Break } else { SK::Continue })
                }
                "assert" | "assume" | "cover" | "restrict" => {
                    self.assertion()?;
                    st(SK::Null)
                }
                "disable" => {
                    self.skip_semi()?;
                    st(SK::Unsupported("disable"))
                }
                "wait" => {
                    self.skip_semi()?;
                    st(SK::Unsupported("wait"))
                }
                "force" | "release" | "assign" | "deassign" => {
                    self.skip_semi()?;
                    st(SK::Unsupported("手続きの中の assign・force"))
                }
                "parameter" | "localparam" => {
                    let v = self.param_stmt()?;
                    let mut v: Vec<Stmt> = v.into_iter().map(|p| Stmt { k: SK::Param(p), pos }).collect();
                    if v.len() == 1 { Ok(v.pop().unwrap()) } else { self.err("手続きの中の localparam は 1 つずつ書く") }
                }
                "typedef" => match self.item()?.pop() {
                    Some(Item { k: IK::Typedef(t, d), .. }) => st(SK::Typedef(t, d)),
                    _ => st(SK::Null),
                },
                "let" => {
                    let f = self.let_decl()?;
                    st(SK::Let(f))
                }
                "import" => self.err("手続きの中の import は使えない"),
                "automatic" | "static" | "var" | "const" => {
                    let mut auto = false;
                    while matches!(self.tok(), Tok::Kw("var" | "static" | "automatic" | "const")) {
                        auto |= self.kw("automatic");
                        self.i += 1;
                    }
                    let ty = self.data_type_or_implicit()?;
                    let d = self.decls()?;
                    self.need(";")?;
                    st(SK::Var(ty, d, auto))
                }
                "void" if self.is_at(1, "'") => {
                    self.i += 2;
                    self.need("(")?;
                    let e = self.expr()?;
                    self.need(")")?;
                    self.need(";")?;
                    st(SK::Call(e))
                }
                _ if self.type_kw() => {
                    let ty = self.data_type()?;
                    let d = self.decls()?;
                    self.need(";")?;
                    st(SK::Var(ty, d, false))
                }
                _ => self.err("文がない"),
            },
            _ if self.named_decl() => {
                let ty = self.data_type()?;
                let d = self.decls()?;
                self.need(";")?;
                st(SK::Var(ty, d, false))
            }
            _ => {
                let s = self.simple_stmt()?;
                self.need(";")?;
                Ok(s)
            }
        }
    }

    /// 1 組の `[…]` の次の位置（相対）。
    fn skip_brackets_one(&self) -> usize {
        let (mut d, mut n) = (0, 0);
        loop {
            match self.at(n) {
                Tok::P("[") => d += 1,
                Tok::P("]") => d -= 1,
                Tok::Eof => return n,
                _ => {}
            }
            n += 1;
            if d == 0 {
                return n;
            }
        }
    }

    /// for の初期化の宣言（`int i = 0, int j = 1` も読む）。
    fn decls_for(&mut self) -> R<Vec<Decl>> {
        let mut out = Vec::new();
        loop {
            if self.type_kw() {
                self.data_type()?;
            }
            let pos = self.pos();
            let name = self.ident()?;
            self.need("=")?;
            let init = Some(self.expr()?);
            out.push(Decl { name, dims: vec![], init, pos });
            if !self.eat(",") {
                return Ok(out);
            }
        }
    }

    fn events(&mut self) -> R<Option<Vec<Ev>>> {
        if self.eat("*") {
            return Ok(None);
        }
        if !self.eat("(") {
            let e = self.postfix()?;
            return Ok(Some(vec![Ev { edge: None, e, iff: None }]));
        }
        if self.eat("*") {
            self.need(")")?;
            return Ok(None);
        }
        let mut v = Vec::new();
        loop {
            let edge = if self.eat_kw("posedge") {
                Some(true)
            } else if self.eat_kw("negedge") {
                Some(false)
            } else {
                None
            };
            let e = self.expr()?;
            let iff = if self.eat_kw("iff") { Some(self.expr()?) } else { None };
            v.push(Ev { edge, e, iff });
            if !self.eat(",") && !self.eat_kw("or") {
                break;
            }
        }
        self.need(")")?;
        Ok(Some(v))
    }

    /// 代入・増減・呼び出し（`;` は読まない）。
    fn simple_stmt(&mut self) -> R<Stmt> {
        let pos = self.pos();
        if self.is("++") || self.is("--") {
            let up = self.is("++");
            self.i += 1;
            let e = self.postfix()?;
            return Ok(Stmt { k: SK::Inc(e, up), pos });
        }
        let lhs = self.postfix()?;
        let op = match self.tok() {
            Tok::P(p) => *p,
            _ => "",
        };
        let k = match op {
            "=" | "<=" => {
                self.i += 1;
                if self.is("#") {
                    self.delay()?;
                }
                let rhs = self.expr()?;
                SK::Assign { lhs, op: None, rhs, nb: op == "<=" }
            }
            "++" | "--" => {
                self.i += 1;
                SK::Inc(lhs, op == "++")
            }
            "+=" | "-=" | "*=" | "/=" | "%=" | "&=" | "|=" | "^=" | "<<=" | ">>=" | "<<<=" | ">>>=" => {
                self.i += 1;
                let rhs = self.expr()?;
                SK::Assign { lhs, op: Some(&op[..op.len() - 1]), rhs, nb: false }
            }
            _ => match &lhs.k {
                EK::Call(..) | EK::Sys(..) => SK::Call(lhs),
                // 引数のない task の呼び出し
                EK::Id(_) | EK::Scoped(..) | EK::Dot(..) if self.is(";") => SK::Call(Expr { pos, k: EK::Call(Box::new(lhs), vec![]) }),
                _ => return self.err("代入か呼び出しがない"),
            },
        };
        Ok(Stmt { k, pos })
    }

    // ---- 式 ----

    pub fn expr(&mut self) -> R<Expr> {
        let c = self.binary(0)?;
        if self.is("?") {
            let pos = c.pos;
            self.i += 1;
            let a = self.expr()?;
            self.need(":")?;
            let b = self.expr()?;
            return Ok(Expr { k: EK::Cond(Box::new(c), Box::new(a), Box::new(b)), pos });
        }
        Ok(c)
    }

    fn binary(&mut self, min: u8) -> R<Expr> {
        let mut l = self.unary()?;
        loop {
            if self.kw("inside") && INSIDE_PREC >= min {
                self.i += 1;
                self.need("{")?;
                let mut v = vec![self.range_item()?];
                while self.eat(",") {
                    v.push(self.range_item()?);
                }
                self.need("}")?;
                l = Expr { pos: l.pos, k: EK::Inside(Box::new(l), v) };
                continue;
            }
            let Tok::P(op) = *self.tok() else { return Ok(l) };
            let Some(p) = prec(op).filter(|p| *p >= min) else { return Ok(l) };
            self.i += 1;
            // `->` だけ右結合
            let r = self.binary(if p == 1 { p } else { p + 1 })?;
            l = Expr { pos: l.pos, k: EK::Bin(op, Box::new(l), Box::new(r)) };
        }
    }

    fn range_item(&mut self) -> R<Item2> {
        if self.is("[") {
            self.i += 1;
            let a = self.expr()?;
            self.need(":")?;
            let b = self.expr()?;
            self.need("]")?;
            return Ok(Item2::Range(a, b));
        }
        Ok(Item2::One(self.expr()?))
    }

    fn unary(&mut self) -> R<Expr> {
        if let Tok::P(op @ ("+" | "-" | "!" | "~" | "&" | "|" | "^" | "~&" | "~|" | "~^" | "^~")) = *self.tok() {
            let pos = self.pos();
            self.i += 1;
            let e = self.unary()?;
            return Ok(Expr { k: EK::Un(op, Box::new(e)), pos });
        }
        self.postfix()
    }

    /// 一次式と、後ろに続く添字・メンバー・型変換。
    fn postfix(&mut self) -> R<Expr> {
        let mut e = self.primary()?;
        loop {
            let pos = e.pos;
            if self.eat("[") {
                let a = self.expr()?;
                let sel = if self.eat(":") {
                    Some(Sel::Const)
                } else if self.eat("+:") {
                    Some(Sel::Up)
                } else if self.eat("-:") {
                    Some(Sel::Down)
                } else {
                    None
                };
                e = match sel {
                    None => Expr { k: EK::Index(Box::new(e), Box::new(a)), pos },
                    Some(s) => {
                        let b = self.expr()?;
                        Expr { k: EK::Range(Box::new(e), s, Box::new(a), Box::new(b)), pos }
                    }
                };
                self.need("]")?;
            } else if self.eat(".") {
                let n = self.ident()?;
                e = Expr { k: EK::Dot(Box::new(e), n), pos };
            } else if self.is("(") && matches!(e.k, EK::Id(_) | EK::Scoped(..) | EK::Dot(..)) {
                self.i += 1;
                let a = self.args()?;
                e = Expr { k: EK::Call(Box::new(e), a), pos };
            } else if self.is("'") && self.is_at(1, "(") {
                self.i += 2;
                let x = self.expr()?;
                self.need(")")?;
                e = Expr { k: EK::Cast(Box::new(e), Box::new(x)), pos };
            } else if self.is("'{") && matches!(e.k, EK::Id(_) | EK::Scoped(..) | EK::Type(_)) {
                e = self.pattern(Some(Box::new(e)))?;
            } else {
                return Ok(e);
            }
        }
    }

    fn pattern(&mut self, ty: Option<BE>) -> R<Expr> {
        let pos = self.pos();
        self.need("'{")?;
        let mut v = Vec::new();
        if self.eat("}") {
            return Ok(Expr { k: EK::Pattern(ty, v), pos });
        }
        loop {
            if self.eat_kw("default") {
                self.need(":")?;
                v.push((PatKey::Default, self.expr()?));
            } else {
                let e = self.type_expr()?;
                if self.eat(":") {
                    v.push((PatKey::Key(e), self.expr()?));
                } else if self.is("{") && v.is_empty() {
                    self.i += 1;
                    let mut items = vec![self.expr()?];
                    while self.eat(",") {
                        items.push(self.expr()?);
                    }
                    self.need("}")?;
                    self.need("}")?;
                    return Ok(Expr { k: EK::PatRepl(ty, Box::new(e), items), pos });
                } else {
                    v.push((PatKey::None, e));
                }
            }
            if !self.eat(",") {
                break;
            }
        }
        self.need("}")?;
        Ok(Expr { k: EK::Pattern(ty, v), pos })
    }

    fn primary(&mut self) -> R<Expr> {
        let pos = self.pos();
        let ex = |k: EK| Ok(Expr { k, pos });
        match self.tok().clone() {
            Tok::Num(n) => {
                self.i += 1;
                ex(EK::Num(n))
            }
            Tok::Unbased(b) => {
                self.i += 1;
                ex(EK::Unbased(b))
            }
            Tok::Real(r) => {
                self.i += 1;
                ex(EK::Real(r))
            }
            Tok::Str(s) => {
                self.i += 1;
                ex(EK::Str(s))
            }
            Tok::Id(n) => {
                self.i += 1;
                if self.is("::") {
                    self.i += 1;
                    let m = self.ident()?;
                    return ex(EK::Scoped(n, m));
                }
                ex(EK::Id(n))
            }
            Tok::Sys(n) => {
                self.i += 1;
                if &*n == "unit" && self.eat("::") {
                    let m = self.ident()?;
                    return ex(EK::Id(m));
                }
                let a = if self.eat("(") { self.args()? } else { vec![] };
                ex(EK::Sys(n, a))
            }
            Tok::P("(") => {
                self.i += 1;
                let e = self.expr()?;
                if self.is(":") {
                    return self.err("min:typ:max の式は使えない");
                }
                self.need(")")?;
                Ok(e)
            }
            Tok::P("'{") => self.pattern(None),
            Tok::P("{") => {
                self.i += 1;
                if self.is("<<") || self.is(">>") {
                    let left = self.is("<<");
                    self.i += 1;
                    let n = if self.is("{") { None } else { Some(Box::new(self.type_expr()?)) };
                    self.need("{")?;
                    let mut v = vec![self.expr()?];
                    while self.eat(",") {
                        v.push(self.expr()?);
                    }
                    self.need("}")?;
                    self.need("}")?;
                    return ex(EK::Stream(left, n, v));
                }
                let first = self.expr()?;
                if self.eat("{") {
                    let mut v = vec![self.expr()?];
                    while self.eat(",") {
                        v.push(self.expr()?);
                    }
                    self.need("}")?;
                    self.need("}")?;
                    return ex(EK::Repl(Box::new(first), v));
                }
                let mut v = vec![first];
                while self.eat(",") {
                    v.push(self.expr()?);
                }
                self.need("}")?;
                ex(EK::Concat(v))
            }
            Tok::Kw(k @ ("signed" | "unsigned")) if self.is_at(1, "'") => {
                self.i += 2;
                self.need("(")?;
                let e = self.expr()?;
                self.need(")")?;
                ex(EK::CastSign(k == "signed", Box::new(e)))
            }
            Tok::Kw("const") if self.is_at(1, "'") => {
                self.i += 2;
                self.need("(")?;
                let e = self.expr()?;
                self.need(")")?;
                Ok(e)
            }
            Tok::Kw(_) if self.type_kw() => {
                let t = self.data_type()?;
                ex(EK::Type(Box::new(t)))
            }
            _ => self.err("式がない"),
        }
    }
}

/// 名前だけを並べたポートに、モジュールの中の `input`・`output` と `reg` の宣言を合わせる。
fn nonansi(names: &[(Name, Pos)], items: &mut Vec<Item>) -> R<Vec<Port>> {
    let mut decl: HashMap<Name, Port> = HashMap::new();
    let mut rest = Vec::new();
    for it in items.drain(..) {
        match it.k {
            IK::PortDecl(dir, ty, ds) => {
                for d in ds {
                    decl.insert(d.name.clone(), Port { dir, ty: ty.clone(), d });
                }
            }
            k => rest.push(Item { k, pos: it.pos }),
        }
    }
    for it in rest {
        let Item { k: IK::Var { ty, net, supply, decls }, pos } = it else {
            items.push(it);
            continue;
        };
        let mut keep = Vec::new();
        for d in decls {
            match decl.get_mut(&d.name) {
                Some(p) => {
                    // `output [3:0] q; reg [3:0] q;`: 型は後の宣言に従う（型のない方に書いた範囲は同じはず）
                    if !(matches!(ty.k, DK::Logic | DK::Implicit) && ty.packed.is_empty()) {
                        p.ty = ty.clone();
                    }
                    if let Some(init) = d.init {
                        p.d.init = Some(init);
                    }
                    if !d.dims.is_empty() {
                        p.d.dims = d.dims;
                    }
                }
                None => keep.push(d),
            }
        }
        if !keep.is_empty() {
            items.push(Item { k: IK::Var { ty, net, supply, decls: keep }, pos });
        }
    }
    names.iter().map(|(n, pos)| decl.remove(n).ok_or_else(|| (*pos, format!("ポート {n} の向きの宣言がない")))).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(s: &str) -> R<Unit> {
        Parser::new(crate::lex::lex(s)?).unit()
    }

    #[test]
    fn module_forms() {
        let u = parse(
            "module a #(parameter int W = 3, D = 4, parameter type T = logic [W-1:0]) (input logic clk, rst, input T x, output reg [W-1:0] q [2]);
               typedef enum logic [1:0] {A, B = 2} e_t; e_t s; p::t [1:0] v; b #(.X(1)) u (.clk, .q(q[0]), .*), w (clk);
               always_ff @(posedge clk or negedge rst) if (!rst) q[0] <= '0; else begin q[0] <= x + 1; end
             endmodule
             module b (a, y); input [3:0] a; output y; reg y; always @* y = &a; endmodule",
        )
        .unwrap();
        let m = &u.modules[0];
        assert_eq!((m.params.len(), m.ports.len()), (3, 4));
        assert!(matches!(m.params[1].ty.k, DK::Atom(32, true)));
        assert!(m.params[2].is_type);
        assert_eq!(m.ports[1].dir, Dir::In);
        assert!(m.items.iter().any(|i| matches!(&i.k, IK::Inst { insts, .. } if insts.len() == 2 && insts[0].wild)));
        let b = &u.modules[1];
        assert_eq!((b.ports.len(), b.ports[1].dir, b.items.len()), (2, Dir::Out, 1));
    }

    #[test]
    fn expressions() {
        let mut p = Parser::new(crate::lex::lex("a + b * c == d ? x[3+:2] : {2{y.z}}").unwrap());
        let e = p.expr().unwrap();
        let EK::Cond(c, a, b) = &e.k else { panic!() };
        assert!(matches!(&c.k, EK::Bin("==", l, _) if matches!(&l.k, EK::Bin("+", _, r) if matches!(r.k, EK::Bin("*", ..)))));
        assert!(matches!(a.k, EK::Range(_, Sel::Up, ..)) && matches!(b.k, EK::Repl(..)));
        let mut p = Parser::new(crate::lex::lex("$bits(logic [3:0])'(0) + t'{a: 1, default: '0}").unwrap());
        assert!(matches!(p.expr().unwrap().k, EK::Bin("+", l, r) if matches!(l.k, EK::Cast(..)) && matches!(r.k, EK::Pattern(Some(_), _))));
    }

    #[test]
    fn errors_have_positions() {
        let e = parse("module a; assign x = ; endmodule").err().unwrap();
        assert_eq!(e.0, 21);
    }
}
