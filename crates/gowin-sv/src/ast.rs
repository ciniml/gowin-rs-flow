//! 構文木。合成に要る部分だけを持つ。

use std::rc::Rc;

/// 前処理した文字列の中の位置。
pub type Pos = u32;
pub type Name = Rc<str>;

/// 数のリテラル。ビットは LSB 先頭で、0・1・2 (x)・3 (z)。
#[derive(Clone, Debug, PartialEq)]
pub struct NumLit {
    pub bits: Vec<u8>,
    pub signed: bool,
    pub sized: bool,
}

#[derive(Debug)]
pub struct Expr {
    pub k: EK,
    pub pos: Pos,
}

pub type BE = Box<Expr>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sel {
    /// `[a:b]`
    Const,
    /// `[a +: b]`
    Up,
    /// `[a -: b]`
    Down,
}

#[derive(Debug)]
pub enum EK {
    Num(NumLit),
    Unbased(u8),
    Str(Rc<str>),
    Real(f64),
    Id(Name),
    /// `pkg::name`
    Scoped(Name, Name),
    Dot(BE, Name),
    Index(BE, BE),
    Range(BE, Sel, BE, BE),
    Un(&'static str, BE),
    Bin(&'static str, BE, BE),
    Cond(BE, BE, BE),
    Concat(Vec<Expr>),
    Repl(BE, Vec<Expr>),
    /// `{<<n{…}}`・`{>>{…}}`。true は `<<`。
    Stream(bool, Option<BE>, Vec<Expr>),
    /// `型'(x)`・`幅'(x)`。型の名前か幅の式かは名前を引いて決める。
    Cast(BE, BE),
    /// `signed'(x)`・`unsigned'(x)`
    CastSign(bool, BE),
    /// `'{…}`。型が付いていれば `T'{…}`。
    Pattern(Option<BE>, Vec<(PatKey, Expr)>),
    /// `'{n{…}}`
    PatRepl(Option<BE>, BE, Vec<Expr>),
    Call(BE, Vec<Arg>),
    Sys(Name, Vec<Arg>),
    /// 型（`$bits(logic [3:0])`、型のパラメータの値）。
    Type(Box<DataType>),
    /// `x inside {…}`
    Inside(BE, Vec<Item2>),
}

/// `inside`・`case … inside` の要素。
#[derive(Debug)]
pub enum Item2 {
    One(Expr),
    Range(Expr, Expr),
}

#[derive(Debug)]
pub enum PatKey {
    None,
    Default,
    Key(Expr),
}

/// 引数・ポート・パラメータの接続。
#[derive(Debug)]
pub struct Arg {
    pub name: Option<Name>,
    pub e: Option<Expr>,
    pub pos: Pos,
}

#[derive(Debug)]
pub struct DataType {
    pub k: DK,
    /// パックした次元（外側から）。
    pub packed: Vec<(Expr, Option<Expr>)>,
    pub signed: Option<bool>,
    pub pos: Pos,
}

#[derive(Debug)]
pub enum DK {
    /// 型が書かれていない（`input [3:0] a`、`parameter P = 1`）。
    Implicit,
    /// logic・reg・bit
    Logic,
    /// byte・int など（幅、符号）。
    Atom(usize, bool),
    Real,
    Str,
    Void,
    Enum(Option<Box<DataType>>, Vec<EnumItem>),
    Struct { union: bool, packed: bool, fields: Vec<(DataType, Vec<Decl>)> },
    Named(Option<Name>, Name),
    /// `type(x)`
    TypeOf(BE),
    /// インターフェースのポート（`if_t.mp`、`interface`）。
    Iface,
}

#[derive(Debug)]
pub struct EnumItem {
    pub name: Name,
    pub range: Option<(Expr, Option<Expr>)>,
    pub val: Option<Expr>,
    pub pos: Pos,
}

#[derive(Debug)]
pub enum Dim {
    Range(Expr, Expr),
    Size(Expr),
    /// `[]`・`[$]`・`[string]` など（合成では使えない）。
    Dynamic,
}

/// 宣言する名前 1 つ。
#[derive(Debug)]
pub struct Decl {
    pub name: Name,
    pub dims: Vec<Dim>,
    pub init: Option<Expr>,
    pub pos: Pos,
}

#[derive(Debug)]
pub struct ParamDecl {
    pub local: bool,
    /// `parameter type T = …`（値は `EK::Type` か型の名前）。
    pub is_type: bool,
    pub ty: DataType,
    pub d: Decl,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dir {
    In,
    Out,
    Inout,
    Ref,
}

#[derive(Debug)]
pub struct Port {
    pub dir: Dir,
    pub ty: Rc<DataType>,
    pub d: Decl,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MK {
    Module,
    Interface,
    Package,
}

#[derive(Debug)]
pub struct Module {
    pub kind: MK,
    pub name: Name,
    pub params: Vec<ParamDecl>,
    pub ports: Vec<Port>,
    pub items: Vec<Item>,
    pub pos: Pos,
    /// Gowin のプリミティブの宣言か（中身のない箱）。
    pub prim: bool,
}

impl Module {
    /// 宣言だけで、中身（代入・手続き・インスタンスなど）がないか。
    pub fn is_empty(&self) -> bool {
        self.items.iter().all(|i| match &i.k {
            IK::Param(_) | IK::PortDecl(..) => true,
            IK::Var { decls, .. } => decls.iter().all(|d| d.init.is_none()),
            _ => false,
        })
    }
}

#[derive(Debug)]
pub struct Func {
    pub name: Name,
    pub ret: DataType,
    pub args: Vec<Port>,
    pub body: Vec<Stmt>,
    /// `let`。本体は `return 式` だけで、型の書いていない引数は渡した値の型になる。
    pub is_let: bool,
    pub pos: Pos,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AK {
    Always,
    Comb,
    Ff,
    Latch,
}

#[derive(Debug)]
pub struct Inst {
    pub name: Name,
    pub dims: Vec<Dim>,
    pub conns: Vec<Arg>,
    /// `.*`
    pub wild: bool,
    pub pos: Pos,
}

#[derive(Debug)]
pub struct Item {
    pub k: IK,
    pub pos: Pos,
}

#[derive(Debug)]
pub enum IK {
    Param(ParamDecl),
    Typedef(DataType, Decl),
    Import(Name, Option<Name>),
    /// 変数・配線。net なら `= x` は続けて駆動する代入。supply は supply0・supply1。
    Var { ty: Rc<DataType>, net: bool, supply: Option<bool>, decls: Vec<Decl> },
    Func(Func),
    Assign(Vec<(Expr, Expr)>),
    Always(AK, Stmt),
    Initial(Stmt),
    Inst { module: Name, params: Vec<Arg>, insts: Vec<Inst> },
    /// and・or などのゲート。
    Gate(&'static str, Option<Dim>, Vec<Arg>),
    GenFor { var: Name, init: Expr, cond: Expr, step: Box<Stmt>, body: Box<Item> },
    GenIf(Expr, Box<Item>, Option<Box<Item>>),
    GenCase(Expr, Vec<(Vec<Expr>, Item)>, Option<Box<Item>>),
    GenBlock(Option<Name>, Vec<Item>),
    Defparam(Vec<(Expr, Expr)>),
    /// `$error`・`$fatal` など。
    ElabTask(Name, Vec<Arg>),
    /// ポートの宣言（ポートの名前だけを並べた書き方）。読み終わったら `Module::ports` に移す。
    PortDecl(Dir, Rc<DataType>, Vec<Decl>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CK {
    Case,
    Casez,
    Casex,
    Inside,
}

#[derive(Debug)]
pub struct Stmt {
    pub k: SK,
    pub pos: Pos,
}

#[derive(Debug)]
pub struct Ev {
    /// Some(true): posedge、Some(false): negedge。
    pub edge: Option<bool>,
    pub e: Expr,
    /// `iff 式`: 式が真のときだけ起きる。
    pub iff: Option<Expr>,
}

#[derive(Debug)]
pub enum SK {
    Null,
    Block(Option<Name>, Vec<Stmt>),
    /// 変数の宣言。最後は automatic と書いてあるか。
    Var(DataType, Vec<Decl>, bool),
    Param(ParamDecl),
    Typedef(DataType, Decl),
    Let(Func),
    If(Expr, Box<Stmt>, Option<Box<Stmt>>),
    /// uniq: unique か priority（どれかの腕が必ず選ばれる）。
    Case { kind: CK, uniq: bool, e: Expr, arms: Vec<(Vec<Item2>, Stmt)>, default: Option<Box<Stmt>> },
    For { init: Vec<Stmt>, cond: Option<Expr>, step: Vec<Stmt>, body: Box<Stmt> },
    While(Expr, Box<Stmt>),
    DoWhile(Box<Stmt>, Expr),
    Repeat(Expr, Box<Stmt>),
    Foreach(Expr, Vec<Option<Name>>, Box<Stmt>),
    /// 演算つきの代入は op（`+=` なら `+`）。nb なら `<=`。
    Assign { lhs: Expr, op: Option<&'static str>, rhs: Expr, nb: bool },
    /// `i++`（1）・`i--`（−1）
    Inc(Expr, bool),
    Call(Expr),
    Return(Option<Expr>),
    Break,
    Continue,
    /// `@(…) 文`。None は `@*`。
    Event(Option<Vec<Ev>>, Box<Stmt>),
    /// 合成できない文（理由）。実行しようとしたらエラーにする。
    Unsupported(&'static str),
}
