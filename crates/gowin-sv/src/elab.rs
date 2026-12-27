//! 階層の展開と、信号・接続。

use std::collections::{BTreeMap, HashMap};
use std::path::PathBuf;
use std::rc::Rc;

use anyhow::{Result, anyhow, bail};
use wir::{CellId, CellKind, Design, MemRead, MemWrite, Memory, Net, Param, Value};

use crate::ast::*;
use crate::build::{Bits, Build, consts, from_bools, to_i64};
use crate::parse::Unit;
use crate::pp::Source;
use crate::process::Env;
use crate::types::{Field, Ty, TyK, Val};
use crate::usage::Usage;

pub type ScopeId = usize;
pub type SigId = usize;

#[derive(Clone)]
pub enum Sym<'a> {
    Val(Rc<Val>),
    Type(Ty),
    Sig(SigId),
    Func(&'a Func, ScopeId),
    Scope(ScopeId),
    /// generate の for・インスタンスの配列（添字 → スコープ）。
    Scopes(Rc<Vec<(i64, ScopeId)>>),
}

pub struct Scope<'a> {
    pub parent: Option<ScopeId>,
    /// 階層名の前に付ける文字列（`u_a.`）。
    pub path: String,
    pub syms: HashMap<Name, Sym<'a>>,
    /// `import p::*` したパッケージ。
    imports: Vec<ScopeId>,
    /// モジュールの境目（ここから外の名前は、モジュールの外の宣言だけが見える）。
    boundary: bool,
    genblk: usize,
}

/// 変数・配線・ポート。
pub struct Sig {
    pub name: String,
    pub ty: Ty,
    /// ビットの番号（別名なら相手のビット）。まだ決めていない配列は空。
    pub bits: Rc<Vec<u32>>,
    pub nets: Rc<Bits>,
    /// 手続きの中だけの変数（駆動しない）。
    pub local: bool,
    /// メモリにするかまだ決めていない配列。
    pub undecided: bool,
    /// メモリにした配列なら、最初のメモリの番号（先頭の次元の添字ごとに 1 つ）。
    pub mem: Option<usize>,
    pub pos: Pos,
}

#[derive(Clone, Copy, Debug)]
pub enum Drv {
    Net(Net),
    /// 3 ステート（出す値, 出力の許可）。
    Tri(Net, Net),
}

/// 作りかけのメモリ。
pub struct MemB {
    pub name: String,
    pub width: usize,
    pub depth: usize,
    pub init: Vec<Option<bool>>,
    pub writes: Vec<MemWrite>,
    /// 読み出しの番地と、値の仮配線。
    pub reads: Vec<(Bits, CellId)>,
    /// 同じ番地の読み出しは 1 つのポートにする。
    pub seen: HashMap<Bits, Bits>,
}

/// 全部の宣言が終わってから行う仕事。
#[derive(Clone)]
pub enum Work<'a> {
    Assign(ScopeId, &'a Expr, &'a Expr),
    /// 配線の宣言に付いた値。
    NetInit(ScopeId, SigId, &'a Expr),
    /// 変数の初期値。
    VarInit(ScopeId, SigId, &'a Expr),
    Always(ScopeId, AK, &'a Stmt),
    Initial(ScopeId, &'a Stmt),
    /// 関数の本体（配列の使われ方を調べるだけ）。
    Func(ScopeId, &'a Func),
    /// 入力ポートへの接続（親, 子の信号, 式, インスタンスの配列の (何番目, 個数)）。
    In(ScopeId, SigId, &'a Expr, (usize, usize)),
    /// 出力ポートからの接続。
    Out(ScopeId, SigId, &'a Expr, (usize, usize)),
    Prim(PrimInst<'a>),
    /// 最後は (配列の何番目, 個数)。
    Gate(ScopeId, &'static str, &'a [Arg], Pos, (usize, usize)),
}

#[derive(Clone)]
pub struct PrimInst<'a> {
    pub scope: ScopeId,
    /// パラメータを入れたスコープ。
    pub inner: ScopeId,
    pub m: &'a Module,
    pub name: String,
    pub conns: Rc<Vec<(usize, Conn<'a>)>>,
    pub idx: (usize, usize),
    pub pos: Pos,
}

/// ポートにつなぐもの。
#[derive(Clone, Copy)]
pub enum Conn<'a> {
    Expr(&'a Expr),
    /// `.*` でつないだ同じ名前。
    Name(&'a Name),
    Open,
}

/// パラメータの上書き。
#[derive(Clone)]
enum Ov {
    Val(Val),
    Type(Ty),
}

/// 展開を後回しにしたインスタンス。
struct Pending<'a> {
    scope: ScopeId,
    module: &'a Name,
    params: &'a [Arg],
    inst: &'a Inst,
}

pub struct Elab<'a> {
    pub b: Build,
    src: &'a Source,
    pub dirs: &'a [PathBuf],
    mods: HashMap<&'a str, &'a Module>,
    pub scopes: Vec<Scope<'a>>,
    pub sigs: Vec<Sig>,
    pub bit_net: Vec<Net>,
    pub drv: Vec<Option<Drv>>,
    pub init: Vec<Option<bool>>,
    /// トップの inout のビットと、パッドから読む値。
    pub pads: HashMap<u32, Net>,
    pub mems: Vec<MemB>,
    /// 定数の配列から作った ROM（値の番地 → メモリ）。値は `rom_vals` で生かしておく。
    pub roms: HashMap<(*const Val, usize), usize>,
    pub rom_vals: Vec<Rc<Val>>,
    pub work: Vec<Work<'a>>,
    pending: Vec<Pending<'a>>,
    defparams: HashMap<String, Val>,
    pkgs: HashMap<Name, ScopeId>,
    /// 手続きの中で宣言した変数のうち、値を持ち続けるもの。
    pub hoisted: HashMap<*const Decl, SigId>,
    /// 読むときに置き換えるネット（非同期リセットを 0・1 とみなすとき）。
    pub subst: HashMap<Net, Net>,
    /// 仮配線（あとで駆動を入れる）。
    bufs: Vec<(CellId, u32, usize)>,
    pub depth: usize,
    /// `let` の宣言があるか。
    pub lets: bool,
    pub next_wid: u64,
    /// 今見ている場所（エラーに付ける）。
    pub pos: Pos,
    /// 駆動がぶつかった・決まらないなどの、使われていなければ問題にしない失敗（セルの種類の名前 → 説明）。
    pub marks: Vec<String>,
}

pub fn elaborate(src: &Source, unit: &Unit, dirs: &[PathBuf], top: &str, params: &BTreeMap<String, Param>) -> Result<Design> {
    let mut mods: HashMap<&str, &Module> = HashMap::new();
    for m in &unit.modules {
        if let Some(old) = mods.get(&*m.name) {
            // 使う側のファイルにある宣言を、同梱のプリミティブより優先する
            if m.prim {
                continue;
            }
            let (f, l) = src.locate(m.pos);
            let (g, k) = src.locate(old.pos);
            bail!("{}:{l}: {} が 2 回定義されている（{}:{k}）", f.display(), m.name, g.display());
        }
        mods.insert(&m.name, m);
    }
    let mut e = Elab {
        b: Build { d: Design::new(top) },
        src,
        dirs,
        mods,
        scopes: vec![],
        sigs: vec![],
        bit_net: vec![],
        drv: vec![],
        init: vec![],
        pads: HashMap::new(),
        mems: vec![],
        roms: HashMap::new(),
        rom_vals: vec![],
        work: vec![],
        pending: vec![],
        defparams: HashMap::new(),
        pkgs: HashMap::new(),
        hoisted: HashMap::new(),
        subst: HashMap::new(),
        bufs: vec![],
        depth: 0,
        lets: false,
        next_wid: 0,
        pos: 0,
        marks: vec![],
    };
    e.run(unit, top, params).map_err(|err| {
        let (f, l) = src.locate(e.pos);
        anyhow!("{}:{l}: {err:#}", f.display())
    })
}

pub fn param_val(p: &Param) -> Val {
    match p {
        Param::Int(i) if i32::try_from(*i).is_ok() => Val::int(*i),
        Param::Int(i) => Val::new((0..64).map(|k| Net::from_bool(i >> k & 1 == 1)).collect(), Ty::bits(64, true)),
        Param::Bits(b) => Val::new(from_bools(b.iter().copied()), Ty::bits(b.len().max(1), false)),
        Param::Str(s) => str_val(s),
    }
}

/// 文字列のビット列（先頭の文字が上位）。
pub fn str_val(s: &str) -> Val {
    let mut v: Bits = s.bytes().rev().flat_map(|c| (0..8).map(move |i| Net::from_bool(c >> i & 1 == 1))).collect();
    if v.is_empty() {
        v = vec![Net::Zero; 8];
    }
    let ty = Ty::bits(v.len(), false);
    Val { s: Some(s.into()), ..Val::new(v, ty) }
}

impl<'a> Elab<'a> {
    fn run(&mut self, unit: &'a Unit, top: &str, params: &BTreeMap<String, Param>) -> Result<Design> {
        // 0 番のスコープはモジュールの外
        let root = self.scope(None, String::new(), true);
        self.items(root, &unit.items)?;
        let m = *self.mods.get(top).filter(|m| m.kind == MK::Module).ok_or_else(|| anyhow!("トップモジュール {top} が見つからない"))?;
        self.pos = m.pos;
        let ov: HashMap<Name, Ov> = params.iter().map(|(k, v)| (k.as_str().into(), Ov::Val(param_val(v)))).collect();
        let s = self.scope(Some(root), String::new(), true);
        self.header(s, m, ov)?;
        let mut outs: Vec<(String, SigId, Option<usize>)> = Vec::new();
        for p in &m.ports {
            self.pos = p.d.pos;
            let ty = self.port_type(s, p)?;
            let id = self.new_sig(s, &p.d.name, ty.clone(), p.d.pos);
            match p.dir {
                Dir::In => {
                    let v = self.b.d.add_input(&*p.d.name, ty.w);
                    for (b, n) in self.sigs[id].bits.clone().iter().zip(v.0) {
                        self.drv[*b as usize] = Some(Drv::Net(n));
                    }
                }
                Dir::Inout => {
                    let v = self.b.d.add_inout(&*p.d.name, ty.w);
                    let port = self.b.d.ports.len() - 1;
                    self.pads.extend(self.sigs[id].bits.iter().copied().zip(v.0));
                    outs.push((p.d.name.to_string(), id, Some(port)));
                }
                _ => {
                    if let Some(e) = &p.d.init {
                        self.work.push(Work::VarInit(s, id, e));
                    }
                    outs.push((p.d.name.to_string(), id, None));
                }
            }
        }
        self.body(s, m)?;

        // 配列をメモリにするかどうかを決めてから、式と文を下ろす
        let work = std::mem::take(&mut self.work);
        let usage = Usage::scan(self, &work)?;
        self.decide_arrays(&usage);
        let (first, rest): (Vec<_>, Vec<_>) = work.into_iter().partition(|w| matches!(w, Work::VarInit(..) | Work::Initial(..)));
        for w in first.into_iter().chain(rest) {
            self.work_item(w)?;
        }
        self.fill();
        // トップの出力と inout
        for (name, id, inout) in outs {
            let bits = self.sigs[id].bits.clone();
            let w = bits.len();
            let tri = bits.iter().any(|b| matches!(self.drv[*b as usize], Some(Drv::Tri(..))));
            let (data, oe): (Bits, Bits) = bits
                .iter()
                .map(|b| match self.drv[*b as usize] {
                    Some(Drv::Tri(d, e)) => (d, e),
                    None if inout.is_some() => (Net::Undef, Net::Zero),
                    _ => (self.bit_net[*b as usize], Net::One),
                })
                .unzip();
            let port = match inout {
                Some(p) => p,
                None => {
                    self.b.d.add_output(name, Value(self.sigs[id].nets.to_vec()));
                    self.b.d.ports.len() - 1
                }
            };
            if w > 0 && (tri || inout.is_some()) {
                self.b.d.set_tristate(port, Value(data), Value(oe));
            }
        }
        for s in &self.sigs {
            if !s.local && !s.nets.is_empty() && !self.b.d.names.contains_key(&s.name) {
                self.b.d.names.insert(s.name.clone(), Value(s.nets.to_vec()));
            }
        }
        let d = std::mem::take(&mut self.b.d);
        crate::finish::finish(d, &self.marks)
    }

    // ---- スコープと名前 ----

    pub fn scope(&mut self, parent: Option<ScopeId>, path: String, boundary: bool) -> ScopeId {
        self.scopes.push(Scope { parent, path, syms: HashMap::new(), imports: vec![], boundary, genblk: 0 });
        self.scopes.len() - 1
    }

    pub fn lookup(&self, mut s: ScopeId, n: &str) -> Option<Sym<'a>> {
        loop {
            let sc = &self.scopes[s];
            if let Some(x) = sc.syms.get(n) {
                return Some(x.clone());
            }
            if let Some(x) = sc.imports.iter().find_map(|p| self.scopes[*p].syms.get(n)) {
                return Some(x.clone());
            }
            s = if sc.boundary && s != 0 { 0 } else { sc.parent? };
        }
    }

    /// 関数の名前。関数の中では、同じ名前の戻り値の変数を飛ばして探す（再帰呼び出し）。
    pub fn lookup_func(&self, mut s: ScopeId, n: &str) -> Option<Sym<'a>> {
        loop {
            match self.lookup(s, n)? {
                x @ Sym::Func(..) => return Some(x),
                x => match self.scopes[s].parent {
                    Some(p) => s = p,
                    None => return Some(x),
                },
            }
        }
    }

    pub fn package(&mut self, n: &Name) -> Result<ScopeId> {
        if let Some(s) = self.pkgs.get(n) {
            return Ok(*s);
        }
        let m = *self.mods.get(&**n).filter(|m| m.kind == MK::Package).ok_or_else(|| anyhow!("パッケージ {n} がない"))?;
        let s = self.scope(Some(0), format!("{n}::"), true);
        self.pkgs.insert(n.clone(), s);
        let pos = self.pos;
        self.items(s, &m.items)?;
        self.pos = pos;
        Ok(s)
    }

    pub fn new_sig(&mut self, s: ScopeId, name: &Name, ty: Ty, pos: Pos) -> SigId {
        let id = self.sigs.len();
        self.sigs.push(Sig {
            name: format!("{}{name}", self.scopes[s].path),
            ty,
            bits: Default::default(),
            nets: Default::default(),
            local: false,
            undecided: false,
            mem: None,
            pos,
        });
        self.alloc(id);
        self.scopes[s].syms.insert(name.clone(), Sym::Sig(id));
        id
    }

    /// ビットと仮配線を割り当てる。
    fn alloc(&mut self, id: SigId) {
        let w = self.sigs[id].ty.w;
        let start = self.bit_net.len() as u32;
        let (cell, nets) = self.b.buf(w);
        self.bufs.push((cell, start, w));
        self.bit_net.extend(&nets);
        self.drv.resize(self.bit_net.len(), None);
        self.init.resize(self.bit_net.len(), None);
        self.sigs[id].bits = Rc::new((start..start + w as u32).collect());
        self.sigs[id].nets = Rc::new(nets);
        self.sigs[id].undecided = false;
    }

    /// 手続きの中だけの変数。
    pub fn new_local(&mut self, s: ScopeId, name: &Name, ty: Ty, pos: Pos) -> SigId {
        let id = self.sigs.len();
        self.sigs.push(Sig {
            name: name.to_string(),
            nets: Rc::new(vec![Net::Undef; ty.w]),
            ty,
            bits: Default::default(),
            local: true,
            undecided: false,
            mem: None,
            pos,
        });
        self.scopes[s].syms.insert(name.clone(), Sym::Sig(id));
        id
    }

    /// 相手のビットの別名にした信号。
    fn alias_sig(&mut self, s: ScopeId, name: &Name, ty: Ty, bits: Vec<u32>, pos: Pos) -> SigId {
        let id = self.sigs.len();
        let nets = Rc::new(bits.iter().map(|b| self.bit_net[*b as usize]).collect());
        let name_full = format!("{}{name}", self.scopes[s].path);
        self.sigs.push(Sig { name: name_full, ty, bits: Rc::new(bits), nets, local: false, undecided: false, mem: None, pos });
        self.scopes[s].syms.insert(name.clone(), Sym::Sig(id));
        id
    }

    // ---- 型 ----

    pub fn cint(&mut self, s: ScopeId, e: &'a Expr) -> Result<i64> {
        self.cint_env(s, e, &mut Env::default())
    }

    pub fn cint_env(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<i64> {
        let v = self.eval(s, e, env)?;
        if let Some(r) = v.r {
            return Ok(r.round() as i64);
        }
        match to_i64(&v.v, v.ty.signed()) {
            Some(x) => Ok(x),
            None => {
                self.pos = e.pos;
                bail!("定数でなければならない式の値が決まらない")
            }
        }
    }

    pub fn ty(&mut self, s: ScopeId, t: &'a DataType) -> Result<Ty> {
        self.ty_env(s, t, &mut Env::default())
    }

    pub fn ty_env(&mut self, s: ScopeId, t: &'a DataType, env: &mut Env) -> Result<Ty> {
        let sg = t.signed;
        let mut ty = match &t.k {
            DK::Implicit | DK::Logic => Ty::bit(sg.unwrap_or(false)),
            DK::Atom(w, d) => Ty::bits(*w, sg.unwrap_or(*d)),
            DK::Real => Ty::of(TyK::Real, 0),
            DK::Str => Ty::of(TyK::Str, 0),
            DK::Void => Ty::of(TyK::Void, 0),
            DK::Named(p, n) => {
                let sym = match p {
                    Some(p) => {
                        let ps = self.package(p)?;
                        self.scopes[ps].syms.get(n).cloned()
                    }
                    None => self.lookup(s, n),
                };
                match sym {
                    Some(Sym::Type(t)) => t,
                    _ => {
                        self.pos = t.pos;
                        bail!("型 {n} がない")
                    }
                }
            }
            DK::TypeOf(e) => self.tyof(s, e, env)?,
            DK::Iface => bail!("インターフェースはここでは型として使えない"),
            DK::Enum(base, items) => {
                let base = match base {
                    Some(b) => self.ty_env(s, b, env)?,
                    None => Ty::bits(32, true),
                };
                let mut out: Vec<(Name, Bits)> = Vec::new();
                let mut next: Bits = vec![Net::Zero; base.w];
                for it in items {
                    self.pos = it.pos;
                    if let Some(e) = &it.val {
                        next = self.eval_as(s, e, &base, env)?.v;
                        if next.iter().any(|n| matches!(n, Net::Cell(..))) {
                            bail!("列挙の値 {} が定数でない", it.name);
                        }
                    }
                    let names: Vec<Name> = match &it.range {
                        None => vec![it.name.clone()],
                        Some((a, b)) => {
                            let a = self.cint_env(s, a, env)?;
                            let (lo, hi) = match b {
                                Some(b) => (a, self.cint_env(s, b, env)?),
                                None => (0, a - 1),
                            };
                            let v: Vec<i64> = if lo <= hi { (lo..=hi).collect() } else { (hi..=lo).rev().collect() };
                            v.into_iter().map(|i| format!("{}{i}", it.name).into()).collect()
                        }
                    };
                    for n in names {
                        out.push((n, next.clone()));
                        let one = crate::build::from_u64(1, base.w);
                        next = self.b.addv(&next, &one);
                    }
                }
                let ty = Ty::of(TyK::Enum { base: base.clone(), items: out.clone() }, base.w);
                for (n, v) in out {
                    self.scopes[s].syms.insert(n, Sym::Val(Rc::new(Val::new(v, ty.clone()))));
                }
                ty
            }
            DK::Struct { union, packed, fields } => {
                let mut fs: Vec<Field> = Vec::new();
                for (t, ds) in fields {
                    let base = self.ty_env(s, t, env)?;
                    for d in ds {
                        self.pos = d.pos;
                        let ty = self.dims(s, base.clone(), &d.dims, env)?;
                        fs.push(Field { name: d.name.clone(), ty, off: 0 });
                    }
                }
                let w = if *union { fs.iter().map(|f| f.ty.w).max().unwrap_or(0) } else { fs.iter().map(|f| f.ty.w).sum() };
                if !*union {
                    let mut off = w;
                    for f in &mut fs {
                        off -= f.ty.w;
                        f.off = off;
                    }
                }
                Ty::of(TyK::Struct { fields: fs, signed: sg.unwrap_or(false), packed: *packed }, w)
            }
        };
        let n = t.packed.len();
        for (i, (a, b)) in t.packed.iter().enumerate().rev() {
            let a = self.cint_env(s, a, env)?;
            let (l, r) = match b {
                Some(b) => (a, self.cint_env(s, b, env)?),
                None => (0, a - 1),
            };
            self.limit((l - r).unsigned_abs() as usize + 1, ty.w)?;
            let outer_signed = i == 0 && (sg.unwrap_or(false) || n == 1 && ty.signed() && matches!(*ty.k, TyK::Bit { .. }));
            let elem = if matches!(*ty.k, TyK::Bit { .. }) { Ty::bit(false) } else { ty };
            ty = Ty::vec(l, r, elem, outer_signed);
        }
        Ok(ty)
    }

    fn limit(&self, n: usize, w: usize) -> Result<()> {
        if n.saturating_mul(w.max(1)) > 1 << 27 {
            bail!("大きすぎる型（{n} × {w} ビット）");
        }
        Ok(())
    }

    /// アンパックした次元を付ける。
    pub fn dims(&mut self, s: ScopeId, mut ty: Ty, dims: &'a [Dim], env: &mut Env) -> Result<Ty> {
        for d in dims.iter().rev() {
            let (l, r) = match d {
                Dim::Range(a, b) => (self.cint_env(s, a, env)?, self.cint_env(s, b, env)?),
                Dim::Size(n) => {
                    let n = self.cint_env(s, n, env)?;
                    if n < 1 {
                        bail!("配列の大きさ {n} が正しくない");
                    }
                    (0, n - 1)
                }
                Dim::Dynamic => bail!("大きさの決まらない配列は使えない"),
            };
            self.limit((l - r).unsigned_abs() as usize + 1, ty.w)?;
            ty = Ty::arr(l, r, ty);
        }
        Ok(ty)
    }

    fn port_type(&mut self, s: ScopeId, p: &'a Port) -> Result<Ty> {
        let t = self.ty(s, &p.ty)?;
        self.dims(s, t, &p.d.dims, &mut Env::default())
    }

    // ---- 宣言 ----

    /// import とパラメータ。
    fn header(&mut self, s: ScopeId, m: &'a Module, mut ov: HashMap<Name, Ov>) -> Result<()> {
        for it in &m.items {
            if let IK::Import(p, n) = &it.k {
                self.pos = it.pos;
                self.import(s, p, n.as_ref())?;
            }
        }
        for p in &m.params {
            let o = if p.local { None } else { ov.remove(&p.d.name) };
            self.param(s, p, o)?;
        }
        // 本体の parameter の上書き（`#(…)` のないモジュール）
        if !ov.is_empty() {
            for it in &m.items {
                if let IK::Param(p) = &it.k
                    && !p.local
                    && let Some(o) = ov.remove(&p.d.name)
                {
                    let v = match o {
                        Ov::Val(v) => v,
                        Ov::Type(_) => bail!("本体の parameter type {} は上書きできない", p.d.name),
                    };
                    self.defparams.insert(format!("{}{}", self.scopes[s].path, p.d.name), v);
                }
            }
        }
        if let Some(n) = ov.keys().next() {
            bail!("{} にパラメータ {n} がない", m.name);
        }
        Ok(())
    }

    fn import(&mut self, s: ScopeId, p: &Name, n: Option<&Name>) -> Result<()> {
        let ps = self.package(p)?;
        match n {
            None => self.scopes[s].imports.push(ps),
            Some(n) => {
                let sym = self.scopes[ps].syms.get(n).cloned().ok_or_else(|| anyhow!("パッケージ {p} に {n} がない"))?;
                self.scopes[s].syms.insert(n.clone(), sym);
            }
        }
        Ok(())
    }

    fn param(&mut self, s: ScopeId, p: &'a ParamDecl, ov: Option<Ov>) -> Result<()> {
        self.pos = p.d.pos;
        let n = &p.d.name;
        if p.is_type {
            let t = match (ov, &p.d.init) {
                (Some(Ov::Type(t)), _) => t,
                (Some(Ov::Val(_)), _) => bail!("パラメータ {n} には型を与える"),
                (None, Some(e)) => self.tyof(s, e, &mut Env::default())?,
                (None, None) => bail!("パラメータ {n} に値がない"),
            };
            self.scopes[s].syms.insert(n.clone(), Sym::Type(t));
            return Ok(());
        }
        let ov = match ov {
            Some(Ov::Type(_)) => bail!("パラメータ {n} に型を与えている"),
            Some(Ov::Val(v)) => Some(v),
            None => self.defparams.remove(&format!("{}{n}", self.scopes[s].path)).filter(|_| !p.local),
        };
        let free = matches!(p.ty.k, DK::Implicit) && p.ty.packed.is_empty() && p.ty.signed.is_none() && p.d.dims.is_empty();
        let v = if free {
            match (ov, &p.d.init) {
                (Some(v), _) => v,
                (None, Some(e)) => self.eval(s, e, &mut Env::default())?,
                (None, None) => bail!("パラメータ {n} に値がない"),
            }
        } else {
            let t = self.ty(s, &p.ty)?;
            let t = self.dims(s, t, &p.d.dims, &mut Env::default())?;
            match (ov, &p.d.init) {
                (Some(v), _) => self.convert(v, &t),
                (None, Some(e)) => self.eval_as(s, e, &t, &mut Env::default())?,
                (None, None) => bail!("パラメータ {n} に値がない"),
            }
        };
        if v.v.iter().any(|n| matches!(n, Net::Cell(..))) {
            bail!("パラメータ {n} の値が定数でない");
        }
        self.scopes[s].syms.insert(n.clone(), Sym::Val(Rc::new(v)));
        Ok(())
    }

    /// モジュールの本体。中のインスタンスは、宣言が全部終わってから展開する。
    fn body(&mut self, s: ScopeId, m: &'a Module) -> Result<()> {
        self.depth += 1;
        if self.depth > 200 {
            bail!("{} の階層が深すぎる（再帰）", m.name);
        }
        let saved = std::mem::take(&mut self.pending);
        let w0 = self.work.len();
        self.items(s, &m.items)?;
        // 宣言のない配線（assign の左辺とポートの接続）
        if self.src.implicit_nets(m.pos) {
            for i in w0..self.work.len() {
                if let Work::Assign(sc, l, _) = self.work[i] {
                    self.implicit(sc, l);
                }
            }
        }
        for p in std::mem::replace(&mut self.pending, saved) {
            if self.src.implicit_nets(m.pos) {
                for e in p.inst.conns.iter().filter_map(|c| c.e.as_ref()) {
                    self.implicit(p.scope, e);
                }
            }
            self.instance(&p)?;
        }
        self.depth -= 1;
        Ok(())
    }

    fn implicit(&mut self, s: ScopeId, e: &'a Expr) {
        if let EK::Id(n) = &e.k
            && self.lookup(s, n).is_none()
        {
            self.new_sig(s, n, Ty::bit(false), e.pos);
        }
    }

    fn items(&mut self, s: ScopeId, items: &'a [Item]) -> Result<()> {
        for it in items {
            if let IK::Func(f) = &it.k {
                self.lets |= f.is_let;
                self.scopes[s].syms.insert(f.name.clone(), Sym::Func(f, s));
                self.work.push(Work::Func(s, f));
            }
        }
        for it in items {
            self.pos = it.pos;
            self.item(s, it)?;
        }
        Ok(())
    }

    fn item(&mut self, s: ScopeId, it: &'a Item) -> Result<()> {
        match &it.k {
            IK::Func(_) | IK::PortDecl(..) => {}
            IK::Import(p, n) => self.import(s, p, n.as_ref())?,
            IK::Param(p) => self.param(s, p, None)?,
            IK::Typedef(t, d) => {
                let t = self.ty(s, t)?;
                let t = self.dims(s, t, &d.dims, &mut Env::default())?;
                self.scopes[s].syms.insert(d.name.clone(), Sym::Type(t));
            }
            IK::Var { ty, net, supply, decls } => {
                let base = self.ty(s, ty)?;
                for d in decls {
                    self.pos = d.pos;
                    let t = self.dims(s, base.clone(), &d.dims, &mut Env::default())?;
                    if t.w == 0 {
                        // 実数・文字列の変数は回路にならない
                        continue;
                    }
                    if self.scopes[s].syms.contains_key(&d.name) {
                        bail!("{} が 2 回宣言されている", d.name);
                    }
                    let id = if t.is_arr() && !*net {
                        // メモリにするかもしれないので、ビットの割り当ては後で
                        let id = self.sigs.len();
                        self.sigs.push(Sig {
                            name: format!("{}{}", self.scopes[s].path, d.name),
                            ty: t,
                            bits: Default::default(),
                            nets: Default::default(),
                            local: false,
                            undecided: true,
                            mem: None,
                            pos: d.pos,
                        });
                        self.scopes[s].syms.insert(d.name.clone(), Sym::Sig(id));
                        id
                    } else {
                        self.new_sig(s, &d.name, t, d.pos)
                    };
                    if let Some(v) = supply {
                        for b in self.sigs[id].bits.clone().iter() {
                            self.drv[*b as usize] = Some(Drv::Net(Net::from_bool(*v)));
                        }
                    }
                    if let Some(e) = &d.init {
                        self.work.push(if *net { Work::NetInit(s, id, e) } else { Work::VarInit(s, id, e) });
                    }
                }
            }
            IK::Assign(v) => self.work.extend(v.iter().map(|(l, r)| Work::Assign(s, l, r))),
            IK::Always(k, st) => {
                if matches!(k, AK::Ff | AK::Always) {
                    self.hoist(s, st)?;
                }
                self.work.push(Work::Always(s, *k, st));
            }
            IK::Initial(st) => self.work.push(Work::Initial(s, st)),
            IK::Gate(k, dim, a) => {
                let n = match dim {
                    None => 1,
                    Some(Dim::Size(n)) => self.cint(s, n)?.max(0) as usize,
                    Some(Dim::Range(l, r)) => (self.cint(s, l)? - self.cint(s, r)?).unsigned_abs() as usize + 1,
                    Some(_) => bail!("ゲートの配列の範囲がない"),
                };
                for i in 0..n {
                    self.work.push(Work::Gate(s, k, a, it.pos, (i, n)));
                }
            }
            IK::Defparam(v) => {
                for (l, r) in v {
                    let mut path = Vec::new();
                    let mut e = l;
                    loop {
                        match &e.k {
                            EK::Dot(b, n) => {
                                path.push(n.to_string());
                                e = b;
                            }
                            EK::Id(n) => {
                                path.push(n.to_string());
                                break;
                            }
                            _ => bail!("defparam の相手が読めない"),
                        }
                    }
                    path.reverse();
                    let v = self.eval(s, r, &mut Env::default())?;
                    self.defparams.insert(format!("{}{}", self.scopes[s].path, path.join(".")), v);
                }
            }
            IK::ElabTask(n, a) => {
                if matches!(&**n, "error" | "fatal") {
                    let msg = a.iter().filter_map(|a| a.e.as_ref()).find_map(|e| match &e.k {
                        EK::Str(s) => Some(s.to_string()),
                        _ => None,
                    });
                    bail!("${n}: {}", msg.unwrap_or_default());
                }
            }
            IK::Inst { module, params, insts } => {
                for inst in insts {
                    let p = Pending { scope: s, module, params, inst };
                    if self.mods.get(&**module).is_some_and(|m| m.kind == MK::Interface) {
                        // インターフェースの中の信号は、あとの宣言やポートから参照される
                        self.instance(&p)?;
                    } else {
                        self.pending.push(p);
                    }
                }
            }
            IK::GenBlock(label, items) => {
                let (n, path) = self.gen_name(s, label.as_ref());
                let c = self.scope(Some(s), format!("{path}."), false);
                self.scopes[s].syms.insert(n, Sym::Scope(c));
                self.items(c, items)?;
            }
            IK::GenIf(c, t, e) => {
                let v = self.eval(s, c, &mut Env::default())?;
                let on = self.truth(&v, c.pos)?;
                match (on, e) {
                    (true, _) => self.item(s, t)?,
                    (false, Some(e)) => self.item(s, e)?,
                    _ => {}
                }
            }
            IK::GenCase(e, arms, def) => {
                let mut hit = None;
                'o: for (ls, b) in arms {
                    for l in ls {
                        let (a, b2) = self.eval_pair(s, e, l, &mut Env::default())?;
                        if a == b2 {
                            hit = Some(b);
                            break 'o;
                        }
                    }
                }
                if let Some(b) = hit.or(def.as_deref()) {
                    self.item(s, b)?;
                }
            }
            IK::GenFor { var, init, cond, step, body } => {
                let IK::GenBlock(label, items) = &body.k else {
                    // `for (…) if (…)` の形
                    return self.gen_for(s, var, init, cond, step, None, std::slice::from_ref(&**body));
                };
                self.gen_for(s, var, init, cond, step, label.as_ref(), items)?;
            }
        }
        Ok(())
    }

    fn gen_name(&mut self, s: ScopeId, label: Option<&Name>) -> (Name, String) {
        let n: Name = match label {
            Some(l) => l.clone(),
            None => {
                self.scopes[s].genblk += 1;
                format!("genblk{}", self.scopes[s].genblk).into()
            }
        };
        let path = format!("{}{n}", self.scopes[s].path);
        (n, path)
    }

    #[allow(clippy::too_many_arguments)]
    fn gen_for(
        &mut self,
        s: ScopeId,
        var: &'a Name,
        init: &'a Expr,
        cond: &'a Expr,
        step: &'a Stmt,
        label: Option<&Name>,
        items: &'a [Item],
    ) -> Result<()> {
        let (n, path) = self.gen_name(s, label);
        let mut i = self.cint(s, init)?;
        let mut out = Vec::new();
        loop {
            let c = self.scope(Some(s), format!("{path}[{i}]."), false);
            self.scopes[c].syms.insert(var.clone(), Sym::Val(Rc::new(Val::int(i))));
            let v = self.eval(c, cond, &mut Env::default())?;
            if !self.truth(&v, cond.pos)? {
                self.scopes.pop();
                break;
            }
            if out.len() >= 1 << 16 {
                bail!("generate の for が終わらない");
            }
            out.push((i, c));
            // 中から外の同じ名前の要素（`g[i-1].x`）を参照できるように、途中でも登録しておく
            self.scopes[s].syms.insert(n.clone(), Sym::Scopes(Rc::new(out.clone())));
            self.items(c, items)?;
            i = match &step.k {
                SK::Inc(_, up) => i + if *up { 1 } else { -1 },
                SK::Assign { op: None, rhs, .. } => self.cint(c, rhs)?,
                SK::Assign { op: Some(op), rhs, .. } => {
                    let r = self.cint(c, rhs)?;
                    match *op {
                        "+" => i + r,
                        "-" => i - r,
                        "*" => i * r,
                        "/" if r != 0 => i / r,
                        "<<" => i << r,
                        ">>" => i >> r,
                        _ => bail!("generate の for の {op}= は使えない"),
                    }
                }
                _ => bail!("generate の for の増分が読めない"),
            };
        }
        self.scopes[s].syms.insert(n, Sym::Scopes(Rc::new(out)));
        Ok(())
    }

    /// 値を持ち続ける変数（always の中のブロックで宣言し、automatic でないもの）を、モジュールの信号として宣言する。
    fn hoist(&mut self, s: ScopeId, st: &'a Stmt) -> Result<()> {
        match &st.k {
            SK::Event(_, b) => self.hoist(s, b)?,
            SK::If(_, t, e) => {
                self.hoist(s, t)?;
                if let Some(e) = e {
                    self.hoist(s, e)?;
                }
            }
            SK::Case { arms, default, .. } => {
                for a in arms.iter().map(|a| &a.1).chain(default.as_deref()) {
                    self.hoist(s, a)?;
                }
            }
            SK::Block(label, v) => {
                if !v.iter().any(|x| matches!(x.k, SK::Var(..))) {
                    for x in v {
                        self.hoist(s, x)?;
                    }
                    return Ok(());
                }
                let (_, path) = self.gen_name(s, label.as_ref());
                let c = self.scope(Some(s), format!("{path}."), false);
                for x in v {
                    match &x.k {
                        SK::Var(t, ds, false) => {
                            let base = self.ty(c, t)?;
                            for d in ds {
                                self.pos = d.pos;
                                let ty = self.dims(c, base.clone(), &d.dims, &mut Env::default())?;
                                if ty.w > 0 && d.init.is_none() {
                                    let id = self.new_sig(c, &d.name, ty, d.pos);
                                    self.hoisted.insert(d, id);
                                }
                            }
                        }
                        SK::Typedef(t, d) => {
                            let t = self.ty(c, t)?;
                            self.scopes[c].syms.insert(d.name.clone(), Sym::Type(t));
                        }
                        SK::Param(p) => self.param(c, p, None)?,
                        _ => self.hoist(c, x)?,
                    }
                }
            }
            _ => {}
        }
        Ok(())
    }

    // ---- インスタンス ----

    fn instance(&mut self, p: &Pending<'a>) -> Result<()> {
        let inst = p.inst;
        self.pos = inst.pos;
        let Some(&m) = self.mods.get(&**p.module).filter(|m| m.kind != MK::Package) else {
            bail!("モジュール {} の定義がない", p.module);
        };
        // パラメータ
        let mut ov: HashMap<Name, Ov> = HashMap::new();
        let mut pos_names = m.params.iter().filter(|q| !q.local).map(|q| (&q.d.name, q.is_type)).collect::<Vec<_>>();
        if m.params.is_empty() {
            for it in &m.items {
                if let IK::Param(q) = &it.k
                    && !q.local
                {
                    pos_names.push((&q.d.name, q.is_type));
                }
            }
        }
        for (i, a) in p.params.iter().enumerate() {
            self.pos = a.pos;
            let (n, is_type) = match &a.name {
                Some(n) => match pos_names.iter().find(|q| q.0 == n) {
                    Some(q) => *q,
                    None => bail!("{} にパラメータ {n} がない", m.name),
                },
                None => *pos_names.get(i).ok_or_else(|| anyhow!("{} のパラメータが多すぎる", m.name))?,
            };
            let Some(e) = &a.e else { continue };
            let o = if is_type { Ov::Type(self.tyof(p.scope, e, &mut Env::default())?) } else { Ov::Val(self.eval_param(p.scope, m, n, e)?) };
            ov.insert(n.clone(), o);
        }
        // ポートの接続
        let mut conns: Vec<(usize, Conn<'a>)> = Vec::new();
        for (i, a) in inst.conns.iter().enumerate() {
            self.pos = a.pos;
            let k = match &a.name {
                Some(n) => m.ports.iter().position(|q| q.d.name == *n).ok_or_else(|| anyhow!("{} にポート {n} がない", m.name))?,
                None if i < m.ports.len() => i,
                None if a.e.is_none() => continue,
                None => bail!("{} のポートが多すぎる", m.name),
            };
            if conns.iter().any(|c| c.0 == k) {
                bail!("ポート {} を 2 回つないでいる", m.ports[k].d.name);
            }
            conns.push((k, a.e.as_ref().map_or(Conn::Open, Conn::Expr)));
        }
        if inst.wild {
            for (k, q) in m.ports.iter().enumerate() {
                if !conns.iter().any(|c| c.0 == k) && self.lookup(p.scope, &q.d.name).is_some() {
                    conns.push((k, Conn::Name(&q.d.name)));
                }
            }
        }
        let conns = Rc::new(conns);
        if inst.dims.is_empty() {
            let path = format!("{}{}", self.scopes[p.scope].path, inst.name);
            let c = self.one_instance(p, m, ov, path, &conns, (0, 1))?;
            self.scopes[p.scope].syms.insert(inst.name.clone(), Sym::Scope(c));
            return Ok(());
        }
        let [d] = &inst.dims[..] else { bail!("2 次元以上のインスタンスの配列は使えない") };
        let (l, r) = match d {
            Dim::Range(a, b) => (self.cint(p.scope, a)?, self.cint(p.scope, b)?),
            Dim::Size(n) => (0, self.cint(p.scope, n)? - 1),
            Dim::Dynamic => bail!("インスタンスの配列の大きさがない"),
        };
        let n = (l - r).unsigned_abs() as usize + 1;
        let mut out = Vec::new();
        for i in l.min(r)..=l.max(r) {
            // 右端が下位
            let k = (i - r).unsigned_abs() as usize;
            let path = format!("{}{}[{i}]", self.scopes[p.scope].path, inst.name);
            out.push((i, self.one_instance(p, m, ov.clone(), path, &conns, (k, n))?));
        }
        self.scopes[p.scope].syms.insert(inst.name.clone(), Sym::Scopes(Rc::new(out)));
        Ok(())
    }

    /// パラメータの値。子のパラメータの型の代入パターンなら、その型で評価する。
    fn eval_param(&mut self, s: ScopeId, m: &'a Module, n: &Name, e: &'a Expr) -> Result<Val> {
        if matches!(e.k, EK::Pattern(None, _) | EK::PatRepl(None, ..)) {
            // 型がほかのパラメータによらないときだけ分かる
            let p = m.params.iter().find(|p| p.d.name == *n).ok_or_else(|| anyhow!("パラメータ {n} の型が分からない"))?;
            let c = self.scope(Some(0), String::new(), true);
            for it in &m.items {
                if let IK::Import(p, n) = &it.k {
                    self.import(c, p, n.as_ref())?;
                }
            }
            let t = self.ty(c, &p.ty)?;
            let t = self.dims(c, t, &p.d.dims, &mut Env::default())?;
            return self.eval_as(s, e, &t, &mut Env::default());
        }
        self.eval(s, e, &mut Env::default())
    }

    fn one_instance(
        &mut self,
        p: &Pending<'a>,
        m: &'a Module,
        ov: HashMap<Name, Ov>,
        path: String,
        conns: &Rc<Vec<(usize, Conn<'a>)>>,
        idx: (usize, usize),
    ) -> Result<ScopeId> {
        self.pos = p.inst.pos;
        let s = self.scope(Some(0), format!("{path}."), true);
        self.header(s, m, ov)?;
        if m.prim {
            for it in &m.items {
                if let IK::Param(q) = &it.k {
                    self.param(s, q, None)?;
                }
            }
            self.work.push(Work::Prim(PrimInst { scope: p.scope, inner: s, m, name: path, conns: conns.clone(), idx, pos: p.inst.pos }));
            return Ok(s);
        }
        self.b.d.instances.insert(path, m.name.to_string());
        for (k, q) in m.ports.iter().enumerate() {
            self.pos = q.d.pos;
            let conn = conns.iter().find(|c| c.0 == k).map_or(Conn::Open, |c| c.1);
            let name = &q.d.name;
            if self.iface_port(s, p, q, conn, idx)? {
                continue;
            }
            let ty = self.port_type(s, q)?;
            let lhs = match conn {
                Conn::Expr(e) => Some(e),
                Conn::Name(n) => match self.lookup(p.scope, n) {
                    Some(Sym::Sig(o)) if q.dir == Dir::In || !self.sigs[o].undecided => {
                        // `.*`: 同じ名前の信号の別名にする（入力でも、中で書かないので同じ）
                        if !self.sigs[o].undecided && self.sigs[o].ty.w == ty.w {
                            let bits = self.sigs[o].bits.to_vec();
                            self.alias_sig(s, name, ty, bits, q.d.pos);
                            self.note_input(s, q);
                            continue;
                        }
                        bail!("`.*` でつなぐ {n} の幅が違う");
                    }
                    Some(Sym::Val(v)) if q.dir == Dir::In => {
                        let v = self.convert((*v).clone(), &ty);
                        let id = self.new_sig(s, name, ty, q.d.pos);
                        self.drive_sig(id, &v);
                        continue;
                    }
                    _ => bail!("`.*` で {n} をつなげない"),
                },
                Conn::Open => None,
            };
            // 出力と inout は、できれば親の信号の別名にする（3 ステートの駆動をそのまま通すため）
            if q.dir != Dir::In
                && let Some(e) = lhs
            {
                self.pos = e.pos;
                let bits = self.static_bits(p.scope, e)?;
                if let Some(b) = bits {
                    let part = if idx.1 > 1 && b.len() == ty.w * idx.1 { b[idx.0 * ty.w..][..ty.w].to_vec() } else { b };
                    if part.len() == ty.w {
                        let id = self.alias_sig(s, name, ty, part, q.d.pos);
                        if let Some(i) = &q.d.init {
                            self.work.push(Work::VarInit(s, id, i));
                        }
                        continue;
                    }
                }
                if q.dir == Dir::Inout {
                    bail!("inout ポート {name} には、同じ幅の配線をそのままつなぐ");
                }
            }
            let id = self.new_sig(s, name, ty, q.d.pos);
            match (q.dir, lhs) {
                (Dir::In, Some(e)) => self.work.push(Work::In(p.scope, id, e, idx)),
                // つないでいない入力は既定値（親でなく子のスコープで評価する）
                (Dir::In, None) => {
                    if let Some(e) = &q.d.init {
                        self.work.push(Work::In(s, id, e, (0, 1)));
                    }
                }
                (_, Some(e)) => self.work.push(Work::Out(p.scope, id, e, idx)),
                _ => {}
            }
            if q.dir != Dir::In
                && let Some(i) = &q.d.init
            {
                self.work.push(Work::VarInit(s, id, i));
            }
            self.note_input(s, q);
        }
        self.body(s, m)?;
        Ok(s)
    }

    /// 見積もりの内訳に使う、下位のモジュールの入力ポートの名前。
    fn note_input(&mut self, s: ScopeId, q: &Port) {
        if q.dir == Dir::In {
            self.b.d.inner_inputs.insert(format!("{}{}", self.scopes[s].path, q.d.name));
        }
    }

    /// インターフェースのポートなら、つないだインターフェースのスコープの別名にする。
    fn iface_port(&mut self, s: ScopeId, p: &Pending<'a>, q: &'a Port, conn: Conn<'a>, idx: (usize, usize)) -> Result<bool> {
        let named = match &q.ty.k {
            DK::Iface => true,
            DK::Named(None, n) => self.mods.get(&**n).is_some_and(|m| m.kind == MK::Interface),
            _ => false,
        };
        if !named {
            return Ok(false);
        }
        let name = &q.d.name;
        let sym = match conn {
            Conn::Expr(e) => {
                self.pos = e.pos;
                self.scope_of(p.scope, e)?
            }
            Conn::Name(n) => self.lookup(p.scope, n),
            Conn::Open => None,
        };
        let sym = match sym {
            // インスタンスの配列には 1 つずつ配る
            Some(Sym::Scopes(v)) if q.d.dims.is_empty() && idx.1 == v.len() => Sym::Scope(v[idx.0].1),
            Some(x @ (Sym::Scope(_) | Sym::Scopes(_))) => x,
            _ => bail!("インターフェースのポート {name} にインターフェースがつながっていない"),
        };
        // 添字の範囲をポートの宣言に合わせる
        let sym = match sym {
            Sym::Scopes(v) => {
                let (l, r) = match &q.d.dims[..] {
                    [Dim::Size(n)] => (0, self.cint(s, n)? - 1),
                    [Dim::Range(a, b)] => (self.cint(s, a)?, self.cint(s, b)?),
                    _ => bail!("インターフェースの配列のポート {name} の次元が合わない"),
                };
                let lo = l.min(r);
                if v.len() != (l - r).unsigned_abs() as usize + 1 {
                    bail!("インターフェースの配列のポート {name} の大きさが違う");
                }
                Sym::Scopes(Rc::new(v.iter().enumerate().map(|(i, x)| (lo + i as i64, x.1)).collect()))
            }
            x => x,
        };
        self.scopes[s].syms.insert(name.clone(), sym);
        Ok(true)
    }

    /// 動かない場所を指す左辺なら、そのビット。
    fn static_bits(&mut self, s: ScopeId, e: &'a Expr) -> Result<Option<Vec<u32>>> {
        if let EK::Concat(v) = &e.k {
            let mut out = Vec::new();
            for x in v.iter().rev() {
                match self.static_bits(s, x)? {
                    Some(b) => out.extend(b),
                    None => return Ok(None),
                }
            }
            return Ok(Some(out));
        }
        if !matches!(e.k, EK::Id(_) | EK::Dot(..) | EK::Index(..) | EK::Range(..)) || !self.static_path(s, e) {
            return Ok(None);
        }
        let p = self.path(s, e, &mut Env::default())?;
        Ok(p.static_bits(self))
    }

    /// 添字が全部定数で、まだメモリかどうか決まっていない配列を含まないか。
    fn static_path(&mut self, s: ScopeId, e: &'a Expr) -> bool {
        match &e.k {
            EK::Id(n) => match self.lookup(s, n) {
                Some(Sym::Sig(id)) => !self.sigs[id].undecided,
                Some(Sym::Scope(_) | Sym::Scopes(_)) => true,
                _ => false,
            },
            EK::Dot(b, n) => match self.scope_of(s, b) {
                Ok(Some(Sym::Scope(c))) => matches!(self.scopes[c].syms.get(n), Some(Sym::Sig(id)) if !self.sigs[*id].undecided),
                _ => self.static_path(s, b),
            },
            EK::Index(b, i) => self.static_path(s, b) && self.is_const(s, i, &[]),
            EK::Range(b, _, i, j) => self.static_path(s, b) && self.is_const(s, i, &[]) && self.is_const(s, j, &[]),
            _ => false,
        }
    }

    // ---- 駆動 ----

    pub fn drive(&mut self, bit: u32, new: Drv, name: &str) {
        let slot = self.drv[bit as usize];
        let d = match (slot, new) {
            (None, n) => n,
            (Some(Drv::Tri(d1, e1)), Drv::Tri(d2, e2)) => {
                let d = self.b.mux(e2, &[d1], &[d2])[0];
                Drv::Tri(d, self.b.or1(e1, e2))
            }
            (Some(Drv::Net(a)), Drv::Net(b)) if a == b => new,
            _ => {
                // 使われない変数（いくつもの always で使う `integer i` など）なら問題ないので、印のセルにしておく
                let n = self.mark(&format!("{name} を 2 か所以上から駆動している"));
                Drv::Net(n)
            }
        };
        self.drv[bit as usize] = Some(d);
    }

    /// 使われていれば失敗にする印。
    pub fn mark(&mut self, msg: &str) -> Net {
        let k = self.marks.iter().position(|m| m == msg).unwrap_or_else(|| {
            self.marks.push(msg.to_string());
            self.marks.len() - 1
        });
        self.b.add(CellKind::Target {
            prim: format!("{}{k}", crate::finish::MARK),
            params: BTreeMap::new(),
            inputs: vec![],
            outputs: vec![("O".into(), 1)],
        })[0]
    }

    pub fn drive_sig(&mut self, id: SigId, v: &Val) {
        let (bits, name) = (self.sigs[id].bits.clone(), self.sigs[id].name.clone());
        for (i, b) in bits.iter().enumerate() {
            let d = self.drv_of(v.v[i], v.z.as_ref().map(|z| z[i]));
            self.drive(*b, d, &name);
        }
    }

    /// 値と「z か」から駆動を作る。
    pub fn drv_of(&mut self, v: Net, z: Option<Net>) -> Drv {
        match z {
            None | Some(Net::Zero) => Drv::Net(v),
            Some(z) => Drv::Tri(v, self.b.not1(z)),
        }
    }

    /// 仮配線とメモリを埋める。
    fn fill(&mut self) {
        for (cell, start, w) in std::mem::take(&mut self.bufs) {
            let mut undriven: Option<Net> = None;
            let mut v = Vec::with_capacity(w);
            for i in start as usize..start as usize + w {
                v.push(match self.drv[i] {
                    // 出さないこともある inout は、パッドから読む
                    Some(Drv::Tri(..)) | None if self.pads.contains_key(&(i as u32)) => self.pads[&(i as u32)],
                    Some(Drv::Net(n)) => n,
                    Some(Drv::Tri(d, _)) => d,
                    None => match self.init[i] {
                        // 初期値だけの変数は定数
                        Some(b) => Net::from_bool(b),
                        None => *undriven.get_or_insert_with(|| {
                            let sig = self.sigs.iter().find(|s| s.bits.contains(&(i as u32)));
                            let (name, (f, l)) = sig.map_or(("?", self.src.locate(0)), |s| (&s.name, self.src.locate(s.pos)));
                            let msg = format!("{}{name}（{}:{l}）", crate::finish::UNDRIVEN, f.display());
                            self.mark(&msg)
                        }),
                    },
                });
            }
            self.b.d.cell_mut(cell).kind = CellKind::Buf(Value(v));
        }
        for m in std::mem::take(&mut self.mems) {
            let reads: Vec<MemRead> = m
                .reads
                .iter()
                .map(|(a, _)| MemRead { clk: None, posedge: true, en: Net::One, addr: Value(a.clone()), transparent: false, reset: None })
                .collect();
            if reads.is_empty() {
                continue;
            }
            let init = m.init.iter().any(|b| b.is_some()).then(|| m.init.iter().map(|b| b.unwrap_or(false)).collect());
            let mem = Memory { name: m.name.clone(), width: m.width, depth: m.depth, init, writes: m.writes, reads };
            let id = self.b.d.add_named(CellKind::Mem(Box::new(mem)), m.name);
            let out = self.b.d.output(id);
            for (i, (_, buf)) in m.reads.iter().enumerate() {
                self.b.d.cell_mut(*buf).kind = CellKind::Buf(out.slice(i * m.width, m.width));
            }
        }
    }

    fn decide_arrays(&mut self, u: &Usage) {
        for id in 0..self.sigs.len() {
            if !self.sigs[id].undecided {
                continue;
            }
            if !u.is_memory(id) {
                self.alloc(id);
                continue;
            }
            // 最後の次元が番地。前の次元（定数の添字）ごとに別のメモリにする
            let mut ty = self.sigs[id].ty.clone();
            let mut names = vec![self.sigs[id].name.clone()];
            loop {
                let TyK::Arr { l, r, elem } = &*ty.clone().k else { unreachable!() };
                if !elem.is_arr() {
                    break;
                }
                names = names.iter().flat_map(|n| (*l.min(r)..=*l.max(r)).map(move |i| format!("{n}[{i}]"))).collect();
                ty = elem.clone();
            }
            let Some((_, _, elem)) = ty.range() else { unreachable!() };
            self.sigs[id].mem = Some(self.mems.len());
            self.sigs[id].undecided = false;
            for name in names {
                self.mems.push(MemB::new(name, elem.w, ty.w / elem.w));
            }
        }
    }

    fn work_item(&mut self, w: Work<'a>) -> Result<()> {
        match w {
            Work::Func(..) => {}
            Work::Assign(s, l, r) => {
                self.pos = l.pos;
                let mut env = Env::default();
                let t = self.lhs_ty(s, l, &mut env)?;
                let v = self.eval_as(s, r, &t, &mut env)?;
                self.pos = l.pos;
                self.assign_cont(s, l, v)?;
            }
            Work::NetInit(s, id, e) => {
                self.pos = e.pos;
                let t = self.sigs[id].ty.clone();
                let v = self.eval_as(s, e, &t, &mut Env::default())?;
                self.drive_sig(id, &v);
            }
            Work::VarInit(s, id, e) => {
                self.pos = e.pos;
                self.var_init(s, id, e)?;
            }
            Work::Always(s, k, st) => {
                self.pos = st.pos;
                self.always(s, k, st)?;
            }
            Work::Initial(s, st) => {
                self.pos = st.pos;
                self.initial(s, st)?;
            }
            Work::In(s, id, e, idx) => {
                self.pos = e.pos;
                let v = self.input_value(s, e, &self.sigs[id].ty.clone(), idx)?;
                self.drive_sig(id, &v);
            }
            Work::Out(s, id, e, idx) => {
                self.pos = e.pos;
                let v = Val::new(self.sigs[id].nets.to_vec(), self.sigs[id].ty.clone());
                self.output_value(s, e, v, idx)?;
            }
            Work::Gate(s, k, a, pos, idx) => {
                self.pos = pos;
                self.gate(s, k, a, idx)?;
            }
            Work::Prim(p) => {
                self.pos = p.pos;
                self.prim(&p)?;
            }
        }
        Ok(())
    }

    /// 入力ポートにつなぐ値。インスタンスの配列で式の幅がポートの幅 × 個数なら、分けて配る。
    fn input_value(&mut self, s: ScopeId, e: &'a Expr, ty: &Ty, (k, n): (usize, usize)) -> Result<Val> {
        let mut env = Env::default();
        if n > 1 {
            let t = self.tyof(s, e, &mut env)?;
            if t.w == ty.w * n {
                let v = self.eval(s, e, &mut env)?;
                return Ok(Val::new(v.v[k * ty.w..][..ty.w].to_vec(), ty.clone()));
            }
        }
        self.eval_as(s, e, ty, &mut env)
    }

    fn output_value(&mut self, s: ScopeId, e: &'a Expr, v: Val, (k, n): (usize, usize)) -> Result<()> {
        let mut env = Env::default();
        let t = self.lhs_ty(s, e, &mut env)?;
        if n > 1 && t.w == v.v.len() * n {
            // 全体のうちの自分の分だけを駆動する
            let bits = self.static_bits(s, e)?.ok_or_else(|| anyhow!("インスタンスの配列の出力は配線にそのままつなぐ"))?;
            for (b, x) in bits[k * v.v.len()..].iter().zip(&v.v) {
                self.drive(*b, Drv::Net(*x), "インスタンスの配列の出力");
            }
            return Ok(());
        }
        let v = self.convert(v, &t);
        self.assign_cont(s, e, v)
    }

    /// assign: 左辺を駆動する。
    fn assign_cont(&mut self, s: ScopeId, l: &'a Expr, v: Val) -> Result<()> {
        let mut env = Env::default();
        self.write(s, l, v, false, &mut env)?;
        self.commit_comb(env)
    }

    fn gate(&mut self, s: ScopeId, k: &str, a: &'a [Arg], idx: (usize, usize)) -> Result<()> {
        let e: Vec<&'a Expr> = a.iter().filter_map(|a| a.e.as_ref()).collect();
        let (outs, ins) = if matches!(k, "buf" | "not") { e.split_at(e.len().saturating_sub(1)) } else { e.split_at(e.len().min(1)) };
        if outs.is_empty() || ins.is_empty() {
            bail!("{k} の接続が足りない");
        }
        let mut v = Vec::new();
        for x in ins {
            v.push(self.input_value(s, x, &Ty::bits(1, false), idx)?.v[0]);
        }
        let r = match k {
            "and" | "nand" => self.b.reduce_and(&v),
            "or" | "nor" => self.b.reduce_or(&v),
            "xor" | "xnor" => self.b.reduce_xor(&v),
            _ => v[0],
        };
        let r = if matches!(k, "nand" | "nor" | "xnor" | "not") { self.b.not1(r) } else { r };
        for o in outs {
            self.output_value(s, o, Val::new(vec![r], Ty::bits(1, false)), idx)?;
        }
        Ok(())
    }

    // ---- プリミティブ ----

    fn prim(&mut self, p: &PrimInst<'a>) -> Result<()> {
        let prim = p.m.name.to_string();
        let mut params = BTreeMap::new();
        for q in p.m.params.iter().chain(p.m.items.iter().filter_map(|it| match &it.k {
            IK::Param(q) => Some(q),
            _ => None,
        })) {
            if q.local {
                continue;
            }
            let Some(Sym::Val(v)) = self.scopes[p.inner].syms.get(&q.d.name).cloned() else {
                continue;
            };
            let val = match (&v.s, v.r) {
                (Some(s), _) => Param::Str(s.to_string()),
                (_, Some(r)) => Param::Str(r.to_string()),
                _ => Param::Bits(v.v.iter().map(|n| *n == Net::One).collect()),
            };
            params.insert(q.d.name.to_string(), val);
        }
        let diff = matches!(&*prim, "TLVDS_IOBUF" | "ELVDS_IOBUF");
        let (mut ins, mut outs, mut pads) = (Vec::new(), Vec::new(), Vec::new());
        let conn = |n: usize| p.conns.iter().find(|c| c.0 == n).map_or(Conn::Open, |c| c.1);
        for (k, q) in p.m.ports.iter().enumerate() {
            let ty = self.port_type(p.inner, q)?;
            let e = match conn(k) {
                Conn::Expr(e) => Some(e),
                Conn::Name(n) => bail!("プリミティブ {prim} のポート {n} は `.*` でつなげない"),
                Conn::Open => None,
            };
            let name = q.d.name.to_string();
            match q.dir {
                Dir::In => {
                    // つないでいない入力は外す（Veryl から通したときと同じ）
                    if let Some(e) = e {
                        self.pos = e.pos;
                        let v = self.input_value(p.scope, e, &ty, p.idx)?.v;
                        if v.iter().any(|n| *n != Net::Undef) {
                            ins.push((name, Value(v)));
                        }
                    }
                }
                Dir::Inout => {
                    let Some(e) = e else { bail!("{prim} の {name} がつながっていない") };
                    self.pos = e.pos;
                    let bits = self.static_bits(p.scope, e)?.unwrap_or_default();
                    let bit = match bits[..] {
                        [b] => b,
                        _ if bits.len() == p.idx.1 => bits[p.idx.0],
                        _ => bail!("{prim} の {name} はトップの inout ポートの 1 ビットに直接つなぐ"),
                    };
                    if !self.pads.contains_key(&bit) || !(diff || prim == "IOBUF") {
                        bail!("{prim} の {name} はトップの inout ポートの 1 ビットに直接つなぐ（使えるのは IOBUF・TLVDS_IOBUF・ELVDS_IOBUF）");
                    }
                    pads.push((name, bit));
                }
                // つないでいない出力も外す（ビットストリームの生成が、ポートの有無で設定を決めるものがある）
                _ => {
                    if let Some(e) = e {
                        outs.push((name, ty, e));
                    }
                }
            }
        }
        let y: Bits = if prim == "IOBUF" {
            // 片側の IOBUF: O はパッドの値（IO バッファは合成で入れる）
            vec![self.bit_net[pads.first().ok_or_else(|| anyhow!("IOBUF の IO がない"))?.1 as usize]]
        } else {
            let mut inputs = ins.clone();
            inputs.extend(pads.iter().map(|(n, b)| (n.clone(), Value::from(self.bit_net[*b as usize]))));
            let outputs = outs.iter().map(|(n, t, _)| (n.clone(), t.w)).collect();
            let id = self.b.d.add_named(CellKind::Target { prim: prim.clone(), params, inputs, outputs }, p.name.clone());
            self.b.d.output(id).0
        };
        // パッドは I と OEN の 3 ステート
        if !pads.is_empty() {
            let get = |n: &str| ins.iter().find(|x| x.0 == n).map_or(Net::Undef, |x| x.1.bit(0));
            let (i, oen) = (get("I"), get("OEN"));
            let oe = self.b.not1(oen);
            for (n, b) in &pads {
                if self.drv[*b as usize].is_some() {
                    bail!("{prim} の {n} のパッドを 2 か所から駆動している");
                }
                self.drv[*b as usize] = Some(Drv::Tri(i, oe));
            }
        }
        let mut off = 0;
        for (_, ty, e) in outs {
            self.pos = e.pos;
            let v = Val::new(y[off..off + ty.w].to_vec(), ty.clone());
            self.output_value(p.scope, e, v, p.idx)?;
            off += ty.w;
        }
        Ok(())
    }

    /// 定数の条件。
    pub fn truth(&mut self, v: &Val, pos: Pos) -> Result<bool> {
        if let Some(r) = v.r {
            return Ok(r != 0.0);
        }
        if v.v.contains(&Net::One) {
            return Ok(true);
        }
        if consts(&v.v).is_none() && v.v.iter().any(|n| !n.is_const()) {
            self.pos = pos;
            bail!("generate の条件が定数でない");
        }
        Ok(false)
    }
}

impl MemB {
    pub fn new(name: String, width: usize, depth: usize) -> MemB {
        MemB { name, width, depth, init: vec![None; width * depth], writes: vec![], reads: vec![], seen: HashMap::new() }
    }
}
