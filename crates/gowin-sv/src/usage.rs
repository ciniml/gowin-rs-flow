//! 配列の使われ方を調べ、メモリにするものを決める。
//!
//! メモリにするのは、いつも要素の単位（最後の次元の添字まで付けて）で使い、
//! - クロックの always のノンブロッキング代入で、定数でない番地に書くもの（RAM）
//! - 書かずに（initial・宣言の初期値を除く）、定数でない番地で読むもの（ROM）
//!
//! 定数の番地（for の変数を含む。展開すると定数になる）に書くものはレジスタにする: リセットで全部を消す配列や、配列で書いた
//! シフトレジスタは、BSRAM にも SSRAM にもできない。

use std::collections::HashMap;

use anyhow::Result;

use crate::ast::*;
use crate::elab::{Conn, Elab, ScopeId, SigId, Sym, Work};
use crate::process::{Env, children};

#[derive(Clone, Copy, Debug, Default)]
struct Use {
    /// 配列のまま・一部の次元だけで使う、ブロッキング代入で書くなど。
    whole: bool,
    const_w: bool,
    dyn_w: bool,
    dyn_r: bool,
    init: bool,
}

#[derive(Default)]
pub struct Usage {
    uses: HashMap<SigId, Use>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Ctx {
    Comb,
    Ff,
    Initial,
}

/// 手続きの中の名前（for の変数なら true: 展開すると定数になる）。
type Locals = Vec<(Name, bool)>;

impl<'a> Elab<'a> {
    /// 展開したときに定数になる式か。`locals` は手続きの中で宣言した名前。
    pub fn is_const(&mut self, s: ScopeId, e: &'a Expr, locals: &[(Name, bool)]) -> bool {
        match &e.k {
            EK::Id(n) => match locals.iter().rev().find(|l| l.0 == *n) {
                Some(l) => l.1,
                None => match self.lookup(s, n) {
                    // 括弧を省いた let
                    Some(Sym::Func(f, fs)) if f.is_let => matches!(&f.body[..], [Stmt { k: SK::Return(Some(b)), .. }] if self.is_const(fs, b, &[])),
                    x => matches!(x, Some(Sym::Val(_) | Sym::Type(_) | Sym::Func(..))),
                },
            },
            EK::Scoped(..) | EK::Type(_) => true,
            EK::Dot(b, n) => match self.scope_of(s, b) {
                Ok(Some(Sym::Scope(c))) => matches!(self.scopes[c].syms.get(n), Some(Sym::Val(_))),
                _ => self.is_const(s, b, locals),
            },
            // let は本体も調べる（モジュールの信号を読むことがある）
            EK::Call(f, a) if let EK::Id(n) = &f.k && let Some(Sym::Func(f, fs)) = self.lookup_func(s, n) && f.is_let => {
                let args: Vec<(Name, bool)> = (f.args.iter().enumerate())
                    .map(|(i, p)| {
                        let x = a.iter().enumerate().find(|(k, x)| x.name.as_ref().map_or(*k == i, |n| *n == p.d.name)).and_then(|x| x.1.e.as_ref());
                        (p.d.name.clone(), x.or(p.d.init.as_ref()).is_some_and(|x| self.is_const(s, x, locals)))
                    })
                    .collect();
                matches!(&f.body[..], [Stmt { k: SK::Return(Some(b)), .. }] if self.is_const(fs, b, &args))
            }
            // 型だけを見る
            EK::Sys(n, _) if matches!(&**n, "bits" | "size" | "left" | "right" | "high" | "low") => true,
            _ => {
                let mut v = Vec::new();
                children(e, &mut |x| v.push(x));
                v.into_iter().all(|x| self.is_const(s, x, locals))
            }
        }
    }
}

impl Usage {
    pub fn is_memory(&self, id: SigId) -> bool {
        let u = self.uses.get(&id).copied().unwrap_or_default();
        !u.whole && !u.const_w && (u.dyn_w || u.dyn_r && u.init)
    }

    pub fn scan<'a>(e: &mut Elab<'a>, work: &[Work<'a>]) -> Result<Usage> {
        let mut u = Usage::default();
        for w in work {
            let mut l = Locals::new();
            match w {
                Work::Assign(s, a, b) => {
                    u.write(e, *s, a, Ctx::Comb, false, &l);
                    u.read(e, *s, b, &l);
                }
                Work::NetInit(s, _, x) => u.read(e, *s, x, &l),
                Work::VarInit(s, id, x) => {
                    u.uses.entry(*id).or_default().init = true;
                    u.read(e, *s, x, &l);
                }
                Work::Always(s, _, st) => {
                    let (ctx, body) = match &st.k {
                        SK::Event(Some(ev), b) if ev.iter().any(|x| x.edge.is_some()) => (Ctx::Ff, &**b),
                        SK::Event(_, b) => (Ctx::Comb, &**b),
                        _ => (Ctx::Comb, *st),
                    };
                    if let SK::Event(Some(ev), _) = &st.k {
                        ev.iter().filter_map(|x| x.iff.as_ref()).for_each(|x| u.read(e, *s, x, &l));
                    }
                    u.stmt(e, *s, body, ctx, &mut l);
                }
                Work::Initial(s, st) => u.stmt(e, *s, st, Ctx::Initial, &mut l),
                Work::Func(s, f) => {
                    l.extend(f.args.iter().map(|p| (p.d.name.clone(), false)));
                    l.push((f.name.clone(), false));
                    f.body.iter().for_each(|x| u.stmt(e, *s, x, Ctx::Comb, &mut l));
                }
                Work::In(s, _, x, _) => u.read(e, *s, x, &l),
                Work::Out(s, _, x, _) => u.write(e, *s, x, Ctx::Comb, false, &l),
                Work::Gate(s, _, a, ..) => a.iter().filter_map(|a| a.e.as_ref()).for_each(|x| u.write(e, *s, x, Ctx::Comb, false, &l)),
                Work::Prim(p) => {
                    for (k, c) in p.conns.iter() {
                        if let Conn::Expr(x) = c {
                            if p.m.ports[*k].dir == Dir::In {
                                u.read(e, p.scope, x, &l);
                            } else {
                                u.write(e, p.scope, x, Ctx::Comb, false, &l);
                            }
                        }
                    }
                }
            }
        }
        Ok(u)
    }

    /// 添字を外した根元が、まだ決めていない配列なら (信号, 添字の並び（外側から）, 範囲の選択があるか)。
    fn root<'a>(e: &mut Elab<'a>, s: ScopeId, x: &'a Expr, l: &Locals) -> Option<(SigId, Vec<&'a Expr>)> {
        let mut idx = Vec::new();
        let mut c = x;
        loop {
            match &c.k {
                EK::Index(b, i) => {
                    idx.push(&**i);
                    c = b;
                }
                // 要素の中の範囲・メンバーは、配列の添字には数えない
                EK::Range(b, ..) => {
                    idx.clear();
                    c = b;
                }
                EK::Dot(b, n) => {
                    if let Ok(Some(Sym::Scope(sc))) = e.scope_of(s, b) {
                        let Some(Sym::Sig(id)) = e.scopes[sc].syms.get(n) else { return None };
                        let id = *id;
                        idx.reverse();
                        return e.sigs[id].undecided.then_some((id, idx));
                    }
                    idx.clear();
                    c = b;
                }
                EK::Id(n) => {
                    if l.iter().any(|x| x.0 == *n) {
                        return None;
                    }
                    let Some(Sym::Sig(id)) = e.lookup(s, n) else { return None };
                    idx.reverse();
                    return e.sigs[id].undecided.then_some((id, idx));
                }
                _ => return None,
            }
        }
    }

    /// 配列の使い方を調べる。要素まで添字が付いていれば、最後の次元の添字が定数か。付いていなければ None。
    fn element<'a>(e: &mut Elab<'a>, s: ScopeId, id: SigId, idx: &[&'a Expr], l: &Locals) -> Option<bool> {
        let mut dims = 0;
        let mut t = e.sigs[id].ty.clone();
        while t.is_arr() {
            dims += 1;
            t = t.range()?.2;
        }
        if idx.len() < dims || !idx[..dims - 1].iter().all(|i| e.is_const(s, i, l)) {
            return None;
        }
        Some(e.is_const(s, idx[dims - 1], l))
    }

    fn read<'a>(&mut self, e: &mut Elab<'a>, s: ScopeId, x: &'a Expr, l: &Locals) {
        if let Some((id, idx)) = Self::root(e, s, x, l) {
            let k = Self::element(e, s, id, &idx, l);
            let u = self.uses.entry(id).or_default();
            match k {
                Some(c) => u.dyn_r |= !c,
                None => u.whole = true,
            }
            self.indices(e, s, x, l);
            return;
        }
        if let EK::Sys(n, _) = &x.k
            && matches!(&**n, "bits" | "size" | "left" | "right" | "high" | "low" | "increment" | "dimensions" | "unpacked_dimensions")
        {
            return;
        }
        let mut v = Vec::new();
        children(x, &mut |c| v.push(c));
        for c in v {
            self.read(e, s, c, l);
        }
        // 呼び出しの出力の引数は書き込み（配列の要素なら、組合せ回路として書くことになる）
        if let EK::Call(f, a) = &x.k
            && let EK::Id(n) = &f.k
            && let Some(Sym::Func(f, _)) = e.lookup_func(s, n)
        {
            for (p, a) in f.args.iter().zip(a) {
                if let (true, Some(x)) = (p.dir != Dir::In, &a.e) {
                    self.write(e, s, x, Ctx::Comb, false, l);
                }
            }
        }
    }

    /// 添字の式だけを読む。
    fn indices<'a>(&mut self, e: &mut Elab<'a>, s: ScopeId, x: &'a Expr, l: &Locals) {
        match &x.k {
            EK::Index(b, i) => {
                self.read(e, s, i, l);
                self.indices(e, s, b, l);
            }
            EK::Range(b, _, i, j) => {
                self.read(e, s, i, l);
                self.read(e, s, j, l);
                self.indices(e, s, b, l);
            }
            EK::Dot(b, _) => self.indices(e, s, b, l),
            _ => {}
        }
    }

    fn write<'a>(&mut self, e: &mut Elab<'a>, s: ScopeId, x: &'a Expr, ctx: Ctx, nb: bool, l: &Locals) {
        if let Some((id, idx)) = Self::root(e, s, x, l) {
            let k = Self::element(e, s, id, &idx, l);
            let u = self.uses.entry(id).or_default();
            match (ctx, k) {
                (Ctx::Initial, _) => u.init = true,
                (Ctx::Ff, Some(c)) if nb => {
                    u.const_w |= c;
                    u.dyn_w |= !c;
                }
                _ => u.whole = true,
            }
            self.indices(e, s, x, l);
            return;
        }
        match &x.k {
            EK::Concat(v) | EK::Stream(_, _, v) => v.iter().for_each(|c| self.write(e, s, c, ctx, nb, l)),
            EK::Pattern(_, v) => v.iter().for_each(|c| self.write(e, s, &c.1, ctx, nb, l)),
            _ => self.indices(e, s, x, l),
        }
    }

    fn stmt<'a>(&mut self, e: &mut Elab<'a>, s: ScopeId, st: &'a Stmt, ctx: Ctx, l: &mut Locals) {
        let depth = l.len();
        match &st.k {
            SK::Null | SK::Break | SK::Continue | SK::Typedef(..) | SK::Unsupported(_) => {}
            SK::Param(p) => l.push((p.d.name.clone(), true)),
            SK::Let(f) => {
                l.extend(f.args.iter().map(|p| (p.d.name.clone(), false)));
                f.body.iter().for_each(|x| self.stmt(e, s, x, ctx, l));
            }
            SK::Var(_, ds, _) => {
                for d in ds {
                    if let Some(x) = &d.init {
                        self.read(e, s, x, l);
                    }
                    l.push((d.name.clone(), false));
                }
                // ブロックの終わりまで見える（下で戻さない）
                return;
            }
            SK::Block(_, v) => v.iter().for_each(|x| self.stmt(e, s, x, ctx, l)),
            SK::If(c, t, f) => {
                self.read(e, s, c, l);
                // パラメータで消える枝は見ない（決まらなければ両方見る）
                let known = if e.is_const(s, c, &l[..]) && !l.iter().any(|x| x.1) {
                    e.eval(s, c, &mut Env::default()).ok().map(|v| v.v.contains(&wir::Net::One))
                } else {
                    None
                };
                if known != Some(false) {
                    self.stmt(e, s, t, ctx, l);
                }
                if let (Some(f), true) = (f, known != Some(true)) {
                    self.stmt(e, s, f, ctx, l);
                }
            }
            SK::Case { e: x, arms, default, .. } => {
                self.read(e, s, x, l);
                for (ls, b) in arms {
                    for i in ls {
                        match i {
                            Item2::One(x) => self.read(e, s, x, l),
                            Item2::Range(a, b) => {
                                self.read(e, s, a, l);
                                self.read(e, s, b, l);
                            }
                        }
                    }
                    self.stmt(e, s, b, ctx, l);
                }
                if let Some(d) = default {
                    self.stmt(e, s, d, ctx, l);
                }
            }
            SK::For { init, cond, step, body } => {
                for x in init {
                    match &x.k {
                        SK::Var(_, ds, _) => l.extend(ds.iter().map(|d| (d.name.clone(), true))),
                        SK::Assign { lhs: Expr { k: EK::Id(n), .. }, .. } => l.push((n.clone(), true)),
                        _ => self.stmt(e, s, x, ctx, l),
                    }
                }
                if let Some(c) = cond {
                    self.read(e, s, c, l);
                }
                self.stmt(e, s, body, ctx, l);
                step.iter().for_each(|x| self.stmt(e, s, x, ctx, l));
            }
            SK::While(c, b) | SK::DoWhile(b, c) | SK::Repeat(c, b) => {
                self.read(e, s, c, l);
                self.stmt(e, s, b, ctx, l);
            }
            SK::Foreach(_, vars, b) => {
                l.extend(vars.iter().flatten().map(|n| (n.clone(), true)));
                self.stmt(e, s, b, ctx, l);
            }
            SK::Assign { lhs, op, rhs, nb } => {
                self.write(e, s, lhs, ctx, *nb, l);
                if op.is_some() && ctx != Ctx::Initial {
                    self.read(e, s, lhs, l);
                }
                self.read(e, s, rhs, l);
            }
            SK::Inc(x, _) => self.write(e, s, x, ctx, false, l),
            SK::Call(x) => {
                if let EK::Sys(n, a) = &x.k {
                    if n.starts_with("readmem")
                        && let Some(m) = a.get(1).and_then(|a| a.e.as_ref())
                    {
                        self.write(e, s, m, ctx, false, l);
                    }
                    // $display などの引数は回路にならない
                } else {
                    self.read(e, s, x, l);
                }
            }
            SK::Return(x) => x.iter().for_each(|x| self.read(e, s, x, l)),
            SK::Event(_, b) => self.stmt(e, s, b, ctx, l),
        }
        l.truncate(depth);
    }
}
