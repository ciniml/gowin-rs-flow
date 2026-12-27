//! 手続き（always・initial・関数）の記号実行。
//!
//! 変数ごとに今の値（ネット）を持って文を順に実行し、if・case の枝は別々に実行してから Mux で合流させる。
//! ループは展開する（回数は定数でなければならない）。always の最後の値が、FF の D か配線の駆動になる。

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::rc::Rc;

use anyhow::{Context, Result, anyhow, bail};
use wir::{CellKind, FfReset, FlipFlop, MemWrite, Net, Value};

use crate::ast::*;
use crate::build::{Bits, consts, from_u64, resize};
use crate::elab::{Drv, Elab, ScopeId, SigId, Sym};
use crate::expr::{Bz, Root};
use crate::types::{Ty, TyK, Val};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    Comb,
    Ff,
    /// initial と変数の初期値。書いた値が初期値になる。
    Initial,
}

/// 変数の今の値。
#[derive(Clone, Debug)]
pub struct Cv {
    pub v: Rc<Bits>,
    pub z: Option<Rc<Bits>>,
    /// 代入したビット。
    pub m: Rc<Vec<bool>>,
}

/// メモリへの書き込み（許可に、通ってきた条件が入っている）。
#[derive(Clone, Debug)]
pub struct PendingWrite {
    pub id: u64,
    pub mem: usize,
    pub en: Bits,
    pub addr: Bits,
    pub data: Bits,
}

#[derive(Clone)]
pub struct Env {
    /// ブロッキング代入した値。
    pub cur: BTreeMap<SigId, Cv>,
    /// ノンブロッキング代入した値。
    pub nb: BTreeMap<SigId, Cv>,
    pub writes: Vec<PendingWrite>,
    /// return・break・continue したか。
    ret: Net,
    brk: Net,
    cont: Net,
    pub mode: Mode,
    /// 実数の変数。
    pub reals: BTreeMap<SigId, f64>,
}

impl Default for Env {
    fn default() -> Self {
        Env {
            cur: BTreeMap::new(),
            nb: BTreeMap::new(),
            writes: vec![],
            ret: Net::Zero,
            brk: Net::Zero,
            cont: Net::Zero,
            mode: Mode::Comb,
            reals: BTreeMap::new(),
        }
    }
}

/// 展開するループの回数の上限。
const MAX_ITER: usize = 1 << 20;
/// 回数が実行時に決まるループを展開する回数の上限。
const MAX_DYN_ITER: usize = 1024;

/// ループを続ける条件。
enum LoopCond<'a> {
    Always,
    While(&'a Expr),
    /// repeat の回数と、符号つきか。
    Times(Bits, bool),
}

/// 同じ場所を指す式か（名前と定数の添字だけ）。
fn same_place(a: &Expr, b: &Expr) -> bool {
    match (&a.k, &b.k) {
        (EK::Id(x), EK::Id(y)) => x == y,
        (EK::Dot(x, m), EK::Dot(y, n)) => m == n && same_place(x, y),
        (EK::Index(x, i), EK::Index(y, j)) => same_place(x, y) && same_place(i, j),
        (EK::Num(x), EK::Num(y)) => x.bits == y.bits,
        _ => false,
    }
}

impl<'a> Elab<'a> {
    /// まだ代入していない変数の値。
    pub fn fresh(&self, id: SigId, mode: Mode) -> Cv {
        let sig = &self.sigs[id];
        let v = if mode == Mode::Initial && !sig.local {
            Rc::new(sig.bits.iter().map(|b| self.init[*b as usize].map_or(Net::Undef, Net::from_bool)).collect())
        } else {
            sig.nets.clone()
        };
        let m = Rc::new(vec![false; v.len()]);
        Cv { v, z: None, m }
    }

    // ---- always・initial ----

    pub fn always(&mut self, s: ScopeId, k: AK, st: &'a Stmt) -> Result<()> {
        let (ev, body) = match &st.k {
            SK::Event(ev, b) => (Some(ev), &**b),
            _ => (None, st),
        };
        match (k, ev) {
            (AK::Latch, _) => bail!("always_latch は使えない（ラッチには対応していない）"),
            (AK::Comb, Some(_)) => bail!("always_comb にイベントは書けない"),
            (AK::Comb, None) => self.comb(s, body),
            (AK::Always, None) => bail!("イベントのない always は使えない"),
            (AK::Ff, None | Some(None)) => bail!("always_ff にクロックがない"),
            (_, Some(None)) => self.comb(s, body),
            (_, Some(Some(v))) => {
                if v.iter().any(|e| e.edge.is_none() && e.iff.is_some()) {
                    bail!("エッジのないイベントの iff は使えない");
                }
                if v.iter().all(|e| e.edge.is_none()) && k != AK::Ff {
                    return self.comb(s, body);
                }
                if v.iter().any(|e| e.edge.is_none()) {
                    bail!("エッジのあるイベントとないイベントが混ざっている");
                }
                self.ff(s, v, body)
            }
        }
    }

    fn comb(&mut self, s: ScopeId, body: &'a Stmt) -> Result<()> {
        let mut env = Env::default();
        self.exec(s, body, &mut env)?;
        self.commit_comb(env)
    }

    /// 代入したビットを駆動する。
    pub fn commit_comb(&mut self, env: Env) -> Result<()> {
        if let Some(w) = env.writes.first() {
            bail!("メモリ {} にクロックなしで書いている", self.mems[w.mem].name);
        }
        for (id, c) in env.cur.into_iter().chain(env.nb) {
            if self.sigs[id].local {
                continue;
            }
            let (bits, name) = (self.sigs[id].bits.clone(), self.sigs[id].name.clone());
            for i in (0..bits.len()).filter(|i| c.m[*i]) {
                let d = self.drv_of(c.v[i], c.z.as_ref().map(|z| z[i]));
                self.drive(bits[i], d, &name);
            }
        }
        Ok(())
    }

    fn ff(&mut self, s: ScopeId, ev: &'a [Ev], body: &'a Stmt) -> Result<()> {
        // 本体で読むエッジの信号が非同期リセット、読まないものがクロック
        let (clk, rst): (Vec<&Ev>, Vec<&Ev>) = if ev.len() == 1 {
            (vec![&ev[0]], vec![])
        } else {
            ev.iter().partition(|e| {
                let mut hit = false;
                visit_stmt(body, &mut |x| hit |= same_place(x, &e.e));
                !hit || e.iff.is_some()
            })
        };
        let ([clk], [] | [_]) = (&clk[..], &rst[..]) else {
            bail!("クロックと非同期リセットが見分けられない（クロック 1 本と、本体で調べる非同期リセット 1 本までに対応）");
        };
        let posedge = clk.edge == Some(true);
        let iff = clk.iff.as_ref();
        let clk = self.eval(s, &clk.e, &mut Env::default())?.v[0];
        let rst = match rst.first() {
            None => None,
            Some(r) => Some((self.eval(s, &r.e, &mut Env::default())?.v[0], r.edge == Some(true))),
        };
        // 非同期リセットは、リセットの信号を 0・1 とみなして本体を 2 回実行する
        let run = |e: &mut Self, level: Option<bool>| -> Result<Env> {
            if let (Some((n, _)), Some(l)) = (rst, level) {
                e.subst.insert(n, Net::from_bool(l));
            }
            let mut env = Env { mode: Mode::Ff, ..Env::default() };
            // `posedge clk iff c` は、c のときだけクロックが来たのと同じ（非同期リセットの間は関係ない）
            let r = match iff {
                Some(c) if rst.is_none_or(|r| level != Some(r.1)) => e.cond(s, c, &mut env).and_then(|c| {
                    let keep = env.clone();
                    e.exec(s, body, &mut env)?;
                    env = e.merge(c, keep, std::mem::take(&mut env));
                    Ok(())
                }),
                _ => e.exec(s, body, &mut env),
            };
            e.subst.clear();
            r?;
            Ok(env)
        };
        let norm = run(self, rst.map(|r| !r.1))?;
        let on = match rst {
            Some((_, high)) => Some(run(self, Some(high))?),
            None => None,
        };
        // メモリ
        if let Some(w) = on.as_ref().and_then(|e| e.writes.iter().find(|w| w.en.iter().any(|n| *n != Net::Zero))) {
            bail!("非同期リセットの間にメモリ {} へ書いている", self.mems[w.mem].name);
        }
        let not_rst = rst.map(|(n, high)| if high { self.b.not1(n) } else { n });
        for w in self.merge_same_addr(norm.writes.clone()) {
            let en: Bits = match not_rst {
                None => w.en,
                Some(nr) => {
                    let mut cache: HashMap<Net, Net> = HashMap::new();
                    w.en.iter().map(|e| *cache.entry(*e).or_insert_with(|| self.b.and1(*e, nr))).collect()
                }
            };
            if en.iter().any(|n| *n != Net::Zero) {
                self.mems[w.mem].writes.push(MemWrite { clk, posedge, en: Value(en), addr: Value(w.addr), data: Value(w.data) });
            }
        }
        // FF
        let mut ids: BTreeSet<SigId> = norm.cur.keys().chain(norm.nb.keys()).copied().collect();
        if let Some(e) = &on {
            ids.extend(e.cur.keys().chain(e.nb.keys()));
        }
        for id in ids {
            if self.sigs[id].local {
                continue;
            }
            let (d, mask) = self.next_value(&norm, id)?;
            let (rv, rmask) = match &on {
                Some(e) => self.next_value(e, id)?,
                None => (d.clone(), vec![false; d.len()]),
            };
            let (bits, nets, name) = (self.sigs[id].bits.clone(), self.sigs[id].nets.clone(), self.sigs[id].name.clone());
            let used: Vec<usize> = (0..d.len()).filter(|i| mask[*i] || rmask[*i]).collect();
            // リセットの間に値の決まらないビット（リセットの枝で書かない）は、値を保つ
            let held = |i: &usize| on.is_some() && (!rmask[*i] || rv[*i] == nets[*i]);
            let (hold, reset): (Vec<usize>, Vec<usize>) = used.into_iter().partition(held);
            for (group, with_rst) in [(reset, on.is_some()), (hold, false)] {
                if group.is_empty() {
                    continue;
                }
                let mut dd: Bits = group.iter().map(|i| d[*i]).collect();
                let mut fr = None;
                if let (true, Some((net, high))) = (with_rst, rst) {
                    let mut value = Vec::new();
                    for i in &group {
                        value.push(match rv[*i] {
                            Net::Cell(..) => bail!("{name}: 非同期リセットの値が定数でない"),
                            n => n == Net::One,
                        });
                    }
                    fr = Some(FfReset { net, active_high: high, asynchronous: true, value });
                } else if let (true, Some((net, high))) = (on.is_some(), rst) {
                    let act = if high { net } else { self.b.not1(net) };
                    let q: Bits = group.iter().map(|i| nets[*i]).collect();
                    dd = self.b.mux(act, &dd, &q);
                }
                let init: Vec<Option<bool>> = group.iter().map(|i| self.init[bits[*i] as usize]).collect();
                let init = init.iter().any(|b| b.is_some()).then(|| init.iter().map(|b| b.unwrap_or(false)).collect());
                let q = self.b.add(CellKind::Dff(FlipFlop { clk, posedge, d: Value(dd), ce: None, reset: fr, init }));
                for (i, n) in group.iter().zip(q) {
                    self.drive(bits[*i], Drv::Net(n), &name);
                }
            }
        }
        Ok(())
    }

    /// always の終わりの、次の値と代入したビット（ノンブロッキング代入が優先）。
    fn next_value(&self, env: &Env, id: SigId) -> Result<(Bits, Vec<bool>)> {
        let base = self.fresh(id, Mode::Ff);
        let (c, n) = (env.cur.get(&id).unwrap_or(&base), env.nb.get(&id).unwrap_or(&base));
        if [c, n].iter().any(|c| c.z.as_ref().is_some_and(|z| z.iter().any(|b| *b != Net::Zero))) {
            bail!("{}: クロックの always で z を代入している（assign で 3 ステートにする）", self.sigs[id].name);
        }
        let v = (0..base.v.len()).map(|i| if n.m[i] { n.v[i] } else { c.v[i] }).collect();
        Ok((v, c.m.iter().zip(n.m.iter()).map(|(a, b)| *a || *b).collect()))
    }

    pub fn initial(&mut self, s: ScopeId, st: &'a Stmt) -> Result<()> {
        let mut env = Env { mode: Mode::Initial, ..Env::default() };
        self.exec(s, st, &mut env)?;
        for (id, c) in env.cur.into_iter().chain(env.nb) {
            if self.sigs[id].local {
                continue;
            }
            let bits = self.sigs[id].bits.clone();
            for i in (0..bits.len()).filter(|i| c.m[*i]) {
                self.init[bits[i] as usize] = c.v[i].as_const();
            }
        }
        Ok(())
    }

    /// 宣言に付いた変数の初期値。
    pub fn var_init(&mut self, s: ScopeId, id: SigId, e: &'a Expr) -> Result<()> {
        let t = self.sigs[id].ty.clone();
        let mut env = Env { mode: Mode::Initial, ..Env::default() };
        let v = self.eval_as(s, e, &t, &mut env)?;
        if v.v.iter().any(|n| matches!(n, Net::Cell(..))) {
            bail!("{} の初期値が定数でない（配線なら assign を使う）", self.sigs[id].name);
        }
        if self.sigs[id].mem.is_some() {
            return self.init_mem(id, &t, 0, &v.v);
        }
        for (b, n) in self.sigs[id].bits.clone().iter().zip(&v.v) {
            self.init[*b as usize] = n.as_const();
        }
        Ok(())
    }

    // ---- 文 ----

    /// return・break・continue のどれかをしたか。
    fn stopped(&mut self, env: &Env) -> Net {
        self.b.reduce_or(&[env.ret, env.brk, env.cont])
    }

    pub fn exec(&mut self, s: ScopeId, st: &'a Stmt, env: &mut Env) -> Result<()> {
        // 抜けたかどうかが実行時に決まるなら、抜けていないときだけ実行したことにする
        match self.stopped(env) {
            Net::One => Ok(()),
            Net::Zero | Net::Undef => self.stmt(s, st, env),
            stop => {
                let keep = env.clone();
                self.stmt(s, st, env)?;
                let done = std::mem::take(env);
                *env = self.merge(stop, done, keep);
                Ok(())
            }
        }
    }

    fn block(&mut self, s: ScopeId, v: &'a [Stmt], env: &mut Env) -> Result<()> {
        if !v.iter().any(|x| matches!(x.k, SK::Var(..) | SK::Param(_) | SK::Typedef(..) | SK::Let(_))) {
            for x in v {
                self.exec(s, x, env)?;
            }
            return Ok(());
        }
        let first = self.sigs.len();
        let c = self.scope(Some(s), String::new(), false);
        for x in v {
            self.exec(c, x, env)?;
        }
        self.drop_locals(first, env);
        Ok(())
    }

    /// ブロック・関数の中で作った変数を捨てる。
    fn drop_locals(&mut self, first: SigId, env: &mut Env) {
        env.cur.split_off(&first);
        env.reals.split_off(&first);
    }

    fn declare(&mut self, s: ScopeId, t: &'a DataType, ds: &'a [Decl], env: &mut Env) -> Result<()> {
        let base = self.ty_env(s, t, env)?;
        for d in ds {
            self.pos = d.pos;
            if let Some(id) = self.hoisted.get(&(d as *const Decl)) {
                self.scopes[s].syms.insert(d.name.clone(), Sym::Sig(*id));
                continue;
            }
            let ty = self.dims(s, base.clone(), &d.dims, env)?;
            let v = match &d.init {
                Some(e) => Some(self.eval_as(s, e, &ty, env)?),
                None => None,
            };
            let id = self.new_local(s, &d.name, ty, d.pos);
            match v {
                Some(Val { r: Some(r), .. }) => {
                    env.reals.insert(id, r);
                }
                Some(v) => self.set_local(id, v.v, env),
                None => {}
            }
        }
        Ok(())
    }

    fn set_local(&mut self, id: SigId, v: Bits, env: &mut Env) {
        let m = Rc::new(vec![true; v.len()]);
        env.cur.insert(id, Cv { v: Rc::new(v), z: None, m });
    }

    fn stmt(&mut self, s: ScopeId, st: &'a Stmt, env: &mut Env) -> Result<()> {
        self.pos = st.pos;
        match &st.k {
            SK::Null => {}
            SK::Block(_, v) => self.block(s, v, env)?,
            SK::Var(t, ds, _) => self.declare(s, t, ds, env)?,
            SK::Param(p) => {
                let v = match &p.d.init {
                    Some(e) if matches!(p.ty.k, DK::Implicit) && p.ty.packed.is_empty() && p.d.dims.is_empty() => self.eval(s, e, env)?,
                    Some(e) => {
                        let t = self.ty_env(s, &p.ty, env)?;
                        let t = self.dims(s, t, &p.d.dims, env)?;
                        self.eval_as(s, e, &t, env)?
                    }
                    None => bail!("localparam に値がない"),
                };
                self.scopes[s].syms.insert(p.d.name.clone(), Sym::Val(Rc::new(v)));
            }
            SK::Typedef(t, d) => {
                let t = self.ty_env(s, t, env)?;
                let t = self.dims(s, t, &d.dims, env)?;
                self.scopes[s].syms.insert(d.name.clone(), Sym::Type(t));
            }
            SK::Let(f) => {
                self.lets = true;
                self.scopes[s].syms.insert(f.name.clone(), Sym::Func(f, s));
            }
            SK::If(c, t, e) => {
                let c = self.cond(s, c, env)?;
                if c.is_const() {
                    match (c, e) {
                        (Net::One, _) => self.exec(s, t, env)?,
                        (_, Some(e)) => self.exec(s, e, env)?,
                        _ => {}
                    }
                    return Ok(());
                }
                let mut tv = env.clone();
                self.exec(s, t, &mut tv)?;
                let mut fv = std::mem::take(env);
                if let Some(e) = e {
                    self.exec(s, e, &mut fv)?;
                }
                *env = self.merge(c, fv, tv);
            }
            SK::Case { kind, uniq, e, arms, default } => self.case(s, *kind, *uniq, e, arms, default.as_deref(), env)?,
            SK::For { init, cond, step, body } => {
                let first = self.sigs.len();
                let c = self.scope(Some(s), String::new(), false);
                for x in init {
                    self.stmt(c, x, env)?;
                }
                // 外で宣言したループの変数は、break で抜けたときの値を残す
                let var = match step.first().map(|x| &x.k) {
                    Some(SK::Assign { lhs, .. } | SK::Inc(lhs, _)) => match &lhs.k {
                        EK::Id(n) => match self.lookup(c, n) {
                            Some(Sym::Sig(id)) if id < first => Some(id),
                            _ => None,
                        },
                        _ => None,
                    },
                    _ => None,
                };
                self.run_loop(c, cond.as_ref().map_or(LoopCond::Always, LoopCond::While), false, body, step, var, env)?;
                self.drop_locals(first, env);
            }
            SK::While(c, b) => self.run_loop(s, LoopCond::While(c), false, b, &[], None, env)?,
            SK::DoWhile(b, c) => self.run_loop(s, LoopCond::While(c), true, b, &[], None, env)?,
            SK::Repeat(n, b) => {
                let n = self.eval(s, n, env)?;
                let sg = n.ty.signed();
                let w = n.v.len().max(32) + 1;
                self.run_loop(s, LoopCond::Times(resize(n.v, w, sg), sg), false, b, &[], None, env)?;
            }
            SK::Foreach(a, vars, b) => {
                let t = self.tyof(s, a, env)?;
                let outer = std::mem::replace(&mut env.brk, Net::Zero);
                self.foreach(s, &t, vars, b, env)?;
                env.brk = outer;
            }
            SK::Assign { lhs, op, rhs, nb } => {
                let t = self.lhs_ty(s, lhs, env)?;
                if t.is_real() {
                    let v = self.eval_as(s, rhs, &t, env)?;
                    let p = self.path(s, lhs, env)?;
                    let (Root::Sig(id), None, Some(r)) = (&p.root, op, v.r) else { bail!("実数の変数へのこの代入は使えない") };
                    env.reals.insert(*id, r);
                    return Ok(());
                }
                let v = match op {
                    None => self.eval_as(s, rhs, &t, env)?,
                    Some(op) => {
                        let x = self.eval(s, lhs, env)?;
                        let r = if matches!(*op, "<<" | ">>" | "<<<" | ">>>") {
                            let n = self.eval(s, rhs, env)?;
                            self.shift(op, &x.v, &n, t.signed())?
                        } else {
                            let u = self.tyof(s, rhs, env)?;
                            let (w, sg) = (t.w.max(u.w), t.signed() && u.signed());
                            let y = self.ev(s, rhs, w, sg, env)?.v;
                            self.arith(op, &resize(x.v, w, sg), &y, sg)?
                        };
                        Val::new(resize(r, t.w, false), t)
                    }
                };
                self.pos = st.pos;
                self.write(s, lhs, v, *nb, env)?;
            }
            SK::Inc(e, up) => {
                let x = self.eval(s, e, env)?;
                let one = from_u64(1, x.v.len());
                let v = if *up { self.b.addv(&x.v, &one) } else { self.b.subv(&x.v, &one) };
                self.write(s, e, Val::new(v, x.ty), false, env)?;
            }
            SK::Call(e) => match &e.k {
                EK::Call(f, a) => {
                    self.call(s, f, a, env)?;
                }
                EK::Sys(n, a) => self.sys_task(s, n, a, env)?,
                _ => {
                    self.eval(s, e, env)?;
                }
            },
            SK::Return(e) => {
                if let Some(e) = e {
                    // 関数の名前の変数（`call` が置く）に入れる
                    let Some(Sym::Sig(id)) = self.lookup(s, RETURN) else { bail!("関数の外の return") };
                    let t = self.sigs[id].ty.clone();
                    let v = self.eval_as(s, e, &t, env)?;
                    match v.r {
                        Some(r) => {
                            env.reals.insert(id, r);
                        }
                        None => self.set_local(id, v.v, env),
                    }
                }
                env.ret = Net::One;
            }
            SK::Break => env.brk = Net::One,
            SK::Continue => env.cont = Net::One,
            SK::Event(..) => bail!("手続きの途中のイベントは合成できない"),
            SK::Unsupported(what) => bail!("{what} は合成できない"),
        }
        Ok(())
    }

    /// ループを展開する。続ける条件が実行時に決まる回は、続けないときの状態を取っておき、最後に選ぶ（続けた側ではループの変数が
    /// 定数のままなので、条件はいずれ定数になる）。
    #[allow(clippy::too_many_arguments)]
    fn run_loop(
        &mut self,
        s: ScopeId,
        cond: LoopCond<'a>,
        body_first: bool,
        body: &'a Stmt,
        step: &'a [Stmt],
        var: Option<SigId>,
        env: &mut Env,
    ) -> Result<()> {
        let pos = self.pos;
        let outer = std::mem::replace(&mut env.brk, Net::Zero);
        let mut left: Option<Cv> = None;
        // (続ける条件, 続けないときの状態)
        let mut exits: Vec<(Net, Env)> = Vec::new();
        for n in 0.. {
            if n > MAX_ITER {
                bail!("ループが終わらない（{MAX_ITER} 回を超えた）");
            }
            if env.ret == Net::One || env.brk == Net::One {
                break;
            }
            if !body_first || n > 0 {
                let v = match &cond {
                    LoopCond::Always => Net::One,
                    LoopCond::While(c) => self.cond(s, c, env)?,
                    LoopCond::Times(t, signed) => {
                        let k: Bits = (0..t.len()).map(|i| Net::from_bool(i < 63 && n >> i & 1 == 1)).collect();
                        self.b.lt(&k, t, *signed)
                    }
                };
                match v {
                    Net::One => {}
                    Net::Cell(..) => {
                        if exits.len() >= MAX_DYN_ITER {
                            self.pos = pos;
                            bail!("ループの回数の上限が決まらない（回数が実行時に決まるループは {MAX_DYN_ITER} 回まで展開する）");
                        }
                        let mut e = env.clone();
                        self.leave(var, &left, &mut e);
                        exits.push((v, e));
                    }
                    _ => break,
                }
            }
            let before = env.brk;
            self.exec(s, body, env)?;
            env.cont = Net::Zero;
            // この回で抜けたときの変数の値
            if let (Some(id), true) = (var, env.brk != before && env.brk != Net::One) {
                let now = env.cur.get(&id).cloned().unwrap_or_else(|| self.fresh(id, env.mode));
                left = Some(match left {
                    None => now,
                    Some(l) => {
                        let v = self.b.mux(before, &now.v, &l.v);
                        Cv { v: Rc::new(v), ..now }
                    }
                });
            }
            if env.brk == Net::One || env.ret == Net::One {
                break;
            }
            // 増分は抜けたかどうかによらず実行する（ループの条件を定数に保つ）
            for x in step {
                self.stmt(s, x, env)?;
            }
        }
        self.leave(var, &left, env);
        for (go, e) in exits.into_iter().rev() {
            let on = std::mem::take(env);
            *env = self.merge(go, e, on);
        }
        env.brk = outer;
        Ok(())
    }

    /// break で抜けていたら、ループの変数を抜けたときの値にする。
    fn leave(&mut self, var: Option<SigId>, left: &Option<Cv>, env: &mut Env) {
        if let (Some(id), Some(l)) = (var, left)
            && let Some(c) = env.cur.get(&id).cloned()
        {
            let v = self.b.mux(env.brk, &c.v, &l.v);
            env.cur.insert(id, Cv { v: Rc::new(v), ..c });
        }
    }

    fn foreach(&mut self, s: ScopeId, t: &Ty, vars: &'a [Option<Name>], b: &'a Stmt, env: &mut Env) -> Result<()> {
        let Some((v, rest)) = vars.split_first() else {
            self.exec(s, b, env)?;
            env.cont = Net::Zero;
            return Ok(());
        };
        let (l, r, elem) = t.range().ok_or_else(|| anyhow!("foreach の相手が配列でない"))?;
        let Some(v) = v else { return self.foreach(s, &elem, rest, b, env) };
        let mut i = l;
        loop {
            if env.brk == Net::One || env.ret == Net::One {
                return Ok(());
            }
            let c = self.scope(Some(s), String::new(), false);
            self.scopes[c].syms.insert(v.clone(), Sym::Val(Rc::new(Val::int(i))));
            self.foreach(c, &elem, rest, b, env)?;
            if i == r {
                return Ok(());
            }
            i += if l < r { 1 } else { -1 };
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn case(
        &mut self,
        s: ScopeId,
        kind: CK,
        uniq: bool,
        e: &'a Expr,
        arms: &'a [(Vec<Item2>, Stmt)],
        default: Option<&'a Stmt>,
        env: &mut Env,
    ) -> Result<()> {
        // ラベルが全部定数で、どの腕も違う値か（腕が互いに排他）。値を全部尽くしていれば最後の腕は残り全部
        let mut w = self.tyof(s, e, env)?.w;
        let mut simple = true;
        for i in arms.iter().flat_map(|a| &a.0) {
            match i {
                Item2::One(p) if !matches!(p.k, EK::Pattern(None, _)) => w = w.max(self.tyof(s, p, env)?.w),
                _ => simple = false,
            }
        }
        let mut seen: HashSet<Vec<bool>> = HashSet::new();
        if simple {
            'o: for a in arms {
                let mut mine = HashSet::new();
                for i in &a.0 {
                    let Item2::One(p) = i else { unreachable!() };
                    // パラメータや数だけなら評価してもセルはできない
                    if !self.is_const(s, p, &[]) {
                        simple = false;
                        break 'o;
                    }
                    let v = self.eval(s, p, env)?;
                    let sg = v.ty.signed();
                    match consts(&resize(v.v, w, sg)) {
                        Some(b) => mine.insert(b),
                        None => {
                            simple = false;
                            break 'o;
                        }
                    };
                }
                for b in mine {
                    simple &= seen.insert(b);
                }
            }
        }
        let tw = self.tyof(s, e, env)?.w;
        let full = simple && tw < 24 && seen.iter().filter(|b| !b[tw..].contains(&true)).count() == 1 << tw;
        // 選ばれた腕のない場合: default、なければそのまま。腕が全部を尽くしていれば最後の腕
        let mut sel: Vec<(Net, &'a Stmt)> = Vec::new();
        let mut last: Option<&'a Stmt> = default;
        for (ls, b) in arms {
            let mut t = Vec::new();
            for l in ls {
                t.push(self.matches(s, e, l, kind, env)?);
            }
            match self.b.reduce_or(&t) {
                Net::Zero | Net::Undef => {}
                Net::One => {
                    last = Some(b);
                    break;
                }
                c => sel.push((c, b)),
            }
        }
        if default.is_none() && (full || uniq && env.mode == Mode::Comb) && last.is_none() && !sel.is_empty() {
            last = sel.pop().map(|x| x.1);
        }
        let base = env.clone();
        let mut acc = std::mem::take(env);
        if let Some(b) = last {
            self.exec(s, b, &mut acc)?;
        }
        if sel.is_empty() {
            *env = acc;
            return Ok(());
        }
        // 腕が排他なら、ある腕で値を変えない変数は「どの腕も選ばないとき」の値と同じ。それも元のままなら選択はいらない
        // （多くの腕を持つ case で、腕ごとに全部のレジスタへ選択が入るのを防ぐ。gowin-front の case_keep と同じ）
        let changed = |a: &BTreeMap<SigId, Cv>, b: &BTreeMap<SigId, Cv>| -> HashSet<SigId> {
            a.iter().filter(|(id, c)| b.get(id).is_none_or(|o| !Rc::ptr_eq(&o.v, &c.v) && o.v != c.v)).map(|(id, _)| *id).collect()
        };
        let keep = (simple && kind != CK::Inside).then(|| (changed(&acc.cur, &base.cur), changed(&acc.nb, &base.nb)));
        let mut envs = Vec::new();
        for (c, b) in &sel {
            let mut t = base.clone();
            self.exec(s, b, &mut t)?;
            envs.push((*c, t));
        }
        for (c, t) in envs.into_iter().rev() {
            let Some((kc, kn)) = &keep else {
                acc = self.merge(c, acc, t);
                continue;
            };
            let f = acc.clone();
            let mut m = self.merge(c, acc, t.clone());
            for (m, f, t, base, ch) in [(&mut m.cur, &f.cur, &t.cur, &base.cur, kc), (&mut m.nb, &f.nb, &t.nb, &base.nb, kn)] {
                for (id, mv) in m.iter_mut().filter(|x| !ch.contains(x.0)) {
                    let own = self.fresh(*id, env.mode).v;
                    let at = |x: &BTreeMap<SigId, Cv>| x.get(id).map_or_else(|| own.clone(), |c| c.v.clone());
                    let (vb, vt, vf) = (at(base), at(t), at(f));
                    if vt == vb {
                        mv.v = vf;
                    } else if vt.iter().zip(vb.iter()).any(|(a, b)| a == b) {
                        mv.v = Rc::new((0..vt.len()).map(|i| if vt[i] == vb[i] { vf[i] } else { mv.v[i] }).collect());
                    }
                }
            }
            acc = m;
        }
        *env = acc;
        Ok(())
    }

    /// 2 つの環境を `sel` で合流させる（1 なら t）。
    fn merge(&mut self, sel: Net, f: Env, t: Env) -> Env {
        let mode = f.mode;
        let mut out = Env {
            mode,
            ret: self.b.mux(sel, &[f.ret], &[t.ret])[0],
            brk: self.b.mux(sel, &[f.brk], &[t.brk])[0],
            cont: self.b.mux(sel, &[f.cont], &[t.cont])[0],
            reals: f.reals.clone(),
            ..Env::default()
        };
        // 実行時に決まる条件の中で変えた実数は使えない
        out.reals.retain(|k, v| t.reals.get(k) == Some(v));
        out.cur = self.merge_vals(sel, f.cur, t.cur, mode);
        out.nb = self.merge_vals(sel, f.nb, t.nb, mode);
        // メモリへの書き込み: 分岐の前からあるもの（同じ id）はそのまま、分岐の中で増えたものはメモリごとに順に組にして
        // sel で選ぶ（両側は同時には起きないので、組にしても優先順位は変わらない）
        let common = f.writes.iter().zip(&t.writes).take_while(|(a, b)| a.id == b.id).count();
        out.writes = f.writes[..common].to_vec();
        let mems: BTreeSet<usize> = f.writes[common..].iter().chain(&t.writes[common..]).map(|w| w.mem).collect();
        for m in mems {
            let of = |w: &[PendingWrite]| w[common..].iter().filter(|w| w.mem == m).cloned().collect::<Vec<_>>();
            let (fw, tw) = (of(&f.writes), of(&t.writes));
            for i in 0..fw.len().max(tw.len()) {
                let (a, b) = (fw.get(i), tw.get(i));
                let any = a.or(b).unwrap();
                let zero = vec![Net::Zero; any.en.len()];
                let (ef, et) = (a.map_or(&zero, |x| &x.en), b.map_or(&zero, |x| &x.en));
                // 許可はビットごとに作る（同じ組み合わせのビットは同じネットにして、合成で列を分けずに済むようにする）
                let mut cache: HashMap<(Net, Net), Net> = HashMap::new();
                let en = ef.iter().zip(et).map(|(x, y)| *cache.entry((*x, *y)).or_insert_with(|| self.b.mux(sel, &[*x], &[*y])[0])).collect();
                let addr = self.b.mux(sel, &a.unwrap_or(any).addr, &b.unwrap_or(any).addr);
                let data = self.b.mux(sel, &a.unwrap_or(any).data, &b.unwrap_or(any).data);
                self.next_wid += 1;
                out.writes.push(PendingWrite { id: self.next_wid, mem: m, en, addr, data });
            }
        }
        out
    }

    fn merge_vals(&mut self, sel: Net, mut f: BTreeMap<SigId, Cv>, mut t: BTreeMap<SigId, Cv>, mode: Mode) -> BTreeMap<SigId, Cv> {
        let ids: BTreeSet<SigId> = f.keys().chain(t.keys()).copied().collect();
        let mut out = BTreeMap::new();
        for id in ids {
            let a = f.remove(&id).unwrap_or_else(|| self.fresh(id, mode));
            let b = t.remove(&id).unwrap_or_else(|| self.fresh(id, mode));
            if Rc::ptr_eq(&a.v, &b.v) && Rc::ptr_eq(&a.m, &b.m) && a.z.is_none() && b.z.is_none() {
                out.insert(id, a);
                continue;
            }
            let bz = |c: &Cv| Bz { v: c.v.to_vec(), z: c.z.as_ref().map(|z| z.to_vec()) };
            let r = self.mux_z(sel, &bz(&a), &bz(&b));
            let m = a.m.iter().zip(b.m.iter()).map(|(x, y)| *x || *y).collect();
            out.insert(id, Cv { v: Rc::new(r.v), z: r.z.map(Rc::new), m: Rc::new(m) });
        }
        out
    }

    /// 続いた書き込みで番地が同じものを 1 つにまとめる（後の書き込みが優先）。語の一部ずつを別の if で書く設計でも、
    /// 書き込みポートが 1 個になる。
    fn merge_same_addr(&mut self, writes: Vec<PendingWrite>) -> Vec<PendingWrite> {
        let mut out: Vec<PendingWrite> = Vec::new();
        for w in writes {
            match out.iter().rposition(|x| x.mem == w.mem) {
                Some(i) if out[i].addr == w.addr => {
                    let p = out[i].clone();
                    let mut cache: HashMap<(Net, Net), Net> = HashMap::new();
                    for b in 0..w.en.len() {
                        let k = (p.en[b], w.en[b]);
                        out[i].en[b] = *cache.entry(k).or_insert_with(|| self.b.or1(k.0, k.1));
                        out[i].data[b] = self.b.mux(w.en[b], &[p.data[b]], &[w.data[b]])[0];
                    }
                }
                _ => out.push(w),
            }
        }
        out
    }

    // ---- 関数 ----

    /// 関数・task を呼ぶ（本体をその場で展開する）。戻り値のないものは None。
    pub fn call(&mut self, s: ScopeId, f: &'a Expr, a: &'a [Arg], env: &mut Env) -> Result<Option<Val>> {
        let pos = f.pos;
        self.pos = pos;
        let sym = match &f.k {
            EK::Dot(b, n) => match self.scope_of(s, b)? {
                Some(Sym::Scope(c)) => self.scopes[c].syms.get(n).cloned(),
                _ => return Ok(Some(self.method(s, b, n, env)?)),
            },
            EK::Id(n) => self.lookup_func(s, n),
            EK::Scoped(p, n) => {
                let p = self.package(p)?;
                self.scopes[p].syms.get(n).cloned()
            }
            _ => None,
        };
        let Some(Sym::Func(f, fs)) = sym else { bail!("関数の定義がない") };
        if f.is_let {
            let (c, e) = self.let_scope(s, f, fs, a, env)?;
            return Ok(Some(self.eval(c, e, env)?));
        }
        if self.depth > 400 {
            bail!("関数 {} の呼び出しが深すぎる（終わらない再帰）", f.name);
        }
        self.depth += 1;
        let first = self.sigs.len();
        let c = self.scope(Some(fs), String::new(), false);
        if a.len() > f.args.len() {
            bail!("関数 {} の引数が多い", f.name);
        }
        if let Some(n) = a.iter().filter_map(|x| x.name.as_ref()).find(|n| !f.args.iter().any(|p| p.d.name == **n)) {
            bail!("関数 {} に引数 {n} がない", f.name);
        }
        let mut outs: Vec<(SigId, &'a Expr)> = Vec::new();
        for (i, p) in f.args.iter().enumerate() {
            let t = self.ty_env(c, &p.ty, env)?;
            let t = self.dims(c, t, &p.d.dims, env)?;
            let arg = a.iter().enumerate().find(|(k, x)| x.name.as_ref().map_or(*k == i, |n| *n == p.d.name)).and_then(|x| x.1.e.as_ref());
            let v = match (arg, &p.d.init) {
                (Some(e), _) if p.dir != Dir::Out => Some(self.eval_as(s, e, &t, env)?),
                (None, Some(e)) if p.dir == Dir::In => Some(self.eval_as(c, e, &t, env)?),
                (Some(_), _) => None,
                (None, _) => {
                    self.pos = pos;
                    bail!("関数 {} の引数 {} がない", f.name, p.d.name)
                }
            };
            let id = self.new_local(c, &p.d.name, t, p.d.pos);
            match v {
                Some(Val { r: Some(r), .. }) => {
                    env.reals.insert(id, r);
                }
                Some(v) => self.set_local(id, v.v, env),
                None => {}
            }
            if let (true, Some(e)) = (p.dir != Dir::In, arg) {
                outs.push((id, e));
            }
        }
        let rt = self.ty_env(c, &f.ret, env)?;
        let ret = (!matches!(*rt.k, TyK::Void)).then(|| {
            let id = self.new_local(c, &f.name, rt.clone(), f.pos);
            self.scopes[c].syms.insert(RETURN.into(), Sym::Sig(id));
            id
        });
        let flags = (env.ret, env.brk, env.cont);
        (env.ret, env.brk, env.cont) = (Net::Zero, Net::Zero, Net::Zero);
        // 静的な変数の宣言（関数の先頭の `integer i;` など）もここでは呼び出しごとの変数にする
        for x in &f.body {
            self.exec(c, x, env)?;
        }
        (env.ret, env.brk, env.cont) = flags;
        let val = ret.map(|id| match env.reals.get(&id) {
            Some(r) => Val::real(*r),
            None => Val::new(env.cur.get(&id).map_or_else(|| vec![Net::Undef; rt.w], |c| c.v.to_vec()), rt),
        });
        self.pos = pos;
        for (id, e) in outs {
            let v = Val::new(env.cur.get(&id).map_or_else(|| self.sigs[id].nets.to_vec(), |c| c.v.to_vec()), self.sigs[id].ty.clone());
            let t = self.lhs_ty(s, e, env)?;
            let v = self.convert(v, &t);
            self.write(s, e, v, false, env)?;
        }
        self.drop_locals(first, env);
        self.depth -= 1;
        Ok(val)
    }

    /// `let` の呼び出しなら、引数を値に結び付けたスコープと本体の式を返す。本体は書いた場所の文脈の幅で計算する。
    /// 引数のない `let` は括弧を省ける。
    pub fn let_call(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<Option<(ScopeId, &'a Expr)>> {
        let (f, a): (&'a Expr, &'a [Arg]) = match &e.k {
            _ if !self.lets => return Ok(None),
            EK::Call(f, a) => (f, a),
            EK::Id(_) | EK::Scoped(..) => (e, &[]),
            _ => return Ok(None),
        };
        let sym = match &f.k {
            // 関数の中では、同じ名前の戻り値の変数を読む
            EK::Id(n) if matches!(e.k, EK::Id(_)) => self.lookup(s, n),
            EK::Id(n) => self.lookup_func(s, n),
            EK::Scoped(..) => self.sym(s, f)?,
            _ => None,
        };
        match sym {
            Some(Sym::Func(f, fs)) if f.is_let => self.let_scope(s, f, fs, a, env).map(Some),
            _ => Ok(None),
        }
    }

    fn let_scope(&mut self, s: ScopeId, f: &'a Func, fs: ScopeId, a: &'a [Arg], env: &mut Env) -> Result<(ScopeId, &'a Expr)> {
        let [Stmt { k: SK::Return(Some(body)), .. }] = &f.body[..] else { unreachable!() };
        if a.len() > f.args.len() {
            bail!("let {} の引数が多い", f.name);
        }
        if let Some(n) = a.iter().filter_map(|x| x.name.as_ref()).find(|n| !f.args.iter().any(|p| p.d.name == **n)) {
            bail!("let {} に引数 {n} がない", f.name);
        }
        let c = self.scope(Some(fs), String::new(), false);
        for (i, p) in f.args.iter().enumerate() {
            let arg = a.iter().enumerate().find(|(k, x)| x.name.as_ref().map_or(*k == i, |n| *n == p.d.name)).and_then(|x| x.1.e.as_ref());
            let (at, e) = match (arg, &p.d.init) {
                (Some(e), _) => (s, e),
                (None, Some(e)) => (fs, e),
                _ => bail!("let {} の引数 {} がない", f.name, p.d.name),
            };
            let v = if matches!(p.ty.k, DK::Implicit) && p.ty.packed.is_empty() && p.ty.signed.is_none() && p.d.dims.is_empty() {
                self.eval(at, e, env)?
            } else {
                let t = self.ty_env(fs, &p.ty, env)?;
                let t = self.dims(fs, t, &p.d.dims, env)?;
                self.eval_as(at, e, &t, env)?
            };
            self.scopes[c].syms.insert(p.d.name.clone(), Sym::Val(Rc::new(v)));
        }
        Ok((c, body))
    }

    // ---- システムタスク ----

    fn sys_task(&mut self, s: ScopeId, n: &str, a: &'a [Arg], env: &mut Env) -> Result<()> {
        if !matches!(n, "readmemh" | "readmemb") {
            // $display・$error などは回路にならない
            return Ok(());
        }
        if env.mode != Mode::Initial {
            bail!("${n} は initial の中で使う");
        }
        let get = |i: usize| a.get(i).and_then(|a| a.e.as_ref());
        let (Some(file), Some(mem)) = (get(0), get(1)) else { bail!("${n} の引数が足りない") };
        let name = self.eval(s, file, env)?.s.ok_or_else(|| anyhow!("${n} のファイル名が文字列でない"))?;
        let path = std::path::Path::new(&*name);
        let path = if path.is_absolute() {
            path.to_path_buf()
        } else {
            self.dirs.iter().map(|d| d.join(path)).find(|p| p.is_file()).unwrap_or(path.to_path_buf())
        };
        let text = std::fs::read_to_string(&path).with_context(|| format!("${n} のファイル {} が読めない", path.display()))?;
        let p = self.path(s, mem, env)?;
        let (l, r, elem) = p.ty.range().ok_or_else(|| anyhow!("${n} の相手が配列でない"))?;
        let (lo, hi) = (l.min(r), l.max(r));
        let start = match get(2) {
            Some(e) => self.cint_env(s, e, env)?,
            None => lo,
        };
        let end = match get(3) {
            Some(e) => self.cint_env(s, e, env)?,
            None => hi,
        };
        let mut over = 0;
        for (i, bits) in mem_words(&text, if n == "readmemh" { 4 } else { 1 }, start)? {
            if i < lo || i > hi || i > end {
                over += 1;
                continue;
            }
            let q = self.index(p.clone(), Val::int(i))?;
            self.write_path(&q, resize(bits, elem.w, false).into(), false, env)?;
        }
        if over > 0 {
            log::warn!("{}: {} の範囲を超える {over} 語を捨てた", path.display(), n);
        }
        Ok(())
    }
}

/// 戻り値の変数の名前（SV の識別子とは重ならない）。
const RETURN: &str = "return ";

/// `$readmemh`・`$readmemb` の中身: (番地, ビット列)。
fn mem_words(text: &str, digit: usize, start: i64) -> Result<Vec<(i64, Bits)>> {
    let mut t = String::new();
    let mut rest = text;
    while let Some(i) = rest.find('/') {
        t.push_str(&rest[..i]);
        t.push(' ');
        rest = &rest[i..];
        rest = if rest.starts_with("//") {
            rest.find('\n').map_or("", |k| &rest[k..])
        } else if rest.starts_with("/*") {
            rest.find("*/").map_or("", |k| &rest[k + 2..])
        } else {
            &rest[1..]
        };
    }
    t.push_str(rest);
    let mut at = start;
    let mut out = Vec::new();
    for w in t.split_whitespace() {
        if let Some(a) = w.strip_prefix('@') {
            at = i64::from_str_radix(a, 16).with_context(|| format!("番地 @{a} が読めない"))?;
            continue;
        }
        let mut v = Bits::new();
        for c in w.chars().rev().filter(|c| *c != '_') {
            match c {
                'x' | 'X' | 'z' | 'Z' => v.extend(vec![Net::Undef; digit]),
                _ => {
                    let d = c.to_digit(1 << digit).ok_or_else(|| anyhow!("メモリのファイルの値 {w} が読めない"))?;
                    v.extend(from_u64(d as u64, digit));
                }
            }
        }
        out.push((at, v));
        at += 1;
    }
    Ok(out)
}

/// 文の中の式（部分式も）を全部訪れる。
pub fn visit_stmt<'a>(st: &'a Stmt, f: &mut dyn FnMut(&'a Expr)) {
    let decls = |ds: &'a [Decl], f: &mut dyn FnMut(&'a Expr)| ds.iter().filter_map(|d| d.init.as_ref()).for_each(|e| visit(e, f));
    match &st.k {
        SK::Null | SK::Break | SK::Continue | SK::Typedef(..) | SK::Let(_) | SK::Unsupported(_) => {}
        SK::Block(_, v) => v.iter().for_each(|x| visit_stmt(x, f)),
        SK::Var(_, ds, _) => decls(ds, f),
        SK::Param(p) => decls(std::slice::from_ref(&p.d), f),
        SK::If(c, t, e) => {
            visit(c, f);
            visit_stmt(t, f);
            if let Some(e) = e {
                visit_stmt(e, f);
            }
        }
        SK::Case { e, arms, default, .. } => {
            visit(e, f);
            for (ls, b) in arms {
                ls.iter().for_each(|i| visit_item(i, f));
                visit_stmt(b, f);
            }
            if let Some(d) = default {
                visit_stmt(d, f);
            }
        }
        SK::For { init, cond, step, body } => {
            init.iter().chain(step).for_each(|x| visit_stmt(x, f));
            if let Some(c) = cond {
                visit(c, f);
            }
            visit_stmt(body, f);
        }
        SK::While(c, b) | SK::DoWhile(b, c) | SK::Repeat(c, b) | SK::Foreach(c, _, b) => {
            visit(c, f);
            visit_stmt(b, f);
        }
        SK::Assign { lhs, rhs, .. } => {
            visit(lhs, f);
            visit(rhs, f);
        }
        SK::Inc(e, _) | SK::Call(e) => visit(e, f),
        SK::Return(e) => e.iter().for_each(|e| visit(e, f)),
        SK::Event(ev, b) => {
            ev.iter().flatten().for_each(|e| {
                visit(&e.e, f);
                e.iff.iter().for_each(|c| visit(c, f));
            });
            visit_stmt(b, f);
        }
    }
}

fn visit_item<'a>(i: &'a Item2, f: &mut dyn FnMut(&'a Expr)) {
    match i {
        Item2::One(e) => visit(e, f),
        Item2::Range(a, b) => {
            visit(a, f);
            visit(b, f);
        }
    }
}

/// 式とその部分式を全部訪れる。
pub fn visit<'a>(e: &'a Expr, f: &mut dyn FnMut(&'a Expr)) {
    f(e);
    children(e, &mut |x| visit(x, f));
}

/// 直接の部分式。
pub fn children<'a>(e: &'a Expr, f: &mut dyn FnMut(&'a Expr)) {
    match &e.k {
        EK::Num(_) | EK::Unbased(_) | EK::Str(_) | EK::Real(_) | EK::Id(_) | EK::Scoped(..) | EK::Type(_) => {}
        EK::Dot(a, _) | EK::Un(_, a) | EK::CastSign(_, a) => f(a),
        EK::Index(a, b) | EK::Bin(_, a, b) | EK::Cast(a, b) => {
            f(a);
            f(b);
        }
        EK::Range(a, _, b, c) | EK::Cond(a, b, c) => {
            f(a);
            f(b);
            f(c);
        }
        EK::Concat(v) => v.iter().for_each(f),
        EK::Repl(n, v) => {
            f(n);
            v.iter().for_each(f);
        }
        EK::PatRepl(_, n, v) => {
            f(n);
            v.iter().for_each(f);
        }
        EK::Stream(_, _, v) => v.iter().for_each(f),
        EK::Pattern(_, v) => v.iter().for_each(|x| f(&x.1)),
        EK::Call(c, a) => {
            f(c);
            a.iter().filter_map(|a| a.e.as_ref()).for_each(f);
        }
        EK::Sys(_, a) => a.iter().filter_map(|a| a.e.as_ref()).for_each(f),
        EK::Inside(x, v) => {
            f(x);
            for i in v {
                match i {
                    Item2::One(e) => f(e),
                    Item2::Range(a, b) => {
                        f(a);
                        f(b);
                    }
                }
            }
        }
    }
}
