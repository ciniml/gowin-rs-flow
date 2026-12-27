//! 式。
//!
//! 幅と符号は SystemVerilog の規則に従う: まず自己決定の型（[`Elab::tyof`]）を求め、文脈の幅と符号を渡して評価する
//! （[`Elab::ev`]）。値はネットの並びで、定数ならその場で畳まれる。

use std::rc::Rc;

use anyhow::{Result, anyhow, bail};
use wir::Net;

use crate::ast::*;
use crate::build::{Bits, consts, from_u64, resize, to_i64};
use crate::elab::{Elab, MemB, ScopeId, SigId, Sym, str_val};
use crate::process::{Env, Mode};
use crate::types::{Ty, TyK, Val};

/// 値と、ビットごとの「z か」。
#[derive(Clone, Debug)]
pub struct Bz {
    pub v: Bits,
    pub z: Option<Bits>,
}

impl From<Bits> for Bz {
    fn from(v: Bits) -> Self {
        Bz { v, z: None }
    }
}

impl Bz {
    fn resize(self, w: usize, signed: bool) -> Bz {
        Bz { v: resize(self.v, w, signed), z: self.z.map(|z| resize(z, w, signed)) }
    }
}

/// 定数でない添字。k 番目（添字の値 first + k）の要素は pos0 + k × step から始まる。
#[derive(Clone, Debug)]
pub struct Dyn {
    pub idx: Bits,
    pub first: i64,
    pub n: usize,
    pub pos0: i64,
    pub step: i64,
    /// 選ぶ元の幅（はみ出したビットは読めば x、書けば無視）。
    pub cw: i64,
}

#[derive(Clone)]
pub enum Root {
    Sig(SigId),
    Const(Rc<Val>),
    Nets(Rc<Bits>),
}

/// 変数の中の場所。
#[derive(Clone)]
pub struct Path {
    pub root: Root,
    pub ty: Ty,
    pub off: i64,
    pub dyns: Vec<Dyn>,
    /// 定数の添字だけのときの、選ぶ元の範囲。
    pub clip: (i64, i64),
    /// メモリの要素なら、メモリと番地（まだ番地まで来ていなければ None）。
    pub mem: Option<(usize, Bits)>,
    /// メモリの先頭の次元をたどっているときの番号。
    lead: usize,
}

impl Path {
    fn new(root: Root, ty: Ty) -> Path {
        let clip = (0, ty.w as i64);
        Path { root, ty, off: 0, dyns: vec![], clip, mem: None, lead: 0 }
    }

    /// 動かない場所ならそのビット。
    pub fn static_bits(&self, e: &Elab) -> Option<Vec<u32>> {
        let Root::Sig(id) = self.root else { return None };
        let bits = &e.sigs[id].bits;
        if !self.dyns.is_empty() || self.mem.is_some() || e.sigs[id].mem.is_some() {
            return None;
        }
        (self.off >= self.clip.0 && self.off + self.ty.w as i64 <= self.clip.1).then(|| bits[self.off as usize..][..self.ty.w].to_vec())
    }
}

/// 比較・論理など、結果が 1 ビットの演算子か。
fn is_compare(op: &str) -> bool {
    matches!(op, "==" | "!=" | "===" | "!==" | "==?" | "!=?" | "<" | "<=" | ">" | ">=" | "&&" | "||" | "->" | "<->")
}

fn is_shift(op: &str) -> bool {
    matches!(op, "<<" | ">>" | "<<<" | ">>>" | "**")
}

fn is_reduce(op: &str) -> bool {
    matches!(op, "!" | "&" | "|" | "^" | "~&" | "~|" | "~^" | "^~")
}

fn lit(b: u8) -> (Net, bool) {
    match b {
        0 => (Net::Zero, false),
        1 => (Net::One, false),
        2 => (Net::Undef, false),
        _ => (Net::Undef, true),
    }
}

fn lits(bits: &[u8]) -> Bz {
    let z = bits.contains(&3).then(|| bits.iter().map(|b| Net::from_bool(*b == 3)).collect());
    Bz { v: bits.iter().map(|b| lit(*b).0).collect(), z }
}

impl<'a> Elab<'a> {
    fn arg(&mut self, a: &'a [Arg], n: usize) -> Result<&'a Expr> {
        a.get(n).and_then(|a| a.e.as_ref()).ok_or_else(|| anyhow!("引数が足りない"))
    }

    // ---- 名前と場所 ----

    /// スコープ（インスタンス・インターフェース・generate のブロック）を指す式なら、それ。
    pub fn scope_of(&mut self, s: ScopeId, e: &'a Expr) -> Result<Option<Sym<'a>>> {
        let only = |x: Option<Sym<'a>>| x.filter(|x| matches!(x, Sym::Scope(_) | Sym::Scopes(_)));
        Ok(match &e.k {
            EK::Id(n) => only(self.lookup(s, n)),
            EK::Dot(b, n) => match self.scope_of(s, b)? {
                // なければ modport の名前（インターフェースそのもの）
                Some(Sym::Scope(c)) => match self.scopes[c].syms.get(n).cloned() {
                    None if self.scopes[c].parent == Some(0) => Some(Sym::Scope(c)),
                    x => only(x),
                },
                x @ Some(Sym::Scopes(_)) => x,
                _ => None,
            },
            EK::Index(b, i) => match self.scope_of(s, b)? {
                Some(Sym::Scopes(v)) => {
                    let i = self.cint(s, i)?;
                    Some(Sym::Scope(v.iter().find(|x| x.0 == i).ok_or_else(|| anyhow!("[{i}] がない"))?.1))
                }
                _ => None,
            },
            _ => None,
        })
    }

    pub fn sym(&mut self, s: ScopeId, e: &'a Expr) -> Result<Option<Sym<'a>>> {
        self.pos = e.pos;
        match &e.k {
            EK::Id(n) => match self.lookup(s, n) {
                Some(x) => Ok(Some(x)),
                None => bail!("{n} の宣言がない"),
            },
            EK::Scoped(p, n) => {
                let ps = self.package(p)?;
                match self.scopes[ps].syms.get(n) {
                    Some(x) => Ok(Some(x.clone())),
                    None => bail!("パッケージ {p} に {n} がない"),
                }
            }
            EK::Dot(b, n) => match self.scope_of(s, b)? {
                Some(Sym::Scope(c)) => match self.scopes[c].syms.get(n) {
                    Some(x) => Ok(Some(x.clone())),
                    None => {
                        self.pos = e.pos;
                        bail!("{} に {n} がない", self.scopes[c].path.trim_end_matches('.'))
                    }
                },
                _ => Ok(None),
            },
            _ => Ok(None),
        }
    }

    /// 変数・配列の要素などの場所。それ以外の式は値を求めて、その値の中の場所にする。
    pub fn path(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<Path> {
        match self.sym(s, e)? {
            Some(Sym::Sig(id)) => return Ok(Path::new(Root::Sig(id), self.sigs[id].ty.clone())),
            Some(Sym::Val(v)) => {
                let t = v.ty.clone();
                return Ok(Path::new(Root::Const(v), t));
            }
            Some(Sym::Type(_)) => {
                self.pos = e.pos;
                bail!("式の場所に型がある")
            }
            Some(_) => {
                self.pos = e.pos;
                bail!("値として使えない名前")
            }
            None => {}
        }
        Ok(match &e.k {
            EK::Dot(b, n) => {
                let mut p = self.path(s, b, env)?;
                let TyK::Struct { fields, .. } = &*p.ty.clone().k else {
                    self.pos = e.pos;
                    bail!("構造体でないものに .{n} がある");
                };
                let f = fields.iter().find(|f| f.name == *n).ok_or_else(|| anyhow!("構造体に {n} がない"))?;
                if p.dyns.is_empty() {
                    p.clip = (p.off, p.off + p.ty.w as i64);
                }
                p.off += f.off as i64;
                p.ty = f.ty.clone();
                p
            }
            EK::Index(b, i) => {
                let p = self.path(s, b, env)?;
                let iv = self.eval(s, i, env)?;
                self.pos = e.pos;
                self.index(p, iv)?
            }
            EK::Range(b, sel, x, y) => {
                let p = self.path(s, b, env)?;
                self.pos = e.pos;
                self.range(s, p, *sel, x, y, env)?
            }
            _ => {
                let v = self.eval(s, e, env)?;
                Path::new(Root::Nets(Rc::new(v.v)), v.ty)
            }
        })
    }

    pub fn index(&mut self, mut p: Path, iv: Val) -> Result<Path> {
        let Some((l, r, elem)) = p.ty.range() else { bail!("配列でないものに添字がある") };
        let ew = elem.w as i64;
        let (lo, hi) = (l.min(r), l.max(r));
        let pos = |k: i64| if l >= r { (k - r) * ew } else { (r - k) * ew };
        let k = to_i64(&iv.v, iv.ty.signed());
        // メモリ: 先頭の次元で選び、最後の次元が番地になる
        if let (Root::Sig(id), None) = (&p.root, &p.mem)
            && let Some(first) = self.sigs[*id].mem
            && p.ty.is_arr()
        {
            let n = (hi - lo + 1) as usize;
            if elem.is_arr() {
                let k = k.ok_or_else(|| anyhow!("メモリの先頭の次元の添字が定数でない"))?;
                if k < lo || k > hi {
                    bail!("添字 {k} が範囲の外");
                }
                p.lead = p.lead * n + (k - lo) as usize;
                p.ty = elem;
                return Ok(p);
            }
            let m = first + p.lead;
            p.mem = Some((m, self.norm_addr(iv, lo)));
            p.clip = (0, ew);
            p.ty = elem;
            return Ok(p);
        }
        // 定数の配列を定数でない添字で読む: ROM にする（LUT にするか BSRAM にするかは合成で決める）
        if let Root::Const(v) = &p.root
            && k.is_none()
            && p.dyns.is_empty()
            && p.ty.is_arr()
            && !elem.is_arr()
        {
            let v = v.clone();
            let (key, w) = ((Rc::as_ptr(&v), p.off as usize), p.ty.w);
            let m = match self.roms.get(&key) {
                Some(m) => *m,
                None => {
                    let mut m = MemB::new(format!("$rom{}", self.mems.len()), elem.w, w / elem.w);
                    for i in lo..=hi {
                        for b in 0..elem.w {
                            m.init[(i - lo) as usize * elem.w + b] = v.v[(p.off + pos(i)) as usize + b].as_const();
                        }
                    }
                    self.mems.push(m);
                    self.rom_vals.push(v);
                    self.roms.insert(key, self.mems.len() - 1);
                    self.mems.len() - 1
                }
            };
            p.mem = Some((m, self.norm_addr(iv, lo)));
            (p.off, p.clip, p.ty) = (0, (0, ew), elem);
            return Ok(p);
        }
        if p.dyns.is_empty() {
            p.clip = (p.off, p.off + p.ty.w as i64);
        }
        match k {
            // 範囲の外なら、読めば x、書けば無視（clip で落ちる）
            Some(k) if p.dyns.is_empty() || (lo..=hi).contains(&k) => p.off += pos(k.clamp(lo - 1, hi + 1)),
            Some(_) => bail!("添字が範囲の外"),
            None => {
                let step = if l >= r { ew } else { -ew };
                p.dyns.push(Dyn { idx: iv.v, first: lo, n: (hi - lo + 1) as usize, pos0: pos(lo), step, cw: p.ty.w as i64 });
            }
        }
        p.ty = elem;
        Ok(p)
    }

    /// 0 から始まる番地にする。
    fn norm_addr(&mut self, iv: Val, lo: i64) -> Bits {
        if lo == 0 {
            return iv.v;
        }
        let w = iv.v.len().max(1);
        self.b.subv(&iv.v, &from_u64(lo as u64, w))
    }

    fn range(&mut self, s: ScopeId, mut p: Path, sel: Sel, x: &'a Expr, y: &'a Expr, env: &mut Env) -> Result<Path> {
        let Some((l, r, elem)) = p.ty.range() else { bail!("配列でないものに範囲がある") };
        if let Root::Sig(id) = p.root
            && self.sigs[id].mem.is_some()
            && p.mem.is_none()
        {
            bail!("メモリの範囲は選べない");
        }
        let ew = elem.w as i64;
        let down = l >= r;
        let y = self.cint_env(s, y, env)?;
        // 選んだ中の右端（下位）の添字と個数
        let (idx, n, d) = match sel {
            Sel::Const => {
                let x = self.cint_env(s, x, env)?;
                if (x > y) != down && x != y {
                    bail!("範囲 [{x}:{y}] の向きが宣言と逆");
                }
                (Ok(y), (x - y).abs() + 1, 0)
            }
            _ => {
                if y < 1 {
                    bail!("範囲の幅 {y} が正しくない");
                }
                let v = self.eval(s, x, env)?;
                // 右端の添字 = x + d
                let d = match (sel, down) {
                    (Sel::Up, true) | (Sel::Down, false) => 0,
                    (Sel::Up, false) => y - 1,
                    _ => 1 - y,
                };
                match to_i64(&v.v, v.ty.signed()) {
                    Some(k) => (Ok(k + d), y, d),
                    None if v.v.iter().all(|n| n.is_const()) => (Ok(i64::MAX), y, d),
                    None => (Err(v), y, d),
                }
            }
        };
        let pos = |k: i64| if down { (k - r) * ew } else { (r - k) * ew };
        let cw = p.ty.w as i64;
        if p.dyns.is_empty() {
            p.clip = (p.off, p.off + cw);
        }
        match idx {
            Ok(i64::MAX) => p.off = p.clip.1,
            Ok(k) => p.off += pos(k),
            Err(v) => {
                // 添字 x の候補: 選ぶ範囲が元と重なるもの
                let (lo, hi) = (l.min(r), l.max(r));
                let (a, b) = if down { (lo - (n - 1), hi) } else { (lo, hi + n - 1) };
                let first = (a - d).max(0);
                let last = b - d;
                if last < first {
                    p.off = p.clip.1;
                } else {
                    let step = if down { ew } else { -ew };
                    p.dyns.push(Dyn { idx: v.v, first, n: (last - first + 1) as usize, pos0: pos(first + d), step, cw });
                }
            }
        }
        p.ty = if p.ty.is_arr() {
            if down { Ty::arr(n - 1, 0, elem) } else { Ty::arr(0, n - 1, elem) }
        } else {
            Ty::vec(n - 1, 0, elem, false)
        };
        Ok(p)
    }

    /// メモリの読み出し（非同期の読み出しポート）。
    fn mem_read(&mut self, m: usize, addr: &Bits, env: &Env) -> Bits {
        let mb = &self.mems[m];
        let (w, depth) = (mb.width, mb.depth);
        if let Some(a) = to_i64(addr, false)
            && (env.mode == Mode::Initial || mb.writes.is_empty() && mb.name.starts_with("$rom"))
        {
            let a = a as usize;
            return if a < depth { mb.init[a * w..][..w].iter().map(|b| b.map_or(Net::Undef, Net::from_bool)).collect() } else { vec![Net::Undef; w] };
        }
        // 番地の余る上位は落とす（範囲の外を読んだ値は x）
        let ab = (usize::BITS - (depth.max(2) - 1).leading_zeros()) as usize;
        let addr = resize(addr.clone(), ab, false);
        if let Some(v) = self.mems[m].seen.get(&addr) {
            return v.clone();
        }
        let (cell, nets) = self.b.buf(w);
        let mb = &mut self.mems[m];
        mb.reads.push((addr.clone(), cell));
        mb.seen.insert(addr, nets.clone());
        nets
    }

    pub fn read(&mut self, p: &Path, env: &Env) -> Result<Bz> {
        let base: (Rc<Bits>, Option<Rc<Bits>>) = match (&p.mem, &p.root) {
            (Some((m, a)), _) => (Rc::new(self.mem_read(*m, a, env)), None),
            (None, Root::Sig(id)) => {
                if self.sigs[*id].mem.is_some() {
                    bail!("メモリ {} 全体は読めない", self.sigs[*id].name);
                }
                match env.cur.get(id) {
                    Some(c) => (c.v.clone(), c.z.clone()),
                    None if env.mode == Mode::Initial => (self.fresh(*id, env.mode).v, None),
                    None if self.subst.is_empty() => (self.sigs[*id].nets.clone(), None),
                    None => {
                        let n = self.sigs[*id].nets.clone();
                        if n.iter().any(|x| self.subst.contains_key(x)) {
                            (Rc::new(n.iter().map(|x| *self.subst.get(x).unwrap_or(x)).collect()), None)
                        } else {
                            (n, None)
                        }
                    }
                }
            }
            (None, Root::Const(v)) => (Rc::new(v.v.clone()), v.z.clone().map(Rc::new)),
            (None, Root::Nets(v)) => (v.clone(), None),
        };
        let w = p.ty.w as i64;
        let v = self.pick(&base.0, p, 0, p.off, w, Net::Undef);
        let z = base.1.map(|z| self.pick(&z, p, 0, p.off, w, Net::Zero));
        Ok(Bz { v, z })
    }

    /// `d` 番目からの定数でない添字で選んだ値。
    fn pick(&mut self, base: &Bits, p: &Path, d: usize, off: i64, w: i64, oob: Net) -> Bits {
        let Some(x) = p.dyns.get(d) else {
            let (lo, hi) = if p.dyns.is_empty() { p.clip } else { (0, base.len() as i64) };
            return (off..off + w).map(|i| if i >= lo && i < hi { base[i as usize] } else { oob }).collect();
        };
        let x = x.clone();
        let last = d + 1 == p.dyns.len();
        // 添字の値の順に並べ、下位のビットから 2 つずつ選ぶ。値のない添字は x
        let skip = if x.first > 64 { x.first } else { 0 };
        let idx = if skip > 0 { self.b.subv(&x.idx, &from_u64(skip as u64, x.idx.len())) } else { x.idx.clone() };
        let lead = (x.first - skip) as usize;
        let cap = if idx.len() < 31 { 1usize << idx.len() } else { usize::MAX };
        // 選ぶ元の先頭（はみ出しを見るため）
        let mut level: Vec<Bits> = Vec::with_capacity((lead + x.n).min(cap));
        for i in 0..(lead + x.n).min(cap) {
            // 下位が定数の添字では、起こらない値の分は作らない
            let possible = idx.iter().enumerate().all(|(b, n)| n.as_const().is_none_or(|c| c == (b < 63 && i >> b & 1 == 1)));
            if i < lead || !possible {
                level.push(vec![oob; w as usize]);
                continue;
            }
            let pos = x.pos0 + (i - lead) as i64 * x.step;
            let mut v = self.pick(base, p, d + 1, off + pos, w, oob);
            if last {
                // この添字で選ぶ範囲のうち、元からはみ出す分（隣の要素のビットを読まない）
                for (b, n) in v.iter_mut().enumerate() {
                    let q = pos + b as i64;
                    if x.step.unsigned_abs() < w as u64 && !(0..x.cw).contains(&q) {
                        *n = oob;
                    }
                }
            }
            level.push(v);
        }
        for s in &idx {
            if level.len() <= 1 {
                break;
            }
            let mut next = Vec::with_capacity(level.len().div_ceil(2));
            for c in level.chunks(2) {
                next.push(match c {
                    [f, t] => self.b.mux(*s, f, t),
                    [f] if *s == Net::One => vec![oob; f.len()],
                    [f] => f.clone(),
                    _ => unreachable!(),
                });
            }
            level = next;
        }
        level.pop().unwrap_or_else(|| vec![oob; w as usize])
    }

    // ---- 型 ----

    /// 自己決定の型。
    pub fn tyof(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<Ty> {
        let bit = || Ty::bits(1, false);
        if let Some((c, e)) = self.let_call(s, e, env)? {
            return self.tyof(c, e, env);
        }
        Ok(match &e.k {
            EK::Num(n) => Ty::bits(n.bits.len(), n.signed),
            EK::Unbased(_) => bit(),
            EK::Str(x) => Ty::bits((x.len() * 8).max(8), false),
            EK::Real(_) => Ty::of(TyK::Real, 0),
            EK::Id(_) | EK::Scoped(..) | EK::Dot(..) => match self.sym(s, e)? {
                Some(Sym::Sig(id)) => self.sigs[id].ty.clone(),
                Some(Sym::Val(v)) => v.ty.clone(),
                Some(Sym::Type(t)) => t,
                Some(_) => bail!("値として使えない名前"),
                None => {
                    let EK::Dot(b, n) = &e.k else { unreachable!() };
                    let t = self.tyof(s, b, env)?;
                    self.pos = e.pos;
                    let TyK::Struct { fields, .. } = &*t.k else { bail!("構造体でないものに .{n} がある") };
                    fields.iter().find(|f| f.name == *n).ok_or_else(|| anyhow!("構造体に {n} がない"))?.ty.clone()
                }
            },
            EK::Index(b, _) => {
                let t = self.tyof(s, b, env)?;
                self.pos = e.pos;
                t.range().ok_or_else(|| anyhow!("配列でないものに添字がある"))?.2
            }
            EK::Range(b, sel, x, y) => {
                let t = self.tyof(s, b, env)?;
                self.pos = e.pos;
                let (l, r, elem) = t.range().ok_or_else(|| anyhow!("配列でないものに範囲がある"))?;
                let y = self.cint_env(s, y, env)?;
                let n = if *sel == Sel::Const { (self.cint_env(s, x, env)? - y).abs() + 1 } else { y };
                if n < 1 || n > 1 << 27 {
                    bail!("範囲の幅 {n} が正しくない");
                }
                match (t.is_arr(), l >= r) {
                    (true, true) => Ty::arr(n - 1, 0, elem),
                    (true, false) => Ty::arr(0, n - 1, elem),
                    _ => Ty::vec(n - 1, 0, elem, false),
                }
            }
            EK::Un(op, _) if is_reduce(op) => bit(),
            EK::Un(_, x) => {
                let t = self.tyof(s, x, env)?;
                if t.is_real() { t } else { Ty::bits(t.w.max(1), t.signed()) }
            }
            EK::Bin(op, ..) if is_compare(op) => bit(),
            EK::Bin(op, a, b) => {
                let t = self.tyof(s, a, env)?;
                if is_shift(op) && !(t.is_real() || *op == "**") {
                    return Ok(Ty::bits(t.w, t.signed()));
                }
                let u = self.tyof(s, b, env)?;
                if t.is_real() || u.is_real() {
                    return Ok(Ty::of(TyK::Real, 0));
                }
                if *op == "**" { Ty::bits(t.w, t.signed()) } else { Ty::bits(t.w.max(u.w), t.signed() && u.signed()) }
            }
            EK::Cond(c, a, b) => {
                let t = self.tyof(s, a, env)?;
                let u = self.tyof(s, b, env)?;
                if t.is_str() || u.is_str() {
                    // 文字列は長さが値で決まるので、選ばれる側の型にする（条件は定数）
                    let v = self.eval(s, c, env)?;
                    return Ok(if self.truth(&v, c.pos)? { t } else { u });
                }
                if t.is_real() || u.is_real() {
                    return Ok(Ty::of(TyK::Real, 0));
                }
                if Rc::ptr_eq(&t.k, &u.k) || t.is_arr() && u.is_arr() && t.w == u.w {
                    return Ok(t);
                }
                Ty::bits(t.w.max(u.w), t.signed() && u.signed())
            }
            EK::Concat(v) => {
                let mut w = 0;
                for x in v {
                    w += self.tyof(s, x, env)?.w;
                }
                Ty::bits(w, false)
            }
            EK::Repl(n, v) => {
                let n = self.cint_env(s, n, env)?;
                let mut w = 0;
                for x in v {
                    w += self.tyof(s, x, env)?.w;
                }
                if n < 0 || w.saturating_mul(n as usize) > 1 << 27 {
                    bail!("繰り返しの数 {n} が正しくない");
                }
                Ty::bits(w * n as usize, false)
            }
            EK::Stream(_, _, v) => {
                let mut w = 0;
                for x in v {
                    w += self.tyof(s, x, env)?.w;
                }
                Ty::bits(w, false)
            }
            EK::Cast(t, x) => match self.cast_ty(s, t, env)? {
                Ok(t) => t,
                Err(w) => {
                    let sg = self.tyof(s, x, env)?.signed();
                    Ty::bits(w, sg)
                }
            },
            EK::CastSign(sg, x) => {
                let t = self.tyof(s, x, env)?;
                Ty::bits(t.w, *sg)
            }
            EK::Pattern(Some(t), _) | EK::PatRepl(Some(t), ..) => self.tyof(s, t, env)?,
            EK::Pattern(None, _) | EK::PatRepl(None, ..) => {
                self.pos = e.pos;
                bail!("代入パターンの型が分からない（型を付けて書く）")
            }
            EK::Call(f, _) => match if let EK::Id(n) = &f.k { self.lookup_func(s, n) } else { self.sym(s, f)? } {
                Some(Sym::Func(f, fs)) => self.ty_env(fs, &f.ret, &mut Env::default())?,
                _ => match &f.k {
                    // 配列・列挙のメソッド
                    EK::Dot(..) => Ty::bits(32, true),
                    _ => {
                        self.pos = e.pos;
                        bail!("関数でないものを呼んでいる")
                    }
                },
            },
            EK::Sys(n, a) => match &**n {
                "signed" | "unsigned" => {
                    let x = self.arg(a, 0)?;
                    let t = self.tyof(s, x, env)?;
                    Ty::bits(t.w, &**n == "signed")
                }
                "onehot" | "onehot0" | "isunknown" | "test$plusargs" | "value$plusargs" => bit(),
                "itor" | "ceil" | "floor" | "ln" | "log10" | "exp" | "sqrt" | "pow" | "bitstoreal" | "sin" | "cos" | "tan" | "realtime" => {
                    Ty::of(TyK::Real, 0)
                }
                "time" => Ty::bits(64, false),
                "sformatf" => self.eval(s, e, env)?.ty,
                _ => Ty::bits(32, true),
            },
            EK::Type(t) => self.ty_env(s, t, env)?,
            EK::Inside(..) => bit(),
        })
    }

    /// `T'(x)` の T: 型か、幅（Err）。
    fn cast_ty(&mut self, s: ScopeId, t: &'a Expr, env: &mut Env) -> Result<std::result::Result<Ty, usize>> {
        match &t.k {
            EK::Type(t) => return Ok(Ok(self.ty_env(s, t, env)?)),
            EK::Id(_) | EK::Scoped(..) => {
                if let Some(Sym::Type(t)) = self.sym(s, t)? {
                    return Ok(Ok(t));
                }
            }
            _ => {}
        }
        let w = self.cint_env(s, t, env)?;
        if !(1..=1 << 24).contains(&w) {
            self.pos = t.pos;
            bail!("型変換の幅 {w} が正しくない");
        }
        Ok(Err(w as usize))
    }

    /// 左辺の型。連接なら幅だけ。
    pub fn lhs_ty(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<Ty> {
        match &e.k {
            EK::Pattern(None, v) => {
                let mut w = 0;
                for x in v {
                    w += self.lhs_ty(s, &x.1, env)?.w;
                }
                Ok(Ty::bits(w, false))
            }
            _ => self.tyof(s, e, env),
        }
    }

    // ---- 値 ----

    /// 自己決定の評価。
    pub fn eval(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<Val> {
        match &e.k {
            EK::Str(x) => return Ok(str_val(x)),
            EK::Id(_) | EK::Scoped(..) => {
                if let Some(Sym::Val(v)) = self.sym(s, e)? {
                    return Ok((*v).clone());
                }
            }
            // 文字列を選ぶ条件演算子
            EK::Cond(c, a, b) if matches!(a.k, EK::Str(_) | EK::Cond(..) | EK::Id(_)) => {
                let cv = self.eval(s, c, env)?;
                if cv.v.iter().all(|n| n.is_const()) {
                    let x = if self.truth(&cv, c.pos)? { a } else { b };
                    let v = self.eval(s, x, env)?;
                    if v.s.is_some() {
                        return Ok(v);
                    }
                }
            }
            EK::Sys(n, a) if &**n == "sformatf" => return self.sformatf(s, a, env),
            _ => {}
        }
        let t = self.tyof(s, e, env)?;
        if t.is_real() {
            return Ok(Val::real(self.real(s, e, env)?));
        }
        if t.is_aggregate() && matches!(e.k, EK::Pattern(..) | EK::PatRepl(..)) {
            return self.eval_as(s, e, &t, env);
        }
        let x = self.ev(s, e, t.w, t.signed(), env)?;
        Ok(Val { z: x.z, ..Val::new(x.v, t) })
    }

    /// 型 `t` の変数に代入するときの値。
    pub fn eval_as(&mut self, s: ScopeId, e: &'a Expr, t: &Ty, env: &mut Env) -> Result<Val> {
        match &e.k {
            EK::Pattern(None, v) => return self.pattern(s, e, v, t, env),
            EK::PatRepl(Some(pt), n, v) => {
                let pt = self.tyof(s, pt, env)?;
                let v = self.pat_repl(s, e, n, v, &pt, env)?;
                return Ok(self.convert(v, t));
            }
            EK::PatRepl(None, n, v) => return self.pat_repl(s, e, n, v, t, env),
            EK::Pattern(Some(pt), v) => {
                let pt = self.tyof(s, pt, env)?;
                let v = self.pattern(s, e, v, &pt, env)?;
                return Ok(self.convert(v, t));
            }
            // アンパックした配列の連接 `{a, b}`
            EK::Concat(v) if t.is_arr() => {
                let Some((_, _, elem)) = t.range() else { unreachable!() };
                let mut out = Bits::new();
                for x in v.iter().rev() {
                    let xt = self.tyof(s, x, env)?;
                    out.extend(if xt.is_arr() && !elem.is_arr() { self.eval(s, x, env)?.v } else { self.eval_as(s, x, &elem, env)?.v });
                }
                if out.len() != t.w {
                    self.pos = e.pos;
                    bail!("配列の要素の数が合わない");
                }
                return Ok(Val::new(out, t.clone()));
            }
            EK::Stream(..) => {
                // 左詰めで代入する
                let mut b = self.eval(s, e, env)?.v;
                if b.len() < t.w {
                    b.splice(0..0, vec![Net::Zero; t.w - b.len()]);
                } else if b.len() > t.w {
                    b.drain(..b.len() - t.w);
                }
                return Ok(Val::new(b, t.clone()));
            }
            _ => {}
        }
        let et = self.tyof(s, e, env)?;
        if t.is_real() || t.is_str() || et.is_real() || et.is_str() || matches!(e.k, EK::Str(_)) {
            let v = self.eval(s, e, env)?;
            return Ok(self.convert(v, t));
        }
        if (t.is_arr() || et.is_arr()) && t.w != et.w {
            self.pos = e.pos;
            bail!("配列の大きさが違う代入（{} ビットと {} ビット）", t.w, et.w);
        }
        let sg = et.signed();
        let x = self.ev(s, e, t.w.max(et.w), sg, env)?.resize(t.w, sg);
        Ok(Val { z: x.z, ..Val::new(x.v, t.clone()) })
    }

    /// `'{n{…}}`
    fn pat_repl(&mut self, s: ScopeId, e: &'a Expr, n: &'a Expr, v: &'a [Expr], t: &Ty, env: &mut Env) -> Result<Val> {
        let n = self.cint_env(s, n, env)?;
        let Some((_, _, elem)) = t.range() else { bail!("配列でないものへの繰り返しの代入パターン") };
        if n.max(0) as usize * v.len() * elem.w != t.w {
            self.pos = e.pos;
            bail!("代入パターンの要素の数が合わない");
        }
        let mut one = Bits::new();
        for x in v.iter().rev() {
            one.extend(self.eval_as(s, x, &elem, env)?.v);
        }
        Ok(Val::new(one.repeat(n as usize), t.clone()))
    }

    /// 値を型 `t` の変数に入れたもの。
    pub fn convert(&mut self, v: Val, t: &Ty) -> Val {
        if t.is_real() {
            let r = v.r.unwrap_or_else(|| to_i64(&v.v, v.ty.signed()).unwrap_or(0) as f64);
            return Val::real(r);
        }
        if t.is_str() {
            return v;
        }
        if let Some(r) = v.r {
            let x = r.round() as i64;
            return Val::new(resize((0..64).map(|i| Net::from_bool(x >> i & 1 == 1)).collect(), t.w, true), t.clone());
        }
        let sg = v.ty.signed();
        Val { v: resize(v.v, t.w, sg), z: v.z.map(|z| resize(z, t.w, sg)), ty: t.clone(), s: v.s, r: None }
    }

    fn pattern(&mut self, s: ScopeId, e: &'a Expr, v: &'a [(PatKey, Expr)], t: &Ty, env: &mut Env) -> Result<Val> {
        let default = v.iter().find(|x| matches!(x.0, PatKey::Default)).map(|x| &x.1);
        let positional = v.iter().all(|x| matches!(x.0, PatKey::None));
        let mut out = vec![Net::Undef; t.w];
        match &*t.k {
            TyK::Struct { fields, .. } => {
                if positional && v.len() != fields.len() {
                    self.pos = e.pos;
                    bail!("代入パターンの要素の数（{}）が構造体のメンバーの数（{}）と違う", v.len(), fields.len());
                }
                for x in v {
                    if let PatKey::Key(k) = &x.0
                        && !matches!(&k.k, EK::Id(n) if fields.iter().any(|f| f.name == *n))
                    {
                        self.pos = k.pos;
                        bail!("代入パターンのメンバーが構造体にない");
                    }
                }
                for (i, f) in fields.iter().enumerate() {
                    let x = if positional {
                        Some(&v[i].1)
                    } else {
                        v.iter().find(|x| matches!(&x.0, PatKey::Key(Expr { k: EK::Id(n), .. }) if *n == f.name)).map(|x| &x.1)
                    };
                    let val = match (x, default) {
                        (Some(x), _) => self.eval_as(s, x, &f.ty, env)?.v,
                        (None, Some(d)) => self.fill_default(s, d, &f.ty, env)?,
                        _ => {
                            self.pos = e.pos;
                            bail!("代入パターンにメンバー {} がない", f.name)
                        }
                    };
                    out[f.off..f.off + f.ty.w].copy_from_slice(&val);
                }
            }
            _ => {
                let Some((l, r, elem)) = t.range() else {
                    // `'{x}` を 1 つの値に
                    if positional && v.len() == 1 {
                        return self.eval_as(s, &v[0].1, t, env);
                    }
                    self.pos = e.pos;
                    bail!("配列でも構造体でもないものへの代入パターン");
                };
                let (n, ew) = (t.w / elem.w, elem.w);
                if positional && v.len() != n {
                    self.pos = e.pos;
                    bail!("代入パターンの要素の数（{}）が配列の大きさ（{n}）と違う", v.len());
                }
                if positional {
                    // 最初の要素が左
                    for (i, x) in v.iter().enumerate() {
                        let b = self.eval_as(s, &x.1, &elem, env)?.v;
                        out[(n - 1 - i) * ew..][..ew].copy_from_slice(&b);
                    }
                } else {
                    if let Some(d) = default {
                        let b = self.fill_default(s, d, &elem, env)?;
                        out = b.repeat(n);
                    }
                    let mut set = 0;
                    for x in v {
                        let PatKey::Key(k) = &x.0 else { continue };
                        let k = self.cint_env(s, k, env)?;
                        if !(l.min(r)..=l.max(r)).contains(&k) {
                            bail!("代入パターンの添字 {k} が範囲の外");
                        }
                        let b = self.eval_as(s, &x.1, &elem, env)?.v;
                        out[(k - r).unsigned_abs() as usize * ew..][..ew].copy_from_slice(&b);
                        set += 1;
                    }
                    if default.is_none() && set != n {
                        self.pos = e.pos;
                        bail!("代入パターンに足りない要素がある");
                    }
                }
            }
        }
        Ok(Val::new(out, t.clone()))
    }

    /// `default:` の値を型 `t` の全部の要素に入れる。
    fn fill_default(&mut self, s: ScopeId, e: &'a Expr, t: &Ty, env: &mut Env) -> Result<Bits> {
        match &*t.k {
            TyK::Struct { fields, .. } if !matches!(e.k, EK::Pattern(..)) => {
                let mut out = vec![Net::Undef; t.w];
                for f in fields {
                    let b = self.fill_default(s, e, &f.ty, env)?;
                    out[f.off..f.off + f.ty.w].copy_from_slice(&b);
                }
                Ok(out)
            }
            TyK::Arr { elem, .. } if !matches!(e.k, EK::Pattern(..)) => Ok(self.fill_default(s, e, elem, env)?.repeat(t.w / elem.w)),
            _ => Ok(self.eval_as(s, e, t, env)?.v),
        }
    }

    /// 条件（1 ビット）。
    pub fn cond(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<Net> {
        let v = self.eval(s, e, env)?;
        if let Some(r) = v.r {
            return Ok(Net::from_bool(r != 0.0));
        }
        Ok(self.b.reduce_or(&v.v))
    }

    /// 比べる 2 つの値を、同じ幅で。
    pub fn eval_pair(&mut self, s: ScopeId, a: &'a Expr, b: &'a Expr, env: &mut Env) -> Result<(Bits, Bits)> {
        let (x, y, _) = self.pair(s, a, b, env)?;
        Ok((x.v, y.v))
    }

    fn pair(&mut self, s: ScopeId, a: &'a Expr, b: &'a Expr, env: &mut Env) -> Result<(Bz, Bz, bool)> {
        let (t, u) = (self.tyof(s, a, env)?, self.tyof(s, b, env)?);
        if t.is_str() || u.is_str() {
            let (x, y) = (self.eval(s, a, env)?.v, self.eval(s, b, env)?.v);
            let w = x.len().max(y.len());
            return Ok((resize(x, w, false).into(), resize(y, w, false).into(), false));
        }
        let (w, sg) = (t.w.max(u.w), t.signed() && u.signed());
        Ok((self.ev(s, a, w, sg, env)?, self.ev(s, b, w, sg, env)?, sg))
    }

    /// 文脈の幅 `w` と符号 `sg` での評価。
    pub fn ev(&mut self, s: ScopeId, e: &'a Expr, w: usize, sg: bool, env: &mut Env) -> Result<Bz> {
        if let Some((c, e)) = self.let_call(s, e, env)? {
            return self.ev(c, e, w, sg, env);
        }
        Ok(match &e.k {
            EK::Unbased(b) => lits(&vec![*b; w]),
            EK::Un(op, x) if !is_reduce(op) => {
                let v = self.ev(s, x, w, sg, env)?.v;
                match *op {
                    "-" => self.b.neg(&v),
                    "~" => self.b.not(&v),
                    _ => v,
                }
                .into()
            }
            EK::Bin(op, a, b) if !is_compare(op) => {
                if is_shift(op) {
                    let x = self.ev(s, a, w, sg, env)?.v;
                    let n = self.eval(s, b, env)?;
                    self.pos = e.pos;
                    return Ok(self.shift(op, &x, &n, sg)?.into());
                }
                let x = self.ev(s, a, w, sg, env)?.v;
                let y = self.ev(s, b, w, sg, env)?.v;
                self.arith(op, &x, &y, sg)?.into()
            }
            EK::Cond(c, a, b) => {
                let c = self.cond(s, c, env)?;
                match c {
                    Net::One => self.ev(s, a, w, sg, env)?,
                    Net::Zero => self.ev(s, b, w, sg, env)?,
                    _ => {
                        let t = self.ev(s, a, w, sg, env)?;
                        let f = self.ev(s, b, w, sg, env)?;
                        self.mux_z(c, &f, &t)
                    }
                }
            }
            _ => {
                let (x, own) = self.leaf(s, e, env)?;
                x.resize(w, sg && own)
            }
        })
    }

    /// 同じ幅の 2 つの値の演算。
    pub fn arith(&mut self, op: &str, x: &Bits, y: &Bits, sg: bool) -> Result<Bits> {
        Ok(match op {
            "+" => self.b.addv(x, y),
            "-" => self.b.subv(x, y),
            "*" => self.b.mulv(x, y),
            "/" => self.b.divmod(x, y, sg).0,
            "%" => self.b.divmod(x, y, sg).1,
            "&" => self.b.bitwise('&', x, y),
            "|" => self.b.bitwise('|', x, y),
            "^" => self.b.bitwise('^', x, y),
            "~^" | "^~" => {
                let t = self.b.bitwise('^', x, y);
                self.b.not(&t)
            }
            _ => bail!("演算子 {op} は使えない"),
        })
    }

    pub fn mux_z(&mut self, c: Net, f: &Bz, t: &Bz) -> Bz {
        let v = self.b.mux(c, &f.v, &t.v);
        let z = match (&f.z, &t.z) {
            (None, None) => None,
            (a, b) => {
                let none = vec![Net::Zero; v.len()];
                Some(self.b.mux(c, a.as_ref().unwrap_or(&none), b.as_ref().unwrap_or(&none)))
            }
        };
        Bz { v, z }
    }

    pub fn shift(&mut self, op: &str, x: &Bits, n: &Val, sg: bool) -> Result<Bits> {
        let w = x.len();
        Ok(match op {
            "<<" | "<<<" => self.b.shift(x, &n.v, true, Net::Zero),
            ">>" => self.b.shift(x, &n.v, false, Net::Zero),
            ">>>" => {
                let fill = if sg { x[w - 1] } else { Net::Zero };
                self.b.shift(x, &n.v, false, fill)
            }
            _ => {
                // べき乗: 底が 2 のべき乗の定数か、指数が定数のもの
                let base = to_i64(x, sg);
                match (base, to_i64(&n.v, n.ty.signed())) {
                    (_, Some(k)) if k < 0 => match base {
                        Some(1) => from_u64(1, w),
                        Some(-1) => {
                            if k % 2 == 0 {
                                from_u64(1, w)
                            } else {
                                x.clone()
                            }
                        }
                        _ => vec![Net::Zero; w],
                    },
                    (_, Some(k)) => {
                        let (mut r, mut b, mut k) = (from_u64(1, w), x.clone(), k);
                        while k > 0 {
                            if k & 1 == 1 {
                                r = self.b.mulv(&r, &b);
                            }
                            k >>= 1;
                            if k > 0 {
                                b = self.b.mulv(&b.clone(), &b);
                            }
                        }
                        r
                    }
                    (Some(b), None) if b > 0 && (b as u64).is_power_of_two() && !n.ty.signed() => {
                        // 2^(m·n) = 1 << (m·n)
                        let m = b.trailing_zeros() as u64;
                        let nw = n.v.len() + 7;
                        let amt = self.b.mulv(&resize(n.v.clone(), nw, false), &from_u64(m, nw));
                        self.b.shift(&from_u64(1, w), &amt, true, Net::Zero)
                    }
                    _ => bail!("指数が定数でない ** は使えない（底が 2 のべき乗のときを除く）"),
                }
            }
        })
    }

    /// 自己決定の式の値と、符号つきか。
    fn leaf(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<(Bz, bool)> {
        Ok(match &e.k {
            EK::Num(n) => (lits(&n.bits), n.signed),
            EK::Str(x) => (str_val(x).v.into(), false),
            EK::Real(_) => bail!("ここでは実数を使えない"),
            EK::Id(_) | EK::Scoped(..) | EK::Dot(..) | EK::Index(..) | EK::Range(..) => {
                let p = self.path(s, e, env)?;
                self.pos = e.pos;
                (self.read(&p, env)?, p.ty.signed())
            }
            EK::Un(op, x) => {
                let v = self.eval(s, x, env)?;
                if let Some(r) = v.r {
                    return Ok((vec![Net::from_bool(r == 0.0)].into(), false));
                }
                let r = match *op {
                    "&" | "~&" => self.b.reduce_and(&v.v),
                    "^" | "~^" | "^~" => self.b.reduce_xor(&v.v),
                    _ => self.b.reduce_or(&v.v),
                };
                let r = if op.contains('~') || *op == "!" { self.b.not1(r) } else { r };
                (vec![r].into(), false)
            }
            EK::Bin(op, a, b) => (vec![self.compare(s, e, op, a, b, env)?].into(), false),
            EK::Concat(v) => (self.concat(s, v, env)?, false),
            EK::Repl(n, v) => {
                let n = self.cint_env(s, n, env)?.max(0) as usize;
                let x = self.concat(s, v, env)?;
                (Bz { v: x.v.repeat(n), z: x.z.map(|z| z.repeat(n)) }, false)
            }
            EK::Stream(left, n, v) => {
                let x = self.concat(s, v, env)?.v;
                let n = match n {
                    None => 1,
                    Some(n) => match self.cast_ty(s, n, env)? {
                        Ok(t) => t.w,
                        Err(w) => w,
                    },
                };
                (if *left { x.chunks(n).rev().flatten().copied().collect::<Bits>() } else { x }.into(), false)
            }
            EK::Cast(t, x) => match self.cast_ty(s, t, env)? {
                Ok(t) => {
                    // 中は自己決定。型のないパターンだけは相手の型で読む
                    let v = if matches!(x.k, EK::Pattern(None, _) | EK::PatRepl(None, ..)) { self.eval_as(s, x, &t, env)? } else { self.eval(s, x, env)? };
                    let v = if let EK::Unbased(b) = x.k { Val::new(vec![lit(b).0; t.w], t.clone()) } else { self.convert(v, &t) };
                    let v = if t.is_str() { return Ok((v.v.into(), false)) } else { v };
                    (Bz { v: v.v, z: v.z }, t.signed())
                }
                Err(w) => {
                    let v = self.eval(s, x, env)?;
                    let sg = v.ty.signed();
                    if let EK::Unbased(b) = x.k {
                        return Ok((lits(&vec![b; w]), false));
                    }
                    let v = self.convert(v, &Ty::bits(w, sg));
                    (Bz { v: v.v, z: v.z }, sg)
                }
            },
            EK::CastSign(sg, x) => {
                let v = self.eval(s, x, env)?;
                (Bz { v: v.v, z: v.z }, *sg)
            }
            EK::Pattern(Some(t), v) => {
                let t = self.tyof(s, t, env)?;
                (self.pattern(s, e, v, &t, env)?.v.into(), t.signed())
            }
            EK::PatRepl(Some(t), n, v) => {
                let t = self.tyof(s, t, env)?;
                (self.pat_repl(s, e, n, v, &t, env)?.v.into(), t.signed())
            }
            EK::Pattern(None, _) | EK::PatRepl(None, ..) => {
                self.pos = e.pos;
                bail!("代入パターンの型が分からない")
            }
            EK::Call(f, a) => {
                let v = self.call(s, f, a, env)?.ok_or_else(|| anyhow!("値を返さない関数を式で使っている"))?;
                let sg = v.ty.signed();
                (v.v.into(), sg)
            }
            EK::Sys(n, a) => {
                let v = self.sys(s, e, n, a, env)?;
                let sg = v.ty.signed();
                (Bz { v: v.v, z: v.z }, sg)
            }
            EK::Type(_) => {
                self.pos = e.pos;
                bail!("式の場所に型がある")
            }
            EK::Inside(x, v) => {
                let mut r = Vec::new();
                for i in v {
                    r.push(self.matches(s, x, i, CK::Inside, env)?);
                }
                (vec![self.b.reduce_or(&r)].into(), false)
            }
            EK::Unbased(_) | EK::Cond(..) => {
                let t = self.tyof(s, e, env)?;
                (self.ev(s, e, t.w, t.signed(), env)?, t.signed())
            }
        })
    }

    fn concat(&mut self, s: ScopeId, v: &'a [Expr], env: &mut Env) -> Result<Bz> {
        let mut parts = Vec::new();
        for x in v {
            // 0 回の繰り返しは消える
            if let EK::Repl(n, _) = &x.k
                && self.cint_env(s, n, env)? == 0
            {
                continue;
            }
            let y = self.eval(s, x, env)?;
            parts.push(Bz { v: y.v, z: y.z });
        }
        let any = parts.iter().any(|p| p.z.is_some());
        let z = any.then(|| parts.iter().rev().flat_map(|p| p.z.clone().unwrap_or_else(|| vec![Net::Zero; p.v.len()])).collect());
        Ok(Bz { v: parts.into_iter().rev().flat_map(|p| p.v).collect(), z })
    }

    /// `x` が case の項目・`inside` の要素に当てはまるか。
    pub fn matches(&mut self, s: ScopeId, x: &'a Expr, i: &'a Item2, kind: CK, env: &mut Env) -> Result<Net> {
        match i {
            Item2::Range(a, b) => {
                let (v, lo, sg) = self.pair(s, x, a, env)?;
                let below = self.b.lt(&v.v, &lo.v, sg);
                let (v, hi, sg) = self.pair(s, x, b, env)?;
                let above = self.b.lt(&hi.v, &v.v, sg);
                let out = self.b.or1(below, above);
                Ok(self.b.not1(out))
            }
            Item2::One(p) => {
                if kind == CK::Inside {
                    let t = self.tyof(s, p, env)?;
                    if t.is_arr() {
                        // 配列の要素のどれか
                        let Some((_, _, elem)) = t.range() else { unreachable!() };
                        let v = self.eval(s, p, env)?.v;
                        let xv = self.eval_as(s, x, &elem, env)?.v;
                        let r: Vec<Net> = v.chunks(elem.w).map(|c| self.b.eq(&xv, c)).collect();
                        return Ok(self.b.reduce_or(&r));
                    }
                }
                let (a, b, _) = self.pair(s, x, p, env)?;
                Ok(self.wild_eq(&a, &b, kind))
            }
        }
    }

    /// 比べないビットのある比較。case はどのビットも比べ、casez は z、casex と ==? と inside は x と z を比べない。
    fn wild_eq(&mut self, a: &Bz, b: &Bz, kind: CK) -> Net {
        let is_z = |x: &Bz, i: usize| x.z.as_ref().is_some_and(|z| z[i] == Net::One);
        let skip = |x: &Bz, i: usize| match kind {
            CK::Case => false,
            CK::Casez => is_z(x, i),
            CK::Casex | CK::Inside => x.v[i] == Net::Undef || is_z(x, i),
        };
        let both = matches!(kind, CK::Casez | CK::Casex);
        let keep: Vec<usize> = (0..b.v.len()).filter(|i| !skip(b, *i) && !(both && skip(a, *i))).collect();
        let x: Bits = keep.iter().map(|i| a.v[*i]).collect();
        let y: Bits = keep.iter().map(|i| b.v[*i]).collect();
        self.b.eq(&x, &y)
    }

    fn compare(&mut self, s: ScopeId, e: &'a Expr, op: &str, a: &'a Expr, b: &'a Expr, env: &mut Env) -> Result<Net> {
        if matches!(op, "&&" | "||" | "->" | "<->") {
            let x = self.cond(s, a, env)?;
            // 左だけで決まれば右は見ない（`N > 0 && a[N-1]` のような書き方）
            match (op, x) {
                ("&&", Net::Zero) => return Ok(Net::Zero),
                ("||", Net::One) => return Ok(Net::One),
                ("->", Net::Zero) => return Ok(Net::One),
                _ => {}
            }
            let y = self.cond(s, b, env)?;
            return Ok(match op {
                "&&" => self.b.and1(x, y),
                "||" => self.b.or1(x, y),
                "->" => {
                    let n = self.b.not1(x);
                    self.b.or1(n, y)
                }
                _ => {
                    let t = self.b.bitwise('^', &[x], &[y])[0];
                    self.b.not1(t)
                }
            });
        }
        let (t, u) = (self.tyof(s, a, env)?, self.tyof(s, b, env)?);
        if t.is_real() || u.is_real() {
            let (x, y) = (self.real(s, a, env)?, self.real(s, b, env)?);
            return Ok(Net::from_bool(match op {
                "==" | "===" | "==?" => x == y,
                "!=" | "!==" | "!=?" => x != y,
                "<" => x < y,
                "<=" => x <= y,
                ">" => x > y,
                _ => x >= y,
            }));
        }
        if (t.is_arr() || u.is_arr()) && t.w != u.w {
            self.pos = e.pos;
            bail!("大きさの違う配列の比較");
        }
        // 型のない代入パターンとの比較は、相手の型で読む
        let (x, y, sg) = self.pair(s, a, b, env)?;
        let r = match op {
            "==" | "!=" => self.b.eq(&x.v, &y.v),
            "===" | "!==" => {
                // 両方が定数なら x・z も比べる
                let cst = |v: &Bz| v.v.iter().all(|n| n.is_const());
                if cst(&x) && cst(&y) {
                    let zs = |v: &Bz| v.z.clone().unwrap_or_else(|| vec![Net::Zero; v.v.len()]);
                    Net::from_bool(x.v == y.v && zs(&x) == zs(&y))
                } else {
                    self.b.eq(&x.v, &y.v)
                }
            }
            "==?" | "!=?" => self.wild_eq(&x, &y, CK::Inside),
            "<" | ">=" => self.b.lt(&x.v, &y.v, sg),
            _ => self.b.lt(&y.v, &x.v, sg),
        };
        Ok(if matches!(op, "!=" | "!==" | "!=?" | ">=" | "<=") { self.b.not1(r) } else { r })
    }

    /// 実数の式（定数だけ）。
    fn real(&mut self, s: ScopeId, e: &'a Expr, env: &mut Env) -> Result<f64> {
        let t = self.tyof(s, e, env)?;
        if !t.is_real() {
            let v = self.eval(s, e, env)?;
            self.pos = e.pos;
            return Ok(to_i64(&v.v, t.signed()).ok_or_else(|| anyhow!("実数の式に定数でない値がある"))? as f64);
        }
        Ok(match &e.k {
            EK::Real(r) => *r,
            EK::Un("-", x) => -self.real(s, x, env)?,
            EK::Un(_, x) => self.real(s, x, env)?,
            EK::Bin(op, a, b) => {
                let (x, y) = (self.real(s, a, env)?, self.real(s, b, env)?);
                match *op {
                    "+" => x + y,
                    "-" => x - y,
                    "*" => x * y,
                    "/" => x / y,
                    "**" => x.powf(y),
                    _ => bail!("実数に演算子 {op} は使えない"),
                }
            }
            EK::Cond(c, a, b) => {
                let v = self.eval(s, c, env)?;
                if self.truth(&v, c.pos)? { self.real(s, a, env)? } else { self.real(s, b, env)? }
            }
            EK::Cast(_, x) => self.real(s, x, env)?,
            EK::Call(f, a) => self.call(s, f, a, env)?.and_then(|v| v.r).ok_or_else(|| anyhow!("実数を返さない関数"))?,
            EK::Sys(n, a) => {
                let x = self.arg(a, 0)?;
                let x = self.real(s, x, env)?;
                match &**n {
                    "itor" => x,
                    "ceil" => x.ceil(),
                    "floor" => x.floor(),
                    "ln" => x.ln(),
                    "log10" => x.log10(),
                    "exp" => x.exp(),
                    "sqrt" => x.sqrt(),
                    "sin" => x.sin(),
                    "cos" => x.cos(),
                    "tan" => x.tan(),
                    "pow" => {
                        let y = self.arg(a, 1)?;
                        x.powf(self.real(s, y, env)?)
                    }
                    _ => bail!("${n} は使えない"),
                }
            }
            _ => {
                let p = self.path(s, e, env)?;
                match &p.root {
                    Root::Const(v) if v.r.is_some() => v.r.unwrap(),
                    Root::Sig(id) => env.reals.get(id).copied().ok_or_else(|| anyhow!("実数の変数の値が定数でない"))?,
                    _ => bail!("実数の式が定数でない"),
                }
            }
        })
    }

    // ---- システム関数 ----

    fn sys(&mut self, s: ScopeId, e: &'a Expr, n: &str, a: &'a [Arg], env: &mut Env) -> Result<Val> {
        self.pos = e.pos;
        let one = |n: Net| Val::new(vec![n], Ty::bits(1, false));
        Ok(match n {
            "clog2" => {
                let x = self.arg(a, 0)?;
                let v = self.eval(s, x, env)?;
                let v = if v.r.is_some() { self.convert(v, &Ty::bits(64, false)) } else { v };
                self.pos = e.pos;
                let b = consts(&v.v).ok_or_else(|| anyhow!("$clog2 の引数が定数でない"))?;
                let top = b.iter().rposition(|x| *x);
                Val::int(match top {
                    None => 0,
                    Some(t) => t as i64 + b[..t].contains(&true) as i64,
                })
            }
            "bits" => {
                let x = self.arg(a, 0)?;
                let t = self.tyof(s, x, env)?;
                Val::int(t.w as i64)
            }
            "size" | "left" | "right" | "high" | "low" | "increment" | "dimensions" | "unpacked_dimensions" => {
                let x = self.arg(a, 0)?;
                let mut t = self.tyof(s, x, env)?;
                if n.ends_with("dimensions") {
                    let mut k = 0;
                    while let Some((_, _, el)) = t.range() {
                        k += (n == "dimensions" || t.is_arr()) as i64;
                        t = el;
                    }
                    return Ok(Val::int(k));
                }
                let d = match a.get(1).and_then(|a| a.e.as_ref()) {
                    Some(d) => self.cint_env(s, d, env)?,
                    None => 1,
                };
                for _ in 1..d {
                    t = t.range().ok_or_else(|| anyhow!("${n} の次元 {d} がない"))?.2;
                }
                let (l, r, _) = t.range().ok_or_else(|| anyhow!("${n} の引数が配列でない"))?;
                Val::int(match n {
                    "size" => (l - r).abs() + 1,
                    "left" => l,
                    "right" => r,
                    "high" => l.max(r),
                    "low" => l.min(r),
                    _ => 1 - 2 * (l < r) as i64,
                })
            }
            "signed" | "unsigned" => {
                let x = self.arg(a, 0)?;
                let v = self.eval(s, x, env)?;
                let w = v.v.len();
                Val { ty: Ty::bits(w, n == "signed"), ..v }
            }
            "countones" | "onehot" | "onehot0" => {
                let x = self.arg(a, 0)?;
                let v = self.eval(s, x, env)?.v;
                let w = (usize::BITS - v.len().leading_zeros()) as usize;
                // 2 つずつ足す木
                let mut lv: Vec<Bits> = v.iter().map(|b| resize(vec![*b], w, false)).collect();
                while lv.len() > 1 {
                    lv = lv.chunks(2).map(|c| if c.len() == 2 { self.b.addv(&c[0], &c[1]) } else { c[0].clone() }).collect();
                }
                let sum = lv.pop().unwrap_or(vec![Net::Zero]);
                match n {
                    "countones" => Val::new(resize(sum, 32, false), Ty::bits(32, true)),
                    "onehot" => one(self.b.eq(&sum, &from_u64(1, sum.len()))),
                    _ => one(self.b.lt(&sum, &from_u64(2, sum.len().max(2))[..sum.len()], false)),
                }
            }
            "isunknown" | "test$plusargs" | "value$plusargs" => one(Net::Zero),
            "rtoi" => {
                let x = self.arg(a, 0)?;
                let r = self.real(s, x, env)?;
                Val::int(r.trunc() as i64)
            }
            "time" => Val::new(vec![Net::Zero; 64], Ty::bits(64, false)),
            "stime" => Val::int(0),
            _ => bail!("システム関数 ${n} は使えない"),
        })
    }

    /// 文字列を作る（エラーの文やファイル名の組み立てに使う程度の書式だけ）。
    fn sformatf(&mut self, s: ScopeId, a: &'a [Arg], env: &mut Env) -> Result<Val> {
        let f = self.arg(a, 0)?;
        let f = self.eval(s, f, env)?.s.ok_or_else(|| anyhow!("$sformatf の書式が文字列でない"))?;
        let mut out = String::new();
        let mut k = 1;
        let mut it = f.chars().peekable();
        while let Some(c) = it.next() {
            if c != '%' {
                out.push(c);
                continue;
            }
            let mut w = String::new();
            while let Some(d) = it.next_if(|c| c.is_ascii_digit()) {
                w.push(d);
            }
            let c = it.next().unwrap_or('%');
            if c == '%' {
                out.push('%');
                continue;
            }
            let x = self.arg(a, k)?;
            k += 1;
            let v = self.eval(s, x, env)?;
            let n = to_i64(&v.v, v.ty.signed());
            let t = match (c.to_ascii_lowercase(), &v.s, n) {
                ('s', Some(t), _) => t.to_string(),
                ('d', _, Some(n)) => n.to_string(),
                ('h' | 'x', _, Some(n)) => format!("{n:x}"),
                ('b', _, Some(n)) => format!("{n:b}"),
                _ => bail!("$sformatf の %{c} が作れない"),
            };
            let width = w.trim_start_matches('0').parse().unwrap_or(0);
            for _ in t.len()..width {
                out.push(if w.starts_with('0') { '0' } else { ' ' });
            }
            out.push_str(&t);
        }
        Ok(str_val(&out))
    }

    /// 配列・列挙のメソッド（`a.size()` など）。
    pub fn method(&mut self, s: ScopeId, b: &'a Expr, n: &str, env: &mut Env) -> Result<Val> {
        let t = self.tyof(s, b, env)?;
        match (&*t.k, n) {
            (TyK::Arr { l, r, .. }, "size") => Ok(Val::int((l - r).abs() + 1)),
            (TyK::Enum { items, .. }, "num") => Ok(Val::int(items.len() as i64)),
            (TyK::Enum { items, .. }, "first" | "last") => {
                let x = if n == "first" { items.first() } else { items.last() };
                Ok(Val::new(x.map(|x| x.1.clone()).unwrap_or_default(), t.clone()))
            }
            (TyK::Arr { elem, .. }, "sum" | "and" | "or" | "xor") => {
                let v = self.eval(s, b, env)?.v;
                let mut acc: Option<Bits> = None;
                for c in v.chunks(elem.w) {
                    acc = Some(match acc {
                        None => c.to_vec(),
                        Some(a) => match n {
                            "sum" => self.b.addv(&a, c),
                            "and" => self.b.bitwise('&', &a, c),
                            "or" => self.b.bitwise('|', &a, c),
                            _ => self.b.bitwise('^', &a, c),
                        },
                    });
                }
                Ok(Val::new(acc.unwrap_or_default(), elem.clone()))
            }
            _ => bail!("メソッド .{n}() は使えない"),
        }
    }

    // ---- 書き込み ----

    /// 左辺の `e` に `v`（左辺と同じ幅）を書く。
    pub fn write(&mut self, s: ScopeId, e: &'a Expr, v: Val, nb: bool, env: &mut Env) -> Result<()> {
        match &e.k {
            EK::Concat(items) => return self.write_parts(s, items.iter(), v, nb, env),
            EK::Pattern(None, items) => return self.write_parts(s, items.iter().map(|x| &x.1), v, nb, env),
            EK::Stream(left, n, items) => {
                let n = match n {
                    None => 1,
                    Some(n) => match self.cast_ty(s, n, env)? {
                        Ok(t) => t.w,
                        Err(w) => w,
                    },
                };
                let w = v.v.len();
                // `{<<n{…}} = v`: 右辺の側の区切りは上位から
                let b: Bits = if *left {
                    let mut hi = w;
                    let mut out = Bits::new();
                    while hi > 0 {
                        let lo = hi.saturating_sub(n);
                        out.extend(&v.v[lo..hi]);
                        hi = lo;
                    }
                    out
                } else {
                    v.v
                };
                return self.write_parts(s, items.iter(), Val::new(b, v.ty), nb, env);
            }
            _ => {}
        }
        let p = self.path(s, e, env)?;
        self.pos = e.pos;
        self.write_path(&p, Bz { v: v.v, z: v.z }, nb, env)
    }

    fn write_parts(&mut self, s: ScopeId, items: impl DoubleEndedIterator<Item = &'a Expr>, v: Val, nb: bool, env: &mut Env) -> Result<()> {
        let mut off = 0;
        for x in items.rev() {
            let t = self.lhs_ty(s, x, env)?;
            if off + t.w > v.v.len() {
                bail!("連接への代入の幅が足りない");
            }
            let part = Val { v: v.v[off..off + t.w].to_vec(), z: v.z.as_ref().map(|z| z[off..off + t.w].to_vec()), ty: t.clone(), s: None, r: None };
            self.write(s, x, part, nb, env)?;
            off += t.w;
        }
        Ok(())
    }

    /// 書く場所の候補（条件, 先頭のビット, この範囲の外のビットは書かない）。
    fn places(&mut self, p: &Path) -> Vec<(Net, i64, (i64, i64))> {
        let mut out = vec![(Net::One, p.off, if p.dyns.is_empty() { p.clip } else { (i64::MIN, i64::MAX) })];
        for (i, d) in p.dyns.iter().enumerate() {
            let last = i + 1 == p.dyns.len();
            let mut next = Vec::new();
            for (c, off, clip) in out {
                for k in 0..d.n as i64 {
                    let v = d.first + k;
                    if d.idx.len() < 63 && v >> d.idx.len() != 0 {
                        break;
                    }
                    let e = self.b.eq(&d.idx, &from_u64(v as u64, d.idx.len()));
                    let c = self.b.and1(c, e);
                    if c == Net::Zero {
                        continue;
                    }
                    let pos = d.pos0 + k * d.step;
                    // 部分の選択だけがはみ出しうる
                    let clip = if last && d.step.unsigned_abs() < p.ty.w as u64 { (off, off + d.cw) } else { clip };
                    next.push((c, off + pos, clip));
                }
            }
            out = next;
        }
        out
    }

    pub fn write_path(&mut self, p: &Path, v: Bz, nb: bool, env: &mut Env) -> Result<()> {
        let Root::Sig(id) = p.root else { bail!("代入できないもの（定数か式）への代入") };
        if let Some((m, addr)) = &p.mem {
            return self.write_mem(*m, addr, p, &v.v, nb, env);
        }
        if self.sigs[id].mem.is_some() {
            // メモリ全体の初期化（initial の中の `mem = '{…}`）
            if env.mode == Mode::Initial && p.ty.is_arr() {
                return self.init_mem(id, &p.ty, p.lead, &v.v);
            }
            bail!("メモリ {} 全体への代入", self.sigs[id].name);
        }
        let places = self.places(p);
        // 手続きの中だけの変数は、いつもその場で代入する
        let nb = nb && !self.sigs[id].local;
        let w = p.ty.w;
        let mut cv = match if nb { env.nb.remove(&id) } else { env.cur.remove(&id) } {
            Some(c) => c,
            None => self.fresh(id, env.mode),
        };
        let total = cv.v.len() as i64;
        for (c, off, clip) in places {
            let idx: Vec<usize> =
                (0..w).filter(|b| (off + *b as i64) >= clip.0.max(0) && off + (*b as i64) < clip.1.min(total)).collect();
            if idx.is_empty() {
                continue;
            }
            let at = |b: usize| (off + b as i64) as usize;
            let new: Bits = idx.iter().map(|b| v.v[*b]).collect();
            let r = if c == Net::One {
                new
            } else {
                let old: Bits = idx.iter().map(|b| cv.v[at(*b)]).collect();
                self.b.mux(c, &old, &new)
            };
            if v.z.is_some() || cv.z.is_some() {
                let nz: Bits = idx.iter().map(|b| v.z.as_ref().map_or(Net::Zero, |z| z[*b])).collect();
                let len = cv.v.len();
                let z = Rc::make_mut(cv.z.get_or_insert_with(|| Rc::new(vec![Net::Zero; len])));
                let oz: Bits = idx.iter().map(|b| z[at(*b)]).collect();
                let rz = self.b.mux(c, &oz, &nz);
                idx.iter().zip(rz).for_each(|(b, n)| z[at(*b)] = n);
            }
            let cur = Rc::make_mut(&mut cv.v);
            idx.iter().zip(r).for_each(|(b, n)| cur[at(*b)] = n);
            let m = Rc::make_mut(&mut cv.m);
            idx.iter().for_each(|b| m[at(*b)] = true);
        }
        if nb { env.nb.insert(id, cv) } else { env.cur.insert(id, cv) };
        Ok(())
    }

    fn write_mem(&mut self, m: usize, addr: &Bits, p: &Path, v: &Bits, nb: bool, env: &mut Env) -> Result<()> {
        let (w, depth) = (self.mems[m].width, self.mems[m].depth);
        let places = self.places(p);
        if env.mode == Mode::Initial {
            let Some(a) = to_i64(addr, false) else { bail!("initial の中のメモリの番地が定数でない") };
            for (_, off, _) in places {
                for (b, n) in v.iter().enumerate() {
                    let at = off + b as i64;
                    if (a as usize) < depth && (0..w as i64).contains(&at) {
                        self.mems[m].init[a as usize * w + at as usize] = n.as_const();
                    }
                }
            }
            return Ok(());
        }
        if !nb {
            bail!("メモリ {} へのブロッキング代入", self.mems[m].name);
        }
        let (mut en, mut data) = (vec![Net::Zero; w], vec![Net::Undef; w]);
        for (c, off, clip) in places {
            for (b, n) in v.iter().enumerate() {
                let at = off + b as i64;
                if at < clip.0.max(0) || at >= clip.1.min(w as i64) {
                    continue;
                }
                let at = at as usize;
                data[at] = self.b.mux(c, &[data[at]], &[*n])[0];
                en[at] = self.b.or1(en[at], c);
            }
        }
        // 範囲の外の番地には書かない
        let ab = (usize::BITS - (depth.max(2) - 1).leading_zeros()) as usize;
        if addr.len() > ab {
            let over = self.b.reduce_or(&addr[ab..]);
            let ok = self.b.not1(over);
            en = en.iter().map(|e| self.b.and1(*e, ok)).collect();
        }
        self.next_wid += 1;
        env.writes.push(crate::process::PendingWrite { id: self.next_wid, mem: m, en, addr: resize(addr.clone(), ab, false), data });
        Ok(())
    }

    /// 配列の値をメモリの初期値にする。
    pub fn init_mem(&mut self, id: SigId, ty: &Ty, lead: usize, v: &Bits) -> Result<()> {
        let Some((l, r, elem)) = ty.range() else { unreachable!() };
        let n = ty.w / elem.w;
        for i in 0..n {
            // i は添字の小さい方から
            let k = if l >= r { i } else { n - 1 - i };
            let part = &v[k * elem.w..][..elem.w];
            if elem.is_arr() {
                self.init_mem(id, &elem, lead * n + i, &part.to_vec())?;
            } else {
                let m = &mut self.mems[self.sigs[id].mem.unwrap() + lead];
                for (b, x) in part.iter().enumerate() {
                    m.init[i * elem.w + b] = x.as_const();
                }
            }
        }
        Ok(())
    }
}
