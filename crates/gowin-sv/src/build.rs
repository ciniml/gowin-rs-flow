//! WIR のセルを作る小道具。入力が定数ならその場で畳む（パラメータの計算もこれで行う）。

use wir::{CellId, CellKind, Design, Net, Value};

pub type Bits = Vec<Net>;

pub struct Build {
    pub d: Design,
}

/// すべて 0/1 の定数なら、そのビット列。
pub fn consts(v: &[Net]) -> Option<Vec<bool>> {
    v.iter().map(|n| n.as_const()).collect()
}

pub fn from_bools(v: impl IntoIterator<Item = bool>) -> Bits {
    v.into_iter().map(Net::from_bool).collect()
}

pub fn from_u64(v: u64, w: usize) -> Bits {
    (0..w).map(|i| Net::from_bool(i < 64 && v >> i & 1 == 1)).collect()
}

/// 整数に（64 ビットに収まらない値は None）。
pub fn to_i64(v: &[Net], signed: bool) -> Option<i64> {
    let b = consts(v)?;
    let sign = signed && b.last() == Some(&true);
    let mut r: i64 = if sign { -1 } else { 0 };
    for (i, x) in b.iter().enumerate() {
        if i >= 63 {
            if *x != sign {
                return None;
            }
        } else if *x != sign {
            r ^= 1 << i;
        }
    }
    Some(r)
}

pub fn resize(mut v: Bits, w: usize, signed: bool) -> Bits {
    if v.len() < w {
        let fill = if signed { v.last().copied().unwrap_or(Net::Zero) } else { Net::Zero };
        v.resize(w, fill);
    } else {
        v.truncate(w);
    }
    v
}

fn all_undef(v: &[Net]) -> bool {
    v.iter().all(|n| *n == Net::Undef)
}

fn undef_const(v: &[Net]) -> bool {
    v.iter().all(|n| n.is_const()) && v.contains(&Net::Undef)
}

/// 2 のべき乗の定数なら、その指数。
fn log2(v: &[Net]) -> Option<usize> {
    let b = consts(v)?;
    let i = b.iter().position(|x| *x)?;
    (!b[i + 1..].contains(&true)).then_some(i)
}

impl Build {
    pub fn add(&mut self, k: CellKind) -> Bits {
        self.d.add_value(k).0
    }

    pub fn buf(&mut self, w: usize) -> (CellId, Bits) {
        let id = self.d.add(CellKind::Buf(Value::undef(w)));
        (id, self.d.output(id).0)
    }

    pub fn not1(&mut self, a: Net) -> Net {
        match a {
            Net::Zero => Net::One,
            Net::One => Net::Zero,
            Net::Undef => Net::Undef,
            _ => self.add(CellKind::Not(a.into()))[0],
        }
    }

    pub fn and1(&mut self, a: Net, b: Net) -> Net {
        self.bitwise('&', &[a], &[b])[0]
    }

    pub fn or1(&mut self, a: Net, b: Net) -> Net {
        self.bitwise('|', &[a], &[b])[0]
    }

    pub fn not(&mut self, a: &[Net]) -> Bits {
        let live: Vec<usize> = (0..a.len()).filter(|&i| !a[i].is_const()).collect();
        let mut out: Bits = a
            .iter()
            .map(|n| match n {
                Net::Zero => Net::One,
                Net::One => Net::Zero,
                _ => Net::Undef,
            })
            .collect();
        if !live.is_empty() {
            let y = self.add(CellKind::Not(Value(live.iter().map(|&i| a[i]).collect())));
            live.iter().zip(y).for_each(|(&i, n)| out[i] = n);
        }
        out
    }

    /// ビットごとの演算（`&`・`|`・`^`）。定数で決まるビットはセルにしない。
    pub fn bitwise(&mut self, op: char, a: &[Net], b: &[Net]) -> Bits {
        let one = |x: Net, y: Net| -> Option<Net> {
            match (op, x, y) {
                ('&', Net::Zero, _) | ('&', _, Net::Zero) => Some(Net::Zero),
                ('&', Net::One, n) | ('&', n, Net::One) => Some(n),
                ('|', Net::One, _) | ('|', _, Net::One) => Some(Net::One),
                ('|', Net::Zero, n) | ('|', n, Net::Zero) => Some(n),
                ('^', Net::Zero, n) | ('^', n, Net::Zero) => Some(n),
                ('^', Net::One, Net::One) => Some(Net::Zero),
                (_, Net::Undef, n) | (_, n, Net::Undef) if n.is_const() => Some(Net::Undef),
                ('&' | '|', x, y) if x == y => Some(x),
                ('^', x, y) if x == y => Some(Net::Zero),
                _ => None,
            }
        };
        let mut out: Vec<Option<Net>> = a.iter().zip(b).map(|(x, y)| one(*x, *y)).collect();
        let live: Vec<usize> = (0..a.len()).filter(|&i| out[i].is_none()).collect();
        if !live.is_empty() {
            let x = Value(live.iter().map(|&i| a[i]).collect());
            let y = Value(live.iter().map(|&i| b[i]).collect());
            let r = self.add(match op {
                '&' => CellKind::And(x, y),
                '|' => CellKind::Or(x, y),
                _ => CellKind::Xor(x, y),
            });
            live.iter().zip(r).for_each(|(&i, n)| out[i] = Some(n));
        }
        out.into_iter().map(|n| n.unwrap()).collect()
    }

    pub fn reduce_or(&mut self, v: &[Net]) -> Net {
        if v.contains(&Net::One) {
            return Net::One;
        }
        let v: Bits = v.iter().copied().filter(|n| *n != Net::Zero).collect();
        match v.len() {
            0 => Net::Zero,
            1 => v[0],
            _ if all_undef(&v) => Net::Undef,
            _ => self.add(CellKind::ReduceOr(Value(v)))[0],
        }
    }

    pub fn reduce_and(&mut self, v: &[Net]) -> Net {
        if v.contains(&Net::Zero) {
            return Net::Zero;
        }
        let v: Bits = v.iter().copied().filter(|n| *n != Net::One).collect();
        match v.len() {
            0 => Net::One,
            1 => v[0],
            _ if all_undef(&v) => Net::Undef,
            _ => self.add(CellKind::ReduceAnd(Value(v)))[0],
        }
    }

    pub fn reduce_xor(&mut self, v: &[Net]) -> Net {
        if undef_const(v) {
            return Net::Undef;
        }
        let inv = v.iter().filter(|n| **n == Net::One).count() % 2 == 1;
        let v: Bits = v.iter().copied().filter(|n| !matches!(n, Net::One | Net::Zero)).collect();
        let r = match v.len() {
            0 => Net::Zero,
            1 => v[0],
            _ => self.add(CellKind::ReduceXor(Value(v)))[0],
        };
        if inv { self.not1(r) } else { r }
    }

    /// `sel` が 1 なら t。両側で同じビットは選ばずに通す（配列の要素を順に書くとき、まだ書いていないビットが変数自身のままで、
    /// 幅全体の Mux にするとセルの単位では自分を通るループに見えるため）。片側が全部 x ならもう片側。
    pub fn mux(&mut self, sel: Net, f: &[Net], t: &[Net]) -> Bits {
        match sel {
            Net::One => return t.to_vec(),
            Net::Zero | Net::Undef => return f.to_vec(),
            _ => {}
        }
        let diff: Vec<usize> = (0..f.len()).filter(|&i| f[i] != t[i]).collect();
        let fd: Bits = diff.iter().map(|&i| f[i]).collect();
        let td: Bits = diff.iter().map(|&i| t[i]).collect();
        if all_undef(&fd) {
            return t.to_vec();
        }
        if all_undef(&td) {
            return f.to_vec();
        }
        if fd.len() == 1 && fd[0].as_const().is_some() && td[0].as_const().is_some() {
            let mut out = f.to_vec();
            out[diff[0]] = if td[0] == Net::One { sel } else { self.not1(sel) };
            return out;
        }
        let y = self.add(CellKind::Mux { sel, f: Value(fd), t: Value(td) });
        let mut out = f.to_vec();
        diff.iter().zip(y).for_each(|(&i, n)| out[i] = n);
        out
    }

    /// 両方が定数のビットは比べない。違っていれば 0。x と比べれば 0。
    pub fn eq(&mut self, a: &[Net], b: &[Net]) -> Net {
        let (mut x, mut y) = (Bits::new(), Bits::new());
        for (p, q) in a.iter().zip(b) {
            if p.is_const() && q.is_const() {
                if p != q || *p == Net::Undef {
                    return Net::Zero;
                }
            } else if p != q {
                x.push(*p);
                y.push(*q);
            }
        }
        if x.is_empty() {
            return Net::One;
        }
        if x.len() == 1 {
            let (v, c) = if x[0].is_const() { (y[0], x[0]) } else { (x[0], y[0]) };
            match c {
                Net::One => return v,
                Net::Zero => return self.not1(v),
                _ => {}
            }
        }
        self.add(CellKind::Eq(Value(x), Value(y)))[0]
    }

    pub fn lt(&mut self, a: &[Net], b: &[Net], signed: bool) -> Net {
        if undef_const(a) || undef_const(b) {
            return Net::Undef;
        }
        if let (Some(x), Some(y)) = (consts(a), consts(b)) {
            let n = x.len();
            for i in (0..n).rev() {
                if x[i] != y[i] {
                    return Net::from_bool(if signed && i == n - 1 { x[i] } else { y[i] });
                }
            }
            return Net::Zero;
        }
        // 分からないビットがあっても、とりうる範囲で決まるもの（`x < 0`、`8 < {29'b0, i}` など）
        let bound = |v: &[Net], high: bool| -> Bits {
            // 符号と、符号拡張で並んだ同じビットは、1 のときに小さい
            let sign = v[v.len() - 1];
            v.iter().map(|n| if n.as_const().is_some() { *n } else { Net::from_bool(high != (signed && *n == sign)) }).collect()
        };
        if !a.is_empty() {
            if self.lt(&bound(a, true), &bound(b, false), signed) == Net::One {
                return Net::One;
            }
            if self.lt(&bound(a, false), &bound(b, true), signed) == Net::Zero {
                return Net::Zero;
            }
        }
        self.add(CellKind::Lt { a: Value(a.to_vec()), b: Value(b.to_vec()), signed })[0]
    }

    pub fn addv(&mut self, a: &[Net], b: &[Net]) -> Bits {
        let w = a.len();
        if undef_const(a) || undef_const(b) {
            return vec![Net::Undef; w];
        }
        match (consts(a), consts(b)) {
            (Some(x), Some(y)) => {
                let mut c = false;
                return (0..w)
                    .map(|i| {
                        let s = x[i] as u8 + y[i] as u8 + c as u8;
                        c = s > 1;
                        Net::from_bool(s & 1 == 1)
                    })
                    .collect();
            }
            (Some(x), None) if !x.contains(&true) => return b.to_vec(),
            (None, Some(y)) if !y.contains(&true) => return a.to_vec(),
            // 定数を足すとき、下位の 0 のビットは計算しない（`i * 8 + 8` のような添字を、どの場所にあたるか畳めるように）
            (Some(_), None) => return self.add_low(b, a),
            (None, Some(_)) => return self.add_low(a, b),
            _ => {}
        }
        self.add(CellKind::Add(Value(a.to_vec()), Value(b.to_vec())))
    }

    /// 変数 + 定数。
    fn add_low(&mut self, a: &[Net], c: &[Net]) -> Bits {
        let k = a.iter().zip(c).take_while(|(x, y)| **y == Net::Zero || **x == Net::Zero).count();
        let known = a.iter().take_while(|x| **x == Net::Zero).count();
        if known == 0 || k == 0 {
            return self.add(CellKind::Add(Value(a.to_vec()), Value(c.to_vec())));
        }
        let mut out: Bits = (0..k).map(|i| if c[i] == Net::Zero { a[i] } else { c[i] }).collect();
        if k < a.len() {
            out.extend(self.add(CellKind::Add(Value(a[k..].to_vec()), Value(c[k..].to_vec()))));
        }
        out
    }

    pub fn subv(&mut self, a: &[Net], b: &[Net]) -> Bits {
        if undef_const(a) || undef_const(b) {
            return vec![Net::Undef; a.len()];
        }
        if let Some(y) = consts(b) {
            if !y.contains(&true) {
                return a.to_vec();
            }
            if let Some(x) = consts(a) {
                let mut br = false;
                return (0..x.len())
                    .map(|i| {
                        let s = x[i] as i8 - y[i] as i8 - br as i8;
                        br = s < 0;
                        Net::from_bool(s & 1 != 0)
                    })
                    .collect();
            }
        }
        self.add(CellKind::Sub(Value(a.to_vec()), Value(b.to_vec())))
    }

    pub fn neg(&mut self, a: &[Net]) -> Bits {
        self.subv(&vec![Net::Zero; a.len()], a)
    }

    pub fn mulv(&mut self, a: &[Net], b: &[Net]) -> Bits {
        let w = a.len();
        if undef_const(a) || undef_const(b) {
            return vec![Net::Undef; w];
        }
        let (ca, cb) = (consts(a), consts(b));
        if ca.as_ref().is_some_and(|x| !x.contains(&true)) || cb.as_ref().is_some_and(|x| !x.contains(&true)) {
            return vec![Net::Zero; w];
        }
        if ca.is_some() && cb.is_some() {
            // 筆算（定数だけ）
            let mut acc = vec![Net::Zero; w];
            for (i, x) in ca.unwrap().iter().enumerate() {
                if *x {
                    let sh = shl(b, i);
                    acc = self.addv(&acc, &sh);
                }
            }
            return acc;
        }
        if let Some(k) = log2(a) {
            return shl(b, k);
        }
        if let Some(k) = log2(b) {
            return shl(a, k);
        }
        self.add(CellKind::Mul(Value(a.to_vec()), Value(b.to_vec())))
    }

    /// シフト（量は符号なし）。左でなければ右に、空いたビットは fill。
    pub fn shift(&mut self, a: &[Net], n: &[Net], left: bool, fill: Net) -> Bits {
        let w = a.len();
        if undef_const(n) {
            return vec![Net::Undef; w];
        }
        let mut v = a.to_vec();
        let mut over = Vec::new();
        for (k, s) in n.iter().enumerate() {
            let sh = 1usize.checked_shl(k as u32).unwrap_or(usize::MAX);
            if k >= 63 || sh >= w.max(1) {
                over.push(*s);
                continue;
            }
            let t: Bits = if left { shl(&v, sh) } else { (0..w).map(|i| if i + sh < w { v[i + sh] } else { fill }).collect() };
            v = self.mux(*s, &v, &t);
        }
        let any = self.reduce_or(&over);
        self.mux(any, &v, &vec![if left { Net::Zero } else { fill }; w])
    }

    /// 除算と剰余（0 の方向に切り捨て）。gowin-front の lower と同じ引き戻し法。
    pub fn divmod(&mut self, a: &[Net], b: &[Net], signed: bool) -> (Bits, Bits) {
        let w = a.len();
        if undef_const(a) || undef_const(b) || consts(b).is_some_and(|b| !b.contains(&true)) {
            return (vec![Net::Undef; w], vec![Net::Undef; w]);
        }
        if signed {
            let (sa, sb) = (a[w - 1], b[w - 1]);
            let (na, nb) = (self.neg(a), self.neg(b));
            let (ua, ub) = (self.mux(sa, a, &na), self.mux(sb, b, &nb));
            let (q, r) = self.divmod(&ua, &ub, false);
            let sq = self.bitwise('^', &[sa], &[sb])[0];
            let (nq, nr) = (self.neg(&q), self.neg(&r));
            return (self.mux(sq, &q, &nq), self.mux(sa, &r, &nr));
        }
        if let Some(k) = log2(b) {
            let q = (0..w).map(|i| if i + k < w { a[i + k] } else { Net::Zero }).collect();
            let r = (0..w).map(|i| if i < k { a[i] } else { Net::Zero }).collect();
            return (q, r);
        }
        let mut r: Bits = Vec::new();
        let mut q = vec![Net::Zero; w];
        for i in (0..w).rev() {
            let n = w - i;
            let mut t = vec![a[i]];
            t.extend(r.iter().copied());
            t.resize(n, Net::Zero);
            let any = self.reduce_or(&b[n..]);
            let hi_zero = self.not1(any);
            let mut tx = t.clone();
            tx.push(Net::Zero);
            let mut bx = b[..n].to_vec();
            bx.push(Net::Zero);
            let dx = self.subv(&tx, &bx);
            let ge_lo = self.not1(dx[n]);
            let ge = self.and1(hi_zero, ge_lo);
            r = self.mux(ge, &t, &dx[..n]);
            q[i] = ge;
        }
        r.resize(w, Net::Zero);
        (q, r)
    }
}

pub fn shl(v: &[Net], n: usize) -> Bits {
    (0..v.len()).map(|i| if i >= n { v[i - n] } else { Net::Zero }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn folding() {
        let mut b = Build { d: Design::new("t") };
        let n = |v: i64, w: usize| from_u64(v as u64, w);
        assert_eq!(to_i64(&b.addv(&resize(n(-3, 8), 70, true), &n(5, 70)), true), Some(2));
        let (x, y) = (resize(n(-7, 16), 70, true), n(2, 70));
        assert_eq!(to_i64(&b.mulv(&x, &y), true), Some(-14));
        let (q, r) = b.divmod(&x, &y, true);
        assert_eq!((to_i64(&q, true), to_i64(&r, true)), (Some(-3), Some(-1)));
        let (q, r) = b.divmod(&n(1000, 12), &n(7, 12), false);
        assert_eq!((to_i64(&q, false), to_i64(&r, false)), (Some(142), Some(6)));
        assert_eq!(to_i64(&b.shift(&n(0x80, 8), &n(3, 4), false, Net::One), false), Some(0xf0));
        assert_eq!(to_i64(&b.subv(&n(3, 8), &n(5, 8)), true), Some(-2));
        assert_eq!(b.lt(&n(-1, 4), &n(1, 4), true), Net::One);
        assert_eq!(b.lt(&n(-1, 4), &n(1, 4), false), Net::Zero);
        assert!(b.d.cells.is_empty());
    }
}
