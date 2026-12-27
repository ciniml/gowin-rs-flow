//! データ型と値。
//!
//! どの型もビットの並びに平らにして持つ。並びは左（最初の添字・最初のメンバー）が上位。アンパックした配列も同じなので、
//! 向きの違う配列どうしの代入（左どうしが対応する）も、ビット列の代入のままでよい。

use std::rc::Rc;

use wir::Net;

use crate::ast::Name;
use crate::build::Bits;

#[derive(Clone, Debug)]
pub struct Ty {
    pub w: usize,
    pub k: Rc<TyK>,
}

#[derive(Debug)]
pub struct Field {
    pub name: Name,
    pub ty: Ty,
    /// 下位からの位置。
    pub off: usize,
}

#[derive(Debug)]
pub enum TyK {
    Bit { signed: bool },
    /// パックした配列 `[l:r]`。
    Vec { l: i64, r: i64, elem: Ty, signed: bool },
    Enum { base: Ty, items: Vec<(Name, Bits)> },
    Struct { fields: Vec<Field>, signed: bool, packed: bool },
    /// アンパックした配列 `[l:r]`。
    Arr { l: i64, r: i64, elem: Ty },
    Str,
    Real,
    Void,
}

impl Ty {
    pub fn bit(signed: bool) -> Ty {
        Ty { w: 1, k: Rc::new(TyK::Bit { signed }) }
    }

    pub fn bits(w: usize, signed: bool) -> Ty {
        Ty::vec(w as i64 - 1, 0, Ty::bit(false), signed)
    }

    pub fn vec(l: i64, r: i64, elem: Ty, signed: bool) -> Ty {
        Ty { w: ((l - r).unsigned_abs() as usize + 1) * elem.w, k: Rc::new(TyK::Vec { l, r, elem, signed }) }
    }

    pub fn arr(l: i64, r: i64, elem: Ty) -> Ty {
        Ty { w: ((l - r).unsigned_abs() as usize + 1) * elem.w, k: Rc::new(TyK::Arr { l, r, elem }) }
    }

    pub fn of(k: TyK, w: usize) -> Ty {
        Ty { w, k: Rc::new(k) }
    }

    pub fn signed(&self) -> bool {
        match &*self.k {
            TyK::Bit { signed } | TyK::Vec { signed, .. } | TyK::Struct { signed, .. } => *signed,
            TyK::Enum { base, .. } => base.signed(),
            _ => false,
        }
    }

    pub fn is_real(&self) -> bool {
        matches!(*self.k, TyK::Real)
    }

    pub fn is_str(&self) -> bool {
        matches!(*self.k, TyK::Str)
    }

    pub fn is_arr(&self) -> bool {
        matches!(*self.k, TyK::Arr { .. })
    }

    /// 配列か構造体か（代入パターンの相手になる型）。
    pub fn is_aggregate(&self) -> bool {
        matches!(*self.k, TyK::Arr { .. } | TyK::Struct { .. })
    }

    /// 添字を付けられるなら (左, 右, 要素の型)。パックした構造体と列挙はビットの並びとみなす。
    pub fn range(&self) -> Option<(i64, i64, Ty)> {
        match &*self.k {
            TyK::Vec { l, r, elem, .. } | TyK::Arr { l, r, elem } => Some((*l, *r, elem.clone())),
            TyK::Struct { packed: true, .. } => Some((self.w as i64 - 1, 0, Ty::bit(false))),
            TyK::Enum { base, .. } => base.range(),
            _ => None,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Val {
    pub v: Bits,
    /// ビットごとの、値が z（出さない）か。None なら z はない。
    pub z: Option<Bits>,
    pub ty: Ty,
    /// 文字列（リテラルか文字列のパラメータ）。
    pub s: Option<Rc<str>>,
    pub r: Option<f64>,
}

impl Val {
    pub fn new(v: Bits, ty: Ty) -> Val {
        Val { v, z: None, ty, s: None, r: None }
    }

    pub fn int(x: i64) -> Val {
        Val::new((0..32).map(|i| Net::from_bool(x >> i & 1 == 1)).collect(), Ty::bits(32, true))
    }

    pub fn real(x: f64) -> Val {
        Val { r: Some(x), ..Val::new(vec![], Ty::of(TyK::Real, 0)) }
    }
}
