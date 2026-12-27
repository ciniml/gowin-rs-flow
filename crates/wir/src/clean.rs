//! 仮配線（Buf）の除去と、使われていないセルの削除。

use crate::fasthash::HashMap;

use crate::{CellId, CellKind, Design, Net};

/// Buf セルを取り除き（参照を元の値に付け替え）、出力ポートから到達できないセルを削除する。
/// セルの添字は振り直される。
pub fn clean(design: &mut Design) {
    remove_bufs(design);
    remove_unused(design);
}

/// Buf の参照を入力側に付け替える。Buf の連鎖も解決する。Buf のループ（未駆動の変数の自己参照）は Undef にする。
pub fn remove_bufs(design: &mut Design) {
    let n = design.cells.len();
    let mut resolved: HashMap<(CellId, u32), Net> = HashMap::default();
    fn resolve(
        design: &Design,
        net: Net,
        resolved: &mut HashMap<(CellId, u32), Net>,
        depth: usize,
    ) -> Net {
        let Net::Cell(c, b) = net else { return net };
        if let CellKind::Buf(v) = &design.cells[c.index()].kind {
            if let Some(r) = resolved.get(&(c, b)) {
                return *r;
            }
            if depth > design.cells.len() {
                return Net::Undef;
            }
            let r = resolve(design, v.0[b as usize], resolved, depth + 1);
            resolved.insert((c, b), r);
            r
        } else {
            net
        }
    }
    let mut map: HashMap<Net, Net> = HashMap::default();
    for i in 0..n {
        if let CellKind::Buf(v) = &design.cells[i].kind {
            for b in 0..v.width() as u32 {
                let net = Net::Cell(CellId(i as u32), b);
                let r = resolve(design, net, &mut resolved, 0);
                map.insert(net, r);
            }
        }
    }
    design.map_all_nets(|x| *map.get(&x).unwrap_or(&x));
}

/// 出力ポート・名前から到達できないセルを消して、添字を詰める。
/// Input セルは残す。名前（names）は到達性の起点にしない（消えたセルを指す名前は Undef になる）。
pub fn remove_unused(design: &mut Design) {
    let n = design.cells.len();
    let mut live = vec![false; n];
    let mut stack: Vec<CellId> = Vec::new();
    let mark = |net: Net, live: &mut Vec<bool>, stack: &mut Vec<CellId>| {
        if let Net::Cell(c, _) = net
            && !live[c.index()]
        {
            live[c.index()] = true;
            stack.push(c);
        }
    };
    for v in design.outputs.values() {
        for net in v.iter() {
            mark(*net, &mut live, &mut stack);
        }
    }
    for (i, c) in design.cells.iter().enumerate() {
        let keep = matches!(c.kind, CellKind::Input { .. })
            || matches!(&c.kind, CellKind::Target { outputs, .. } if outputs.is_empty())
            // GW_JTAG は出力が使われていなくても、入力（tdo_er1_i など）が JTAG の TDO に出る
            || matches!(&c.kind, CellKind::Target { prim, .. } if prim == "GW_JTAG")
            // 差動入力の N 側の IBUF は出力を使わないが、ピンの設定に要る
            || matches!(&c.kind, CellKind::Target { prim, params, .. } if prim == "IBUF" && params.contains_key("DIFF"));
        if keep && !live[i] {
            live[i] = true;
            stack.push(CellId(i as u32));
        }
    }
    while let Some(c) = stack.pop() {
        let mut ins = Vec::new();
        design.cells[c.index()].kind.for_each_input(|x| ins.push(x));
        for x in ins {
            mark(x, &mut live, &mut stack);
        }
    }
    let mut remap = vec![u32::MAX; n];
    let mut cells = Vec::with_capacity(n);
    for (i, c) in design.cells.drain(..).enumerate() {
        if live[i] {
            remap[i] = cells.len() as u32;
            cells.push(c);
        }
    }
    design.cells = cells;
    let f = |x: Net| match x {
        Net::Cell(c, b) => {
            let r = remap[c.index()];
            if r == u32::MAX { Net::Undef } else { Net::Cell(CellId(r), b) }
        }
        other => other,
    };
    design.map_all_nets(f);
    for p in &mut design.ports {
        if let Some(c) = p.cell {
            p.cell = Some(CellId(remap[c.index()]));
        }
    }
}

/// 同じ組合せのセル（種類と入力が同じもの）を 1 つにまとめる（語単位の共通部分式の削除）。
///
/// 交換できる演算（And・Or・Xor・Add・Mul・Eq）は入力の順をそろえて比べる。まとめたセルの使い手も同じになりうるので、
/// 変わらなくなるまで繰り返す。FF・メモリ・ターゲットのプリミティブ・入力は対象にしない。
/// まとめたあとの使われないセルは `clean` で消える。
pub fn cse(design: &mut Design) {
    use crate::Value;
    #[derive(PartialEq, Eq, Hash)]
    enum Key {
        Un(u8, Value),
        Bin(u8, Value, Value),
        Mux(Net, Value, Value),
        Lt(Value, Value, bool),
    }
    remove_bufs(design);
    let ord = |a: &Value, b: &Value| if a.0 <= b.0 { (a.clone(), b.clone()) } else { (b.clone(), a.clone()) };
    loop {
        let mut seen: HashMap<Key, CellId> = HashMap::default();
        let mut replace: HashMap<Net, Net> = HashMap::default();
        for (i, c) in design.cells.iter().enumerate() {
            let key = match &c.kind {
                CellKind::Not(a) => Key::Un(0, a.clone()),
                CellKind::ReduceAnd(a) => Key::Un(1, a.clone()),
                CellKind::ReduceOr(a) => Key::Un(2, a.clone()),
                CellKind::ReduceXor(a) => Key::Un(3, a.clone()),
                CellKind::And(a, b) => {
                    let (a, b) = ord(a, b);
                    Key::Bin(0, a, b)
                }
                CellKind::Or(a, b) => {
                    let (a, b) = ord(a, b);
                    Key::Bin(1, a, b)
                }
                CellKind::Xor(a, b) => {
                    let (a, b) = ord(a, b);
                    Key::Bin(2, a, b)
                }
                CellKind::Add(a, b) => {
                    let (a, b) = ord(a, b);
                    Key::Bin(3, a, b)
                }
                CellKind::Mul(a, b) => {
                    let (a, b) = ord(a, b);
                    Key::Bin(4, a, b)
                }
                CellKind::Eq(a, b) => {
                    let (a, b) = ord(a, b);
                    Key::Bin(5, a, b)
                }
                CellKind::Sub(a, b) => Key::Bin(6, a.clone(), b.clone()),
                CellKind::Mux { sel, f, t } => Key::Mux(*sel, f.clone(), t.clone()),
                CellKind::Lt { a, b, signed } => Key::Lt(a.clone(), b.clone(), *signed),
                _ => continue,
            };
            let id = CellId(i as u32);
            match seen.get(&key) {
                Some(&first) => {
                    let w = c.output_width(design);
                    for b in 0..w as u32 {
                        replace.insert(Net::Cell(id, b), Net::Cell(first, b));
                    }
                }
                None => {
                    seen.insert(key, id);
                }
            }
        }
        // まとめた側のセルは残っていて次の周でもまた見つかるので、実際に付け替えたネットがなくなったら終わり
        let mut changed = false;
        design.map_all_nets(|n| match replace.get(&n) {
            Some(&r) => {
                changed = true;
                r
            }
            None => n,
        });
        if !changed {
            break;
        }
    }
}

/// 和・差・積・ビット演算・Mux の出力の、使わない上位のビットを切る（入力も同じ幅に切る。下位のビットは入力の下位だけで
/// 決まる）。SV の式は文脈の幅（`acc + a * b` を 36 ビットの FF に入れても 64 ビットなど）で来るが、Veryl からは使う幅で来る。
/// 合成の積和の認識（同じ幅の和の木、54 ビットまで）などは Veryl の形を前提にしているので、それに合わせる。
/// 変わらなくなるまで繰り返す（切った演算の入力の演算も使う幅が減る）。名前だけが使う上位のビットは x にする。
pub fn trim_unused_msbs(d: &mut Design) {
    use crate::Value;
    for _ in 0..64 {
        let mut used: HashMap<CellId, usize> = HashMap::default();
        let mut f = |n: Net| {
            if let Net::Cell(c, b) = n {
                let e = used.entry(c).or_default();
                *e = (*e).max(b as usize + 1);
            }
        };
        for c in &d.cells {
            c.kind.for_each_input(&mut f);
        }
        for v in d.outputs.values() {
            v.iter().for_each(|n| f(*n));
        }
        let mut cut: HashMap<CellId, usize> = HashMap::default();
        for (i, c) in d.cells.iter_mut().enumerate() {
            let id = CellId(i as u32);
            let u = used.get(&id).copied().unwrap_or(0);
            let w = match &c.kind {
                CellKind::Add(a, _) | CellKind::Sub(a, _) | CellKind::Mul(a, _) => a.width(),
                CellKind::And(a, _) | CellKind::Or(a, _) | CellKind::Xor(a, _) | CellKind::Not(a) => a.width(),
                CellKind::Mux { f, .. } => f.width(),
                _ => continue,
            };
            if u == 0 || u >= w {
                continue;
            }
            let t = |v: &Value| v.slice(0, u);
            c.kind = match &c.kind {
                CellKind::Add(a, b) => CellKind::Add(t(a), t(b)),
                CellKind::Sub(a, b) => CellKind::Sub(t(a), t(b)),
                CellKind::Mul(a, b) => CellKind::Mul(t(a), t(b)),
                CellKind::And(a, b) => CellKind::And(t(a), t(b)),
                CellKind::Or(a, b) => CellKind::Or(t(a), t(b)),
                CellKind::Xor(a, b) => CellKind::Xor(t(a), t(b)),
                CellKind::Not(a) => CellKind::Not(t(a)),
                CellKind::Mux { sel, f, t: tv } => CellKind::Mux { sel: *sel, f: t(f), t: t(tv) },
                _ => unreachable!(),
            };
            cut.insert(id, u);
        }
        if cut.is_empty() {
            return;
        }
        for v in d.names.values_mut() {
            for n in v.0.iter_mut() {
                if let Net::Cell(c, b) = *n
                    && cut.get(&c).is_some_and(|u| b as usize >= *u)
                {
                    *n = Net::Undef;
                }
            }
        }
    }
}
