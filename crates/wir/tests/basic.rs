use wir::{CellKind, Design, Net, Value};

#[test]
fn value_resize_and_const() {
    let v = Value::from_u64(0b101, 3);
    assert_eq!(v.as_const_u64(), Some(5));
    assert_eq!(v.resize(5, false).as_const_u64(), Some(5));
    assert_eq!(v.resize(5, true).as_const_u64(), Some(0b11101));
    assert_eq!(v.resize(2, false).as_const_u64(), Some(1));
}

#[test]
fn clean_removes_bufs_and_dead_cells() {
    let mut d = Design::new("t");
    let a = d.add_input("a", 2);
    let buf = d.add(CellKind::Buf(Value::undef(2)));
    let b = d.output(buf);
    let _dead = d.add_value(CellKind::Not(a.clone()));
    let y = d.add_value(CellKind::Xor(b.clone(), a.clone()));
    d.cell_mut(buf).kind = CellKind::Buf(a.clone());
    d.add_output("y", y);
    wir::clean::clean(&mut d);
    // Input + Xor だけが残る
    assert_eq!(d.cells.len(), 2);
    let CellKind::Xor(p, q) = &d.cells[1].kind else { panic!() };
    assert_eq!(p, q);
    assert!(matches!(p.bit(0), Net::Cell(c, 0) if c.0 == 0));
    wir::check::check(&d).unwrap();
}

#[test]
fn check_finds_comb_loop() {
    let mut d = Design::new("t");
    let buf = d.add(CellKind::Buf(Value::undef(1)));
    let x = d.output(buf);
    let n = d.add_value(CellKind::Not(x));
    d.cell_mut(buf).kind = CellKind::Buf(n.clone());
    d.add_output("y", n);
    assert!(wir::check::check(&d).is_err());
}
