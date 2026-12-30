//! 多くのシードを配置し、見積もりの良いものだけを配線するための関門。
//!
//! 全部の配置が出そろうまで待ち、見積もりの良い順に `keep` 個ずつ配線に進ませる。前の組がすべて終わり、使える結果が
//! 1 つもなかったときだけ、次の組を進ませる。順位は見積もりとシードの順番だけで決まるので、選ばれるシードは実行の順番によらない。

use std::sync::{Arc, Condvar, Mutex};

pub struct Gate {
    keep: usize,
    state: Mutex<State>,
    cv: Condvar,
}

/// 組が終わってから呼び、結果が使えるかを返す。
type Usable = Box<dyn Fn() -> bool + Send>;

struct State {
    /// 配置の見積もり（小さいほど良い）。None はまだ、Some(None) は配置に失敗。
    scores: Vec<Option<Option<f64>>>,
    /// 配線の結果。None はまだ、Some(None) は失敗。
    routed: Vec<Option<Option<Usable>>>,
}

/// 1 つのシードの札。途中で失敗しても（パニックでも）、捨てるときに失敗として届けるので、ほかを待たせ続けない。
pub struct Ticket {
    gate: Arc<Gate>,
    k: usize,
}

impl Gate {
    pub fn new(n: usize, keep: usize) -> Arc<Gate> {
        let state = Mutex::new(State { scores: vec![None; n], routed: (0..n).map(|_| None).collect() });
        Arc::new(Gate { keep: keep.max(1), state, cv: Condvar::new() })
    }

    pub fn ticket(self: &Arc<Gate>, k: usize) -> Ticket {
        Ticket { gate: self.clone(), k }
    }
}

impl State {
    /// 配置できたシードの、見積もりの良い順。
    fn order(&self) -> Vec<usize> {
        let mut v: Vec<(f64, usize)> = self.scores.iter().enumerate().filter_map(|(k, s)| Some((s.flatten()?, k))).collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        v.into_iter().map(|x| x.1).collect()
    }
}

impl Ticket {
    /// 配置の見積もりを届け、配線に進むかどうかが決まるまで待つ。
    pub fn wait(&self, score: f64) -> bool {
        let g = &self.gate;
        let mut s = g.state.lock().unwrap();
        s.scores[self.k] = Some(Some(score));
        g.cv.notify_all();
        loop {
            if s.scores.iter().all(|x| x.is_some()) {
                let order = s.order();
                let rank = order.iter().position(|&k| k == self.k).expect("見積もりは届けてある");
                let before = &order[..rank / g.keep * g.keep];
                // 組の全部が終わってから見るので、判断は終わった順番によらない
                if before.iter().all(|&k| s.routed[k].is_some()) {
                    return !before.iter().any(|&k| s.routed[k].as_ref().is_some_and(|r| r.as_ref().is_some_and(|f| f())));
                }
            }
            s = g.cv.wait(s).unwrap();
        }
    }

    /// 配線が通った。`usable` は、同じ組の全部が終わったあとで呼ぶ（ほかとの比較で決まる条件も書ける）。
    pub fn done(&self, usable: impl Fn() -> bool + Send + 'static) {
        self.gate.state.lock().unwrap().routed[self.k] = Some(Some(Box::new(usable)));
        self.gate.cv.notify_all();
    }
}

impl Drop for Ticket {
    fn drop(&mut self) {
        let mut s = self.gate.state.lock().unwrap_or_else(|e| e.into_inner());
        s.scores[self.k].get_or_insert(None);
        s.routed[self.k].get_or_insert(None);
        drop(s);
        self.gate.cv.notify_all();
    }
}

/// 見積もりの良いほかのシードが配線できたので、配線しなかった。
#[derive(Debug)]
pub struct Passed;

impl std::fmt::Display for Passed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("配置後の見積もりがほかのシードより悪いので、配線しない")
    }
}

impl std::error::Error for Passed {}

#[cfg(test)]
mod tests {
    use super::*;

    /// `scores` のシードを走らせ、配線に進んだものを返す。`fails` は配線に失敗するシード、`poor` は使えない結果になるシード。
    fn run(scores: &[Option<f64>], keep: usize, fails: &[usize], poor: &'static [usize]) -> Vec<usize> {
        let gate = Gate::new(scores.len(), keep);
        let mut v: Vec<usize> = std::thread::scope(|s| {
            let hs: Vec<_> = scores
                .iter()
                .enumerate()
                .map(|(k, &sc)| {
                    let t = gate.ticket(k);
                    s.spawn(move || {
                        let go = t.wait(sc?);
                        if go && !fails.contains(&k) {
                            t.done(move || !poor.contains(&k));
                        }
                        go.then_some(k)
                    })
                })
                .collect();
            hs.into_iter().filter_map(|h| h.join().unwrap()).collect()
        });
        v.sort();
        v
    }

    #[test]
    fn routes_only_the_best() {
        for _ in 0..50 {
            assert_eq!(run(&[Some(5.0), Some(1.0), None, Some(3.0), Some(1.0)], 2, &[], &[]), [1, 4]);
        }
    }

    #[test]
    fn falls_back_when_all_of_the_best_fail() {
        for _ in 0..50 {
            assert_eq!(run(&[Some(5.0), Some(1.0), None, Some(3.0), Some(1.0)], 2, &[1, 4], &[]), [0, 1, 3, 4]);
            // 1 つでも通れば次へは進まない
            assert_eq!(run(&[Some(5.0), Some(1.0), Some(3.0), Some(2.0)], 2, &[1], &[]), [1, 3]);
            // 配線できても使えない結果なら、次へ進む
            assert_eq!(run(&[Some(5.0), Some(1.0), Some(3.0), Some(2.0)], 2, &[1], &[3]), [0, 1, 2, 3]);
        }
    }

    #[test]
    fn all_failed_placements_do_not_hang() {
        assert!(run(&[None, None, None], 2, &[], &[]).is_empty());
    }
}
