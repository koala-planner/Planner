use std::collections::HashMap;

use nalgebra::{DMatrix, DVector};

use super::node::Graph;

/// One of the two bounds of a search node.
#[derive(Clone, Copy, PartialEq)]
pub enum Bound {
    Lo,
    Hi,
}

/// A choice replaces the current one only if it is better by more than this.
/// The values are computed in floating point, so without a margin two equally
/// good choices could replace each other forever.
const MARGIN: f64 = 1e-9;

impl Graph {
    /// PolicyIteration(C, x), Algorithm 4: computes the bound `x` of the
    /// strongly connected component `c` and stores it in its nodes. The
    /// successors outside of `c` keep their bounds.
    ///
    /// Returns a best choice for each node of `c`, in the order of `c`, as an
    /// index into the `choices` of the node; `None` for a node without choices.
    pub fn policy_iteration(&mut self, c: &[usize], x: Bound) -> Vec<Option<usize>> {
        // Where each node of the component is in `c`
        let position: HashMap<usize, usize> = c.iter().enumerate().map(|(i, &n)| (n, i)).collect();
        // V(n') of a successor outside the component (Lines 4-5)
        let outside = |n: usize| match x {
            Bound::Lo => self.nodes[n].lo as f64,
            Bound::Hi => self.nodes[n].hi as f64,
        };
        // Lines 1-3
        let mut pi: Vec<Option<usize>> = c
            .iter()
            .map(|&n| {
                let node = &self.nodes[n];
                node.best.or(if node.choices.is_empty() {
                    None
                } else {
                    Some(0)
                })
            })
            .collect();
        // V(n) of the nodes of the component, in the order of `c`
        let mut v = vec![0.0; c.len()];
        loop {
            // Lines 7-10: the nodes from which π reaches a positive value
            let mut live = vec![false; c.len()];
            let mut grown = true;
            while grown {
                grown = false;
                for (i, &n) in c.iter().enumerate() {
                    let Some(e) = pi[i] else { continue };
                    if live[i] {
                        continue;
                    }
                    live[i] =
                        self.nodes[n].choices[e].outcomes.iter().any(|&(s, _)| {
                            match position.get(&s) {
                                Some(&j) => live[j],
                                None => outside(s) > 0.0,
                            }
                        });
                    grown |= live[i];
                }
            }

            // Lines 11-14: V is 0 on the other nodes. On the live ones it is
            // the solution of a · V = b, which has a row for each of them:
            // V(n) − Σ Pr(n' | n, π(n)) · V(n') over the live n' is equal to
            // Σ Pr(n' | n, π(n)) · V(n') over the n' outside.
            let mut row = vec![0; c.len()];
            let mut rows = 0;
            for i in 0..c.len() {
                if live[i] {
                    row[i] = rows;
                    rows += 1;
                }
            }
            v.fill(0.0);
            if rows > 0 {
                let mut a = DMatrix::<f64>::identity(rows, rows);
                let mut b = DVector::<f64>::zeros(rows);
                for (i, &n) in c.iter().enumerate() {
                    if !live[i] {
                        continue;
                    }
                    for &(s, p) in &self.nodes[n].choices[pi[i].unwrap()].outcomes {
                        match position.get(&s) {
                            Some(&j) if live[j] => a[(row[i], row[j])] -= p,
                            Some(_) => {}
                            None => b[row[i]] += p * outside(s),
                        }
                    }
                }
                // Every live node leaves the live ones with a positive
                // probability, so the solution is unique
                let solution = a
                    .lu()
                    .solve(&b)
                    .expect("the equations of the live nodes are regular");
                for i in 0..c.len() {
                    if live[i] {
                        v[i] = solution[row[i]];
                    }
                }
            }

            // Lines 15-19: switch to the choices that are strictly better
            let mut switched = false;
            for (i, &n) in c.iter().enumerate() {
                let mut best = v[i];
                for (e, choice) in self.nodes[n].choices.iter().enumerate() {
                    let q: f64 = choice
                        .outcomes
                        .iter()
                        .map(|&(s, p)| match position.get(&s) {
                            Some(&j) => p * v[j],
                            None => p * outside(s),
                        })
                        .sum();
                    if q > best + MARGIN {
                        pi[i] = Some(e);
                        best = q;
                        switched = true;
                    }
                }
            }
            if !switched {
                break;
            }
        }
        // Line 21. The bounds are stored in single precision.
        for (i, &n) in c.iter().enumerate() {
            let value = v[i].clamp(0.0, 1.0) as f32;
            match x {
                Bound::Lo => self.nodes[n].lo = value,
                Bound::Hi => self.nodes[n].hi = value,
            }
        }
        pi
    }
}
