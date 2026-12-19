//! Duplicate detection for MaxProb AND*. Stop at each unassigned decision
//! and write the root probability as c + sum_i w_i x_i, where c is the
//! probability already at goals, w_i is the first-arrival probability at
//! decision i and x_i is its eventual success probability.

use super::partial_policy::{make_key, MemoKey, NodeKind, ReachNode, ReachView};
use super::probability::Evaluator;
use crate::domain::{FONDProblem, Task};
use std::collections::HashMap;

#[derive(Eq, Hash, PartialEq)]
struct Continuation {
    frontier: Vec<usize>,
    // A later decision may return to an assigned configuration. Its choice
    // is then binding, so equal frontiers alone need not admit the same x.
    commitments: Vec<(usize, Vec<(usize, u64)>)>,
}

pub(super) struct Dominance {
    ids: HashMap<MemoKey, usize>,
    children: Vec<Vec<u32>>,
    seen: HashMap<Continuation, Vec<Prefix>>,
}

impl Dominance {
    pub fn new(problem: &FONDProblem) -> Self {
        let children = problem
            .tasks
            .get_all_tasks()
            .iter()
            .map(|task| {
                let mut children = Vec::new();
                if let Task::Compound(compound) = &*task.borrow() {
                    for method in &compound.methods {
                        children.extend(method.decomposition.mappings.values().copied());
                    }
                    children.sort_unstable();
                    children.dedup();
                }
                children
            })
            .collect();
        Self {
            ids: HashMap::new(),
            children,
            seen: HashMap::new(),
        }
    }

    fn id(&mut self, node: &ReachNode) -> usize {
        let next = self.ids.len();
        *self
            .ids
            .entry(make_key(&node.tn, &node.state))
            .or_insert(next)
    }

    fn continuation(
        &mut self,
        view: &ReachView<'_>,
        frontier: &[usize],
    ) -> (Continuation, Vec<usize>) {
        // A future network can only contain tasks already in the frontier
        // or introduced by decomposing them. Ignore ordering and applicability
        // to overestimate the set of configurations which can be revisited.
        let mut possible = vec![false; self.children.len()];
        let mut stack = Vec::new();
        let mut ordered = Vec::with_capacity(frontier.len());
        for &i in frontier {
            let node = view.get(i);
            ordered.push((self.id(node), i));
            stack.extend(node.tn.mappings.values().copied());
        }
        while let Some(id) = stack.pop() {
            if !std::mem::replace(&mut possible[id as usize], true) {
                stack.extend(self.children[id as usize].iter().copied());
            }
        }
        let mut commitments = Vec::new();
        for node in view.iter() {
            if matches!(node.kind, NodeKind::Assigned)
                && node.tn.mappings.values().all(|&id| possible[id as usize])
            {
                let mut edges: Vec<_> = node
                    .successors
                    .iter()
                    .map(|&(i, p)| (self.id(view.get(i)), p.to_bits()))
                    .collect();
                edges.sort_unstable();
                commitments.push((self.id(node), edges));
            }
        }
        commitments.sort_unstable();
        ordered.sort_unstable();
        let (frontier, indices) = ordered.into_iter().unzip();
        (
            Continuation {
                frontier,
                commitments,
            },
            indices,
        )
    }

    pub fn admit(
        &mut self,
        view: &ReachView<'_>,
        frontier: &[usize],
        evaluator: &Evaluator,
        loss: f64,
    ) -> bool {
        let (key, indices) = self.continuation(view, frontier);
        let goal: f64 = view
            .iter()
            .enumerate()
            .filter(|(_, node)| matches!(node.kind, NodeKind::Goal))
            .map(|(i, _)| evaluator.mass[i])
            .sum();
        let candidate = Prefix {
            goal: goal.to_bits(),
            weights: indices
                .into_iter()
                .map(|i| evaluator.mass[i].to_bits())
                .collect(),
            loss,
        };
        let bucket = self.seen.entry(key).or_default();
        if bucket.iter().any(|known| known.dominates(&candidate)) {
            return false;
        }
        bucket.retain(|known| !candidate.dominates(known));
        bucket.push(candidate);
        true
    }
}

struct Prefix {
    goal: u64,
    weights: Vec<u64>,
    loss: f64,
}

impl Prefix {
    fn dominates(&self, other: &Self) -> bool {
        // Retain improvements in failure probability even if the computed
        // success probabilities both round to one.
        self.loss <= other.loss
            && affine_dominates(self.goal, &self.weights, other.goal, &other.weights)
    }
}

/// Dominance for the *computed* binary64 coefficients, with no quantization.
/// c_A - c_B + sum(min(0, w_A - w_B)) must be nonnegative. A signed integer
/// accumulator sums these dyadic numbers exactly, including cancellation and
/// subnormals; floating subtraction followed by summation can get its sign wrong.
fn affine_dominates(ac: u64, a: &[u64], bc: u64, b: &[u64]) -> bool {
    debug_assert_eq!(a.len(), b.len());
    if ac < bc {
        return false;
    }
    if ac == bc {
        return a.iter().zip(b).all(|(x, y)| x >= y);
    }
    // Scale by 2^1074. A finite f64 occupies at most 2098 bits, plus up to
    // 64 carry bits for a usize-sized vector. Limbs hold signed, uncarried
    // 64-bit chunks; i128 leaves ample room for all feasible vector lengths.
    let mut limbs = [0_i128; 34];
    let mut add = |bits: u64, sign: i128| {
        let exponent = ((bits >> 52) & 0x7ff) as usize;
        let mantissa = (bits & ((1_u64 << 52) - 1)) | if exponent == 0 { 0 } else { 1_u64 << 52 };
        let shift = exponent.saturating_sub(1);
        let word = shift / 64;
        let value = (mantissa as u128) << (shift % 64);
        limbs[word] += sign * (value as u64) as i128;
        limbs[word + 1] += sign * (value >> 64) as i128;
    };
    add(ac, 1);
    add(bc, -1);
    for (&x, &y) in a.iter().zip(b) {
        if x < y {
            add(x, 1);
            add(y, -1);
        }
    }
    for i in 0..33 {
        limbs[i + 1] += limbs[i] >> 64;
    }
    limbs[33] >= 0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dominance_matches_all_corners() {
        let bits = |v: u32| (v as f64 / 16.0).to_bits();
        let map = |x: u32| (x & 3, [(x >> 2) & 3, (x >> 4) & 3]);
        for (ac, a) in (0..64).map(map) {
            for (bc, b) in (0..64).map(map) {
                let expected = (0..4).all(|corner| {
                    let eval = |c: u32, w: [u32; 2]| c + w[0] * (corner & 1) + w[1] * (corner >> 1);
                    eval(ac, a) >= eval(bc, b)
                });
                assert_eq!(
                    affine_dominates(bits(ac), &a.map(bits), bits(bc), &b.map(bits)),
                    expected
                );
            }
        }
    }

    #[test]
    fn small_losses_survive_cancellation_and_rounding() {
        let half = 0.5f64.to_bits();
        let tiny = f64::from_bits(1);
        assert!(!affine_dominates(half, &[0, 0], 0, &[half, tiny.to_bits()]));
        assert!(affine_dominates(half, &[0, 1], 0, &[half, tiny.to_bits()]));
        let make = |loss| Prefix {
            goal: half,
            weights: vec![half],
            loss,
        };
        assert!(!make(tiny).dominates(&make(0.0)));
        assert!(make(0.0).dominates(&make(tiny)));
    }

    #[test]
    fn recursively_reachable_choices_are_part_of_the_key() {
        use crate::domain::HTN;
        use std::{collections::HashMap, rc::Rc};

        for recursive in [false, true] {
            let mut methods = vec![
                ("go".into(), "root".into(), vec!["open".into()], vec![]),
                ("stop".into(), "open".into(), vec![], vec![]),
            ];
            if recursive {
                methods.push(("back".into(), "open".into(), vec!["root".into()], vec![]));
            }
            let problem = FONDProblem::new(
                vec![],
                vec![],
                methods,
                vec!["root".into(), "open".into()],
                Default::default(),
                "root".into(),
            );
            let node = |task: &str, kind, successors| ReachNode {
                tn: Rc::new(HTN::new(
                    [0].into(),
                    vec![],
                    problem.tasks.clone(),
                    HashMap::from([(0, problem.tasks.get_id(task))]),
                )),
                state: Rc::default(),
                kind,
                successors,
                cost_lower: 0.0,
                prob_upper: 1.0,
                alternatives: 0,
                landmarks: vec![],
            };
            let reach = [
                node("root", NodeKind::Assigned, vec![(1, 1.0)]),
                node("open", NodeKind::Compound, vec![]),
            ];
            let mut seen = Dominance::new(&problem);
            let mut evaluator = Evaluator::default();
            // Both policies first reach "open" with probability one.
            // Only the first one binds the choice at "root" on a return.
            for (view, frontier, expected) in [
                (ReachView::Full(&reach), 1, true),
                (ReachView::Full(&reach[1..]), 0, recursive),
                (ReachView::Full(&reach), 1, false),
            ] {
                let value = evaluator.evaluate(&view);
                assert_eq!(
                    seen.admit(&view, &[frontier], &evaluator, value.failure),
                    expected
                );
            }
        }
    }
}
