//! Duplicate detection for MaxProb AND*. Stop at each unassigned decision
//! and write the root probability as c + sum_i w_i x_i, where c is the
//! probability already at goals, w_i is the first-arrival probability at
//! decision i and x_i is its eventual success probability.

use super::configuration::MemoKey;
use super::partial_policy::{NodeKind, ReachNode, ReachView};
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

/// In a cycle of residual networks, some compound task must recur as a
/// last subtask (possibly via several methods). Order the task occurrences
/// by their longest distance to a sink, starting at the sinks. Replacing an
/// enabled task leaves all other distances unchanged. Only last subtasks
/// inherit its distance. If these edges form a DAG, a topological rank drops
/// at that distance at every decomposition. Execution removes an occurrence.
/// The same network therefore cannot recur, even under a renaming.
fn can_cycle(problem: &FONDProblem) -> bool {
    let mut graph = petgraph::graphmap::DiGraphMap::<u32, ()>::new();
    for (id, task) in problem.tasks.get_all_tasks().iter().enumerate() {
        if let Task::Compound(compound) = &*task.borrow() {
            for method in &compound.methods {
                let tn = &method.decomposition;
                for (&node, &child) in &tn.mappings {
                    if tn.get_outgoing_edges(node).is_empty() {
                        graph.add_edge(id as u32, child, ());
                    }
                }
            }
        }
    }
    petgraph::algo::toposort(&graph, None).is_err()
}

pub(super) struct Dominance {
    cyclic: bool,
    ids: HashMap<MemoKey, usize>,
    children: Vec<Vec<u32>>,
    seen: HashMap<Continuation, Vec<Prefix>>,
    unfinished: Vec<usize>,
    predecessors: Vec<Vec<usize>>,
    work: Vec<usize>,
}

impl Dominance {
    pub fn new(problem: &FONDProblem) -> Self {
        let cyclic = can_cycle(problem);
        let children = if cyclic {
            problem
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
                .collect()
        } else {
            Vec::new()
        };
        Self {
            cyclic,
            ids: HashMap::new(),
            children,
            seen: HashMap::new(),
            unfinished: Vec::new(),
            predecessors: Vec::new(),
            work: Vec::new(),
        }
    }

    fn id(&mut self, node: &ReachNode) -> usize {
        let next = self.ids.len();
        *self.ids.entry(node.key.clone()).or_insert(next)
    }

    // A fixed choice which already guarantees a goal can only improve on
    // a proposed continuation that returns to it. Prove this backwards from
    // goals. Leave cycles and paths to unresolved decisions unproved.
    fn mark_finished(&mut self, view: &ReachView<'_>) {
        let n = view.len();
        self.unfinished.clear();
        self.work.clear();
        if self.predecessors.len() < n {
            self.predecessors.resize_with(n, Vec::new);
        }
        for list in &mut self.predecessors[..n] {
            list.clear();
        }
        for (i, node) in view.iter().enumerate() {
            let pending = match node.kind {
                NodeKind::Goal => {
                    self.work.push(i);
                    0
                }
                NodeKind::Compound | NodeKind::Dead => usize::MAX,
                _ => {
                    for &(j, _) in &node.successors {
                        self.predecessors[j].push(i);
                    }
                    node.successors.len()
                }
            };
            self.unfinished.push(pending);
        }
        while let Some(i) = self.work.pop() {
            for &parent in &self.predecessors[i] {
                self.unfinished[parent] -= 1;
                if self.unfinished[parent] == 0 {
                    self.work.push(parent);
                }
            }
        }
    }

    fn continuation(
        &mut self,
        view: &ReachView<'_>,
        frontier: &[usize],
    ) -> (Continuation, Vec<usize>) {
        // A future network can only contain tasks already in the frontier
        // or introduced by decomposing them. Ignore ordering and applicability
        // to overestimate the set of configurations which can be revisited.
        let mut stack = Vec::new();
        let mut ordered = Vec::with_capacity(frontier.len());
        for &i in frontier {
            let node = view.get(i);
            ordered.push((self.id(node), i));
            if self.cyclic {
                stack.extend(node.tn.mappings.values().copied());
            }
        }
        ordered.sort_unstable();
        let (frontier, indices) = ordered.into_iter().unzip();
        let mut commitments = Vec::new();
        // On a DAG, an optimal policy's decisions attain the optimal
        // continuation value at every reachable node. A dominating prefix
        // must attain that same value at the optimal frontier values. Its
        // decisions can be completed greedily without introducing a trap.
        if !self.cyclic {
            return (
                Continuation {
                    frontier,
                    commitments,
                },
                indices,
            );
        }
        let mut possible = vec![false; self.children.len()];
        while let Some(id) = stack.pop() {
            if !std::mem::replace(&mut possible[id as usize], true) {
                stack.extend(self.children[id as usize].iter().copied());
            }
        }
        self.mark_finished(view);
        for (i, node) in view.iter().enumerate() {
            if matches!(node.kind, NodeKind::Assigned)
                && self.unfinished[i] != 0
                && node.alternatives > 1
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
            .fold(0.0, |sum, (i, _)| sum + evaluator.mass[i]);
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
    fn only_recursion_at_a_maximal_task_can_repeat_a_network() {
        // A -> A then p grows the pending suffix. Putting p before A
        // (or imposing no order) permits a return to A alone.
        for (order, can_repeat) in [(vec![(0, 1)], false), (vec![(1, 0)], true), (vec![], true)] {
            let problem = FONDProblem::new(
                vec![],
                vec![("p".into(), vec![], vec![(vec![], vec![])], vec![1.0])],
                vec![(
                    "grow".into(),
                    "a".into(),
                    vec!["a".into(), "p".into()],
                    order,
                )],
                vec!["a".into()],
                Default::default(),
                "a".into(),
            );
            assert_eq!(can_cycle(&problem), can_repeat);
        }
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
            let node = |task: &str, kind, successors| {
                let tn = Rc::new(HTN::new(
                    [0].into(),
                    vec![],
                    problem.tasks.clone(),
                    HashMap::from([(0, problem.tasks.get_id(task))]),
                ));
                ReachNode {
                    key: super::super::configuration::make_key(&tn, &Default::default()),
                    tn,
                    successors,
                    alternatives: 2,
                    ..ReachNode::dummy(kind)
                }
            };
            let reach = [
                node("root", NodeKind::Assigned, vec![(1, 1.0)]),
                node("open", NodeKind::Compound, vec![]),
            ];
            let mut seen = Dominance::new(&problem);
            let mut evaluator = Evaluator::default();
            // A decision returning to an earlier index can already be solved.
            // Both outcomes must finish, even if they share a successor.
            let mut done = [
                node("open", NodeKind::Goal, vec![]),
                node("root", NodeKind::Assigned, vec![(2, 1.0)]),
                node("open", NodeKind::Primitive, vec![(0, 0.5), (0, 0.5)]),
            ];
            seen.mark_finished(&ReachView::Full(&done));
            assert_eq!(seen.unfinished[1], 0);
            done[2].successors[0].0 = 1;
            seen.mark_finished(&ReachView::Full(&done));
            assert_ne!(seen.unfinished[1], 0);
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
