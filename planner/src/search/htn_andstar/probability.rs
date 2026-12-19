//! MaxProb evaluation of a single partial AND* policy.
//!
//! The chosen connectors form a Markov chain. Stop at goals, dead ends and
//! unassigned decisions. The root value is the mass reaching goals plus the
//! first-arrival mass at each decision times its optimistic continuation value.
//! A closed component with no exit contributes zero to this least fixed point.

use petgraph::algo::kosaraju_scc;
use petgraph::graph::{DiGraph, NodeIndex};

use super::partial_policy::{NodeKind, ReachNode, ReachView};

#[derive(Clone, Copy, Debug)]
pub(super) struct Value {
    pub success: f64,
    // Keep failure mass separately. A positive loss can be too small to
    // change the floating-point representation of 1 - loss.
    pub failure: f64,
}

impl Value {
    pub fn meets(self, threshold: f64) -> bool {
        self.success >= threshold && (threshold < 1.0 || self.failure == 0.0)
    }

    pub fn improves(self, other: Self) -> bool {
        self.success > other.success
            || (self.success == 1.0 && other.success == 1.0 && self.failure < other.failure)
    }
}

fn transient(node: &ReachNode) -> bool {
    matches!(node.kind, NodeKind::Assigned | NodeKind::Primitive)
}

/// Reuse the workspace across siblings. Only cyclic components require
/// quadratic storage, bounded by the largest component encountered.
#[derive(Default)]
pub(super) struct Evaluator {
    pub(super) mass: Vec<f64>,
    local: Vec<usize>,
    matrix: Vec<f64>,
    exits: Vec<f64>,
}

impl Evaluator {
    pub fn evaluate(&mut self, view: &ReachView<'_>) -> Value {
        let n = view.len();
        self.mass.clear();
        self.mass.resize(n, 0.0);
        self.mass[0] = 1.0;
        let mut failure = 0.0;
        let mut certain = true;

        // Reach construction often already put the nodes in topological order.
        if view.iter().enumerate().all(|(i, node)| {
            node.successors
                .iter()
                .all(|&(j, _)| j > i || !transient(view.get(j)))
        }) {
            for (i, node) in view.iter().enumerate() {
                for &(j, p) in &node.successors {
                    self.mass[j] += self.mass[i] * p;
                }
            }
        } else {
            let mut graph = DiGraph::<(), ()>::with_capacity(n, n);
            for _ in 0..n {
                graph.add_node(());
            }
            for (i, node) in view.iter().enumerate() {
                for &(j, _) in &node.successors {
                    if transient(view.get(j)) {
                        graph.add_edge(NodeIndex::new(i), NodeIndex::new(j), ());
                    }
                }
            }
            self.local.clear();
            self.local.resize(n, usize::MAX);
            // Kosaraju returns sink components first. We propagate probability
            // from the root, so all incoming mass must arrive before a solve.
            for component in kosaraju_scc(&graph).into_iter().rev() {
                if !transient(view.get(component[0].index())) {
                    continue;
                }
                if !self.distribute(view, &component) {
                    certain = false;
                    failure += component.iter().map(|i| self.mass[i.index()]).sum::<f64>();
                }
            }
        }

        // The builder follows only positive-probability edges. Every stored
        // node is reachable, even if its incoming mass underflows here.
        let mut success = 0.0;
        for (node, &mass) in view.iter().zip(&self.mass) {
            match node.kind {
                NodeKind::Goal => success += mass,
                NodeKind::Compound => {
                    success += mass * node.prob_upper;
                    failure += mass * (1.0 - node.prob_upper);
                    certain &= node.prob_upper == 1.0;
                }
                NodeKind::Dead => {
                    failure += mass;
                    certain = false;
                }
                _ => {}
            }
        }
        if certain {
            Value {
                success: 1.0,
                failure: 0.0,
            }
        } else {
            Value {
                success: success.min(1.0),
                failure: failure.max(f64::from_bits(1)),
            }
        }
    }

    /// Distribute a component's incoming probability over its exits. Return
    /// false if it has no escape. Sum outgoing weights explicitly throughout:
    /// computing 1 - P(retry) loses precision when exiting is very unlikely.
    fn distribute(&mut self, view: &ReachView<'_>, nodes: &[NodeIndex]) -> bool {
        let n = nodes.len();
        if n == 1 {
            let i = nodes[0].index();
            let edges = &view.get(i).successors;
            let exit: f64 = edges
                .iter()
                .filter(|&&(j, _)| j != i)
                .map(|&(_, p)| p)
                .sum();
            if exit == 0.0 {
                return false;
            }
            for &(j, p) in edges {
                if j != i {
                    self.mass[j] += self.mass[i] * (p / exit);
                }
            }
            return true;
        }

        for (k, i) in nodes.iter().enumerate() {
            self.local[i.index()] = k;
        }
        self.matrix.clear();
        self.matrix.resize(n * n, 0.0);
        self.exits.clear();
        self.exits.resize(n, 0.0);
        let a = &mut self.matrix;
        for (i, node) in nodes.iter().enumerate() {
            for &(dest, p) in &view.get(node.index()).successors {
                let j = self.local[dest];
                if j == usize::MAX {
                    self.exits[i] += p;
                } else {
                    a[i * n + j] += p;
                }
            }
        }
        let open = self.exits.iter().any(|&p| p > 0.0);
        if open {
            // Eliminate k. Transfer incoming mass to later states and fold
            // paths through k into their transition probabilities. Store the
            // fraction exiting via k below the diagonal for the reverse pass.
            for k in 0..n {
                let escape = self.exits[k] + a[k * n + k + 1..(k + 1) * n].iter().sum::<f64>();
                debug_assert!(escape > 0.0);
                let source = nodes[k].index();
                for j in k + 1..n {
                    let fraction = a[k * n + j] / escape;
                    self.mass[nodes[j].index()] += self.mass[source] * fraction;
                    for i in k + 1..n {
                        if i != j {
                            a[i * n + j] += a[i * n + k] * fraction;
                        }
                    }
                }
                let exit_fraction = self.exits[k] / escape;
                self.mass[source] *= exit_fraction;
                for i in k + 1..n {
                    a[i * n + k] *= exit_fraction;
                    self.exits[i] += a[i * n + k];
                }
            }
            // Split the escaping mass between original exits and detours
            // through earlier states. All factors are probabilities, so even
            // a retry with an enormous expected visit count stays bounded.
            for k in (0..n).rev() {
                let exit = self.exits[k];
                if exit == 0.0 {
                    continue;
                }
                let source = nodes[k].index();
                for j in 0..k {
                    self.mass[nodes[j].index()] += self.mass[source] * (a[k * n + j] / exit);
                }
                for &(dest, p) in &view.get(source).successors {
                    if self.local[dest] == usize::MAX {
                        self.mass[dest] += self.mass[source] * (p / exit);
                    }
                }
            }
        }
        for node in nodes {
            self.local[node.index()] = usize::MAX;
        }
        open
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::{DomainTasks, HTN};
    use crate::search::htn_andstar::partial_policy::PartialPolicyState;
    use std::rc::Rc;
    use NodeKind::*;

    fn node(kind: NodeKind, successors: Vec<(usize, f64)>) -> ReachNode {
        let domain = Rc::new(DomainTasks::new(vec![]));
        ReachNode {
            tn: Rc::new(HTN::new(
                Default::default(),
                vec![],
                domain,
                Default::default(),
            )),
            state: Rc::default(),
            kind,
            successors,
            prob_upper: 1.0,
            cost_lower: 0.0,
            alternatives: 0,
            landmarks: vec![],
        }
    }

    #[test]
    fn exit_ratio_is_independent_of_retry_count() {
        let mut evaluator = Evaluator::default();
        for n in 1..=12 {
            for exit in [0.2, 1e-8, 1e-12, 1e-16] {
                let mut nodes = vec![];
                for i in 0..n {
                    let stay = if i == n / 2 { 1.0 - exit } else { 1.0 };
                    let mut edges = vec![((i + 1) % n, 0.25 * stay), ((i + 2) % n, 0.75 * stay)];
                    if i == n / 2 {
                        edges.extend([(n, exit * 0.3), (n + 1, exit * 0.7)]);
                    }
                    nodes.push(node(Primitive, edges));
                }
                nodes.extend([node(Goal, vec![]), node(Dead, vec![])]);
                let value = evaluator.evaluate(&ReachView::Full(&nodes));
                assert!(
                    (value.success - 0.3).abs() < 1e-13,
                    "n={n}, exit={exit}: {value:?}"
                );
                assert!((value.failure - 0.7).abs() < 1e-13);
            }
        }
    }

    #[test]
    fn probability_trapped_in_a_closed_class_is_lost() {
        let nodes = [
            node(Assigned, vec![(1, 0.4), (3, 0.6)]),
            node(Primitive, vec![(2, 1.0)]),
            node(Assigned, vec![(1, 0.9), (4, 0.03), (3, 0.07)]),
            node(Assigned, vec![(3, 1.0)]),
            node(Goal, vec![]),
        ];
        let value = Evaluator::default().evaluate(&ReachView::Full(&nodes));
        assert!((value.success - 0.12).abs() < 1e-13);
        assert!((value.failure - 0.88).abs() < 1e-13);
    }

    #[test]
    fn small_chains_match_independent_bellman_iteration() {
        let mut evaluator = Evaluator::default();
        // Vary both retry targets and exit locations. A 1/4 chance of
        // absorption at each step keeps the reference iteration well conditioned.
        for code in 0..256 {
            let mut nodes = vec![];
            for i in 0..4 {
                let next = (code >> (2 * i)) & 3;
                nodes.push(node(
                    Assigned,
                    vec![(next, 0.5), ((i + 1) % 4, 0.25), (4 + i % 3, 0.25)],
                ));
            }
            nodes.extend([
                node(Goal, vec![]),
                node(Dead, vec![]),
                node(Compound, vec![]),
            ]);
            nodes[6].prob_upper = 0.75;
            let view = ReachView::Full(&nodes);
            let expected = PartialPolicyState::compute_f_by_vi(&view);
            let value = evaluator.evaluate(&view);
            assert!(
                (value.success - expected).abs() < 1e-10,
                "chain {code}: {value:?}"
            );
            assert!((value.success + value.failure - 1.0).abs() < 1e-13);
        }
    }
}
