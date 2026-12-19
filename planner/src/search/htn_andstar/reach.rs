//! Build the initial reach graph and extend it after assigning one decision.
//! A configuration is interned once within a policy, including back-edges.

use std::collections::{HashMap, HashSet, VecDeque};
use std::rc::Rc;

use super::configuration::{make_key, MemoKey};
use super::irreversible_risk::IrreversibleRisk;
use super::partial_policy::{HCache, NodeKind, ReachNode};
use crate::domain::{FONDProblem, Task, HTN};
use crate::heuristics::LandmarkCuts;
use crate::relaxation::{OutcomeDeterminizer, RelaxedComposition};
use crate::search::{
    h_val_lmcut_incremental, h_val_with_landmarks, progress, ConnectionLabel, HeuristicType,
    NodeExpansion,
};

pub(super) type Index = HashMap<MemoKey, usize>;

/// Only the new configurations belong to this child. Siblings share the
/// parent's index, which can be much larger than the extension.
struct Extension<'a> {
    parent: &'a Index,
    added: Index,
    queue: VecDeque<(MemoKey, Rc<HTN>, Rc<HashSet<u32>>)>,
}

impl<'a> Extension<'a> {
    fn new(parent: &'a Index) -> Self {
        Self {
            parent,
            added: Index::new(),
            queue: VecDeque::new(),
        }
    }

    fn intern(&mut self, tn: &Rc<HTN>, state: &Rc<HashSet<u32>>) -> usize {
        let key = make_key(tn, state);
        if let Some(&i) = self.parent.get(&key).or_else(|| self.added.get(&key)) {
            return i;
        }
        let i = self.parent.len() + self.added.len();
        self.added.insert(key.clone(), i);
        self.queue.push_back((key, tn.clone(), state.clone()));
        i
    }

    fn outcomes(&mut self, connector: &NodeExpansion, probabilistic: bool) -> Vec<(usize, f64)> {
        // Progression returns one state per effect in the original order.
        // An impossible outcome cannot introduce a decision or a dead end.
        if let (true, ConnectionLabel::Execution(name, _)) =
            (probabilistic, &connector.connection_label)
        {
            let tasks = &connector.tn.domain;
            let task = tasks.get_task(tasks.get_id(name)).borrow();
            let Task::Primitive(action) = &*task else {
                unreachable!()
            };
            debug_assert_eq!(action.probabilities.len(), connector.states.len());
            return connector
                .states
                .iter()
                .zip(&action.probabilities)
                .filter(|(_, p)| **p > 0.0)
                .map(|(state, &p)| (self.intern(&connector.tn, state), p))
                .collect();
        }
        // Decompositions are deterministic. FOND uses every outcome.
        connector
            .states
            .iter()
            .map(|state| (self.intern(&connector.tn, state), 1.0))
            .collect()
    }
}

pub(super) struct ReachBuilder {
    relaxed: RelaxedComposition,
    bijection: HashMap<u32, u32>,
    heuristic: HeuristicType,
    estimates: HCache,
    probabilistic: bool,
    risk: IrreversibleRisk,
}

impl ReachBuilder {
    pub fn new(problem: &FONDProblem, heuristic: HeuristicType, probabilistic: bool) -> Self {
        let (determinized, bijection) = OutcomeDeterminizer::from_fond_problem(problem);
        Self {
            relaxed: RelaxedComposition::new(&determinized),
            bijection,
            heuristic,
            estimates: HCache::new(),
            probabilistic,
            risk: if probabilistic {
                IrreversibleRisk::new(problem)
            } else {
                IrreversibleRisk::default()
            },
        }
    }

    pub fn initial(&mut self, problem: &FONDProblem) -> (Vec<ReachNode>, Vec<usize>) {
        let empty = Index::new();
        let mut extension = Extension::new(&empty);
        extension.intern(
            &Rc::new(problem.init_tn.clone()),
            &Rc::new(problem.initial_state.clone()),
        );
        let mut frontier = Vec::new();
        let nodes = self.expand(extension, &mut frontier, None);
        (nodes, frontier)
    }

    pub fn assign(
        &mut self,
        parent: &Index,
        node: &ReachNode,
        connector: &NodeExpansion,
        frontier: &mut Vec<usize>,
    ) -> (ReachNode, Vec<ReachNode>) {
        let mut extension = Extension::new(parent);
        let mut assigned = node.clone();
        assigned.kind = NodeKind::Assigned;
        assigned.successors = extension.outcomes(connector, self.probabilistic);

        // Only the direct successor of a decomposition may reuse its cuts.
        let warm_start = match (&self.heuristic, &connector.connection_label) {
            (HeuristicType::HLMCut, ConnectionLabel::Decomposition(_, name)) => self
                .relaxed
                .domain
                .actions
                .iter()
                .position(|a| a.name == *name)
                .map(|action| (assigned.successors[0].0, &node.landmarks, action)),
            _ => None,
        };
        let nodes = self.expand(extension, frontier, warm_start);
        (assigned, nodes)
    }

    fn expand(
        &mut self,
        mut extension: Extension<'_>,
        frontier: &mut Vec<usize>,
        warm_start: Option<(usize, &LandmarkCuts, usize)>,
    ) -> Vec<ReachNode> {
        // Queue order is allocation order. Filling a slot can only append
        // later slots, including when several outcomes share a successor.
        let mut nodes = Vec::new();
        while let Some((key, tn, state)) = extension.queue.pop_front() {
            let index = extension.parent.len() + nodes.len();
            let mut node = ReachNode {
                key: key.clone(),
                tn: tn.clone(),
                state: state.clone(),
                kind: NodeKind::Goal,
                prob_upper: 1.0,
                cost_lower: 0.0,
                successors: vec![],
                alternatives: 0,
                landmarks: vec![],
            };
            if !tn.is_empty() {
                let choices = progress(tn.clone(), state.clone());
                match choices.as_slice() {
                    [] => {
                        node.kind = NodeKind::Dead;
                        node.prob_upper = 0.0;
                    }
                    // Multiple primitives can interfere. Only force a sole primitive.
                    [only] if !only.connection_label.is_decomposition() => {
                        node.kind = NodeKind::Primitive;
                        node.successors = extension.outcomes(only, self.probabilistic);
                    }
                    _ => {
                        let (h, landmarks) = self.estimates.entry(key).or_insert_with(|| {
                            if let Some((_, cuts, action)) =
                                warm_start.filter(|&(i, _, _)| i == index)
                            {
                                h_val_lmcut_incremental(
                                    &tn,
                                    &state,
                                    &self.relaxed,
                                    &self.bijection,
                                    cuts,
                                    action,
                                )
                            } else {
                                h_val_with_landmarks(
                                    &tn,
                                    &state,
                                    &self.relaxed,
                                    &self.bijection,
                                    &self.heuristic,
                                )
                            }
                        });
                        node.kind = NodeKind::Compound;
                        node.alternatives = choices.len();
                        node.cost_lower = *h as f64;
                        node.prob_upper = if h.is_infinite() {
                            0.0
                        } else {
                            self.risk.upper(&tn, &state)
                        };
                        node.landmarks = landmarks.clone();
                        frontier.push(index);
                    }
                }
            }
            nodes.push(node);
        }
        nodes
    }
}
