use std::cmp::Reverse;
use std::collections::hash_map::DefaultHasher;
use std::collections::HashSet;
use std::hash::{Hash, Hasher};
use std::rc::Rc;

use super::node::{Choice, Node};
use super::search::{F, HARP};
use crate::domain::{Task, HTN};
use crate::search::h_val::h_val;
use crate::search::progression::{progress, ConnectionLabel};

impl HARP<'_> {
    /// Expand(v): fills in prog(tn, state) of `v`. A successor that was
    /// generated before is reused; a new one is appended to the graph.
    pub(super) fn expand(&mut self, v: usize) {
        let node = &self.graph.nodes[v];
        let (reach, depth, state) = (node.reach, node.depth, node.state);
        let expansions = progress(
            Rc::new(self.graph.tns[node.tn as usize].clone()),
            Rc::new(self.graph.states[state as usize].clone()),
        );
        let mut choices = Vec::with_capacity(expansions.len());
        for expansion in expansions {
            let label = expansion.connection_label;
            let tn = self.tn_id(Rc::unwrap_or_clone(expansion.tn));
            let mut outcomes: Vec<(usize, f64)> = Vec::with_capacity(expansion.states.len());
            for (i, outcome) in expansion.states.into_iter().enumerate() {
                let q = self.probability(&label, i);
                if q == 0.0 {
                    continue;
                }
                // A decomposition leaves the state as it is
                let state = match label {
                    ConnectionLabel::Decomposition(_, _) => state,
                    ConnectionLabel::Execution(_, _) => self.state_id(Rc::unwrap_or_clone(outcome)),
                };
                let successor = self.node_of(tn, state, depth + 1, reach * q as f32);
                // Several outcomes of an action can lead to the same node
                match outcomes.iter_mut().find(|(n, _)| *n == successor) {
                    Some((_, p)) => *p += q,
                    None => outcomes.push((successor, q)),
                }
            }
            for &(successor, p) in outcomes.iter() {
                self.reached(successor, v, reach * p as f32);
            }
            choices.push(Choice { label, outcomes });
        }
        self.graph.nodes[v].choices = choices;
    }

    /// The probability of the `i`-th state of an expansion with this label.
    /// `progress` returns the outcomes of an action in the order of its effects.
    fn probability(&self, label: &ConnectionLabel, i: usize) -> f64 {
        match label {
            ConnectionLabel::Decomposition(_, _) => 1.0,
            ConnectionLabel::Execution(name, _) => {
                let tasks = &self.problem.tasks;
                match &*tasks.get_task(tasks.get_id(name)).borrow() {
                    Task::Primitive(action) => action.probabilities[i],
                    Task::Compound(_) => unreachable!("{} was executed", name),
                }
            }
        }
    }

    /// The index of `tn` in the graph. A task network that is not isomorphic
    /// to any of the graph is added to it.
    pub(super) fn tn_id(&mut self, tn: HTN) -> u32 {
        let mut hasher = DefaultHasher::new();
        tn.hash(&mut hasher);
        let candidates = self.tn_index.entry(hasher.finish()).or_default();
        for &id in candidates.iter() {
            if HTN::is_isomorphic(&self.graph.tns[id as usize], &tn) {
                return id;
            }
        }
        let id = self.graph.tns.len() as u32;
        candidates.push(id);
        self.graph.tns.push(tn);
        id
    }

    /// The index of `state` in the graph. A state that the graph does not
    /// have yet is added to it.
    pub(super) fn state_id(&mut self, state: HashSet<u32>) -> u32 {
        let mut facts: Vec<u32> = state.iter().copied().collect();
        facts.sort_unstable();
        let mut hasher = DefaultHasher::new();
        facts.hash(&mut hasher);
        let candidates = self.state_index.entry(hasher.finish()).or_default();
        for &id in candidates.iter() {
            if self.graph.states[id as usize] == state {
                return id;
            }
        }
        let id = self.graph.states.len() as u32;
        candidates.push(id);
        self.graph.states.push(state);
        id
    }

    /// The node of ⟨tn, state⟩: the one generated before, or else a new one
    /// with the given depth and reach. A new node enters both open lists,
    /// unless it is solved from the start.
    pub(super) fn node_of(&mut self, tn: u32, state: u32, depth: u32, reach: f32) -> usize {
        if let Some(&n) = self.node_index.get(&(tn, state)) {
            return n;
        }
        // ⟨lo, hi, solved?⟩ of a new node
        let network = &self.graph.tns[tn as usize];
        let (h, lo, hi, solved) = if network.is_empty() {
            (0.0, 1.0, 1.0, true)
        } else {
            let facts = &self.graph.states[state as usize];
            let h = h_val(network, facts, &self.relaxed, &self.bijection, &self.h_type);
            if h == f32::INFINITY {
                (h, 0.0, 0.0, true)
            } else {
                (h, 0.0, 1.0, false)
            }
        };
        let node = Node {
            tn,
            state,
            reach,
            lo,
            hi,
            depth,
            parents: vec![],
            best: None,
            solved,
            h,
            choices: vec![],
        };
        let n = self.graph.nodes.len();
        if !solved {
            self.open_f.push((F(node.f()), Reverse(n)));
            self.open_d.push(Reverse((depth, n)));
            self.n_open += 1;
        }
        self.graph.nodes.push(node);
        self.node_index.insert((tn, state), n);
        n
    }

    /// Records that `n` is reached from `parent` by a path of probability `reach`.
    fn reached(&mut self, n: usize, parent: usize, reach: f32) {
        let node = &mut self.graph.nodes[n];
        if !node.parents.contains(&parent) {
            node.parents.push(parent);
        }
        if reach > node.reach {
            node.reach = reach;
            // A larger reach is a larger f, so an open node moves up in Open_f.
            // Its old entry stays behind and is skipped when it is popped.
            if !node.solved && !self.closed.contains(&n) {
                self.open_f.push((F(node.f()), Reverse(n)));
            }
        }
    }
}
