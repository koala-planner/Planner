use std::collections::HashSet;

use crate::domain::HTN;
use crate::search::progression::ConnectionLabel;

/// Bounds that differ by at most this much count as equal. They are stored in
/// single precision, which resolves about seven digits.
pub const EPS: f32 = 1e-5;

/// One of the two bounds of a search node.
#[derive(Clone, Copy, PartialEq)]
pub enum Bound {
    Lo,
    Hi,
}

/// A search node (Definition 11).
pub struct Node {
    /// The task network and the state, as indices into `Graph::tns` and
    /// `Graph::states`
    pub tn: u32,
    pub state: u32,
    /// Largest probability of a path from the root to this node found so far
    pub reach: f32,
    /// Lower and upper bound on the success probability achievable from here
    pub lo: f32,
    pub hi: f32,
    /// Depth at which the node was first generated
    pub depth: u32,
    pub parents: Vec<usize>,
    /// The currently best choice, as an index into `choices`
    pub best: Option<usize>,
    /// The value is known: the bounds have met, up to `EPS`
    pub solved: bool,
    /// h(tn, state), computed once when the node is generated
    pub h: f32,
    /// prog(tn, state); empty until the node is expanded
    pub choices: Vec<Choice>,
}

impl Node {
    /// f(n) = reach · (hi − lo) / (1 + h). A dead end has hi = lo, so its
    /// infinite h needs no special case: the value is 0.
    pub fn f(&self) -> f32 {
        self.reach * (self.hi - self.lo) / (1.0 + self.h)
    }

    pub fn bound(&self, x: Bound) -> f32 {
        match x {
            Bound::Lo => self.lo,
            Bound::Hi => self.hi,
        }
    }

    /// The successors under all choices. A node that several choices lead to
    /// comes once for each of them.
    pub fn successors(&self) -> impl Iterator<Item = usize> + '_ {
        let outcomes = self.choices.iter().flat_map(|choice| &choice.outcomes);
        outcomes.map(|&(successor, _)| successor)
    }
}

/// One element of prog(tn, state): a method, or an action with all its outcomes.
pub struct Choice {
    pub label: ConnectionLabel,
    /// (successor, probability)
    pub outcomes: Vec<(usize, f64)>,
}

/// The explored part of the search space, which owns all of its data.
/// Nodes refer to each other by their index in `nodes`; the root is 0.
pub struct Graph {
    pub nodes: Vec<Node>,
    /// Every task network of the nodes once, up to isomorphism
    pub tns: Vec<HTN>,
    /// Every state of the nodes once
    pub states: Vec<HashSet<u32>>,
}
