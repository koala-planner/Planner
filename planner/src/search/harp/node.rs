use std::collections::HashSet;

use crate::domain::HTN;
use crate::search::progression::ConnectionLabel;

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
    /// The value is known exactly, and `lo == hi`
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
