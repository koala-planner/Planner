use std::{collections::HashSet, rc::Rc};

use crate::domain::HTN;
use crate::search::progression::ConnectionLabel;

/// A search node (Definition 11).
pub struct Node {
    pub tn: Rc<HTN>,
    pub state: Rc<HashSet<u32>>,
    /// Largest probability of a path from the root to this node found so far
    pub reach: f64,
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

/// One element of prog(tn, state): a method, or an action with all its outcomes.
pub struct Choice {
    pub label: ConnectionLabel,
    /// (successor, probability)
    pub outcomes: Vec<(usize, f64)>,
}

/// The explored part of the search space.
/// Nodes refer to each other by their index in `nodes`; the root is 0.
pub struct Graph {
    pub nodes: Vec<Node>,
}
