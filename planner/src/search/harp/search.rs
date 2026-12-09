use std::cmp::{Ordering, Reverse};
use std::collections::{BinaryHeap, HashMap, HashSet};

use super::node::Graph;
use crate::domain::FONDProblem;
use crate::relaxation::RelaxedComposition;
use crate::search::{HeuristicType, Policy};

pub struct Params {
    /// λ: the success probability that a policy has to reach
    pub threshold: f32,
    /// b_max: the number of iterations of the main loop
    pub budget: u64,
    /// Every k-th iteration probes from the depth-ordered list
    pub k: u32,
    /// d_max: the number of steps of a probe
    pub d_max: u32,
}

pub enum Answer {
    /// A policy whose value reaches the threshold
    Yes(Policy),
    /// No policy reaches the threshold
    No,
    /// The budget ran out: the best policy found so far, whose value is the
    /// lower bound, and the upper bound
    Unknown(Policy, f32),
}

pub struct Search<'a> {
    pub(super) problem: &'a FONDProblem,
    pub(super) graph: Graph,
    /// Duplicate detection: hash of (tn, state) -> the nodes with that hash
    pub(super) index: HashMap<u64, Vec<usize>>,
    /// Largest f first, then oldest
    pub(super) open_f: BinaryHeap<(F, Reverse<usize>)>,
    /// Smallest depth first, then oldest
    pub(super) open_d: BinaryHeap<Reverse<(u32, usize)>>,
    pub(super) closed: HashSet<usize>,
    /// Number of nodes that are generated, not closed and not solved
    pub(super) n_open: usize,
    // The heuristic
    pub(super) relaxed: RelaxedComposition,
    pub(super) bijection: HashMap<u32, u32>,
    pub(super) h_type: HeuristicType,
}

/// An f-value with a total order, so that it can be the key of a heap.
#[derive(PartialEq)]
pub(super) struct F(pub(super) f64);

impl Eq for F {}

impl Ord for F {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.total_cmp(&other.0)
    }
}

impl PartialOrd for F {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
