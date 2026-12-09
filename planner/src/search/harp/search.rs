use std::cmp::{Ordering, Reverse};
use std::collections::{BinaryHeap, HashMap, HashSet};

use super::node::Graph;
use crate::domain::FONDProblem;
use crate::relaxation::{OutcomeDeterminizer, RelaxedComposition};
use crate::search::{HeuristicType, Policy};

pub struct HARPParams {
    /// λ: the success probability that a policy has to reach
    pub threshold: f32,
    /// b_max: the number of iterations of the main loop
    pub budget: u64,
    /// Every k-th iteration probes from the depth-ordered list
    pub k: u32,
    /// d_max: the number of steps of a probe
    pub d_max: u32,
}

pub enum HARPResult {
    /// A policy whose value reaches the threshold
    Yes(Policy),
    /// No policy reaches the threshold
    No,
    /// The budget ran out: the best policy found so far, whose value is the
    /// lower bound, and the upper bound
    Unknown(Policy, f32),
}

pub struct HARP<'a> {
    pub(super) problem: &'a FONDProblem,
    pub(super) graph: Graph,
    /// Hash of a task network -> the task networks of the graph with that hash
    pub(super) tn_index: HashMap<u64, Vec<u32>>,
    /// Hash of a state -> the states of the graph with that hash
    pub(super) state_index: HashMap<u64, Vec<u32>>,
    /// (tn, state) -> the node of that pair
    pub(super) node_index: HashMap<(u32, u32), usize>,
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

impl<'a> HARP<'a> {
    /// The search with only the root generated (Algorithm 1, lines 1-3).
    pub fn new(problem: &'a FONDProblem, h_type: HeuristicType) -> HARP<'a> {
        let (outcome_det, bijection) = OutcomeDeterminizer::from_fond_problem(problem);
        let relaxed = RelaxedComposition::new(&outcome_det);
        let mut harp = HARP {
            problem,
            graph: Graph {
                nodes: vec![],
                tns: vec![],
                states: vec![],
            },
            tn_index: HashMap::new(),
            state_index: HashMap::new(),
            node_index: HashMap::new(),
            open_f: BinaryHeap::new(),
            open_d: BinaryHeap::new(),
            closed: HashSet::new(),
            n_open: 0,
            relaxed,
            bijection,
            h_type,
        };
        let tn = harp.tn_id(problem.init_tn.clone());
        let state = harp.state_id(problem.initial_state.clone());
        harp.node_of(tn, state, 0, 1.0);
        harp
    }
}

/// An f-value with a total order, so that it can be the key of a heap.
#[derive(PartialEq)]
pub(super) struct F(pub(super) f32);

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
