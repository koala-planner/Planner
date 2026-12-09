use std::cmp::{Ordering, Reverse};
use std::collections::{BinaryHeap, HashMap, HashSet, VecDeque};
use std::rc::Rc;
use std::time::Instant;

use super::node::{Graph, EPS};
use crate::domain::FONDProblem;
use crate::relaxation::{OutcomeDeterminizer, RelaxedComposition};
use crate::search::progression::ConnectionLabel;
use crate::search::{HeuristicType, Policy, PolicyNode, PolicyOutput, SearchStats};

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

impl Default for HARPParams {
    fn default() -> HARPParams {
        HARPParams {
            threshold: 1.0,
            budget: u64::MAX,
            k: 2,
            d_max: 100,
        }
    }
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

/// Decides whether `problem` has a policy whose value reaches the threshold
/// (Algorithm 1).
pub fn run(
    problem: &FONDProblem,
    h_type: HeuristicType,
    params: &HARPParams,
) -> (HARPResult, SearchStats) {
    let start = Instant::now();
    let mut harp = HARP::new(problem, h_type);
    let result = harp.search(params);
    let nodes = &harp.graph.nodes;
    let stats = SearchStats {
        max_depth: nodes.iter().map(|node| node.depth).max().unwrap() as u16,
        search_nodes: nodes.len() as u32,
        explored_nodes: harp.closed.len() as u32,
        seach_time: start.elapsed(),
        success_probability: Some(nodes[0].lo as f64),
    };
    (result, stats)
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

    /// The main loop (Algorithm 1, lines 4-12).
    fn search(&mut self, params: &HARPParams) -> HARPResult {
        let mut b = 0;
        loop {
            // Lines 9-10. They come first, so that they are also tested
            // before the first iteration: a root that is solved when it is
            // generated never enters the open lists.
            let (lo, hi) = (self.graph.nodes[0].lo, self.graph.nodes[0].hi);
            if lo >= params.threshold - EPS {
                return HARPResult::Yes(self.extract_policy());
            }
            if hi < params.threshold - EPS {
                return HARPResult::No;
            }
            // Lines 4 and 12
            if self.n_open == 0 {
                return HARPResult::No;
            }
            // Line 5
            if b >= params.budget {
                return HARPResult::Unknown(self.extract_policy(), hi);
            }
            // Lines 6-8. A node is open, so each list has one to pop.
            if b % params.k as u64 == 0 {
                let n = self.pop_d().unwrap();
                self.rollout(n, params.d_max);
            } else {
                let n = self.pop_f().unwrap();
                self.rollout(n, 1);
            }
            b += 1;
        }
    }

    /// ExtractPolicy(n0): follows the best choices from the root. The policy
    /// has an entry for every node that it reaches and that has a best
    /// choice, and its value is the lower bound of the root.
    fn extract_policy(&self) -> Policy {
        let mut transitions = vec![];
        let mut makespan = 0;
        let mut reached = HashSet::from([0]);
        let mut queue = VecDeque::from([0]);
        while let Some(n) = queue.pop_front() {
            let node = &self.graph.nodes[n];
            let Some(best) = node.best else { continue };
            let choice = &node.choices[best];
            let facts = &self.graph.states[node.state as usize];
            let input = PolicyNode {
                tn: Rc::new(self.graph.tns[node.tn as usize].clone()),
                state: facts
                    .iter()
                    .map(|&fact| self.problem.facts.get_fact(fact).clone())
                    .collect(),
            };
            let output = match &choice.label {
                ConnectionLabel::Decomposition(task, method) => PolicyOutput {
                    task: task.clone(),
                    method: method.clone(),
                },
                ConnectionLabel::Execution(action, _) => PolicyOutput {
                    task: action.clone(),
                    method: "ε".to_string(),
                },
            };
            transitions.push((input, output));
            makespan = makespan.max(node.depth);
            for &(successor, _) in &choice.outcomes {
                if reached.insert(successor) {
                    queue.push_back(successor);
                }
            }
        }
        Policy {
            transitions,
            makespan: makespan as u16,
            success_probability: self.graph.nodes[0].lo as f64,
        }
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
