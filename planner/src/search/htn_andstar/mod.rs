mod domain_tests;
mod dominance;
mod irreversible_risk;
pub(crate) mod partial_policy;
mod probability;
mod reach;

use std::collections::{BinaryHeap, HashSet};
use std::rc::Rc;
use std::time::Instant;

use super::{
    progress, ConnectionLabel, HeuristicType, Policy, PolicyNode, PolicyOutput, SearchResult,
    SearchStats,
};
use crate::domain::{FONDProblem, Task};
use dominance::Dominance;
pub use partial_policy::TiebreakerKind;
use partial_policy::{
    compute_reach_sig, delta_nearest_f_value, make_key, EscapeScratch, PartialPolicyState,
    PolicyAssignment, PolicyLink, ReachSig, ReachView,
};
use probability::{Evaluator, Value};
use reach::{Index, ReachBuilder};

/// Which unresolved configuration to assign within a partial policy.
/// This does not change the priority of policies in the outer OPEN queue.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FrontierOrder {
    #[default]
    Fifo,
    Lifo,
    MinH,
    FewestAlternatives,
}

impl std::str::FromStr for FrontierOrder {
    type Err = String;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "fifo" => Ok(Self::Fifo),
            "lifo" => Ok(Self::Lifo),
            "min-h" => Ok(Self::MinH),
            "fewest-alternatives" => Ok(Self::FewestAlternatives),
            _ => Err(format!(
                "Unknown --frontier-order '{value}'. Use fifo, lifo, min-h or fewest-alternatives."
            )),
        }
    }
}

#[derive(Clone, Copy)]
pub struct SearchOrder {
    pub tiebreaker: TiebreakerKind,
    pub frontier: FrontierOrder,
}

// Preserve FIFO for callers that only specify a policy tie break.
impl From<TiebreakerKind> for SearchOrder {
    fn from(tiebreaker: TiebreakerKind) -> Self {
        Self {
            tiebreaker,
            frontier: FrontierOrder::Fifo,
        }
    }
}

/// Search for a strong-cyclic FOND policy under fair outcomes.
pub fn run(
    problem: &FONDProblem,
    heuristic: HeuristicType,
    order: impl Into<SearchOrder>,
) -> (SearchResult, SearchStats) {
    search(
        problem,
        heuristic,
        order.into(),
        Objective::Fond {
            escape: EscapeScratch::default(),
            seen: HashSet::new(),
        },
    )
}

/// Maximise success probability. A threshold filters unacceptable answers,
/// but the first policy meeting it may still be improved.
pub fn run_maxprob(
    problem: &FONDProblem,
    heuristic: HeuristicType,
    order: impl Into<SearchOrder>,
    threshold: f64,
) -> Result<(SearchResult, SearchStats), String> {
    if !(0.0..=1.0).contains(&threshold) {
        return Err("AND* requires a threshold between 0 and 1".into());
    }
    for task in problem.tasks.get_all_tasks() {
        if let Task::Primitive(action) = &*task.borrow() {
            let p = &action.probabilities;
            if p.len() != action.effect.len().max(1)
                || p.iter().any(|x| !(0.0..=1.0).contains(x))
                || (p.iter().sum::<f64>() - 1.0).abs() > 1e-12
            {
                return Err(format!("Invalid outcome probabilities for {}", action.name));
            }
        }
    }
    Ok(search(
        problem,
        heuristic,
        order.into(),
        Objective::MaxProb {
            threshold,
            evaluator: Evaluator::default(),
            seen: std::env::var_os("KOALA_ANDSTAR_DISABLE_SEEN")
                .is_none()
                .then(|| Dominance::new(problem)),
        },
    ))
}

enum Objective {
    Fond {
        escape: EscapeScratch,
        seen: HashSet<ReachSig>,
    },
    MaxProb {
        threshold: f64,
        evaluator: Evaluator,
        seen: Option<Dominance>,
    },
}

struct Score {
    priority: f64,
    guidance: f64,
    completion: Option<Value>,
}

struct Solution {
    value: Value,
    tail: Option<Rc<PolicyLink>>,
}

impl Objective {
    /// Evaluate a child before committing its reach graph to the open list.
    /// FOND prunes any trapped branch. MaxProb only loses its probability mass.
    fn consider(
        &mut self,
        view: &ReachView<'_>,
        frontier: &[usize],
        size: usize,
        incumbent: Option<&Solution>,
    ) -> Option<Score> {
        match self {
            Self::Fond { escape, seen } => {
                if !escape.has_escape_routes(view) {
                    return None;
                }
                let f = delta_nearest_f_value(view, frontier, size);
                seen.insert(compute_reach_sig(view, f, size))
                    .then_some(Score {
                        priority: f,
                        guidance: 0.0,
                        completion: None,
                    })
            }
            Self::MaxProb {
                threshold,
                evaluator,
                seen,
            } => {
                let value = evaluator.evaluate(view);
                if !value.meets(*threshold)
                    || incumbent.is_some_and(|best| !value.improves(best.value))
                {
                    return None;
                }
                if !frontier.is_empty()
                    && seen.as_mut().is_some_and(|filter| {
                        !filter.admit(view, frontier, evaluator, value.failure)
                    })
                {
                    return None;
                }
                // Depth prevents an infinite recursive dive on an equal-bound
                // plateau. Distance only breaks ties and never prunes a policy.
                let distance = frontier
                    .iter()
                    .map(|&i| view.get(i).cost_lower)
                    .filter(|h| h.is_finite())
                    .fold(0.0, f64::max);
                let guidance = size as f64 + 100.0 * distance;
                Some(Score {
                    priority: value.success,
                    guidance,
                    completion: frontier.is_empty().then_some(value),
                })
            }
        }
    }
}

fn search(
    problem: &FONDProblem,
    heuristic: HeuristicType,
    order: SearchOrder,
    mut objective: Objective,
) -> (SearchResult, SearchStats) {
    let SearchOrder {
        tiebreaker,
        frontier: selection,
    } = order;
    let start = Instant::now();
    let probabilistic = matches!(objective, Objective::MaxProb { .. });
    let mut builder = ReachBuilder::new(problem, heuristic, probabilistic);
    let (initial, frontier) = builder.initial(problem);
    let mut incumbent = None;
    let mut open = BinaryHeap::new();
    let mut next_id = 0;
    let mut explored = 0;

    if let Some(score) = objective.consider(&ReachView::Full(&initial), &frontier, 0, None) {
        if let Some(value) = score.completion {
            incumbent = Some(Solution { value, tail: None });
        } else {
            open.push(PartialPolicyState {
                base_reach: Rc::default(),
                modification: None,
                extension: initial,
                out_c: frontier,
                policy_tail: None,
                f_value: score.priority,
                guidance: score.guidance,
                policy_size: 0,
                tiebreaker,
                insertion_order: next_id,
            });
        }
    }

    while let Some(pi) = open.pop() {
        if let Some(best) = &incumbent {
            // Two values may both round to 1.0 but have different tiny losses.
            if pi.f_value < best.value.success
                || best.value.failure == 0.0
                || (pi.f_value == best.value.success && pi.f_value < 1.0)
            {
                break;
            }
        }
        explored += 1;
        if explored % 10_000 == 0 {
            eprintln!(
                "[AND*] explored={explored} open={} priority={} elapsed={:.1}s",
                open.len(),
                pi.f_value,
                start.elapsed().as_secs_f64(),
            );
        }
        if pi.is_closed() {
            // FOND orders closed policies by size. MaxProb records closed
            // children immediately so they can bound the rest of the search.
            incumbent = Some(Solution {
                value: Value {
                    success: 1.0,
                    failure: 0.0,
                },
                tail: pi.policy_tail,
            });
            break;
        }
        let parent = Rc::new(pi.reconstruct_reach());
        let index: Index = parent
            .iter()
            .enumerate()
            .map(|(i, node)| (make_key(&node.tn, &node.state), i))
            .collect();
        let selected = selection.select(&pi.out_c, &parent);
        let node = &parent[selected];
        for connector in progress(node.tn.clone(), node.state.clone()) {
            let mut frontier = pi
                .out_c
                .iter()
                .copied()
                .filter(|&i| i != selected)
                .collect();
            let (assigned, extension) = builder.assign(&index, node, &connector, &mut frontier);
            let view = ReachView::Incremental {
                parent: &parent,
                modified_idx: selected,
                modified: &assigned,
                extension: &extension,
            };
            let size = pi.policy_size + 1;
            let Some(score) = objective.consider(&view, &frontier, size, incumbent.as_ref()) else {
                continue;
            };
            let tail = Some(Rc::new(PolicyLink {
                parent: pi.policy_tail.clone(),
                assignment: PolicyAssignment {
                    tn_snapshot: node.tn.clone(),
                    state: node.state.clone(),
                    label: connector.connection_label,
                },
            }));
            if let Some(value) = score.completion {
                incumbent = Some(Solution { value, tail });
                if value.failure == 0.0 {
                    break;
                }
                continue;
            }
            next_id += 1;
            open.push(PartialPolicyState {
                base_reach: parent.clone(),
                modification: Some((selected, assigned)),
                extension,
                out_c: frontier,
                policy_tail: tail,
                f_value: score.priority,
                guidance: score.guidance,
                policy_size: size,
                tiebreaker,
                insertion_order: next_id,
            });
        }
    }

    let Some(solution) = incumbent else {
        return (SearchResult::NoSolution, make_stats(explored, start, None));
    };
    let success_probability = solution.value.success;
    let mut transitions = Vec::new();
    let mut current = solution.tail.as_ref();
    while let Some(link) = current {
        let a = &link.assignment;
        let state = a
            .state
            .iter()
            .map(|&id| problem.facts.get_fact(id).clone())
            .collect();
        let (task, method) = match &a.label {
            ConnectionLabel::Decomposition(t, m) => (t.clone(), m.clone()),
            ConnectionLabel::Execution(action, _) => (action.clone(), String::new()),
        };
        transitions.push((
            PolicyNode {
                tn: a.tn_snapshot.clone(),
                state,
            },
            PolicyOutput { task, method },
        ));
        current = link.parent.as_ref();
    }
    let policy = Policy {
        makespan: transitions.len() as u16,
        transitions,
        success_probability,
    };
    (
        SearchResult::Success(policy),
        make_stats(explored, start, Some(success_probability)),
    )
}

fn make_stats(explored: u32, start_time: Instant, prob: Option<f64>) -> SearchStats {
    SearchStats {
        max_depth: 0,
        search_nodes: explored,
        explored_nodes: explored,
        seach_time: start_time.elapsed(),
        success_probability: prob,
    }
}

// ── Unit tests ──────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::run;
    use super::TiebreakerKind;
    use crate::domain::{CompoundTask, Method, PrimitiveAction, Task, HTN};
    use crate::domain::{DomainTasks, FONDProblem, Facts};
    use crate::search::{HeuristicType, SearchResult};
    use std::collections::{BTreeSet, HashMap, HashSet};
    use std::rc::Rc;

    #[test]
    fn retry_must_have_a_route_to_the_goal() {
        // Repeating a task allocates fresh network IDs. A failed attempt
        // must return to the original decision, even after that renaming.
        for can_win in [false, true] {
            let won = "won".to_string();
            let on_success = if can_win { vec![won.clone()] } else { vec![] };
            let problem = FONDProblem::new(
                vec![won.clone()],
                vec![
                    (
                        "try".into(),
                        vec![],
                        vec![(on_success, vec![]), (vec![], vec![])],
                        vec![0.5, 0.5],
                    ),
                    (
                        "finish".into(),
                        vec![won],
                        vec![(vec![], vec![])],
                        vec![1.0],
                    ),
                ],
                vec![
                    (
                        "retry".into(),
                        "top".into(),
                        vec!["try".into(), "top".into()],
                        vec![(0, 1)],
                    ),
                    ("stop".into(), "top".into(), vec!["finish".into()], vec![]),
                ],
                vec!["top".into()],
                HashSet::new(),
                "top".into(),
            );
            let root = Rc::new(problem.init_tn.clone());
            let renamed = Rc::new(HTN::relabel_nodes(&root, 100));
            let key = |tn| super::make_key(tn, &problem.initial_state);
            assert!(key(&root) == key(&renamed));

            let (answer, _) = run(&problem, HeuristicType::HMax, TiebreakerKind::Combined);
            assert_eq!(matches!(answer, SearchResult::Success(_)), can_win);
        }
    }

    #[test]
    fn unordered_primitives_can_require_the_second_action_first() {
        // Both are initially applicable, but erase disables use.
        for order in [["erase", "use"], ["use", "erase"]] {
            let available = "available".to_string();
            let problem = FONDProblem::new(
                vec![available.clone()],
                vec![
                    (
                        "erase".into(),
                        vec![],
                        vec![(vec![], vec![available.clone()])],
                        vec![1.0],
                    ),
                    (
                        "use".into(),
                        vec![available.clone()],
                        vec![(vec![], vec![])],
                        vec![1.0],
                    ),
                ],
                vec![(
                    "both".into(),
                    "top".into(),
                    order.map(String::from).to_vec(),
                    vec![],
                )],
                vec!["top".into()],
                HashSet::from([available]),
                "top".into(),
            );
            for h in [
                HeuristicType::HMax,
                HeuristicType::HAdd,
                HeuristicType::HFF,
                HeuristicType::HLMCut,
            ] {
                let (answer, _) = run(&problem, h, TiebreakerKind::Combined);
                let SearchResult::Success(policy) = answer else {
                    panic!("use then erase must work for {order:?}");
                };
                assert!(policy
                    .transitions
                    .iter()
                    .any(|(_, output)| output.task == "use"));
            }
        }
    }

    #[test]
    fn deterministic_single_action() {
        let a = Task::Primitive(PrimitiveAction::new(
            "a".to_string(),
            1,
            HashSet::new(),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let domain = Rc::new(DomainTasks::new(vec![a]));
        let tn = HTN::new(
            BTreeSet::from([1]),
            vec![],
            domain.clone(),
            HashMap::from([(1, 0)]),
        );
        let mut problem = FONDProblem {
            facts: Facts::new(vec!["f0".to_string()]),
            tasks: domain,
            initial_state: HashSet::new(),
            init_tn: tn,
        };
        problem.collapse_tn();
        let (result, _) = run(&problem, HeuristicType::HAdd, TiebreakerKind::Combined);
        match result {
            SearchResult::Success(policy) => assert!(
                (policy.success_probability - 1.0).abs() < 1e-9,
                "Expected 1.0, got {}",
                policy.success_probability
            ),
            SearchResult::NoSolution => panic!("Expected success for deterministic action"),
        }
    }

    #[test]
    fn two_deterministic_actions() {
        // Two sequential deterministic actions; strong plan always exists.
        let a1 = Task::Primitive(PrimitiveAction::new(
            "a1".to_string(),
            1,
            HashSet::new(),
            vec![HashSet::from([0])],
            vec![HashSet::new()],
        ));
        let a2 = Task::Primitive(PrimitiveAction::new(
            "a2".to_string(),
            1,
            HashSet::from([0]),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let domain = Rc::new(DomainTasks::new(vec![a1, a2]));
        let tn = HTN::new(
            BTreeSet::from([1, 2]),
            vec![(1, 2)],
            domain.clone(),
            HashMap::from([(1, 0), (2, 1)]),
        );
        let mut problem = FONDProblem {
            facts: Facts::new(vec!["f0".to_string()]),
            tasks: domain,
            initial_state: HashSet::new(),
            init_tn: tn,
        };
        problem.collapse_tn();
        let (result, _) = run(&problem, HeuristicType::HAdd, TiebreakerKind::Combined);
        match result {
            SearchResult::Success(policy) => assert!(
                (policy.success_probability - 1.0).abs() < 1e-9,
                "Expected 1.0, got {}",
                policy.success_probability
            ),
            SearchResult::NoSolution => panic!("Expected strong plan for deterministic sequence"),
        }
    }

    #[test]
    fn nd_action_no_retry_no_strong_plan() {
        // ND action: adds f0 OR nothing. Gate requires f0. No retry → NoSolution.
        let a1 = Task::Primitive(PrimitiveAction::new(
            "a1".to_string(),
            1,
            HashSet::new(),
            vec![HashSet::from([0]), HashSet::new()],
            vec![HashSet::new(), HashSet::new()],
        ));
        let gate = Task::Primitive(PrimitiveAction::new(
            "gate".to_string(),
            1,
            HashSet::from([0]),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let domain = Rc::new(DomainTasks::new(vec![a1, gate]));
        let tn = HTN::new(
            BTreeSet::from([1, 2]),
            vec![(1, 2)],
            domain.clone(),
            HashMap::from([(1, 0), (2, 1)]),
        );
        let mut problem = FONDProblem {
            facts: Facts::new(vec!["f0".to_string()]),
            tasks: domain,
            initial_state: HashSet::new(),
            init_tn: tn,
        };
        problem.collapse_tn();
        let (result, _) = run(&problem, HeuristicType::HAdd, TiebreakerKind::Combined);
        // Without a retry mechanism, the bad outcome has no recovery → no strong plan.
        assert!(
            matches!(result, SearchResult::NoSolution),
            "Expected NoSolution: no retry mechanism in this flat HTN"
        );
    }

    #[test]
    fn method_choice_deterministic_finds_strong_plan() {
        // Compound task t decomposed by two deterministic methods (m1, m2).
        // AND* must find a strong plan using either method.
        let a1 = Task::Primitive(PrimitiveAction::new(
            "a1".to_string(),
            1,
            HashSet::new(),
            vec![HashSet::from([0])],
            vec![HashSet::new()],
        ));
        let a2 = Task::Primitive(PrimitiveAction::new(
            "a2".to_string(),
            1,
            HashSet::new(),
            vec![HashSet::from([0])],
            vec![HashSet::new()],
        ));
        let a_gate = Task::Primitive(PrimitiveAction::new(
            "a_gate".to_string(),
            1,
            HashSet::from([0]),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let t = Task::Compound(CompoundTask {
            name: "t".to_string(),
            methods: vec![],
        });
        let domain = Rc::new(DomainTasks::new(vec![a1, a2, a_gate, t]));

        let m1 = Method::new(
            "m1".to_string(),
            HTN::new(
                BTreeSet::from([1, 2]),
                vec![(1, 2)],
                domain.clone(),
                HashMap::from([(1, 0), (2, 2)]),
            ),
        );
        let m2 = Method::new(
            "m2".to_string(),
            HTN::new(
                BTreeSet::from([1, 2]),
                vec![(1, 2)],
                domain.clone(),
                HashMap::from([(1, 1), (2, 2)]),
            ),
        );
        let domain = domain.add_methods(vec![(3, m1), (3, m2)]);

        let tn = HTN::new(
            BTreeSet::from([1]),
            vec![],
            domain.clone(),
            HashMap::from([(1, 3)]),
        );
        let mut problem = FONDProblem {
            facts: Facts::new(vec!["f_done".to_string()]),
            tasks: domain,
            initial_state: HashSet::new(),
            init_tn: tn,
        };
        problem.collapse_tn();

        let (result, _) = run(&problem, HeuristicType::HAdd, TiebreakerKind::Combined);
        match result {
            SearchResult::Success(policy) => assert!(
                (policy.success_probability - 1.0).abs() < 1e-9,
                "Expected strong plan (prob=1.0), got {}",
                policy.success_probability
            ),
            SearchResult::NoSolution => panic!("Expected strong plan for deterministic methods"),
        }
    }

    // ── delta_nearest_f_value unit tests ────────────────────────────────────

    #[test]
    fn delta_nearest_closed_policy_cost() {
        // Closed policy (out_c empty) with 3 assignments → f = -(3) = -3
        let f = super::delta_nearest_f_value(&super::ReachView::Full(&[]), &[], 3);
        assert!((f - (-3.0)).abs() < 1e-9, "expected -3.0, got {}", f);
    }

    #[test]
    fn delta_nearest_two_frontier_nodes() {
        // out_c = [0, 1], cost_lower = [2.0, 5.0], policy_size = 3
        // count = 5, h_vals = [5.0, 2.0] desc
        // delta = max(5+0, 2+1) = 5
        // min_out_c_h = 2.0, min_h_term = 1, lb = max(5, 5+1) = 6  → f = -6.0
        use super::partial_policy::{NodeKind, ReachNode};
        let dummy_tn = || {
            Rc::new(HTN::new(
                std::collections::BTreeSet::new(),
                vec![],
                Rc::new(DomainTasks::new(vec![])),
                HashMap::new(),
            ))
        };
        let reach = vec![
            ReachNode {
                tn: dummy_tn(),
                state: Rc::new(HashSet::new()),
                kind: NodeKind::Compound,
                prob_upper: 1.0,
                cost_lower: 2.0,
                successors: vec![],
                alternatives: 0,
                landmarks: vec![],
            },
            ReachNode {
                tn: dummy_tn(),
                state: Rc::new(HashSet::new()),
                kind: NodeKind::Compound,
                prob_upper: 1.0,
                cost_lower: 5.0,
                successors: vec![],
                alternatives: 0,
                landmarks: vec![],
            },
        ];
        let f = super::delta_nearest_f_value(&super::ReachView::Full(&reach), &[0, 1], 3);
        assert!((f - (-6.0)).abs() < 1e-9, "expected -6.0, got {}", f);
    }

    #[test]
    fn delta_nearest_infinity_cost_lower() {
        // INFINITY cost_lower is filtered from h_vals; count = policy_size + out_c = 2
        // No finite h → delta = NEG_INFINITY → lb = count = 2  → f = -2.0
        use super::partial_policy::{NodeKind, ReachNode};
        let reach = vec![ReachNode {
            tn: Rc::new(HTN::new(
                std::collections::BTreeSet::new(),
                vec![],
                Rc::new(DomainTasks::new(vec![])),
                HashMap::new(),
            )),
            state: Rc::new(HashSet::new()),
            kind: NodeKind::Compound,
            prob_upper: 0.0,
            cost_lower: f64::INFINITY,
            successors: vec![],
            alternatives: 0,
            landmarks: vec![],
        }];
        let f = super::delta_nearest_f_value(&super::ReachView::Full(&reach), &[0], 1);
        assert!((f - (-2.0)).abs() < 1e-9, "expected -2.0, got {}", f);
    }
}
