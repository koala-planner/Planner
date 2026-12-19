mod domain_tests;
mod reach;
use reach::{Index, ReachBuilder};
pub(crate) mod partial_policy;

use std::collections::{BinaryHeap, HashSet};
use std::rc::Rc;
use std::time::{Duration, Instant};

use crate::domain::FONDProblem;

pub use partial_policy::TiebreakerKind;
use partial_policy::{
    compute_reach_sig, delta_nearest_f_value, make_key, EscapeScratch,
    PartialPolicyState, PolicyAssignment, PolicyLink, ReachSig, ReachView,
};

use super::progress;
use super::{
    ConnectionLabel, HeuristicType, Policy, PolicyNode, PolicyOutput,
    SearchResult, SearchStats,
};

/// Search for a strong-cyclic FOND policy under fair outcomes.
pub fn run(
    problem: &FONDProblem,
    h_type: HeuristicType,
    tiebreaker: TiebreakerKind,
) -> (SearchResult, SearchStats) {
    run_internal(problem, h_type, tiebreaker)
}

fn run_internal(
    problem: &FONDProblem,
    h_type: HeuristicType,
    tiebreaker: TiebreakerKind,
) -> (SearchResult, SearchStats) {
    let start_time = Instant::now();
    let mut builder = ReachBuilder::new(problem, h_type);
    let (init_reach, init_out_c) = builder.initial(problem);
    let init_view = ReachView::Full(&init_reach);
    let f_value = delta_nearest_f_value(&init_view, &init_out_c, 0);
    let init_sig = compute_reach_sig(&init_view, f_value, 0);
    drop(init_view);

    // Root state: no parent, so base_reach is empty; full reach lives in extension.
    let mut next_id: u64 = 0;
    let pi_i = PartialPolicyState {
        base_reach: Rc::new(Vec::new()),
        modification: None,
        extension: init_reach,
        out_c: init_out_c,
        policy_tail: None,
        f_value,
        policy_size: 0,
        tiebreaker,
        insertion_order: next_id,
    };
    next_id += 1;

    let mut open: BinaryHeap<PartialPolicyState> = BinaryHeap::new();
    let mut seen: HashSet<ReachSig> = HashSet::new();
    seen.insert(init_sig);
    open.push(pi_i);

    let mut explored = 0u32;
    let mut escape = EscapeScratch::default();

    // A closed policy must still pass the goal-reachability check.
    let mut best_closed_prob: f64 = -1.0;
    let mut best_closed_policy: Option<PartialPolicyState> = None;

    while let Some(pi) = open.pop() {
        explored += 1;

        if explored % 10_000 == 0 {
            eprintln!(
                "[AND*] explored={} | open={} | est_cost={:.1} | found_plan={} | {:.1}s",
                explored,
                open.len(),
                -pi.f_value,
                best_closed_prob >= 1.0,
                start_time.elapsed().as_secs_f64()
            );
        }

        // ── Closed policy found ────────────────────────────────────────────
        if pi.is_closed() {
            let reach = pi.reconstruct_reach();
            if escape.has_escape_routes(&ReachView::Full(&reach)) {
                best_closed_prob = 1.0;
                best_closed_policy = Some(pi);
                eprintln!(
                    "[AND*] new best closed: prob={:.6} | explored={} | {:.1}s",
                    best_closed_prob,
                    explored,
                    start_time.elapsed().as_secs_f64()
                );
                break;
            }
            continue; // improper (trapped cycle) — keep searching
        }

        // ── Reconstruct this state's full reach (clone-on-pop) ─────────────
        let reach = pi.reconstruct_reach();
        let reach_rc = Rc::new(reach);

        let index_map: Index = reach_rc
            .iter()
            .enumerate()
            .map(|(i, node)| (make_key(&node.tn, &node.state), i))
            .collect();

        // ── Expand first unresolved compound node lazily ───────────────────
        let node_idx = pi.out_c[0];
        let node_tn = reach_rc[node_idx].tn.clone();
        let node_state = reach_rc[node_idx].state.clone();

        // Algorithm 3: try ALL connectors from progress() — both compound decompositions
        // and primitive executions.  Each is a candidate assignment for the OR node at
        // out_c[0].
        let expansions = progress(node_tn.clone(), node_state.clone());
        let total_connectors = expansions.len();
        let mut last_heartbeat = Instant::now();

        for (conn_i, expansion) in expansions.iter().enumerate() {
            if last_heartbeat.elapsed() >= Duration::from_secs(2) {
                eprintln!(
                    "[AND*] explored={} | expanding {}/{} | open={} | elapsed={:.1}s",
                    explored,
                    conn_i + 1,
                    total_connectors,
                    open.len(),
                    start_time.elapsed().as_secs_f64()
                );
                last_heartbeat = Instant::now();
            }

            let mut new_out_c = pi.out_c[1..].to_vec();
            let (modified_node, extension) = builder.assign(
                &index_map, &reach_rc[node_idx], expansion, &mut new_out_c,
            );
            // View the parent reach + modified node + extension as a single
            // virtual reach for the f-value / signature / properness checks,
            // without ever materialising a full Vec<ReachNode>.
            let new_view = ReachView::Incremental {
                parent: &reach_rc,
                modified_idx: node_idx,
                modified: &modified_node,
                extension: &extension,
            };
            // ── Early deadlock detection (MinCost only) ──────────────────────
            // Extending the frontier cannot rescue an already trapped branch.
            if !escape.has_escape_routes(&new_view) {
                continue;
            }
            let new_f = delta_nearest_f_value(&new_view, &new_out_c, pi.policy_size + 1);

            // Signature f-value for deduplication.
            // MaxProb: use the VI probability (already computed as new_f).
            // MinCost (FOND): use delta_nearest directly — the reach graph topology
            // (compound node states + TN structures in compute_reach_sig) already
            // fully distinguishes reach graphs. VI is binary-valued in FOND and adds
            // no extra discrimination, and the reference implementation (Messa &
            // Pereira) uses only structural state IDs, not VI values, for signatures.
            let sig_f = new_f;
            let sig = compute_reach_sig(&new_view, sig_f, pi.policy_size + 1);
            drop(new_view);
            if !seen.contains(&sig) {
                seen.insert(sig);

                let new_link = Rc::new(PolicyLink {
                    parent: pi.policy_tail.clone(),
                    assignment: PolicyAssignment {
                        tn_snapshot: node_tn.clone(),
                        state: node_state.clone(),
                        label: expansion.connection_label.clone(),
                    },
                });
                open.push(PartialPolicyState {
                    base_reach: Rc::clone(&reach_rc), // shared, O(1)
                    modification: Some((node_idx, modified_node)),
                    extension,
                    out_c: new_out_c,
                    policy_tail: Some(new_link),
                    f_value: new_f,
                    policy_size: pi.policy_size + 1,
                    tiebreaker,
                    insertion_order: next_id,
                });
                next_id += 1;
            }
        }
        // reach_rc is dropped here; its refcount falls to zero once all
        // children created above are either popped or pruned.
    }

    // Return the best closed policy found (if any and above threshold).
    if let Some(best_pi) = best_closed_policy {
        if best_closed_prob >= 1.0 - 1e-12 {
            let mut transitions: Vec<(PolicyNode, PolicyOutput)> = vec![];
            let mut cur = best_pi.policy_tail.as_ref();
            while let Some(link) = cur {
                let a = &link.assignment;
                let state_strings: HashSet<String> = a
                    .state
                    .iter()
                    .map(|id| problem.facts.get_fact(*id).clone())
                    .collect();
                let (task, method) = match &a.label {
                    ConnectionLabel::Decomposition(t, m) => (t.clone(), m.clone()),
                    ConnectionLabel::Execution(action, _) => (action.clone(), String::new()),
                };
                transitions.push((
                    PolicyNode {
                        tn: a.tn_snapshot.clone(),
                        state: state_strings,
                    },
                    PolicyOutput { task, method },
                ));
                cur = link.parent.as_ref();
            }
            let makespan = transitions.len() as u16;
            let policy = Policy {
                transitions,
                makespan,
                success_probability: best_closed_prob,
            };
            return (
                SearchResult::Success(policy),
                make_stats(explored, start_time, Some(best_closed_prob)),
            );
        }
    }

    (
        SearchResult::NoSolution,
        make_stats(explored, start_time, None),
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
    use crate::domain::{DomainTasks, FONDProblem, Facts};
    use crate::search::{HeuristicType, SearchResult};
    use crate::domain::{CompoundTask, Method, PrimitiveAction, Task, HTN};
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
                    ("try".into(), vec![], vec![(on_success, vec![]), (vec![], vec![])], vec![0.5, 0.5]),
                    ("finish".into(), vec![won], vec![(vec![], vec![])], vec![1.0]),
                ],
                vec![
                    ("retry".into(), "top".into(), vec!["try".into(), "top".into()], vec![(0, 1)]),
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
                    ("erase".into(), vec![], vec![(vec![], vec![available.clone()])], vec![1.0]),
                    ("use".into(), vec![available.clone()], vec![(vec![], vec![])], vec![1.0]),
                ],
                vec![("both".into(), "top".into(), order.map(String::from).to_vec(), vec![])],
                vec!["top".into()],
                HashSet::from([available]),
                "top".into(),
            );
            for h in [HeuristicType::HMax, HeuristicType::HAdd, HeuristicType::HFF, HeuristicType::HLMCut] {
                let (answer, _) = run(&problem, h, TiebreakerKind::Combined);
                let SearchResult::Success(policy) = answer else {
                    panic!("use then erase must work for {order:?}");
                };
                assert!(policy.transitions.iter().any(|(_, output)| output.task == "use"));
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
        let dummy_tn = || Rc::new(HTN::new(
            std::collections::BTreeSet::new(),
            vec![],
            Rc::new(DomainTasks::new(vec![])),
            HashMap::new(),
        ));
        let reach = vec![
            ReachNode {
                tn: dummy_tn(),
                state: Rc::new(HashSet::new()),
                kind: NodeKind::Compound,
                prob_upper: 1.0,
                cost_lower: 2.0,
                successors: vec![],
                landmarks: vec![],
            },
            ReachNode {
                tn: dummy_tn(),
                state: Rc::new(HashSet::new()),
                kind: NodeKind::Compound,
                prob_upper: 1.0,
                cost_lower: 5.0,
                successors: vec![],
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
            landmarks: vec![],
        }];
        let f = super::delta_nearest_f_value(&super::ReachView::Full(&reach), &[0], 1);
        assert!((f - (-2.0)).abs() < 1e-9, "expected -2.0, got {}", f);
    }
}
