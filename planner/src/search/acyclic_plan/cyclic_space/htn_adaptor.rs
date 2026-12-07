use std::{
    collections::{HashMap, HashSet},
    rc::Rc,
};

use crate::{
    domain_description::FONDProblem,
    heuristics::*,
    search::{
        acyclic_plan::cyclic_space::cfc_rev::{cfc_rev, INode, NodeType},
        progression::{progress, ConnectionLabel},
        HeuristicType,
    },
    task_network::HTN,
};

use crate::relaxation::OutcomeDeterminizer;
use crate::relaxation::RelaxedComposition;

use super::*;
enum CFCNode {
    /// Decision point: choose one decomposition or one action to fire.
    Or {
        tn: Rc<HTN>,
        state: Rc<HashSet<u32>>,
    },
    /// A committed action firing: all outcomes must be handled.
    And {
        tn: Rc<HTN>,
        outcomes: Vec<Rc<HashSet<u32>>>,
    },
}

impl PartialEq for CFCNode {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (CFCNode::Or { tn: t1, state: s1 }, CFCNode::Or { tn: t2, state: s2 }) => {
                HTN::is_isomorphic(t1, t2) && **s1 == **s2
            }
            (
                CFCNode::And {
                    tn: t1,
                    outcomes: o1,
                },
                CFCNode::And {
                    tn: t2,
                    outcomes: o2,
                },
            ) => {
                HTN::is_isomorphic(t1, t2)
                    && o1.len() == o2.len()
                    && o1.iter().all(|a| o2.iter().any(|b| **a == **b))
            }
            _ => false,
        }
    }
}

impl Eq for CFCNode {}
fn succ(node: &CFCNode) -> Vec<(INode<CFCNode>, f32)> {
    match node {
        // Expanding a decision node: decompositions yield OR children,
        // executions yield AND children (even when deterministic).
        CFCNode::Or { tn, state } => progress(tn.clone(), state.clone())
            .into_iter()
            .map(|exp| match exp.connection_label {
                ConnectionLabel::Decomposition(_, _) => {
                    let state = exp
                        .states
                        .into_iter()
                        .next()
                        .expect("decomposition carries exactly one state");
                    (
                        INode {
                            state: CFCNode::Or { tn: exp.tn, state },
                            n_type: NodeType::OR,
                        },
                        0.0,
                    )
                }
                ConnectionLabel::Execution(_, cost) => (
                    INode {
                        state: CFCNode::And {
                            tn: exp.tn,
                            outcomes: exp.states,
                        },
                        n_type: NodeType::AND,
                    },
                    cost as f32,
                ),
            })
            .collect(),

        // Expanding an AND node: one OR child per cached outcome.
        // No call to `progress` needed here.
        CFCNode::And { tn, outcomes } => outcomes
            .iter()
            .map(|s| {
                (
                    INode {
                        state: CFCNode::Or {
                            tn: tn.clone(),
                            state: s.clone(),
                        },
                        n_type: NodeType::OR,
                    },
                    0.0,
                )
            })
            .collect(),
    }
}

pub fn h_val(
    tn: &HTN,
    state: &HashSet<u32>,
    encoder: &RelaxedComposition,
    bijection: &HashMap<u32, u32>,
    h_type: &HeuristicType,
) -> f32 {
    let occurances = tn.count_tasks_with_frequency();
    let task_ids = occurances
        .iter()
        .map(|(task, _)| *bijection.get(task).unwrap())
        .collect();
    let relaxed_state = encoder.compute_relaxed_state(&task_ids, state);
    let goal_state = encoder.compute_goal_state(&task_ids);
    let mut val = match h_type {
        HeuristicType::HFF => h_ff(&encoder.domain, &relaxed_state, &goal_state),
        HeuristicType::HAdd => h_add(&encoder.domain, &relaxed_state, &goal_state),
        HeuristicType::HMax => h_max(&encoder.domain, &relaxed_state, &goal_state),
        HeuristicType::HLMCut => h_lmcut(&encoder.domain, &relaxed_state, &goal_state),
    };

    // Compensate for the repetition of tasks
    for (_, count) in occurances {
        if count > 1 {
            val += (count - 1) as f32
        }
    }
    val
}

pub fn find_strong_sol(problem: &FONDProblem, h_type: HeuristicType) -> f32 {
    let (outcome_det, bijection) = OutcomeDeterminizer::from_fond_problem(&problem);
    let relaxed = RelaxedComposition::new(&outcome_det);

    cfc_rev(
        INode {
            state: CFCNode::Or {
                tn: Rc::new(problem.init_tn.clone()),
                state: Rc::new(problem.initial_state.clone()),
            },
            n_type: NodeType::OR,
        },
        succ,
        |x| match x {
            CFCNode::Or { tn, state } => h_val(tn, state, &relaxed, &bijection, &h_type),
            CFCNode::And { tn, outcomes } => outcomes
                .iter()
                .map(|s| h_val(tn, s, &relaxed, &bijection, &h_type))
                .fold(0.0, f32::max),
        },
        |x| match x {
            CFCNode::Or { tn, .. } => tn.is_goal(),
            // AND nodes are never terminal themselves; their outcome
            // children are checked instead.
            CFCNode::And { .. } => false,
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        domain_description::DomainTasks,
        task_network::{CompoundTask, Method, PrimitiveAction, Task},
    };
    use std::collections::{BTreeSet, HashMap};

    fn is_terminal(node: &CFCNode) -> bool {
        match node {
            CFCNode::Or { tn, .. } => tn.is_goal(),
            CFCNode::And { .. } => false,
        }
    }

    /// Decompositions must yield OR children with cost 0,
    /// regardless of how many methods there are.
    #[test]
    fn decomposition_yields_or_children_test() {
        let p1 = Task::Primitive(PrimitiveAction::new(
            "p1".to_string(),
            1,
            HashSet::new(),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let p2 = Task::Primitive(PrimitiveAction::new(
            "p2".to_string(),
            1,
            HashSet::new(),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let t1 = Task::Compound(CompoundTask::new("t1".to_string(), vec![]));
        let domain = Rc::new(DomainTasks::new(vec![p1, p2, t1]));
        let m1 = Method::new(
            "m1".to_string(),
            HTN::new(
                BTreeSet::from([1]),
                vec![],
                domain.clone(),
                HashMap::from([(1, domain.get_id("p1"))]),
            ),
        );
        let m2 = Method::new(
            "m2".to_string(),
            HTN::new(
                BTreeSet::from([1]),
                vec![],
                domain.clone(),
                HashMap::from([(1, domain.get_id("p2"))]),
            ),
        );
        let id = domain.get_id("t1");
        let domain = domain.add_methods(vec![(id, m1), (id, m2)]);
        let tn = HTN::new(
            BTreeSet::from([1]),
            vec![],
            domain.clone(),
            HashMap::from([(1, domain.get_id("t1"))]),
        );

        let node = CFCNode::Or {
            tn: Rc::new(tn),
            state: Rc::new(HashSet::new()),
        };
        let children = succ(&node);

        assert_eq!(children.len(), 2);
        for (child, cost) in children.iter() {
            assert!(matches!(child.n_type, NodeType::OR));
            assert!(matches!(child.state, CFCNode::Or { .. }));
            assert_eq!(*cost, 0.0);
        }
    }

    /// A non-deterministic execution must yield exactly one AND child
    /// carrying the action cost, and expanding that AND child must
    /// yield one OR node per outcome, each at cost 0.
    #[test]
    fn execution_yields_and_node_then_outcomes_test() {
        // Two outcomes: add {1} del {0}, or add {2} del {0}
        let a = Task::Primitive(PrimitiveAction::new(
            "a".to_string(),
            3,
            HashSet::from([0]),
            vec![HashSet::from([1]), HashSet::from([2])],
            vec![HashSet::from([0]), HashSet::from([0])],
        ));
        let domain = Rc::new(DomainTasks::new(vec![a]));
        let tn = HTN::new(
            BTreeSet::from([1]),
            vec![],
            domain.clone(),
            HashMap::from([(1, domain.get_id("a"))]),
        );

        let node = CFCNode::Or {
            tn: Rc::new(tn),
            state: Rc::new(HashSet::from([0])),
        };
        let children = succ(&node);

        // One applicable action, so exactly one AND child
        assert_eq!(children.len(), 1);
        let (and_child, cost) = &children[0];
        assert!(matches!(and_child.n_type, NodeType::AND));
        assert_eq!(*cost, 3.0);

        // Expanding the AND node unpacks the cached outcomes
        let grandchildren = succ(&and_child.state);
        assert_eq!(grandchildren.len(), 2);
        let mut seen = vec![];
        for (gc, gc_cost) in grandchildren.iter() {
            assert!(matches!(gc.n_type, NodeType::OR));
            assert_eq!(*gc_cost, 0.0);
            if let CFCNode::Or { tn, state } = &gc.state {
                assert!(tn.is_goal());
                seen.push(state.as_ref().clone());
            }
        }
        assert!(seen.contains(&HashSet::from([1])));
        assert!(seen.contains(&HashSet::from([2])));
    }

    /// End-to-end strong solution. Action a1 (cost 1) has two outcomes,
    /// producing fact 1 or fact 2. The follow-up abstract task t has two
    /// methods, one applicable only after outcome 1 (via b, cost 1) and
    /// one only after outcome 2 (via c, cost 1). A strong plan must fire
    /// a1, then pick the matching method in each branch. CFC_REV* sums
    /// the two branches under the AND node, so the expected value is
    /// 1 + (1 + 1) = 3.
    #[test]
    fn strong_solution_over_nondeterministic_outcomes_test() {
        let a1 = Task::Primitive(PrimitiveAction::new(
            "a1".to_string(),
            1,
            HashSet::from([0]),
            vec![HashSet::from([1]), HashSet::from([2])],
            vec![HashSet::new(), HashSet::new()],
        ));
        let b = Task::Primitive(PrimitiveAction::new(
            "b".to_string(),
            1,
            HashSet::from([1]),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let c = Task::Primitive(PrimitiveAction::new(
            "c".to_string(),
            1,
            HashSet::from([2]),
            vec![HashSet::new()],
            vec![HashSet::new()],
        ));
        let t = Task::Compound(CompoundTask::new("t".to_string(), vec![]));
        let domain = Rc::new(DomainTasks::new(vec![a1, b, c, t]));
        let m_b = Method::new(
            "m_b".to_string(),
            HTN::new(
                BTreeSet::from([1]),
                vec![],
                domain.clone(),
                HashMap::from([(1, domain.get_id("b"))]),
            ),
        );
        let m_c = Method::new(
            "m_c".to_string(),
            HTN::new(
                BTreeSet::from([1]),
                vec![],
                domain.clone(),
                HashMap::from([(1, domain.get_id("c"))]),
            ),
        );
        let id = domain.get_id("t");
        let domain = domain.add_methods(vec![(id, m_b), (id, m_c)]);
        let tn = HTN::new(
            BTreeSet::from([1, 2]),
            vec![(1, 2)],
            domain.clone(),
            HashMap::from([(1, domain.get_id("a1")), (2, domain.get_id("t"))]),
        );

        let result = cfc_rev(
            INode {
                state: CFCNode::Or {
                    tn: Rc::new(tn),
                    state: Rc::new(HashSet::from([0])),
                },
                n_type: NodeType::OR,
            },
            succ,
            |_| 0.0,
            is_terminal,
        );

        assert_eq!(result, 3.0);
    }

    /// Two applicable primitive actions in the same state must produce two
    /// distinct AND children under the OR node, each carrying its own action
    /// cost and caching its own outcomes. Expanding each AND child must then
    /// yield exactly its cached outcomes as OR nodes at cost 0.
    #[test]
    fn multiple_applicable_actions_build_correct_graph() {
        // a1: cost 2, non-deterministic with two outcomes, add {1} or add {2}
        let a1 = Task::Primitive(PrimitiveAction::new(
            "a1".to_string(),
            2,
            HashSet::from([0]),
            vec![HashSet::from([1]), HashSet::from([2])],
            vec![HashSet::new(), HashSet::new()],
        ));
        // a2: cost 5, deterministic, add {3}
        let a2 = Task::Primitive(PrimitiveAction::new(
            "a2".to_string(),
            5,
            HashSet::from([0]),
            vec![HashSet::from([3])],
            vec![HashSet::new()],
        ));
        let domain = Rc::new(DomainTasks::new(vec![a1, a2]));

        // Both tasks unconstrained, so both actions are applicable at once.
        let tn = HTN::new(
            BTreeSet::from([1, 2]),
            vec![],
            domain.clone(),
            HashMap::from([(1, domain.get_id("a1")), (2, domain.get_id("a2"))]),
        );

        let root = CFCNode::Or {
            tn: Rc::new(tn),
            state: Rc::new(HashSet::from([0])),
        };
        let children = succ(&root);

        // One AND child per applicable action, nothing merged, nothing bundled.
        assert_eq!(children.len(), 2);
        assert!(children
            .iter()
            .all(|(c, _)| matches!(c.n_type, NodeType::AND)));
        assert!(children
            .iter()
            .all(|(c, _)| matches!(c.state, CFCNode::And { .. })));

        // Costs identify which child belongs to which action. Even the
        // deterministic a2 must come out as an AND node, since node type
        // follows the expansion kind, not the outcome count.
        let (and_a1, cost_a1) = children
            .iter()
            .find(|(_, cost)| *cost == 2.0)
            .expect("no AND child with a1's cost");
        let (and_a2, cost_a2) = children
            .iter()
            .find(|(_, cost)| *cost == 5.0)
            .expect("no AND child with a2's cost");
        assert_eq!(*cost_a1, 2.0);
        assert_eq!(*cost_a2, 5.0);

        // Each AND child caches exactly its own action's outcomes.
        if let CFCNode::And { outcomes, .. } = &and_a1.state {
            assert_eq!(outcomes.len(), 2);
        } else {
            panic!("a1 child is not an And variant");
        }
        if let CFCNode::And { outcomes, .. } = &and_a2.state {
            assert_eq!(outcomes.len(), 1);
        } else {
            panic!("a2 child is not an And variant");
        }

        // Expanding a1's AND child unpacks its two outcomes as OR nodes
        // at cost 0, with the states kept separate per outcome.
        let a1_grandchildren = succ(&and_a1.state);
        assert_eq!(a1_grandchildren.len(), 2);
        let mut a1_states = vec![];
        for (gc, cost) in a1_grandchildren.iter() {
            assert!(matches!(gc.n_type, NodeType::OR));
            assert_eq!(*cost, 0.0);
            if let CFCNode::Or { state, .. } = &gc.state {
                a1_states.push(state.as_ref().clone());
            } else {
                panic!("a1 outcome is not an Or variant");
            }
        }
        assert!(a1_states.contains(&HashSet::from([0, 1])));
        assert!(a1_states.contains(&HashSet::from([0, 2])));

        // Same for a2's single deterministic outcome.
        let a2_grandchildren = succ(&and_a2.state);
        assert_eq!(a2_grandchildren.len(), 1);
        let (gc, cost) = &a2_grandchildren[0];
        assert!(matches!(gc.n_type, NodeType::OR));
        assert_eq!(*cost, 0.0);
        if let CFCNode::Or { state, .. } = &gc.state {
            assert_eq!(state.as_ref().clone(), HashSet::from([0, 3]));
        } else {
            panic!("a2 outcome is not an Or variant");
        }
    }
}
