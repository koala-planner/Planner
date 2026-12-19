#![allow(dead_code, unused_must_use)]
use crate::domain::ClassicalDomain;
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone)]
pub struct GraphPlan<'a> {
    /// fact_placed[fact_id] = layer at which the fact was first placed (u32::MAX = unplaced).
    pub fact_placed: Vec<u32>,
    pub depth: u32,
    domain: &'a ClassicalDomain,
    layer_to_actions: HashMap<u32, Vec<usize>>,
    layer_to_facts: HashMap<u32, Vec<u32>>,
    pub(crate) effect_to_actions: Vec<Vec<usize>>, // fact_id -> actions that produce it
    pub(crate) action_layer: Vec<u32>,             // action_idx -> layer (u32::MAX = unplaced)
}

impl<'a> GraphPlan<'a> {
    /// Record the first layer of each fact and action in the relaxed graph.
    /// Facts have even layers and actions have odd layers. Return None if
    /// a goal cannot be reached.
    pub fn build_graph(
        domain: &'a ClassicalDomain,
        state: &HashSet<u32>,
        goal: &HashSet<u32>,
    ) -> Option<GraphPlan<'a>> {
        let n_actions = domain.actions.len();
        let n_facts = domain.facts.count() as usize;

        // Per-action and per-fact placement layers (u32::MAX = unplaced)
        let mut fact_placed: Vec<u32> = vec![u32::MAX; n_facts];

        let fact_to_actions = &domain.fact_to_actions;
        let mut precond_remaining: Vec<u32> = domain.precond_counts.clone();

        let mut layer_to_actions: HashMap<u32, Vec<usize>> = HashMap::new();
        let mut layer_to_facts: HashMap<u32, Vec<u32>> = HashMap::new();
        let mut effect_to_actions: Vec<Vec<usize>> = vec![vec![]; n_facts];
        let mut action_layer = vec![u32::MAX; n_actions];

        // Seed with initial state facts at layer 0
        let mut facts = Vec::with_capacity(state.len());
        for &f in state.iter() {
            let fi = f as usize;
            if fi < n_facts && fact_placed[fi] == u32::MAX {
                fact_placed[fi] = 0;
                layer_to_facts.entry(0).or_default().push(f);
                facts.push(f);
            }
        }

        // Count goals not yet satisfied by the initial state
        let mut remaining_goals: usize = goal
            .iter()
            .filter(|&&f| (f as usize) >= n_facts || fact_placed[f as usize] == u32::MAX)
            .count();

        // No fact will trigger an action with no preconditions. Put these
        // actions in layer 1 alongside those enabled by the initial facts.
        let mut ready = domain.no_precondition_actions.clone();
        let mut depth = 0;
        while remaining_goals > 0 {
            for fact in facts.drain(..) {
                for &idx in &fact_to_actions[fact as usize] {
                    precond_remaining[idx] -= 1;
                    if precond_remaining[idx] == 0 {
                        ready.push(idx);
                    }
                }
            }
            if ready.is_empty() {
                return None;
            }

            // Finish the layer so FF can choose among all its achievers.
            depth += 2;
            for idx in ready.drain(..) {
                action_layer[idx] = depth - 1;
                layer_to_actions.entry(depth - 1).or_default().push(idx);
                let Some(outcome) = domain.actions[idx].effect.first() else {
                    continue;
                };
                for &effect in outcome.add.iter().flatten() {
                    let ei = effect as usize;
                    if ei >= n_facts {
                        continue;
                    }
                    effect_to_actions[ei].push(idx);
                    if fact_placed[ei] == u32::MAX {
                        fact_placed[ei] = depth;
                        layer_to_facts.entry(depth).or_default().push(effect);
                        facts.push(effect);
                        if goal.contains(&effect) {
                            remaining_goals -= 1;
                        }
                    }
                }
            }
        }

        Some(GraphPlan {
            fact_placed,
            depth,
            domain,
            layer_to_actions,
            layer_to_facts,
            effect_to_actions,
            action_layer,
        })
    }

    // computes the goals that are satisfied in each layer
    pub fn compute_goal_indices(&self, goal: &HashSet<u32>) -> HashMap<u32, HashSet<u32>> {
        let mut mapping: HashMap<u32, HashSet<u32>> = HashMap::new();
        let n = self.fact_placed.len();
        for &g in goal.iter() {
            let gi = g as usize;
            if gi < n {
                let layer = self.fact_placed[gi];
                if layer != u32::MAX {
                    mapping.entry(layer).or_default().insert(g);
                }
            }
        }
        mapping
    }

    pub fn get_action_layer(&self, index: u32) -> HashSet<usize> {
        if index % 2 == 0 {
            panic!("actions are odd layers")
        }
        self.layer_to_actions
            .get(&index)
            .map(|v| v.iter().cloned().collect())
            .unwrap_or_default()
    }

    pub fn get_fact_layer(&self, index: u32) -> HashSet<u32> {
        if index % 2 == 1 {
            panic!("facts are even layer")
        }
        self.layer_to_facts
            .get(&index)
            .map(|v| v.iter().cloned().collect())
            .unwrap_or_default()
    }
}

impl<'a> std::fmt::Display for GraphPlan<'a> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> Result<(), std::fmt::Error> {
        write!(f, "digraph G {{\n\trankdir=\"LR\"\n");
        for layer in 0..self.depth {
            if layer % 2 == 0 {
                let ids = self.get_fact_layer(layer);
                let facts: Vec<&String> =
                    ids.iter().map(|x| self.domain.facts.get_fact(*x)).collect();
                write!(f, "\tsubgraph cluster{} {{\n\t\tlabel=\"layer{}\"\n\t\tstyle=filled;\n\t\tcolor=lightgrey;\n", layer, layer);
                for (id, fact) in ids.iter().zip(facts.iter()) {
                    write!(f, "\t\t{} [label=\"{}\",shape=box]\n", id, fact);
                }
            } else {
                let ids = self.get_action_layer(layer);
                let actions: Vec<&String> =
                    ids.iter().map(|x| &self.domain.actions[*x].name).collect();
                write!(
                    f,
                    "\tsubgraph cluster{} {{\n\t\tlabel=\"layer{}\"\n",
                    layer, layer
                );
                for (id, action) in ids.iter().zip(actions.iter()) {
                    write!(f, "\t\t{} [label=\"{}\",shape=box]\n", id, action);
                }
            }
            write!(f, "\t}}\n");
        }
        write!(f, "}}\n");
        Ok(())
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::{domain::Facts, domain::PrimitiveAction};

    pub fn generate_domain() -> ClassicalDomain {
        let p1 = PrimitiveAction::new(
            "p1".to_string(),
            1,
            HashSet::from([0]),
            vec![HashSet::from([1])],
            vec![HashSet::from([3])],
        );
        let p2 = PrimitiveAction::new(
            "p2".to_string(),
            1,
            HashSet::from([1]),
            vec![HashSet::from([2])],
            vec![HashSet::new()],
        );
        let p3 = PrimitiveAction::new(
            "p3".to_string(),
            1,
            HashSet::from([1]),
            vec![HashSet::from([3])],
            vec![HashSet::new()],
        );
        let p4 = PrimitiveAction::new(
            "p4".to_string(),
            1,
            HashSet::from([1, 2, 3]),
            vec![HashSet::from([4])],
            vec![HashSet::new()],
        );
        let facts = Facts::new(vec![
            "0".to_owned(),
            "1".to_owned(),
            "2".to_owned(),
            "3".to_owned(),
            "4".to_owned(),
        ]);
        let actions = vec![p1, p2, p3, p4];
        ClassicalDomain::new(facts, actions)
    }

    #[test]
    pub fn graph_correctness_test() {
        let domain = generate_domain();
        let graphplan =
            GraphPlan::build_graph(&domain, &HashSet::from([0]), &HashSet::from([4])).unwrap();

        // Action layers (action_layer Vec)
        assert_eq!(graphplan.action_layer[0], 1);
        assert_eq!(graphplan.action_layer[1], 3);
        assert_eq!(graphplan.action_layer[2], 3);
        assert_eq!(graphplan.action_layer[3], 5);

        // Fact layers (fact_placed Vec)
        assert_eq!(graphplan.fact_placed[0], 0);
        assert_eq!(graphplan.fact_placed[1], 2);
        assert_eq!(graphplan.fact_placed[2], 4);
        assert_eq!(graphplan.fact_placed[3], 4);
        assert_eq!(graphplan.fact_placed[4], 6);

        assert_eq!(graphplan.depth, 6);
        assert_eq!(graphplan.get_action_layer(1), HashSet::from([0]));
        assert_eq!(graphplan.get_action_layer(3), HashSet::from([1, 2]));
        assert_eq!(graphplan.get_action_layer(5), HashSet::from([3]));
    }

    #[test]
    pub fn termination_test() {
        let mut domain = generate_domain();
        domain.actions[3].effect = vec![];
        let graphplan = GraphPlan::build_graph(&domain, &HashSet::from([0]), &HashSet::from([4]));
        assert_eq!(graphplan.is_none(), true);
    }

    #[test]
    fn empty_preconditions_start_a_chain_from_an_empty_state() {
        let seed = PrimitiveAction::new(
            "seed".into(),
            1,
            HashSet::new(),
            vec![HashSet::from([0])],
            vec![HashSet::new()],
        );
        let finish = PrimitiveAction::new(
            "finish".into(),
            1,
            HashSet::from([0]),
            vec![HashSet::from([1])],
            vec![HashSet::new()],
        );
        let domain = ClassicalDomain::new(
            Facts::new(vec!["ready".into(), "done".into()]),
            vec![seed, finish],
        );
        let state = HashSet::new();
        for (goal, expected) in [(HashSet::from([0]), 1.0), (HashSet::from([1]), 2.0)] {
            assert_eq!(crate::heuristics::h_max(&domain, &state, &goal), expected);
            assert_eq!(crate::heuristics::h_ff(&domain, &state, &goal), expected);
        }

        let goal = HashSet::from([1]);
        let graph = GraphPlan::build_graph(&domain, &state, &goal).unwrap();
        assert_eq!(graph.get_action_layer(1), HashSet::from([0]));
        assert_eq!(graph.get_fact_layer(2), HashSet::from([0]));
        assert_eq!(graph.get_action_layer(3), HashSet::from([1]));
        assert_eq!(graph.get_fact_layer(4), HashSet::from([1]));
        let solved = GraphPlan::build_graph(&domain, &goal, &goal).unwrap();
        assert_eq!(solved.depth, 0);
        assert!(solved.get_action_layer(1).is_empty());
    }

    #[test]
    fn empty_preconditions_and_initial_facts_enable_the_same_layer() {
        let action = |name: &str, pre, add| {
            PrimitiveAction::new(name.into(), 1, pre, vec![add], vec![HashSet::new()])
        };
        let domain = ClassicalDomain::new(
            Facts::new(vec!["start".into(), "left".into(), "right".into()]),
            vec![
                action("both", HashSet::from([0]), HashSet::from([1, 2])),
                action("left", HashSet::new(), HashSet::from([1])),
                action("right", HashSet::new(), HashSet::from([2])),
            ],
        );
        let state = HashSet::from([0]);
        let goal = HashSet::from([1, 2]);
        let graph = GraphPlan::build_graph(&domain, &state, &goal).unwrap();
        assert_eq!(graph.get_action_layer(1), HashSet::from([0, 1, 2]));
        assert_eq!(crate::heuristics::h_ff(&domain, &state, &goal), 1.0);
        assert_eq!(crate::heuristics::h_ff(&domain, &HashSet::new(), &goal), 2.0);
        assert_eq!(crate::heuristics::h_max(&domain, &HashSet::new(), &goal), 1.0);
    }

    #[test]
    fn final_layer_includes_all_achievers() {
        // From fact 0, produce 1 before 2. The two separate achievers fire
        // first. The joint achiever has the lowest index at the same layer.
        let action = |name: &str, pre, add| {
            PrimitiveAction::new(
                name.into(),
                1,
                HashSet::from([pre]),
                vec![add],
                vec![HashSet::new()],
            )
        };
        let domain = ClassicalDomain::new(
            Facts::new((0..5).map(|i| i.to_string()).collect()),
            vec![
                action("joint", 2, HashSet::from([3, 4])),
                action("left", 1, HashSet::from([3])),
                action("right", 1, HashSet::from([4])),
                action("first", 0, HashSet::from([1])),
                action("second", 0, HashSet::from([2])),
            ],
        );
        let state = HashSet::from([0]);
        let goals = HashSet::from([3, 4]);
        let graph = GraphPlan::build_graph(&domain, &state, &goals).unwrap();
        assert_eq!(graph.get_action_layer(3), HashSet::from([0, 1, 2]));
        assert_eq!(crate::heuristics::h_ff(&domain, &state, &goals), 2.0);
    }
}
