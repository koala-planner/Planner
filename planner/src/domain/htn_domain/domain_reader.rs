use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::fs;

use super::*;

#[derive(Debug, Deserialize, Serialize)]
struct RawDomain {
    #[serde(rename = "state_features")]
    facts: Vec<String>,
    mutex_groups: Vec<String>,
    #[serde(rename = "further_strict_mutex_groups")]
    further_mutex_groups: Vec<String>,
    #[serde(rename = "further_non_strict_mutex_groups")]
    non_strict_mutex_groups: Vec<String>,
    #[serde(rename = "known_invariants")]
    invariants: Vec<String>,
    actions: HashMap<String, RawAction>,
    initial_state: HashSet<String>,
    goal: Vec<String>,
    initial_abstract_task: String,
    methods: HashMap<String, RawMethod>,
    tasks: Vec<String>,
}

#[derive(Debug, Deserialize, Serialize)]
struct RawAction {
    cost: u32,
    precond: Vec<String>,
    effects: Vec<RawEffect>,
    #[serde(default)]
    probability: Option<Vec<f64>>,
}

#[derive(Debug, Deserialize, Serialize)]
struct RawEffect {
    add_eff: RawFacts,
    del_eff: RawFacts,
}

/// The facts that an outcome adds, or deletes: some of them always, and the
/// others only where their condition holds.
#[derive(Debug, Deserialize, Serialize)]
struct RawFacts {
    unconditional: Vec<String>,
    conditional: Vec<RawConditional>,
}

#[derive(Debug, Deserialize, Serialize)]
struct RawConditional {
    condition: Vec<String>,
    effect: String,
}

#[derive(Debug, Deserialize, Serialize)]
struct RawMethod {
    task: String,
    subtasks: Vec<String>,
    orderings: Vec<(u32, u32)>,
}

pub fn read_json_domain(path: &str) -> FONDProblem {
    let istream = fs::read_to_string(path).expect("Unable to read file");
    let domain: RawDomain = serde_json::from_str(&istream).unwrap();
    let facts = Facts::new(domain.facts);
    let ids = |names: &[String]| -> HashSet<u32> {
        names.iter().map(|x| facts.get_id(x)).collect()
    };
    // Process actions
    let mut actions = Vec::new();
    for (name, body) in domain.actions.into_iter() {
        let n_effects = body.effects.len();
        let probabilities: Vec<f64> = match body.probability {
            Some(probs) => probs,
            None => {
                let n = if n_effects == 0 { 1 } else { n_effects };
                vec![1.0 / n as f64; n]
            }
        };
        // Entry 0 of an outcome is what always holds; each fact that is
        // added, or deleted, under a condition is one more entry
        let effect = body
            .effects
            .iter()
            .map(|raw| {
                let mut outcome = Effect {
                    cond: vec![HashSet::new()],
                    add: vec![ids(&raw.add_eff.unconditional)],
                    del: vec![ids(&raw.del_eff.unconditional)],
                };
                for x in raw.add_eff.conditional.iter() {
                    outcome.cond.push(ids(&x.condition));
                    outcome.add.push(HashSet::from([facts.get_id(&x.effect)]));
                    outcome.del.push(HashSet::new());
                }
                for x in raw.del_eff.conditional.iter() {
                    outcome.cond.push(ids(&x.condition));
                    outcome.add.push(HashSet::new());
                    outcome.del.push(HashSet::from([facts.get_id(&x.effect)]));
                }
                outcome
            })
            .collect();
        actions.push(PrimitiveAction {
            name,
            cost: 1,
            pre_cond: ids(&body.precond),
            effect,
            probabilities,
        });
    }
    // Processed methods
    let mut methods = vec![];
    for (name, method) in domain.methods.into_iter() {
        let processed_m = (name, method.task, method.subtasks, method.orderings);
        methods.push(processed_m);
    }
    let problem = FONDProblem::from_actions(
        facts,
        actions,
        methods,
        domain.tasks,
        domain.initial_state,
        domain.initial_abstract_task,
    );
    problem
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    pub fn correct_count_test() {
        // Fixture: Rover pfile02 (1 rover, 4 waypoints, 1 camera, 1 objective)
        let domain = read_json_domain("src/domain/htn_domain/test_case.json");
        assert_eq!(domain.facts.count(), 20);
        let facts = [
            "+at[rover0,waypoint0]",
            "+at[rover0,waypoint1]",
            "+at[rover0,waypoint2]",
            "+at[rover0,waypoint3]",
            "+at_rock_sample[waypoint0]",
            "+calibrated[camera0,rover0]",
            "+empty[rover0store]",
            "+full[rover0store]",
            "+have_image[rover0,objective1,low_res]",
            "+have_rock_analysis[rover0,waypoint0]",
            "-at[rover0,waypoint0]",
            "-visited[waypoint0]",
            "-visited[waypoint1]",
            "-visited[waypoint2]",
            "-visited[waypoint3]",
        ];
        for fact in facts.iter() {
            domain.facts.get_id(fact);
        }
        let all_tasks = domain.tasks.get_all_tasks();
        assert_eq!(all_tasks.len(), 59);
        let mut prim_counter = 0;
        let mut method_counter = 0;
        for task in all_tasks.iter() {
            match &*task.borrow() {
                Task::Compound(CompoundTask { name: _, methods }) => {
                    method_counter += methods.len()
                }
                Task::Primitive(_) => {
                    prim_counter += 1;
                }
            };
        }
        assert_eq!(prim_counter, 45);
        assert_eq!(method_counter, 48);
        assert_eq!(domain.initial_state.len(), 10);
    }
}
