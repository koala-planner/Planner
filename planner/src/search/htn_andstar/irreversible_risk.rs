use std::collections::{BTreeMap, HashSet};

use crate::domain::{FONDProblem, Task, HTN};

/// Upper bound from mandatory primitive occurrences sharing an irreversible
/// precondition. All but the last such action must preserve that fact. Relax
/// ordering and permit the least reliable action to run last. Different facts
/// may share outcomes, so combine their bounds by minimum, never multiplication.
#[derive(Default)]
pub(super) struct IrreversibleRisk {
    facts: Vec<u32>,
    by_task: Vec<Vec<(usize, f64)>>,
    tasks: Vec<u32>,
    weakest: Vec<f64>,
    products: Vec<f64>,
}

// Nonnegative, upward-rounded operations. Preserve exact zero/one identities;
// next representable values cover rounding and underflow in other operations.
fn multiply_up(a: f64, b: f64) -> f64 {
    if a == 0.0 || b == 0.0 {
        return 0.0;
    }
    if a == 1.0 {
        return b;
    }
    if b == 1.0 {
        return a;
    }
    f64::from_bits((a * b).to_bits() + 1).min(1.0)
}

impl IrreversibleRisk {
    pub fn new(problem: &FONDProblem) -> Self {
        let mut renewable = HashSet::new();
        for task in problem.tasks.get_all_tasks() {
            if let Task::Primitive(a) = &*task.borrow() {
                // Even a conditional add may restore the precondition.
                for outcome in &a.effect {
                    renewable.extend(outcome.add.iter().flatten().copied());
                }
            }
        }
        let mut groups: BTreeMap<u32, Vec<(u32, f64)>> = BTreeMap::new();
        for id in 0..problem.tasks.count_tasks() {
            let task = problem.tasks.get_task(id);
            if let Task::Primitive(a) = &*task.borrow() {
                for &fact in &a.pre_cond {
                    if renewable.contains(&fact) {
                        continue;
                    }
                    let mut survival = 0.0;
                    let mut can_lose = false;
                    for (outcome, &p) in a.effect.iter().zip(&a.probabilities) {
                        if p == 0.0 {
                            continue;
                        }
                        // A guarded delete might never fire. Only charge
                        // outcomes which unconditionally consume this fact.
                        if outcome
                            .cond
                            .iter()
                            .zip(&outcome.del)
                            .any(|(guard, del)| guard.is_empty() && del.contains(&fact))
                        {
                            can_lose = true;
                            continue;
                        }
                        survival = if survival == 0.0 {
                            p
                        } else {
                            f64::from_bits((survival + p).to_bits() + 1).min(1.0)
                        };
                    }
                    if can_lose && survival < 1.0 {
                        groups.entry(fact).or_default().push((id, survival));
                    }
                }
            }
        }
        let mut by_task = vec![Vec::new(); problem.tasks.count_tasks() as usize];
        let facts: Vec<_> = groups.keys().copied().collect();
        for (group, (_, actions)) in groups.into_iter().enumerate() {
            for (id, survival) in actions {
                by_task[id as usize].push((group, survival));
            }
        }
        Self {
            weakest: vec![1.0; facts.len()],
            products: vec![1.0; facts.len()],
            facts,
            by_task,
            tasks: Vec::new(),
        }
    }

    pub fn upper(&mut self, tn: &HTN, state: &HashSet<u32>) -> f64 {
        if self.facts.is_empty() {
            return 1.0;
        }
        self.tasks.clear();
        let by_task = &self.by_task;
        self.tasks.extend(
            tn.mappings
                .values()
                .copied()
                .filter(|&id| !by_task[id as usize].is_empty()),
        );
        // Stable multiplication order, independent of HashMap iteration.
        self.tasks.sort_unstable();
        self.weakest.fill(1.0);
        self.products.fill(1.0);
        let mut bound = 1.0_f64;
        for &id in &self.tasks {
            for &(group, survival) in &self.by_task[id as usize] {
                if !state.contains(&self.facts[group]) {
                    return 0.0;
                }
                // Maintain the product excluding one weakest occurrence.
                let included = if survival < self.weakest[group] {
                    let old = self.weakest[group];
                    self.weakest[group] = survival;
                    old
                } else {
                    survival
                };
                self.products[group] = multiply_up(self.products[group], included);
                bound = bound.min(self.products[group]);
            }
        }
        bound
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::read_json_domain;
    use std::collections::{BTreeSet, HashMap};

    #[test]
    fn compulsory_attempts_allow_only_the_last_irreversible_failure() {
        // The fixture's attempt consumes 'running' with probability 1e-8;
        // no action can restore it. Ignore ordering and all other tasks.
        let problem = read_json_domain("test_domains/maxprob_slow_escape.json");
        let mut risk = IrreversibleRisk::new(&problem);
        let id = problem.tasks.get_id("attempt");
        for count in 0..=8_u32 {
            let tn = HTN::new(
                (0..count).collect::<BTreeSet<_>>(),
                vec![],
                problem.tasks.clone(),
                (0..count).map(|i| (i, id)).collect::<HashMap<_, _>>(),
            );
            let value = risk.upper(&tn, &problem.initial_state);
            let expected = 0.99999999_f64.powi(count.saturating_sub(1) as i32);
            assert!(value >= expected && value - expected < 1e-14);
            assert_eq!(
                risk.upper(&tn, &HashSet::new()),
                if count == 0 { 1.0 } else { 0.0 }
            );
        }
    }

    #[test]
    fn scheduling_correlated_facts_and_renewal_keep_the_bound_optimistic() {
        use super::super::{run_maxprob, TiebreakerKind};
        use crate::search::{HeuristicType, SearchResult};

        for restore in [false, true] {
            let action = |name: &str, p: f64| {
                (
                    name.into(),
                    vec!["q".into(), "r".into()],
                    vec![(vec![], vec![]), (vec![], vec!["q".into(), "r".into()])],
                    vec![p, 1.0 - p],
                )
            };
            let mut actions = vec![action("safer", 0.8), action("riskier", 0.6)];
            if restore {
                actions.push((
                    "restore".into(),
                    vec![],
                    vec![(vec!["q".into(), "r".into()], vec![])],
                    vec![1.0],
                ));
            }
            let mut problem = FONDProblem::new(
                vec!["q".into(), "r".into()],
                actions,
                vec![],
                vec!["root".into()],
                HashSet::from(["q".into(), "r".into()]),
                "root".into(),
            );
            // Without renewal, choose the riskier action last: optimum .8.
            // With renewal between the actions, all outcomes finish: optimum 1.
            let (ids, edges, mappings) = if restore {
                (
                    BTreeSet::from([0, 1, 2]),
                    vec![(0, 2), (2, 1)],
                    HashMap::from([(0, 0), (1, 1), (2, 2)]),
                )
            } else {
                (
                    BTreeSet::from([0, 1]),
                    vec![],
                    HashMap::from([(0, 0), (1, 1)]),
                )
            };
            problem.init_tn = HTN::new(ids, edges, problem.tasks.clone(), mappings);
            let mut risk = IrreversibleRisk::new(&problem);
            let expected = if restore { 1.0 } else { 0.8 };
            assert_eq!(
                risk.upper(&problem.init_tn, &problem.initial_state),
                expected
            );
            problem.collapse_tn();
            match run_maxprob(
                &problem,
                HeuristicType::HMax,
                TiebreakerKind::Combined,
                expected,
            )
            .unwrap()
            .0
            {
                SearchResult::Success(policy) => {
                    assert!((policy.success_probability - expected).abs() < 1e-13)
                }
                SearchResult::NoSolution => panic!("a schedule reaches the analytical bound"),
            }
        }
    }

    #[test]
    fn upward_products_preserve_extreme_small_probabilities() {
        assert!(multiply_up(f64::MIN_POSITIVE, f64::MIN_POSITIVE) > 0.0);
        assert_eq!(multiply_up(0.0, 0.5), 0.0);
        assert_eq!(multiply_up(1.0, 0.6), 0.6);
    }

    #[test]
    fn conditional_deletes_and_adds_remain_optimistic() {
        use crate::domain::{Facts, PrimitiveAction};
        for guarded_delete in [true, false] {
            let mut action = PrimitiveAction::new(
                "consume".into(),
                1,
                HashSet::from([0]),
                vec![HashSet::new()],
                vec![HashSet::from([0])],
            );
            let effect = &mut action.effect[0];
            if guarded_delete {
                // The guard is false. Repeating this action is safe.
                effect.cond[0].insert(1);
            } else {
                // The unconditional delete is undone by a guarded add
                // evaluated in the incoming state.
                effect.cond.push(HashSet::from([0]));
                effect.add.push(HashSet::from([0]));
                effect.del.push(HashSet::new());
            }
            let problem = FONDProblem::from_actions(
                Facts::new(vec!["q".into(), "guard".into()]),
                vec![action],
                vec![],
                vec!["root".into()],
                HashSet::from(["q".into()]),
                "root".into(),
            );
            let tn = HTN::new(
                BTreeSet::from([0, 1]),
                vec![(0, 1)],
                problem.tasks.clone(),
                HashMap::from([(0, 0), (1, 0)]),
            );
            let mut risk = IrreversibleRisk::new(&problem);
            assert_eq!(risk.upper(&tn, &problem.initial_state), 1.0);
        }
    }
}
