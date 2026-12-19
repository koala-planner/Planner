use super::*;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashSet};

const UNIT_COST: u64 = 1;

/// Settle facts in increasing additive cost. An action fires when its last
/// precondition settles. Earlier achievers of a goal can still be undercut.
/// Keep the existing unit costs and relaxed union of the determinized adds.
pub fn h_add(domain: &ClassicalDomain, state: &HashSet<u32>, goal: &HashSet<u32>) -> f32 {
    let n_facts = domain.facts.count() as usize;
    let mut goals_open = goal.len();
    if goals_open == 0 {
        return 0.0;
    }

    let mut cost = vec![u64::MAX; n_facts];
    let mut remaining = domain.precond_counts.clone();
    let mut sums = vec![0u64; domain.actions.len()];
    let mut queue = BinaryHeap::new();

    for &f in state {
        if let Some(c) = cost.get_mut(f as usize) {
            *c = 0;
            queue.push(Reverse((0, f)));
        }
    }

    // Reserve u64::MAX for unreachable facts, even if an additive sum overflows.
    let fire =
        |i: usize, sum: u64, cost: &mut [u64], queue: &mut BinaryHeap<Reverse<(u64, u32)>>| {
            let Some(effect) = domain.actions[i].effect.first() else {
                return;
            };
            let candidate = sum.saturating_add(UNIT_COST).min(u64::MAX - 1);
            for &f in effect.add.iter().flatten() {
                if let Some(c) = cost.get_mut(f as usize) {
                    if candidate < *c {
                        *c = candidate;
                        queue.push(Reverse((candidate, f)));
                    }
                }
            }
        };

    // These actions have no incoming edges in fact_to_actions.
    for (i, &count) in remaining.iter().enumerate() {
        if count == 0 {
            fire(i, 0, &mut cost, &mut queue);
        }
    }

    let mut total = 0u64;
    while let Some(Reverse((c, f))) = queue.pop() {
        // Only strict improvements enter the heap, so each fact settles once.
        if c != cost[f as usize] {
            continue;
        }
        if goal.contains(&f) {
            total = total.saturating_add(c);
            goals_open -= 1;
            if goals_open == 0 {
                return total as f32;
            }
        }
        for &i in &domain.fact_to_actions[f as usize] {
            sums[i] = sums[i].saturating_add(c);
            remaining[i] -= 1;
            if remaining[i] == 0 {
                fire(i, sums[i], &mut cost, &mut queue);
            }
        }
    }
    f32::INFINITY
}

#[cfg(test)]
mod test {
    use super::*;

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
    pub fn h_val_test() {
        let domain = generate_domain();
        let h = h_add(&domain, &HashSet::from([0]), &HashSet::from([4, 0]));
        assert_eq!(h, 6.0);
        let h = h_add(&domain, &HashSet::from([0]), &HashSet::from([4, 2]));
        assert_eq!(h, 8.0);
    }
    #[test]
    pub fn safety_test() {
        let domain = generate_domain();
        let h = h_add(&domain, &HashSet::from([0]), &HashSet::from([5]));
        assert_eq!(h, f32::INFINITY);
    }
    #[test]
    pub fn goal_awareness_test() {
        let domain = generate_domain();
        let h = h_add(&domain, &HashSet::from([0]), &HashSet::from([0]));
        assert_eq!(h, 0.0);
    }

    #[test]
    fn zero_preconditions_and_multiple_add_groups() {
        let mut action = PrimitiveAction::new(
            "free".into(),
            0,
            HashSet::new(),
            vec![HashSet::from([0])],
            vec![HashSet::new()],
        );
        action.effect[0].cond.push(HashSet::new());
        action.effect[0].add.push(HashSet::from([1]));
        action.effect[0].del.push(HashSet::new());
        let domain = ClassicalDomain::new(Facts::new(vec!["a".into(), "b".into()]), vec![action]);
        assert_eq!(h_add(&domain, &HashSet::new(), &HashSet::from([0, 1])), 2.0);
    }

    #[test]
    fn cheaper_achiever_at_a_later_layer() {
        // The wide action reaches fact 9 in two layers at cost 1 + 5.
        // The longer chain reaches the same fact at cost 3.
        let action = |name: &str, pre: &[u32], add| {
            PrimitiveAction::new(
                name.into(),
                1,
                pre.iter().copied().collect(),
                vec![HashSet::from([add])],
                vec![HashSet::new()],
            )
        };
        let facts = Facts::new((0..10).map(|i| i.to_string()).collect());
        let mut actions: Vec<_> = (1..=5)
            .map(|i| action(&format!("spread{i}"), &[0], i))
            .collect();
        actions.push(action("wide", &[1, 2, 3, 4, 5], 9));
        actions.push(action("chain1", &[0], 6));
        actions.push(action("chain2", &[6], 7));
        actions.push(action("chain3", &[7], 9));
        let domain = ClassicalDomain::new(facts, actions);
        assert_eq!(
            h_add(&domain, &HashSet::from([0]), &HashSet::from([9])),
            3.0
        );
    }

    #[test]
    fn matches_least_fixpoint_on_all_subsets() {
        let domain = generate_domain();
        let n = domain.facts.count();
        let subset = |mask: u32| {
            (0..n)
                .filter(|f| mask & (1 << f) != 0)
                .collect::<HashSet<_>>()
        };
        for state_mask in 0..(1u32 << n) {
            let state = subset(state_mask);
            // Reference calculation by repeated relaxation until convergence.
            let mut d = vec![f32::INFINITY; n as usize];
            for &f in &state {
                d[f as usize] = 0.0;
            }
            loop {
                let mut changed = false;
                for a in &domain.actions {
                    let w = 1.0 + a.pre_cond.iter().map(|&p| d[p as usize]).sum::<f32>();
                    for &e in a.effect[0].add.iter().flatten() {
                        if w < d[e as usize] {
                            d[e as usize] = w;
                            changed = true;
                        }
                    }
                }
                if !changed {
                    break;
                }
            }
            for goal_mask in 0..(1u32 << n) {
                let goal = subset(goal_mask);
                let expected = goal.iter().map(|&g| d[g as usize]).sum::<f32>();
                assert_eq!(
                    h_add(&domain, &state, &goal),
                    expected,
                    "state={state:?} goal={goal:?}"
                );
            }
        }
    }
}
