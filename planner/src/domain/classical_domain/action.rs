#![allow(dead_code)]
use std::collections::HashSet;

use crate::domain::Applicability;

#[derive(Debug, PartialEq, Clone)]
pub struct PrimitiveAction {
    pub name: String,
    pub cost: u32,
    pub pre_cond: HashSet<u32>,
    pub effect: Vec<Effect>,
    pub probabilities: Vec<f64>,
}

#[derive(Debug, PartialEq, Clone)]
pub struct Effect {
    pub cond: Vec<HashSet<u32>>,
    pub add: Vec<HashSet<u32>>,
    pub del: Vec<HashSet<u32>>,
}

impl PrimitiveAction {
    pub fn new(
        name: String,
        cost: u32,
        pre_cond: HashSet<u32>,
        add_effects: Vec<HashSet<u32>>,
        del_effects: Vec<HashSet<u32>>,
    ) -> Self {
        let n = if add_effects.is_empty() {
            1
        } else {
            add_effects.len()
        };
        let probabilities = vec![1.0 / n as f64; n];
        PrimitiveAction::new_with_probabilities(
            name,
            cost,
            pre_cond,
            add_effects,
            del_effects,
            probabilities,
        )
    }

    pub fn new_with_probabilities(
        name: String,
        cost: u32,
        pre_cond: HashSet<u32>,
        add_effects: Vec<HashSet<u32>>,
        del_effects: Vec<HashSet<u32>>,
        probabilities: Vec<f64>,
    ) -> Self {
        // zip would silently drop the outcomes that have no partner
        assert_eq!(
            add_effects.len(),
            del_effects.len(),
            "{}: every outcome needs an add set and a delete set",
            name
        );
        // Each outcome is a single unconditional entry
        let effect = add_effects
            .into_iter()
            .zip(del_effects)
            .map(|(add, del)| Effect {
                cond: vec![HashSet::new()],
                add: vec![add],
                del: vec![del],
            })
            .collect();
        PrimitiveAction {
            name,
            cost,
            pre_cond,
            effect,
            probabilities,
        }
    }

    pub fn is_deterministic(&self) -> bool {
        self.effect.len() < 2
    }

    pub fn augment(
        &self,
        add_extension: HashSet<u32>,
        del_extension: HashSet<u32>,
        precond_extension: HashSet<u32>,
    ) -> PrimitiveAction {
        let mut new_effect = self.effect.clone();
        if new_effect.is_empty() {
            new_effect.push(Effect {
                cond: vec![],
                add: vec![],
                del: vec![],
            });
        }
        // The extension holds unconditionally in every outcome
        for outcome in new_effect.iter_mut() {
            outcome.cond.push(HashSet::new());
            outcome.add.push(add_extension.clone());
            outcome.del.push(del_extension.clone());
        }
        let mut new_precond = self.pre_cond.clone();
        new_precond.extend(precond_extension);
        PrimitiveAction {
            name: self.name.clone(),
            cost: self.cost,
            pre_cond: new_precond,
            effect: new_effect,
            probabilities: self.probabilities.clone(),
        }
    }

    pub fn delete_relax(&self) -> PrimitiveAction {
        let mut new_effect = self.effect.clone();
        for outcome in new_effect.iter_mut() {
            for del in outcome.del.iter_mut() {
                del.clear();
            }
        }
        PrimitiveAction {
            name: self.name.clone() + "__delete_relaxed",
            cost: self.cost,
            pre_cond: self.pre_cond.clone(),
            effect: new_effect,
            probabilities: self.probabilities.clone(),
        }
    }

    pub fn determinize(&self) -> Vec<PrimitiveAction> {
        let mut result = vec![];
        let mut counter = 0;
        for (outcome, prob) in self.effect.iter().zip(self.probabilities.iter()) {
            let new_action = PrimitiveAction {
                name: self.name.clone() + "__determinized_" + &counter.to_string(),
                cost: self.cost,
                pre_cond: self.pre_cond.clone(),
                effect: vec![outcome.clone()],
                probabilities: vec![*prob],
            };
            result.push(new_action);
            counter += 1;
        }
        result
    }
}

impl Applicability for PrimitiveAction {
    fn is_applicable(&self, state: &HashSet<u32>) -> bool {
        for condition in self.pre_cond.iter() {
            if !state.contains(condition) {
                return false;
            }
        }
        true
    }

    fn transition(&self, state: &HashSet<u32>) -> Vec<HashSet<u32>> {
        let mut new_states = Vec::new();
        // Action does not have any effect
        if self.effect.len() == 0 {
            return vec![state.clone()];
        }
        for outcome in self.effect.iter() {
            let mut new_state = state.clone();
            for (cond, del) in outcome.cond.iter().zip(outcome.del.iter()) {
                if cond.is_subset(state) {
                    for fact in del.iter() {
                        new_state.remove(fact);
                    }
                }
            }
            for (cond, add) in outcome.cond.iter().zip(outcome.add.iter()) {
                if cond.is_subset(state) {
                    new_state.extend(add.iter());
                }
            }
            new_states.push(new_state)
        }
        new_states
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    pub fn applicability_test() {
        let mut state = HashSet::from([0, 1]);
        let precond = HashSet::from([0, 1]);
        let empty_effects = Vec::from_iter(HashSet::new());
        let action = PrimitiveAction::new(
            "Action1".to_string(),
            1,
            precond,
            empty_effects.clone(),
            empty_effects.clone(),
        );
        assert_eq!(action.is_applicable(&state), true);
        state.insert(2);
        assert_eq!(action.is_applicable(&state), true);
        state.remove(&1);
        assert_eq!(action.is_applicable(&state), false);
    }

    #[test]
    pub fn determinstic_transition_test() {
        let state = HashSet::from([0, 1]);
        let precond = HashSet::from([0, 1]);
        let action = PrimitiveAction::new(
            "Action1".to_string(),
            1,
            precond,
            vec![HashSet::from([2])],
            vec![HashSet::from([0])],
        );
        let new_state = action.transition(&state);
        assert_eq!(new_state[0].contains(&2), true);
        assert_eq!(!new_state[0].contains(&0), true);
        assert_eq!(new_state.len(), 1);
    }

    #[test]
    pub fn non_determinstic_transition_test() {
        let state = HashSet::from([0, 1]);
        let precond = HashSet::from([0, 1]);
        let action = PrimitiveAction::new(
            "Action1".to_string(),
            1,
            precond,
            vec![HashSet::from([2]), HashSet::from([3, 4, 5])],
            vec![HashSet::from([0]), HashSet::from([1, 3])],
        );
        let new_states = action.transition(&state);
        assert_eq!(new_states.len(), 2);
        // first outcome
        assert_eq!(new_states[0].contains(&2), true);
        assert_eq!(!new_states[0].contains(&0), true);
        // second outcome
        assert_eq!(new_states[1].contains(&3), true);
        assert_eq!(new_states[1].contains(&4), true);
        assert_eq!(new_states[1].contains(&5), true);
        assert_eq!(!new_states[1].contains(&1), true);
    }

    #[test]
    pub fn determinism_test() {
        let precond = HashSet::from([0, 1]);
        let nd_action = PrimitiveAction::new(
            "NDAction1".to_string(),
            1,
            precond.clone(),
            vec![HashSet::from([2]), HashSet::from([3, 4, 5])],
            vec![HashSet::from([0]), HashSet::from([1, 3])],
        );
        assert_eq!(nd_action.is_deterministic(), false);
        let action = PrimitiveAction::new(
            "Action1".to_string(),
            1,
            precond,
            vec![HashSet::from([2])],
            vec![HashSet::from([0])],
        );
        assert_eq!(action.is_deterministic(), true);
    }

    #[test]
    pub fn extension_test() {
        let precond = HashSet::from([0, 1]);
        let action = PrimitiveAction::new(
            "NDAction1".to_string(),
            1,
            precond.clone(),
            vec![HashSet::from([2]), HashSet::from([3, 4, 5])],
            vec![HashSet::from([0]), HashSet::from([1, 3])],
        );
        let new_action = action.augment(
            HashSet::from([4, 18, 20]),
            HashSet::from([3, 6]),
            HashSet::from([12, 9]),
        );
        assert_eq!(new_action.is_applicable(&HashSet::from([12, 0, 1])), false);
        assert_eq!(
            new_action.is_applicable(&HashSet::from([12, 0, 1, 9])),
            true
        );
        let transitions = new_action.transition(&HashSet::from([2, 0, 1]));
        for transition in transitions.iter() {
            assert_eq!(transition.contains(&6), false);
            assert_eq!(transition.contains(&18), true);
        }
    }
    #[test]
    pub fn del_relax_test() {
        let action = PrimitiveAction::new(
            "NDAction1".to_string(),
            1,
            HashSet::from([0, 1]),
            vec![HashSet::from([2]), HashSet::from([2, 5])],
            vec![HashSet::from([0]), HashSet::from([1, 3])],
        );
        let relaxed = action.delete_relax();
        assert_eq!(relaxed.is_applicable(&HashSet::from([0])), false);
        assert_eq!(relaxed.is_applicable(&HashSet::from([0, 1])), true);
        let transitions = relaxed.transition(&HashSet::from([0, 1, 3]));
        for transition in transitions {
            assert_eq!(transition.contains(&0), true);
            assert_eq!(transition.contains(&1), true);
            assert_eq!(transition.contains(&3), true);
            assert_eq!(transition.contains(&2), true);
        }
    }

    #[test]
    pub fn determinization_test() {
        let action = PrimitiveAction::new(
            "NDAction1".to_string(),
            1,
            HashSet::from([0, 1]),
            vec![HashSet::from([2]), HashSet::from([2, 5])],
            vec![HashSet::from([0]), HashSet::from([1, 3])],
        );
        let determinized = action.determinize();
        assert_eq!(determinized.len(), 2);
        let act_1 = &determinized[0];
        let act_2 = &determinized[1];
        assert_eq!(act_1.is_applicable(&HashSet::from([0, 1])), true);
        assert_eq!(act_2.is_applicable(&HashSet::from([0, 1])), true);
        assert_eq!(act_1.name, "NDAction1__determinized_0");
        assert_eq!(act_2.name, "NDAction1__determinized_1");

        let transition_1 = act_1.transition(&HashSet::from([0, 1, 2]));
        assert_eq!(transition_1.len(), 1);
        assert_eq!(transition_1[0], HashSet::from([1, 2]));

        let transition_2 = act_2.transition(&HashSet::from([0, 1, 2, 3]));
        assert_eq!(transition_2.len(), 1);
        assert_eq!(transition_2[0], HashSet::from([0, 2, 5]));
    }
}
