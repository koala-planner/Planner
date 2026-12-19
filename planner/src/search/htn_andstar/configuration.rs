//! Exact configuration keys shared by siblings in the policy search.
use crate::domain::HTN;
use std::{
    collections::{HashMap, HashSet},
    rc::Rc,
};

pub(super) type MemoKey = Rc<(NetworkKey, Vec<u32>)>;

pub(super) fn make_key(tn: &Rc<HTN>, state: &HashSet<u32>) -> MemoKey {
    let mut facts: Vec<_> = state.iter().copied().collect();
    facts.sort_unstable();
    Rc::new((NetworkKey::new(tn), facts))
}

/// With exactly one topological order we can compare the ordered task
/// sequence and the edges between positions, even after a renaming. Use
/// Koala's full isomorphism check when several tasks can be next.
#[derive(Clone, Eq, PartialEq, Hash)]
pub(super) enum NetworkKey {
    Ordered(Vec<u32>, Vec<(usize, usize)>),
    General(Rc<HTN>),
}

impl NetworkKey {
    pub fn new(tn: &Rc<HTN>) -> Self {
        let n = tn.count_tasks();
        if n < 2 {
            return Self::Ordered(tn.mappings.values().copied().collect(), Vec::new());
        }
        let edges = tn.get_orderings();
        if edges.len() < n - 1 {
            return Self::General(tn.clone());
        }
        let mut positions: HashMap<_, _> = tn
            .mappings
            .keys()
            .copied()
            .enumerate()
            .map(|(i, id)| (id, i))
            .collect();
        let mut incoming = vec![0; n];
        let mut outgoing = vec![Vec::new(); n];
        for &(from, to) in &edges {
            incoming[positions[&to]] += 1;
            outgoing[positions[&from]].push(to);
        }
        let mut ready: Vec<_> = positions
            .iter()
            .filter_map(|(&id, &i)| (incoming[i] == 0).then_some(id))
            .collect();
        let mut tasks = Vec::with_capacity(n);
        while tasks.len() < n {
            if ready.len() != 1 {
                return Self::General(tn.clone());
            }
            let node = ready.pop().unwrap();
            let index = positions.insert(node, tasks.len()).unwrap();
            tasks.push(tn.mappings[&node]);
            for &child in &outgoing[index] {
                let degree = &mut incoming[positions[&child]];
                *degree -= 1;
                if *degree == 0 {
                    ready.push(child);
                }
            }
        }
        // Consecutive positions in a unique topological order always have
        // an edge. Keep the remaining edges so equality matches HTN exactly.
        let mut extra: Vec<_> = edges
            .iter()
            .filter_map(|(from, to)| {
                let edge = (positions[from], positions[to]);
                (edge.1 != edge.0 + 1).then_some(edge)
            })
            .collect();
        extra.sort_unstable();
        Self::Ordered(tasks, extra)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::DomainTasks;

    #[test]
    fn keys_agree_with_isomorphism_for_renamed_and_repeated_tasks() {
        // All 64 DAGs on four nodes with a fixed topological order, with
        // repeated labels. Include chains, transitive edges and partial orders.
        let domain = Rc::new(DomainTasks::new(vec![]));
        let network = |ids: [u32; 4], mask: u32| {
            let edges = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
            let order = edges
                .into_iter()
                .enumerate()
                .filter(|(i, _)| mask & (1 << i) != 0)
                .map(|(_, (a, b))| (ids[a], ids[b]))
                .collect();
            Rc::new(HTN::new(
                ids.into_iter().collect(),
                order,
                domain.clone(),
                ids.into_iter().zip([0, 1, 0, 1]).collect(),
            ))
        };
        let originals: Vec<_> = (0..64).map(|i| network([0, 1, 2, 3], i)).collect();
        let renamed: Vec<_> = (0..64).map(|i| network([40, 8, 92, 2], i)).collect();
        for a in &originals {
            let key = make_key(a, &HashSet::from([1, 3]));
            assert!(key != make_key(a, &HashSet::from([1])));
            for b in &renamed {
                let other = make_key(b, &HashSet::from([3, 1]));
                assert_eq!(key == other, HTN::is_isomorphic(a, b));
            }
        }
    }
}
