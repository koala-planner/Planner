use std::collections::{BTreeSet, HashMap, HashSet};
use std::rc::Rc;

use super::node::Choice;
use super::search::HARP;
use crate::domain::*;
use crate::search::progression::ConnectionLabel;
use crate::search::HeuristicType;

/// Figure 1 of the paper as a planning problem.
///
/// The top task has the methods m1 -> [a, X] and m2 -> [B], and B has the
/// single method mB -> [d, X]. The action `a` makes X achievable with .6,
/// changes nothing with .3, and breaks everything with .1; `d` does the same
/// with .7 and .3. X can try `a` again (retry) or finish (m3), which needs the
/// fact that `a` and `d` add.
///
/// In the names of the figure: n1 is the network of m1, n3, n4 and the dead
/// end are the outcomes of `a`, n2 is the network of m2 and r1 that of mB.
/// The values are 6/7 through m1 and .7 through m2. Unlike in the figure, n4
/// offers the same two methods as n3, as they hold the same task network: m3
/// is a dead end in n3 and reaches the goal from n4.
fn figure_problem() -> FONDProblem {
    let (ok, won) = (0, 1);
    let none = HashSet::new;
    let a = PrimitiveAction::new_with_probabilities(
        "a".into(),
        1,
        HashSet::from([ok]),
        vec![HashSet::from([won]), none(), none()],
        vec![none(), none(), HashSet::from([ok])],
        vec![0.6, 0.3, 0.1],
    );
    let d = PrimitiveAction::new_with_probabilities(
        "d".into(),
        1,
        HashSet::from([ok]),
        vec![HashSet::from([won]), none()],
        vec![none(), HashSet::from([ok])],
        vec![0.7, 0.3],
    );
    let finish =
        PrimitiveAction::new("finish".into(), 1, HashSet::from([won]), vec![none()], vec![none()]);
    let compound = |name: &str| Task::Compound(CompoundTask::new(name.into(), vec![]));
    let domain = Rc::new(DomainTasks::new(vec![
        Task::Primitive(a),
        Task::Primitive(d),
        Task::Primitive(finish),
        compound("Top"),
        compound("B"),
        compound("X"),
    ]));
    // A method that decomposes into the given tasks, in this order
    let sequence = |name: &str, tasks: &[&str]| {
        let n = tasks.len() as u32;
        Method::new(
            name.into(),
            HTN::new(
                (1..=n).collect::<BTreeSet<u32>>(),
                (1..n).map(|i| (i, i + 1)).collect(),
                domain.clone(),
                (1..=n)
                    .map(|i| (i, domain.get_id(tasks[i as usize - 1])))
                    .collect::<HashMap<u32, u32>>(),
            ),
        )
    };
    let methods = vec![
        (domain.get_id("Top"), sequence("m1", &["a", "X"])),
        (domain.get_id("Top"), sequence("m2", &["B"])),
        (domain.get_id("B"), sequence("mB", &["d", "X"])),
        (domain.get_id("X"), sequence("retry", &["a", "X"])),
        (domain.get_id("X"), sequence("m3", &["finish"])),
    ];
    let domain = domain.add_methods(methods);
    let init_tn = HTN::new(
        BTreeSet::from([1]),
        vec![],
        domain.clone(),
        HashMap::from([(1, domain.get_id("Top"))]),
    );
    FONDProblem {
        facts: Facts::new(vec!["ok".into(), "won".into()]),
        tasks: domain,
        initial_state: HashSet::from([ok]),
        init_tn,
    }
}

/// The choice of node `n` that applies the method, or executes the action,
/// called `name`.
fn choice<'a>(harp: &'a HARP, n: usize, name: &str) -> &'a Choice {
    harp.graph.nodes[n]
        .choices
        .iter()
        .find(|choice| match &choice.label {
            ConnectionLabel::Decomposition(_, method) => method == name,
            ConnectionLabel::Execution(action, _) => action == name,
        })
        .unwrap()
}

#[test]
fn figure_expansion() {
    let problem = figure_problem();
    let mut harp = HARP::new(&problem, HeuristicType::HFF);

    // n0: the two methods of the top task
    harp.expand(0);
    assert_eq!(harp.graph.nodes[0].choices.len(), 2);
    let n1 = choice(&harp, 0, "m1").outcomes[0].0;
    let n2 = choice(&harp, 0, "m2").outcomes[0].0;

    // n1: a single action with three outcomes
    harp.expand(n1);
    assert_eq!(harp.graph.nodes[n1].choices.len(), 1);
    let a = choice(&harp, n1, "a").outcomes.clone();
    let (n4, n3, dead) = (a[0].0, a[1].0, a[2].0);
    assert_eq!(a, vec![(n4, 0.6), (n3, 0.3), (dead, 0.1)]);
    for n in [n3, n4] {
        let node = &harp.graph.nodes[n];
        assert_eq!((node.lo, node.hi, node.solved), (0.0, 1.0, false));
    }
    let node = &harp.graph.nodes[dead];
    assert_eq!((node.lo, node.hi, node.solved), (0.0, 0.0, true));
    assert_eq!(harp.graph.nodes[n4].reach, 0.6);
    // The outcomes share one task network, and whatever leaves the state as
    // it is shares the state
    let nodes = &harp.graph.nodes;
    assert_eq!((nodes[n3].tn, nodes[dead].tn), (nodes[n4].tn, nodes[n4].tn));
    assert_eq!((nodes[n1].state, nodes[n3].state), (nodes[0].state, nodes[0].state));

    // n3: retry leads back to n1, which is reused and not generated again;
    // m3 is a dead end, as nothing was won
    harp.expand(n3);
    assert_eq!(harp.graph.nodes[n3].choices.len(), 2);
    assert_eq!(choice(&harp, n3, "retry").outcomes, vec![(n1, 1.0)]);
    assert_eq!(harp.graph.nodes[n1].parents, vec![0, n3]);
    let stuck = &harp.graph.nodes[choice(&harp, n3, "m3").outcomes[0].0];
    assert_eq!((stuck.lo, stuck.hi, stuck.solved), (0.0, 0.0, true));

    // n2 and r1: the .7 outcome of d reaches n4 by a more likely path
    harp.expand(n2);
    let r1 = choice(&harp, n2, "mB").outcomes[0].0;
    harp.expand(r1);
    assert_eq!(choice(&harp, r1, "d").outcomes, vec![(n4, 0.7), (dead, 0.3)]);
    assert_eq!(harp.graph.nodes[n4].reach, 0.7);
}
