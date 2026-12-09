use std::collections::{BTreeSet, HashMap, HashSet};
use std::rc::Rc;

use super::node::{Bound, Choice, Graph, Node};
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

// The nodes of Figure 1 under their names in the figure; `DEAD` is ⊥
const N0: usize = 0;
const N1: usize = 1;
const N2: usize = 2;
const N3: usize = 3;
const N4: usize = 4;
const N5: usize = 5;
const DEAD: usize = 6;
const G: usize = 7;
const R1: usize = 8;
const R2: usize = 9;

/// Figure 1 of the paper exactly as it is drawn
fn figure_graph() -> Graph {
    let mut graph = Graph { nodes: vec![], tns: vec![], states: vec![] };
    for n in 0..10 {
        let (lo, hi) = match n {
            DEAD => (0.0, 0.0),
            G => (1.0, 1.0),
            _ => (0.0, 1.0),
        };
        graph.nodes.push(Node {
            tn: 0,
            state: 0,
            reach: 1.0,
            lo,
            hi,
            depth: 0,
            parents: vec![],
            best: None,
            solved: lo == hi,
            h: 0.0,
            choices: vec![],
        });
    }
    // The figure names only some of the methods and none of the actions
    let method = |name: &str| ConnectionLabel::Decomposition(String::new(), name.into());
    let action = || ConnectionLabel::Execution(String::new(), 1);
    let choices = [
        (N0, method("m1"), vec![(N1, 1.0)]),
        (N0, method("m2"), vec![(N2, 1.0)]),
        (N1, action(), vec![(N4, 0.6), (N3, 0.3), (DEAD, 0.1)]),
        (N3, method("m3"), vec![(N5, 1.0)]),
        (N3, method("retry"), vec![(N1, 1.0)]),
        (N2, method(""), vec![(R1, 1.0)]),
        (R1, action(), vec![(N4, 0.7), (R2, 0.3)]),
        (N4, method(""), vec![(G, 1.0)]),
    ];
    for (n, label, outcomes) in choices {
        for &(successor, _) in &outcomes {
            if !graph.nodes[successor].parents.contains(&n) {
                graph.nodes[successor].parents.push(n);
            }
        }
        graph.nodes[n].choices.push(Choice { label, outcomes });
    }
    graph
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

/// Panel (d) of Figure 1: the lower bound of C2 = {n1, n3}.
#[test]
fn figure_policy_iteration() {
    let mut graph = figure_graph();
    let close = |a: f32, b: f32| (a - b).abs() < 1e-6;

    // C1 = {n4} is revised before C2, and gives n4 the lower bound 1
    assert_eq!(graph.policy_iteration(&[N4], Bound::Lo), vec![Some(0)]);
    assert_eq!(graph.nodes[N4].lo, 1.0);

    // n3 starts with m3, which leaves it at 0 and n1 at .6. This makes retry
    // better, and with retry both nodes are worth 6/7.
    assert_eq!(graph.policy_iteration(&[N1, N3], Bound::Lo), vec![Some(0), Some(1)]);
    assert!(close(graph.nodes[N1].lo, 6.0 / 7.0) && close(graph.nodes[N3].lo, 6.0 / 7.0));

    // For the upper bound the open node n5 counts as a goal, so n3 keeps m3
    assert_eq!(graph.policy_iteration(&[N1, N3], Bound::Hi), vec![Some(0), Some(0)]);
    assert!(close(graph.nodes[N1].hi, 0.9) && close(graph.nodes[N3].hi, 1.0));
}

/// Panel (c) of Figure 1: Revise(n4), after the probe has found the goal.
#[test]
fn figure_revise() {
    let mut graph = figure_graph();
    graph.revise(N4);
    let nodes = &graph.nodes;
    let close = |a: f32, b: f32| (a - b).abs() < 1e-6;

    // The lower bounds of C1 to C5
    assert_eq!(nodes[N4].lo, 1.0);
    assert!(close(nodes[N1].lo, 6.0 / 7.0) && close(nodes[N3].lo, 6.0 / 7.0));
    assert!(close(nodes[R1].lo, 0.7) && close(nodes[N2].lo, 0.7));
    assert!(close(nodes[N0].lo, 6.0 / 7.0));
    // No upper bound has changed, so only n4 is solved
    for n in [N0, N1, N2, N3, N4, R1] {
        assert_eq!((nodes[n].hi, nodes[n].solved), (1.0, n == N4));
    }
    // The best policy takes m1 at n0 and retry at n3
    assert_eq!((nodes[N0].best, nodes[N3].best), (Some(0), Some(1)));
    // n5 and r2 are not ancestors of n4 and are only read
    for n in [N5, R2] {
        assert_eq!((nodes[n].lo, nodes[n].hi, nodes[n].best), (0.0, 1.0, None));
    }
}

/// Panel (b) of Figure 1: the probe from n2. In the planning problem the goal
/// is one step further below n4 than in the figure, so the probe expands the
/// network of m3 as well.
#[test]
fn figure_rollout() {
    let problem = figure_problem();
    let mut harp = HARP::new(&problem, HeuristicType::HFF);

    // Panel (a): n0, n1 and n3 are expanded, by probes of a single node
    harp.rollout(0, 1);
    let n1 = choice(&harp, 0, "m1").outcomes[0].0;
    let n2 = choice(&harp, 0, "m2").outcomes[0].0;
    harp.rollout(n1, 1);
    let a = choice(&harp, n1, "a").outcomes.clone();
    let (n4, n3) = (a[0].0, a[1].0);
    harp.rollout(n3, 1);
    assert_eq!(harp.closed, HashSet::from([0, n1, n3]));
    assert_eq!((harp.graph.nodes[0].lo, harp.graph.nodes[0].hi), (0.0, 1.0));

    // The probe expands n2, r1, n4 and the network of m3, where it finds the
    // goal. The revision that follows settles the value of the root.
    harp.rollout(n2, 100);
    let r1 = choice(&harp, n2, "mB").outcomes[0].0;
    let last = choice(&harp, n4, "m3").outcomes[0].0;
    assert_eq!(harp.closed, HashSet::from([0, n1, n3, n2, r1, n4, last]));
    let root = &harp.graph.nodes[0];
    assert!((root.lo - 6.0 / 7.0).abs() < 1e-6 && root.solved);
    // Only the network of retry below n4 is still open
    assert_eq!(harp.n_open, 1);
    assert_eq!(harp.pop_f(), Some(choice(&harp, n4, "retry").outcomes[0].0));
}
