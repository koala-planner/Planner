use std::collections::{HashMap, HashSet};

use super::node::{Bound, Graph, EPS};

impl Graph {
    /// Revise(v), Algorithm 3: recomputes the bounds of the expanded node `v`
    /// and of its ancestors, wherever the expansion can have changed them.
    pub fn revise(&mut self, v: usize) {
        // Δ_lo and Δ_hi: the nodes whose bound has changed (Line 7)
        let mut changed_lo = HashSet::new();
        let mut changed_hi = HashSet::new();
        for c in self.components(v) {
            for (x, changed) in [(Bound::Lo, &mut changed_lo), (Bound::Hi, &mut changed_hi)] {
                // Line 10
                let affected = c.contains(&v)
                    || c.iter()
                        .any(|&n| self.nodes[n].successors().any(|s| changed.contains(&s)));
                if !affected {
                    continue;
                }
                // Lines 11-13
                let before: Vec<f32> = c.iter().map(|&n| self.nodes[n].bound(x)).collect();
                let pi = self.policy_iteration(&c, x);
                for (i, &n) in c.iter().enumerate() {
                    if self.nodes[n].bound(x) != before[i] {
                        changed.insert(n);
                    }
                    if x == Bound::Lo {
                        self.nodes[n].best = pi[i];
                    }
                }
            }
            // Lines 14-15
            for &n in &c {
                let node = &mut self.nodes[n];
                node.solved |= node.hi - node.lo <= EPS;
            }
        }
    }

    /// The strongly connected components of `v` and its ancestors, each one
    /// after all the components that it has successors in (Lines 1-6).
    ///
    /// This is Tarjan's algorithm on the parent edges, started at `v`. Along
    /// these edges it reaches exactly the ancestors, and it yields each
    /// component after the ones that it has parents in, which is the reverse
    /// of the order that is needed. It keeps its own stack of calls instead
    /// of recursing, as the paths of the graph can be long.
    fn components(&self, v: usize) -> Vec<Vec<usize>> {
        // The visited nodes are numbered in the order of their first visit
        let mut number: HashMap<usize, usize> = HashMap::from([(v, 0)]);
        let mut order = vec![v];
        // The smallest number that is known to be in the component of a node
        let mut low = vec![0];
        // The visited nodes whose component is not complete yet
        let mut stack = vec![0];
        let mut on_stack = vec![true];
        // The nodes that are being visited, each with the next of its parents
        let mut calls = vec![(0, 0)];
        let mut components = vec![];
        while let Some(call) = calls.last_mut() {
            let (i, next) = *call;
            call.1 += 1;
            match self.nodes[order[i]].parents.get(next) {
                Some(&p) => match number.get(&p) {
                    Some(&j) => {
                        if on_stack[j] {
                            low[i] = low[i].min(j);
                        }
                    }
                    None => {
                        let j = order.len();
                        number.insert(p, j);
                        order.push(p);
                        low.push(j);
                        stack.push(j);
                        on_stack.push(true);
                        calls.push((j, 0));
                    }
                },
                // All parents of the node are done
                None => {
                    calls.pop();
                    if let Some(&(caller, _)) = calls.last() {
                        low[caller] = low[caller].min(low[i]);
                    }
                    if low[i] == i {
                        // The node is the first of its component, and the
                        // rest of it is what the stack holds above the node
                        let mut component = vec![];
                        loop {
                            let j = stack.pop().unwrap();
                            on_stack[j] = false;
                            component.push(order[j]);
                            if j == i {
                                break;
                            }
                        }
                        components.push(component);
                    }
                }
            }
        }
        components.reverse();
        components
    }
}
