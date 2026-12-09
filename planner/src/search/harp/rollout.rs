use std::cmp::Reverse;

use super::search::{F, HARP};

impl HARP<'_> {
    /// Rollout(n, d_max), Algorithm 2: a probe that starts at `n` and visits
    /// at most `d_max` nodes. It expands the visited nodes that are still
    /// open, and it ends early at a solved node.
    pub(super) fn rollout(&mut self, n: usize, d_max: u32) {
        let mut v = n;
        for _ in 0..d_max {
            // Line 3
            if self.is_open(v) {
                // Line 4
                self.closed.insert(v);
                self.n_open -= 1;
                // Lines 5 and 7-10: the expansion also puts the successors
                // that it generates into both open lists
                self.expand(v);
                // Lines 6 and 11-12: the bounds can only have changed if
                // there is no successor, or if one of them is closed or solved
                let node = &self.graph.nodes[v];
                if node.successors().next().is_none() || node.successors().any(|s| !self.is_open(s))
                {
                    self.graph.revise(v);
                }
            }
            // Line 13
            if self.graph.nodes[v].solved {
                break;
            }
            // Line 14
            let successors = self.graph.nodes[v].successors();
            match successors.max_by_key(|&s| F(self.graph.nodes[s].f())) {
                Some(best) => v = best,
                None => break,
            }
        }
    }

    /// Pop(Open_f): takes the node with the largest f out of the list. A
    /// node stays in the heap after a probe has closed it, so such entries
    /// are dropped on the way.
    pub(super) fn pop_f(&mut self) -> Option<usize> {
        while let Some((_, Reverse(n))) = self.open_f.pop() {
            if self.is_open(n) {
                return Some(n);
            }
        }
        None
    }

    /// Pop(Open_d): takes the node with the smallest depth out of the list,
    /// in the same way as `pop_f`.
    pub(super) fn pop_d(&mut self) -> Option<usize> {
        while let Some(Reverse((_, n))) = self.open_d.pop() {
            if self.is_open(n) {
                return Some(n);
            }
        }
        None
    }

    /// The node is in the open lists: it is neither closed nor solved.
    fn is_open(&self, n: usize) -> bool {
        !self.closed.contains(&n) && !self.graph.nodes[n].solved
    }
}
