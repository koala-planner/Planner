use std::collections::{HashMap, HashSet};

#[derive(Clone)]
pub enum NodeType {
    AND,
    OR,
}

#[derive(Clone)]
struct SearchNode<T: Eq> {
    n_type: NodeType,
    state: T,
    f: f32,
    fnew: f32,
    h: f32,
    found: bool,
    solved: bool,
}

impl<T: Eq> PartialEq for SearchNode<T> {
    fn eq(&self, other: &Self) -> bool {
        self.state == other.state
    }
}

pub struct INode<T: Eq> {
    pub state: T,
    pub n_type: NodeType,
}

struct SearchGraph<T: Eq> {
    nodes: Vec<SearchNode<T>>,
    edges: HashMap<usize, HashSet<usize>>,
    costs: HashMap<(usize, usize), f32>,
    marks: HashSet<(usize, usize)>,
    parents: HashMap<usize, HashSet<usize>>,
}

impl<T: Eq> SearchGraph<T> {
    fn new(init: SearchNode<T>) -> SearchGraph<T> {
        Self {
            nodes: vec![init],
            edges: HashMap::new(),
            costs: HashMap::new(),
            marks: HashSet::new(),
            parents: HashMap::new(),
        }
    }
    fn add_node(&mut self, n: SearchNode<T>) -> usize {
        let id = self.nodes.len();
        self.nodes.push(n);
        id
    }

    fn add_edge(&mut self, parent: usize, child: usize, cost: f32, marked: bool) {
        // Add children
        if let Some(children) = self.edges.get_mut(&parent) {
            children.insert(child);
        } else {
            self.edges.insert(parent, HashSet::from_iter(vec![child]));
        }
        // Add parent (inverse of children)
        if let Some(parents) = self.parents.get_mut(&child) {
            parents.insert(parent);
        } else {
            self.parents.insert(child, HashSet::from_iter(vec![parent]));
        }
        // set cost
        self.costs.insert((parent, child), cost);
        // mark, if needed
        if marked {
            self.marks.insert((parent, child));
        }
    }

    fn get_init(&mut self) -> &mut SearchNode<T> {
        &mut self.nodes[0]
    }
    fn get_tip(&self) -> usize {
        // BFS from root following marked arcs:
        //   - OR node: descend only into its marked child
        //   - AND node: descend into all children
        let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
        let mut visited: HashSet<usize> = HashSet::new();
        queue.push_back(0);
        visited.insert(0);

        while let Some(id) = queue.pop_front() {
            let children = self.get_children(self.get_node(id));

            // No outgoing arcs => never expanded => this is a tip.
            if children.is_empty() {
                if !self.get_node(id).solved {
                    return id;
                }
                continue;
            }

            if self.is_or(self.get_node(id)) {
                // Follow only the marked arc.
                for c in children {
                    if self.is_marked(id, c) && visited.insert(c) {
                        queue.push_back(c);
                    }
                }
            } else {
                // AND node: follow all children.
                for c in children {
                    if visited.insert(c) {
                        queue.push_back(c);
                    }
                }
            }
        }
        panic!("get_tip: no unsolved tip node found in marked psg");
    }
    fn get_id(&self, node: &SearchNode<T>) -> Option<usize> {
        for (i, n) in self.nodes.iter().enumerate() {
            if node == n {
                return Some(i);
            }
        }
        None
    }
    fn expand(&mut self, p: usize, successors: Vec<(SearchNode<T>, f32)>) {
        let mut arcs = vec![];
        for (successor, cost) in successors.into_iter() {
            let id = match self.get_id(&successor) {
                Some(id) => id,
                None => self.add_node(successor),
            };
            arcs.push((id, cost));
        }
        for (id, cost) in arcs {
            self.add_edge(p, id, cost, false);
        }
    }
    fn is_or(&self, node: &SearchNode<T>) -> bool {
        if let NodeType::OR = node.n_type {
            true
        } else {
            false
        }
    }
    fn is_and(&self, node: &SearchNode<T>) -> bool {
        if let NodeType::AND = node.n_type {
            true
        } else {
            false
        }
    }
    fn is_marked(&self, p: usize, c: usize) -> bool {
        self.marks.contains(&(p, c))
    }
    fn predecessors(&self, node: usize) -> HashSet<usize> {
        match self.parents.get(&node) {
            Some(parents) => parents.clone(),
            None => HashSet::new(),
        }
    }
    fn arc_cost(&self, p: &SearchNode<T>, s: &SearchNode<T>) -> f32 {
        let p_id = self.get_id(p).unwrap();
        let s_id = self.get_id(s).unwrap();
        if let Some(cost) = self.costs.get(&(p_id, s_id)) {
            return *cost;
        } else {
            panic!("Arc Cost not found")
        }
    }
    fn get_children(&self, node: &SearchNode<T>) -> HashSet<usize> {
        let node_id = self.get_id(node).unwrap();
        if let Some(children) = self.edges.get(&node_id) {
            return children.clone();
        } else {
            return HashSet::new();
        }
    }

    fn get_node(&self, m: usize) -> &SearchNode<T> {
        &self.nodes[m]
    }

    fn get_mut_node(&mut self, m: usize) -> &mut SearchNode<T> {
        &mut self.nodes[m]
    }

    fn mark(&mut self, p_id: usize, c_id: usize) {
        let is_or = self.is_or(self.get_node(p_id));
        if is_or {
            // OR: mark (p_id, c_id) and unmark the other outgoing arcs
            let mut to_be_removed = HashSet::new();
            for (v1, v2) in self.marks.iter() {
                if *v1 == p_id {
                    to_be_removed.insert((*v1, *v2));
                }
            }
            for item in to_be_removed {
                self.marks.remove(&item);
            }
            self.marks.insert((p_id, c_id));
        } else {
            // AND: mark (p_id, c_id); siblings stay as they are
            self.marks.insert((p_id, c_id));
        }
    }
    fn len(&self) -> usize {
        self.nodes.len()
    }
}

pub fn cfc_rev<F, H, Q, T: Eq>(init: INode<T>, succ: F, heuristic: H, is_terminal: Q) -> f32
where
    F: Fn(&T) -> Vec<(INode<T>, f32)>,
    H: Fn(&T) -> f32,
    Q: Fn(&T) -> bool,
{
    // CFC1
    let init_node = SearchNode {
        solved: is_terminal(&init.state),
        h: 0.0, // Alternatively, h: heuristic(&init.state)
        n_type: init.n_type,
        state: init.state,
        f: 0.0,
        fnew: 0.0,
        found: false,
    };
    let mut g_prime = SearchGraph::new(init_node);

    // CFC2
    while !g_prime.get_init().solved && !g_prime.get_init().f.is_infinite() {
        // CFC2.1
        let n = g_prime.get_tip();
        let S = succ(&g_prime.get_node(n).state)
            .into_iter()
            .map(|(inode, c)| {
                let node = SearchNode {
                    h: heuristic(&inode.state),
                    solved: is_terminal(&inode.state),
                    n_type: inode.n_type,
                    state: inode.state,
                    f: 0.0,
                    fnew: 0.0,
                    found: true,
                };
                (node, c)
            })
            .collect();
        g_prime.expand(n, S);
        /* INITIALIZATION OF POTENTIALLY REVISABLE NODES */
        // CFC2.2
        let mut Z = HashSet::from_iter(vec![n]);
        // build revisable of n
        build_revisable(&mut g_prime, &mut Z, n);
        for z in Z.iter() {
            g_prime.get_mut_node(*z).found = false;
        }
        /* LOCAL COST REVISION TO INITIALIZE OPEN NODES */
        let mut O: HashSet<usize> = HashSet::new();
        init_open(&mut g_prime, &mut Z, &mut O, n);
        /* DEFINITIVE COST ASSIGNMENT AND ARC MARKING */
        // CFC 2.3
        while !O.is_empty() {
            let mut min_val = f32::INFINITY;
            let mut min_id = 0;
            for i in O.iter() {
                let i_node = g_prime.get_node(*i);
                if i_node.fnew < min_val {
                    min_val = i_node.fnew;
                    min_id = *i;
                }
            }
            O.remove(&min_id);
            let m = min_id;
            if g_prime.is_or(g_prime.get_node(m)) {
                // find which child produced the fnew
                let successors_m = g_prime.get_children(g_prime.get_node(m));
                let mut m0 = None;
                for child_id in successors_m.iter() {
                    let child_node = g_prime.get_node(*child_id);
                    let c = g_prime.arc_cost(g_prime.get_node(m), &child_node);
                    let rhs = c + child_node.fnew.max(child_node.h);
                    if rhs == g_prime.get_node(m).fnew {
                        m0 = Some(g_prime.get_id(child_node).unwrap());
                    }
                }
                let m0 = m0.unwrap();
                g_prime.mark(m, m0);
                if g_prime.get_node(m0).solved {
                    g_prime.get_mut_node(m).solved = true;
                }
            }

            if g_prime.get_node(m).fnew > g_prime.get_node(m).f {
                g_prime.get_mut_node(m).f = g_prime.get_node(m).fnew;
            } else {
                if g_prime.get_node(m).solved {
                    solved_propagation(&mut g_prime, m);
                    prune_revisable(&mut g_prime, &mut Z, m);
                }
            }
            // cost propagation of m
            cost_propagation(&mut g_prime, &mut Z, &mut O, m, n);
        }
        for z in Z.iter() {
            let is_found = g_prime.get_node(*z).found;
            if is_found == false {
                g_prime.get_mut_node(*z).f = f32::INFINITY;
            }
        }
    }
    return g_prime.get_init().f;
}

fn build_revisable<T: Eq>(g: &mut SearchGraph<T>, Z: &mut HashSet<usize>, m: usize) {
    let preds: Vec<usize> = g
        .predecessors(m)
        .into_iter()
        .filter(|p| !Z.contains(p))
        .collect();
    for p in preds {
        if g.is_marked(p, m) {
            Z.insert(p);
            build_revisable(g, Z, p);
        }
    }
}

fn init_open<T: Eq>(
    g: &mut SearchGraph<T>,
    Z: &mut HashSet<usize>,
    O: &mut HashSet<usize>,
    m: usize,
) {
    let is_empty = !g.get_children(g.get_node(m)).iter().any(|c| Z.contains(c));
    if g.is_and(g.get_node(m)) && is_empty {
        let mut sum: f32 = 0.0;
        let children = g.get_children(g.get_node(m)).clone();
        for child in children {
            let child_node = g.get_node(child);
            let rhs = g.arc_cost(g.get_node(m), child_node) + child_node.h.max(child_node.f);
            sum += rhs;
            g.mark(m, child);
        }
        g.get_mut_node(m).fnew = sum;
        if g.get_children(g.get_node(m))
            .iter()
            .all(|x| g.get_node(*x).solved)
        {
            g.get_mut_node(m).solved = true;
        }
        O.insert(m);
        if g.get_node(m).fnew > g.get_node(m).f {
            let preds = g.predecessors(m);
            for pred in preds {
                if !O.contains(&pred) && g.is_marked(pred, m) {
                    init_open(g, Z, O, pred);
                }
            }
        }
    } else {
        let z_set: HashSet<usize> = Z.iter().copied().collect();
        let has_child_not_in_z = g
            .get_children(g.get_node(m))
            .iter()
            .any(|c| !z_set.contains(c));
        if g.is_or(g.get_node(m)) && has_child_not_in_z {
            let m_fnew = g
                .get_children(g.get_node(m))
                .into_iter()
                .filter(|c| !Z.contains(c)) // S(m) \ Z
                .map(|c| {
                    let child = g.get_node(c);
                    g.arc_cost(g.get_node(m), child) + child.h.max(child.f)
                })
                .fold(f32::INFINITY, f32::min);
            g.get_mut_node(m).fnew = m_fnew;
            O.insert(m);
            if g.get_node(m).fnew > g.get_node(m).f {
                let preds = g.predecessors(m);
                for pred in preds {
                    if !O.contains(&pred) && g.is_marked(pred, m) {
                        init_open(g, Z, O, pred);
                    }
                }
            }
        } else {
            g.get_mut_node(m).fnew = f32::INFINITY;
            for p in g.predecessors(m) {
                if g.is_marked(p, m) && !O.contains(&p) {
                    init_open(g, Z, O, p);
                }
            }
        }
    }
}

fn solved_propagation<T: Eq>(g: &mut SearchGraph<T>, node: usize) {
    let preds = g.predecessors(node);
    for p in preds {
        if !g.is_marked(p, node) {
            continue;
        }
        if g.get_node(p).solved {
            continue;
        }

        let should_solve = if g.is_and(g.get_node(p)) {
            g.get_children(g.get_node(p))
                .iter()
                .all(|&c| g.get_node(c).solved)
        } else {
            true
        };

        if should_solve {
            g.get_mut_node(p).solved = true;
            solved_propagation(g, p);
        }
    }
}

fn prune_revisable<T: Eq>(g: &mut SearchGraph<T>, Z: &mut HashSet<usize>, m: usize) {
    Z.remove(&m);

    // collect predecessors of m along marked arcs that are still in Z
    let preds: Vec<usize> = g
        .predecessors(m)
        .into_iter()
        .filter(|&p| Z.contains(&p) && g.is_marked(p, m))
        .collect();

    for p in preds {
        // (p is AND and S(p) ∩ Z = ∅) or (p is OR)
        let p_node = g.get_node(p);
        let condition = if g.is_and(p_node) {
            g.get_children(p_node).iter().all(|c| !Z.contains(c)) // S(p) ∩ Z = ∅
        } else {
            true // p is an OR node
        };

        if condition {
            // fnew(p) := f(p)
            let f_p = g.get_node(p).f;
            g.get_mut_node(p).fnew = f_p;
            prune_revisable(g, Z, p);
        }
    }
}

fn cost_propagation<T: Eq>(
    g: &mut SearchGraph<T>,
    Z: &mut HashSet<usize>,
    O: &mut HashSet<usize>,
    m: usize,
    n: usize,
) {
    g.get_mut_node(m).found = true;
    let preds: Vec<usize> = g
        .predecessors(m)
        .iter()
        .filter(|x| g.get_node(**x).found == false)
        .cloned()
        .collect();
    for p in preds.iter() {
        if Z.contains(p) {
            let S_p: Vec<usize> = g.get_children(g.get_node(*p)).iter().copied().collect();
            let all_found = S_p.iter().all(|p_prime| g.get_node(*p_prime).found);
            if all_found {
                if g.is_and(g.get_node(*p)) {
                    let rhs = S_p.iter().fold(0.0, |acc, p_prime| {
                        let p_prime_node = g.get_node(*p_prime);
                        acc + g.arc_cost(g.get_node(*p), p_prime_node)
                            + p_prime_node.h.max(p_prime_node.f)
                    });
                    {
                        g.get_mut_node(*p).fnew = rhs;
                    }
                    if *p == n {
                        for p_prime in S_p.iter() {
                            g.mark(*p, *p_prime);
                        }
                    }
                    if S_p.iter().all(|x| g.get_node(*x).solved) {
                        g.get_mut_node(*p).solved = true;
                    }
                }
                if g.is_or(g.get_node(*p)) {
                    let S_p: Vec<usize> = g.get_children(g.get_node(*p)).iter().copied().collect();
                    let mut min_val = f32::INFINITY;
                    let mut p_0 = None;
                    for p_prime in S_p.iter() {
                        let p_prime_node = g.get_node(*p_prime);
                        let rhs = g.arc_cost(g.get_node(*p), g.get_node(*p_prime))
                            + p_prime_node.h.max(p_prime_node.f);
                        // tie-breaking with a preference toward solved nodes
                        if rhs <= min_val {
                            if rhs == min_val {
                                if !p_prime_node.solved {
                                    continue;
                                }
                            }
                            min_val = rhs;
                            p_0 = Some(p_prime);
                        }
                    }
                    g.get_mut_node(*p).fnew = min_val;
                    g.mark(*p, *p_0.unwrap());
                    if g.get_node(*p_0.unwrap()).solved {
                        g.get_mut_node(*p).solved = true;
                    }
                }
                O.remove(p);
                if g.get_node(*p).fnew > g.get_node(*p).f {
                    let mut p_node = g.get_mut_node(*p);
                    p_node.f = p_node.fnew;
                } else {
                    if g.get_node(*p).solved {
                        solved_propagation(g, *p);
                        prune_revisable(g, Z, *p);
                    }
                }
                cost_propagation(g, Z, O, *p, n);
            } else {
                if g.is_or(g.get_node(*p)) {
                    let cost = g.arc_cost(g.get_node(*p), g.get_node(m))
                        + g.get_node(m).h.max(g.get_node(m).f);
                    if cost < g.get_node(*p).fnew {
                        g.get_mut_node(*p).fnew = cost;
                        if g.get_node(*p).fnew > g.get_node(*p).f {
                            O.insert(*p);
                        } else {
                            O.remove(p);
                            g.mark(*p, m);
                            if g.get_node(m).solved {
                                solved_propagation(g, m);
                            }
                            prune_revisable(g, Z, *p);
                            cost_propagation(g, Z, O, *p, n);
                        }
                    }
                }
            }
        } else {
            O.remove(p);
            cost_propagation(g, Z, O, *p, n);
        }
    }
}
