# About
Koala solves Fully Observable Non Deterministic (FOND) Hierarchical Task Network (HTN) planning problems, expressed in the formalism presented by Chen and Bercher[^1]. Syntactically, the inputs are written down in an extended version of Hierarchical Domain Description Language (HDDL)[^4], where ```oneof``` keyword is used to denote non-deterministic effects. Grounding is done using an unchanged version of PANDA's grounder[^3]. The underlying algorithm is AO* with support for various heuristics[^2].

# Installation
To build the [parser](https://github.com/panda-planner-dev/pandaPIparser) and the [grounder](https://github.com/panda-planner-dev/pandaPIgrounder), follow the instructions on their respective pages. 

To planner is written is Rust. To build it, install Rust from the official website, and run the following command in the ```/planner``` directory.

```cargo make```

# Usage
To solve a planning problem ```/path/to/file/problem.hddl``` in domain ```/path/to/file/doamin.hddl```, on a machine where ```python``` is defined to be an instance of Python 3 interpreter, run the following command.

```python solve.py /path/to/file/doamin.hddl /path/to/file/problem.hddl```

## AND* policies

Use `--andstar-fond` for a strong-cyclic policy under fair outcomes. Every
reachable configuration must have a path to completion. Use `--andstar` to
maximise the probability of completing the task network. Its inclusive
`--threshold` defaults to 1. Set it to 0 to allow any success probability.

```sh
cargo build --release --locked --manifest-path planner/Cargo.toml
python3 solve.py tests/coin/domain.hddl tests/coin/problem.hddl --andstar --ff --threshold 0.36
planner/target/release/planner planner/test_domains/fond_lights_01.json --andstar-fond --ff
```

The coin problem needs two heads in succession. Its optimum is 0.36, so a
threshold of 0.37 rules it out. Use complete probability distributions, including
any explicit no-op outcomes. MaxProb evaluates retries by propagating probability
through strongly connected components of each partial policy. A cycle with no
exit contributes zero. A finite solution need not exist for an unbounded
recursive task network, and the search may run indefinitely.

In both modes, `--frontier-order` selects a decision within a partial policy.
The default `fifo` takes the oldest decision and `lifo` takes the newest.
Use `min-h` for the lowest heuristic value or `fewest-alternatives` for the
fewest applicable executions and decompositions. Ties keep FIFO order.
`--tiebreak` controls a separate choice between equally ranked partial policies.
Use `policy-size` to prefer more assignments or `smallest-policy-size` for
fewer. Use `closure` for fewer unresolved decisions and `combined` for more
assignments followed by fewer unresolved decisions. The default is `none`.

Both modes record choices of methods and executions. A sole applicable primitive
with no competing method executes automatically. The policy omits those forced steps.

# References
[^1]: [Flexible FOND HTN Planning: A Complexity Analysis](https://bercher.net/publications/2022/Chen2022FlexibleFONDHTNs.pdf)

[^2]: [Laying the Foundations for Solving FOND HTN problems: Grounding, Search, Heuristics (and Benchmark Problems)](#)

[^3]: [On Succinct Groundings of HTN Planning Problems](https://ojs.aaai.org/index.php/AAAI/article/view/6529)

[^4]: [HDDL: An Extension to PDDL for Expressing Hierarchical Planning Problems](https://staff.fnwi.uva.nl/g.behnke/papers/Hoeller2020HDDL.pdf)