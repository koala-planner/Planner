use std::env;

extern crate bit_vec;

mod domain;
mod heuristics;
mod relaxation;
mod search;

use crate::search::fixed_method::heuristic_factory;
use crate::search::harp::{HARPParams, HARPResult};
use crate::search::htn_andstar::{FrontierOrder, SearchOrder, TiebreakerKind};
use crate::search::{HeuristicType, SearchResult};
use domain::{read_json_domain, FONDProblem};
use search::{
    astar::AStarResult,
    goal_checks::is_goal_strong_od,
    search_node::get_successors_systematic,
};

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        println!("The path to the problem file is not given.");
        return;
    }
    let problem = read_json_domain(&args[1]);

    if args.iter().any(|s| s == "--frontier-order")
        && !matches!(args.get(2).map(String::as_str), Some("--andstar" | "--andstar-fond"))
    {
        eprintln!("--frontier-order requires --andstar or --andstar-fond");
        std::process::exit(2);
    }

    // Shared heuristic parsing across all solver modes
    let h_type: HeuristicType = args
        .iter()
        .find_map(|a| match a.as_str() {
            "--add"   => Some(HeuristicType::HAdd),
            "--max"   => Some(HeuristicType::HMax),
            "--ff"    => Some(HeuristicType::HFF),
            "--lmcut" => Some(HeuristicType::HLMCut),
            _ => None,
        })
        .unwrap_or_else(|| panic!("Expected a heuristic flag: --ff | --add | --max | --lmcut"));

    match args.get(2) {
        Some(flag) => match flag.as_str() {
            "--fixed" => {
                println!("Running fixed method solver");
                fixed_method(&problem, heuristic_factory::create_function_with_heuristic(h_type.as_classical_fn()))
            }
            "--flexible-acyclic" => {
                println!("Running AO* flexible solver");
                ao_star(&problem, h_type)
            }
            "--flexible-cyclic" => {
                println!("Running CFC_REV* flexible solver");
                cfc_rev_star(&problem, h_type)
            }
            "--andstar" | "--andstar-fond" => {
                if let Err(message) = htn_andstar(&problem, h_type, &args, flag == "--andstar") {
                    eprintln!("{message}");
                    std::process::exit(2);
                }
            }
            "--harp" => {
                println!("Running HARP threshold solver");
                harp(&problem, h_type, harp_params(&args))
            }
            "--fixed-ld" => {
                println!("Running fixed strong-LD solver");
                fixed_ld(&problem, heuristic_factory::create_function_with_heuristic(h_type.as_classical_fn()))
            }
            _ => panic!("Did not recognise flag {}", flag),
        },
        None => ao_star(&problem, h_type),
    }
}

fn cfc_rev_star(problem: &FONDProblem, h_type: HeuristicType) {
    let cost = search::find_strong_sol(problem, h_type);
    print!("{}", cost);
    // print!("{}", stats);
    // match solution {
    //     SearchResult::Success(policy) => {
    //         println!("makespan: {}", policy.makespan);
    //         println!("policy entries: {}", policy.transitions.len());
    //         print!("{}", policy);
    //     }
    //     SearchResult::NoSolution => {
    //         println!("Problem has no solution");
    //     }
    // }
}

fn ao_star(problem: &FONDProblem, h_type: HeuristicType) {
    let (solution, stats) = search::AOStarSearch::run(problem, h_type);
    print!("{}", stats);
    match solution {
        SearchResult::Success(policy) => {
            println!("makespan: {}", policy.makespan);
            println!("policy entries: {}", policy.transitions.len());
            print!("{}", policy);
        }
        SearchResult::NoSolution => {
            println!("Problem has no solution");
        }
    }
}

fn htn_andstar(
    problem: &FONDProblem,
    h_type: HeuristicType,
    args: &[String],
    probabilistic: bool,
) -> Result<(), String> {
    let option = |flag: &str, default: &str| {
        match args.iter().position(|s| s == flag) {
            None => Ok(default.to_string()),
            Some(i) => args.get(i + 1).filter(|s| !s.starts_with("--")).cloned()
                .ok_or_else(|| format!("{flag} requires a value")),
        }
    };
    let tiebreaker = match option("--tiebreak", "none")?.as_str() {
        "none" => TiebreakerKind::NoTiebreak,
        "policy-size" => TiebreakerKind::PolicySize,
        "smallest-policy-size" => TiebreakerKind::SmallestPolicySize,
        "closure" => TiebreakerKind::ClosureFirst,
        "combined" => TiebreakerKind::Combined,
        other => return Err(format!("Unknown --tiebreak '{other}'. Use none, policy-size, smallest-policy-size, closure or combined.")),
    };
    let frontier = option("--frontier-order", "fifo")?.parse::<FrontierOrder>()?;
    let order = SearchOrder { tiebreaker, frontier };
    let threshold = if probabilistic {
        println!("Running HTN-AND* MaxProb solver");
        let value = option("--threshold", "1")?;
        Some(value.parse::<f64>().map_err(|_| format!("Invalid --threshold '{value}'"))?)
    } else {
        println!("Running HTN-AND* FOND solver");
        None
    };
    println!("Tiebreaker: {tiebreaker:?}");
    println!("Frontier order: {frontier:?}");
    let (solution, stats) = match threshold {
        None => search::htn_andstar::run(problem, h_type, order),
        Some(rho) => search::htn_andstar::run_maxprob(problem, h_type, order, rho)?,
    };
    print!("{}", stats);
    match solution {
        SearchResult::Success(x) => {
            println!("makespan: {}", x.makespan);
            println!("policy entries: {}", x.transitions.len());
            print!("{}", x);
            if threshold.is_some() {
                println!("MaxProb: {}", x.success_probability);
            }
        }
        SearchResult::NoSolution => {
            if let Some(rho) = threshold {
                println!("No solution meets the probability threshold of {rho}");
            } else {
                println!("Problem has no solution");
            }
        }
    }
    Ok(())
}

/// The parameters of HARP: the defaults, replaced by the values of the flags
/// --threshold, --budget, --k and --dmax where they are given.
fn harp_params(args: &[String]) -> HARPParams {
    let defaults = HARPParams::default();
    let params = HARPParams {
        threshold: value_of(args, "--threshold").unwrap_or(defaults.threshold),
        budget: value_of(args, "--budget").unwrap_or(defaults.budget),
        k: value_of(args, "--k").unwrap_or(defaults.k),
        d_max: value_of(args, "--dmax").unwrap_or(defaults.d_max),
    };
    if !(0.0..=1.0).contains(&params.threshold) {
        panic!("--threshold is a probability, between 0 and 1");
    }
    if params.k == 0 || params.d_max == 0 {
        panic!("--k and --dmax are at least 1");
    }
    params
}

/// The value that follows `flag` on the command line, if the flag is given.
fn value_of<T: std::str::FromStr>(args: &[String], flag: &str) -> Option<T> {
    let i = args.iter().position(|x| x == flag)?;
    let value = args
        .get(i + 1)
        .unwrap_or_else(|| panic!("{} needs a value", flag));
    match value.parse() {
        Ok(value) => Some(value),
        Err(_) => panic!("Cannot read the value '{}' of {}", value, flag),
    }
}

fn harp(problem: &FONDProblem, h_type: HeuristicType, params: HARPParams) {
    println!("Threshold: {}", params.threshold);
    let (result, stats) = search::harp::run(problem, h_type, &params);
    print!("{}", stats);
    match result {
        HARPResult::Yes(policy) => {
            println!("Answer: yes, the policy reaches the threshold");
            println!("makespan: {}", policy.makespan);
            println!("policy entries: {}", policy.transitions.len());
            print!("{}", policy);
        }
        HARPResult::No => {
            println!("Answer: no, the problem has no policy that reaches the threshold");
        }
        HARPResult::Unknown(policy, hi) => {
            println!("Answer: unknown, the budget of {} iterations is spent", params.budget);
            println!("upper bound: {:.4}", hi);
            println!("makespan: {}", policy.makespan);
            println!("policy entries: {}", policy.transitions.len());
            print!("{}", policy);
        }
    }
}

fn fixed_method(problem: &FONDProblem, heuristic: heuristic_factory::HeuristicFn) {
    let (solution, stats) = search::fixed_method::astar::a_star_search(
        &problem,
        heuristic,
        get_successors_systematic,
        || 1.0,
        is_goal_strong_od,
    );
    println!("{}", stats);
    if let AStarResult::Strong(policy) = solution {
        println!("Solution was found");
        println!("# of policy entries: {}", policy.transitions.len());
        println!("Success probability: {:.4}", policy.success_probability);
    } else {
        println!("Problem has no solution");
    }
}

fn fixed_ld(problem: &FONDProblem, heuristic: heuristic_factory::HeuristicFn) {
    use search::fixed_method::goal_checks::is_goal_strong_ld;
    let (solution, stats) = search::fixed_method::astar::a_star_search(
        &problem,
        heuristic,
        get_successors_systematic,
        || 1.0,
        is_goal_strong_ld,
    );
    println!("{}", stats);
    if let AStarResult::Strong(policy) = solution {
        println!("Solution was found");
        println!("# of policy entries: {}", policy.transitions.len());
        println!("Success probability: {:.4}", policy.success_probability);
        print!("{}", policy);
    } else {
        println!("Problem has no solution");
    }
}
