"""Exercise AND* through the HDDL pipeline, including conditional outcomes."""

from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]


def test_andstar_two_heads():
    subprocess.run(["cargo", "build", "--release", "--locked"], cwd=ROOT / "planner", check=True)
    for threshold in ["0.36", "0.37"]:
        run = subprocess.run(
            [sys.executable, "solve.py", "tests/coin/domain.hddl", "tests/coin/problem.hddl",
             "--andstar", "--ff", "--threshold", threshold],
            cwd=ROOT, capture_output=True, text=True, check=True,
        )
        # Winning requires two consecutive heads, each with probability 0.6.
        if threshold == "0.36":
            assert "MaxProb: 0.36" in run.stdout, run.stdout + run.stderr
        else:
            assert "No solution meets the probability threshold" in run.stdout, run.stdout + run.stderr
