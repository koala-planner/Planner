"""End to end: solve.py takes an HDDL domain with a probabilistic effect that
holds a conditional effect through the parser, the grounder and the serializer
to HARP.

Run from the code directory: python3 -m pytest tests
"""
import subprocess
import sys
from pathlib import Path

CODE = Path(__file__).resolve().parent.parent


def solve(threshold):
    """Runs solve.py with HARP on the coin problem; returns all that it prints."""
    command = [
        sys.executable, "solve.py",
        "tests/coin/domain.hddl", "tests/coin/problem.hddl",
        "--harp", "--threshold", threshold,
    ]
    result = subprocess.run(command, cwd=CODE, capture_output=True, text=True)
    return result.stdout + result.stderr


def test_two_heads_in_a_row():
    # solve.py runs the binary that it finds, so build the present sources
    subprocess.run(["cargo", "build", "--release"], cwd=CODE / "planner", check=True)

    # A toss shows heads with .6 and wins only after heads, so two tosses win
    # with .6 * .6. Other readings of the domain give other values: 0 without
    # the conditional effect, .84 if it always holds, .16 if the probabilities
    # are swapped and .25 if they are lost.
    output = solve("0.36")
    assert "Answer: yes" in output, output
    assert "success probability: 0.3600" in output, output
    # The policy tosses the coin of the domain, not one action per outcome
    assert "Task: toss[]" in output and "Task: collect[]" in output, output
    assert "fond_act__" not in output, output

    output = solve("0.37")
    assert "Answer: no" in output, output
