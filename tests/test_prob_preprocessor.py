"""Keep omitted probability mass through the HDDL pipeline."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from serializer.prob_preprocessor import _parse_probabilistic_block, preprocess

ROOT = Path(__file__).resolve().parents[1]


class ProbabilityRemainderTests(unittest.TestCase):
    def test_remainder(self):
        for block, probabilities, effects in [
            ("0.5 (goal)", [0.5, 0.5], "(goal) (and)"),
            ("0.8 (goal)", [0.8, 0.2], "(goal) (and)"),
            ("0.9999999999999999 (goal)", [0.9999999999999999, 1e-16], "(goal) (and)"),
            ("0.2 (a) 0.3 (b)", [0.2, 0.3, 0.5], "(a) (b) (and)"),
            ("0.5 (goal) 0.5 (and)", [0.5, 0.5], "(goal) (and)"),
            ("1 (goal)", [1.0], "(goal)"),
            ("0 (goal)", [0.0, 1.0], "(goal) (and)"),
            ("0.01 (a) 0.29 (b) 0.70 (c)", [0.01, 0.29, 0.70], "(a) (b) (c)"),
            ("0.1 (a) 0.2 (b) 0.7 (c)", [0.1, 0.2, 0.7], "(a) (b) (c)"),
        ]:
            with self.subTest(block=block):
                self.assertEqual(
                    _parse_probabilistic_block(f"(probabilistic {block})"),
                    (probabilities, f"(oneof {effects})"),
                )

    def test_noop_survives_grounding(self):
        with tempfile.TemporaryDirectory() as directory:
            tmp = Path(directory)
            domain = tmp / "domain.hddl"
            domain.write_text("""(define (domain remainder)
              (:requirements :hierarchy)
              (:predicates (goal))
              (:action b :parameters () :precondition ()
                :effect (probabilistic 0.5 (goal))))""")
            problem = tmp / "problem.hddl"
            problem.write_text("""(define (problem remainder-test)
              (:domain remainder)
              (:htn :parameters () :ordered-subtasks (and (b)))
              (:init) (:goal (goal)))""")
            cleaned, probabilities = preprocess(domain)
            try:
                parsed = subprocess.run(
                    [str(ROOT / "parser/pandaPIparser"), "-k", cleaned, str(problem)],
                    capture_output=True, check=True,
                )
            finally:
                Path(cleaned).unlink()
            (tmp / "parsed.htn").write_bytes(parsed.stdout)
            subprocess.run(
                [str(ROOT / "grounder/pandaPIgrounder/pandaPIgrounder"),
                 str(tmp / "parsed.htn"), str(tmp / "model.sas")],
                capture_output=True, check=True,
            )
            (tmp / "probabilities.json").write_text(json.dumps(probabilities))
            subprocess.run(
                [sys.executable, str(ROOT / "serializer/htn_parser.py"),
                 str(tmp / "model.sas"), str(tmp / "model.json"),
                 str(tmp / "probabilities.json")],
                capture_output=True, check=True,
            )
            action = json.loads((tmp / "model.json").read_text())["actions"]["b[]"]
            self.assertEqual(action["probability"], [0.5, 0.5])
            self.assertEqual(len(action["effects"]), 2)
            self.assertEqual(action["effects"][0]["add_eff"]["unconditional"], ["+goal[]"])
            self.assertEqual(action["effects"][1], {
                "add_eff": {"unconditional": [], "conditional": []},
                "del_eff": {"unconditional": [], "conditional": []},
            })


if __name__ == "__main__":
    unittest.main()
