import importlib.util
from pathlib import Path
import unittest

root = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('evaluation', root/'tools/evaluate_sar.py')
evaluation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(evaluation)


class Scoring(unittest.TestCase):
    def test_duplicate_person_does_not_count_twice(self):
        run = root/'src/typhon_sim/worlds'
        result = evaluation.score_people(run,[dict(id=i,xy=[2.53,3.8]) for i in ['H01','H02',None]])
        self.assertEqual(result,dict(confirmed=2,matched=1,unmatched=1,evidence_pairs=0))
