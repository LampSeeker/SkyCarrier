import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from hierarchy_report import interval, iqm, read, summarize, write


class StudyTest(unittest.TestCase):
    def test_fractional_iqm_and_intervals(self):
        self.assertAlmostEqual(iqm([100, 1, 2, 10, -20]), 4.1)
        self.assertEqual(interval([0, 0, 0]), (0, 0))
        self.assertEqual(interval([1]), ("", ""))

    def test_pairing_and_missing_episode(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            (root/"study.json").write_text('{"seeds":[1,2],"arms":["constrained"],"rounds":1,"evaluation_seeds":[8,9]}')
            write(root/"runs.csv", [dict(arm="constrained", train_seed=s, initial_sha256=str(s)) for s in (1,2)])
            for s in (1,2):
                run = root/f"constrained-{s}"
                run.mkdir()
                write(run/"training.csv", [dict(round=1)])
                rows = []
                for t in (8,9):
                    for stage in (7,8):
                        for mode in ("full","silent","rule_assignment","rule_worker"):
                            r = dict(stage=stage,seed=t,mode=mode,rounds=1,invalid=0,aircraft_seconds=3,ticks=90,
                                     received=0,changed=0,peak_aircraft=2,p50_ms=1,p95_ms=2,p99_ms=3,
                                     separation=0,stability=0,intervention=0,overlap_s=0,hull_contact_s=0,
                                     terrain_s=0,reverse_s=0,stall_s=0)
                            r["return"] = s*10 + t + (mode == "silent")
                            rows.append(r)
                write(run/"benchmark.csv",rows)
            summarize(root)
            result = next(r for r in read(root/"summary.csv") if r["mode"]=="silent" and r["metric"]=="return")
            self.assertEqual(int(result["n"]),2)
            self.assertEqual(float(result["mean"]),24.5)
            self.assertEqual(float(result["delta_low95"]),1)
            self.assertEqual(float(result["delta_high95"]),1)
            write(run/"benchmark.csv",rows[:-1])
            with self.assertRaisesRegex(ValueError,"Missing"):
                summarize(root)


if __name__ == "__main__":
    unittest.main()
