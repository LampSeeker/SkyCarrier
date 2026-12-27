"""Summarize complete matched studies. The independent unit is a training seed."""
import csv
import json
import math
import random
import statistics as stats
import sys
from pathlib import Path

MODES = ("full", "silent", "rule_assignment", "rule_worker")
METRICS = ("return", "separation", "stability", "intervention", "overlap_s", "hull_contact_s",
           "terrain_s", "reverse_s", "stall_s", "received", "changed", "peak_aircraft", "p95_ms", "p99_ms")


def read(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def iqm(values):
    # Fractional endpoint weights also work with five seeds.
    n = len(values)
    return sum(x * max(0, min(i+1, .75*n)-max(i, .25*n))
               for i, x in enumerate(sorted(values))) / (.5*n)


def interval(values):
    if len(values) < 2:
        return "", ""
    rng = random.Random(6724)
    means = sorted(sum(rng.choices(values, k=len(values))) / len(values) for _ in range(4000))
    return means[99], means[3899]


def write(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def summarize(root):
    cfg = json.loads((root/"study.json").read_text(encoding="utf-8"))
    runs = read(root/"runs.csv")
    seeds, arms, scenarios = cfg["seeds"], cfg["arms"], cfg["evaluation_seeds"]
    pairs = {(arm, seed) for arm in arms for seed in seeds}
    initial = {(r["arm"], int(r["train_seed"])): r["initial_sha256"] for r in runs}
    if set(initial) != pairs or len(runs) != len(pairs):
        raise ValueError("Incomplete or duplicate runs")
    raw, history, samples = [], [], {}
    for arm, seed in sorted(pairs):
        if arm != "scratch" and initial[arm, seed] != initial["constrained", seed]:
            raise ValueError("Unmatched initialization")
        folder = root / f"{arm}-{seed}"
        history.extend(dict(arm=arm, train_seed=seed, **r) for r in read(folder/"training.csv"))
        for r in read(folder/"benchmark.csv"):
            key = arm, seed, int(r["stage"]), r["mode"], int(r["seed"])
            if (key in samples or int(r["rounds"]) != cfg["rounds"] or int(r["invalid"])
                    or float(r["aircraft_seconds"]) <= 0 or int(r["ticks"]) < 1
                    or not all(math.isfinite(float(v)) for k, v in r.items() if k != "mode")
                    or not 0 <= float(r["p50_ms"]) <= float(r["p95_ms"]) <= float(r["p99_ms"])
                    or (r["mode"] == "silent" and (int(r["received"]) or int(r["changed"])))):
                raise ValueError(f"Invalid observation {key}")
            samples[key] = r
            raw.append(dict(arm=arm, train_seed=seed, **r))
    expected = {(a, s, level, mode, scenario) for a, s in pairs for level in (7, 8)
                for mode in MODES for scenario in scenarios}
    if samples.keys() != expected:
        raise ValueError("Missing or mismatched benchmark scenarios")
    summary = []
    for level in (7, 8):
        for metric in METRICS:
            def means(arm, mode):
                return [stats.fmean(float(samples[arm, s, level, mode, t][metric]) for t in scenarios) for s in seeds]
            base = means("constrained", "full")
            for arm in arms:
                for mode in MODES:
                    values = means(arm, mode)
                    delta = [x-y for x, y in zip(values, base)]
                    lo, hi = interval(values)
                    dlo, dhi = interval(delta)
                    summary.append(dict(stage=level, arm=arm, mode=mode, metric=metric, n=len(values),
                                        mean=stats.fmean(values), sd=stats.stdev(values) if len(values)>1 else "",
                                        iqm=iqm(values), low95=lo, high95=hi, paired_delta=stats.fmean(delta),
                                        delta_low95=dlo, delta_high95=dhi))
    write(root/"episodes.csv", raw)
    write(root/"learning.csv", history)
    write(root/"summary.csv", summary)
    print(f"{len(runs)} runs, {len(raw)} matched episodes. Results in {root}")


if __name__ == "__main__":
    summarize(Path(sys.argv[1]))
