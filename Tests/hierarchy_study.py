"""Run matched training seeds and serial, out-of-sample SkyCarrier probes."""
import argparse
import csv
import hashlib
import json
import platform
import subprocess
from pathlib import Path

TESTS = Path(__file__).resolve().parent
EXE = TESTS.parent / "Intermediate/TrainingHierarchy/hierarchy.exe"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--duel", action="store_true", help="Run the original two-carrier experiment")
    p.add_argument("--seeds", nargs="+", type=int, default=[101, 202, 303, 404, 505])
    p.add_argument("--arms", nargs="+", choices=("constrained", "reward_only", "scratch", "curriculum"),
                   default=["constrained", "reward_only"])
    p.add_argument("--rounds", type=int, default=2)
    p.add_argument("--episodes", type=int, default=4)
    p.add_argument("--seconds", type=int, default=180)
    p.add_argument("--games", type=int, default=2)
    p.add_argument("--probe-seconds", type=int, default=180)
    args = p.parse_args()
    if (len(set(args.seeds)) != len(args.seeds) or len(set(args.arms)) != len(args.arms)
            or "constrained" not in args.arms or any(not 0 <= s < 2**32 for s in args.seeds)
            or min(args.rounds, args.episodes, args.games) < 1 or args.games > 10000
            or not all(1 <= t <= 900 for t in (args.seconds, args.probe_seconds))):
        p.error("Use distinct seeds and arms, a constrained reference and positive budgets.")
    if not EXE.exists():
        p.error("Build first with Tests\\train_hierarchy.cmd --build")
    root = args.output.resolve()
    if root.exists():
        p.error("Choose a new directory to preserve previous runs.")
    root.mkdir(parents=True)
    meta = dict(vars(args), output=root.name, executable_sha256=sha(EXE),
                platform=platform.platform(), processor=platform.processor(),
                evaluation_seeds=list(range(92000000, 92000000+args.games)))
    (root / "study.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    with (root / "runs.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["arm", "train_seed", "initial_sha256", "latest_sha256", "selected_round"])
        for i, seed in enumerate(args.seeds):
            for arm in (args.arms if i % 2 == 0 else reversed(args.arms)):
                out = root / f"{arm}-{seed}"
                print(out.name, flush=True)
                out.mkdir()
                command = [EXE, out]
                if args.duel:
                    command.append("--duel")
                train = [*command, str(args.rounds), str(args.episodes), str(args.seconds),
                         "--scratch" if arm == "scratch" else "--warm",
                         "1" if arm == "curriculum" else "7", str(seed)]
                if arm == "reward_only":
                    train.append("--reward-only")
                if sha(EXE) != meta["executable_sha256"]:
                    raise RuntimeError("Trainer changed during study")
                with (out / "run.log").open("w") as log:
                    subprocess.run(train, check=True, stdout=log, stderr=subprocess.STDOUT)
                    subprocess.run([*command, "--benchmark", str(args.games), str(args.probe_seconds)],
                                   check=True, stdout=log, stderr=subprocess.STDOUT)
                with (out / "training.csv").open(encoding="utf-8") as history:
                    rows = list(csv.DictReader(history))
                if len(rows) != args.rounds or (arm == "reward_only" and any(
                        float(row[k]) for row in rows for k in ("lambda_sep", "lambda_stab", "lambda_int"))):
                    raise ValueError(f"Invalid training history in {out}")
                writer.writerow([arm, seed, sha(out/"initial.txt"), sha(out/"latest.txt"), rows[-1]["best_round"]])
                f.flush()
    from hierarchy_report import summarize
    summarize(root)


if __name__ == "__main__":
    main()
