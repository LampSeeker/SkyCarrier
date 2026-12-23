"""Build an offline flight recorder from the held-out survey trajectories."""
import csv
import json
import sys
from pathlib import Path


def frames(path):
    result = []
    with path.open(newline="") as src:
        for row in csv.DictReader(src):
            i = int(row["id"])
            if i == 0:
                result.append([int(row[k]) for k in ("observed", "duplicates", "messages", "blackout")])
            frame = result[-1]
            if len(frame) != 4 + i or round(float(row["t"]) * 10) != len(result):
                raise ValueError(f"{path}: unordered trace")
            frame.append([int(row["lane"]), int(row["camera"]), round(float(row["charge"]) * 100, 1),
                          round(float(row["forward_mps"]), 2), float(row["x"]), float(row["y"]),
                          round(float(row["yaw"]), 4)])
    if len(result) != 1240 or len(result[-1]) != 8:
        raise ValueError(f"{path}: incomplete flight")
    return result


def build(root):
    data = {}
    with (root / "summary.csv").open(newline="") as src:
        for row in csv.DictReader(src):
            name = row["mode"] + ("-stress" if int(row["stress"]) else "-normal")
            data[name] = dict(summary=row, frames=frames(root / (name + ".csv")))
    template = Path(__file__).with_name("survey.html").read_text(encoding="utf-8-sig")
    payload = json.dumps(data, separators=(",", ":"), allow_nan=False)
    (root / "replay.html").write_text(template.replace("/*DATA*/", payload), encoding="utf-8")


if __name__ == "__main__":
    build(Path(sys.argv[1]))

