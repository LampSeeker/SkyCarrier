"""Build a self-contained run report. Optional TensorBoard export follows the CSV as training runs."""
import argparse
import csv
import json
from pathlib import Path
import time


def rows(path):
    if not path.is_file():
        return []
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def report(root, metrics):
    data = {"metrics": metrics, "decisions": rows(root / "decisions.csv"), "summary": rows(root / "summary.csv"), "flights": rows(root / "flights.csv"),
            "traces": {p.name.removesuffix("-trace.csv"): rows(p) for p in sorted(root.glob("*-trace.csv"))}}
    template = Path(__file__).with_name("report.html").read_text(encoding="utf-8")
    html = template.replace("/*RUN_DATA*/", json.dumps(data).replace("<", r"\u003c"))
    tmp = root / "report.html.tmp"
    tmp.write_text(html, encoding="utf-8")
    tmp.replace(root / "report.html")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("--watch", action="store_true")
    parser.add_argument("--tensorboard", action="store_true")
    args = parser.parse_args()
    root = args.run
    seen = {}
    writer = None
    if args.tensorboard:
        from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
        from tensorboard.compat.proto.event_pb2 import Event
        from tensorboard.compat.proto.summary_pb2 import Summary
        from tensorboard.summary.writer.event_file_writer import EventFileWriter
        log = root / "tensorboard"
        if log.is_dir():
            acc = EventAccumulator(str(log)).Reload()
            seen = {k: acc.Scalars(k)[-1].step for k in acc.Tags()["scalars"]}
        writer = EventFileWriter(str(log))
    last = None
    try:
        while True:
            metrics = rows(root / "metrics.csv")
            token = tuple((p.name, p.stat().st_mtime_ns) for p in sorted(root.glob("*.csv")))
            if metrics and last != token:
                report(root, metrics)
                if writer:
                    for row in metrics:
                        index = int(row["step"])
                        values = []
                        for key, raw in row.items():
                            tag = row["stage"] + "/" + key
                            if key in ("stage", "step") or not raw or index <= seen.get(tag, -1):
                                continue
                            if key == "train_loss" and float(raw) == 0:
                                continue
                            values.append(Summary.Value(tag=tag, simple_value=float(raw)))
                            seen[tag] = index
                        if values:
                            writer.add_event(Event(step=index, wall_time=time.time(), summary=Summary(value=values)))
                    writer.flush()
                last = token
                print("report step", metrics[-1]["step"], flush=True)
            if not args.watch:
                if not metrics:
                    parser.error("run has no metrics.csv")
                break
            time.sleep(2)
    except KeyboardInterrupt:
        pass
    finally:
        if writer:
            writer.close()


if __name__ == "__main__":
    main()
