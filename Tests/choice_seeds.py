"""Paired initializations; do not vary the course seeds or the evaluation budget."""
import csv
import statistics
import subprocess
import sys
from pathlib import Path

exe, root = map(Path, sys.argv[1:])
root.mkdir(parents=True, exist_ok=True)
rows = []
for seed in (875, 1597, 2861, 4027, 7901):
    run = root / str(seed)
    print('Choice seed', seed, flush=True)
    subprocess.run([exe, run, str(seed)], check=True)
    for name in ('summary', 'repeat', 'learning'):
        with (run / (name + '.csv')).open(newline='') as src:
            for r in csv.DictReader(src):
                rows.append(dict(init=seed, suite=name, **r))
with (root / 'runs.csv').open('w', newline='') as out:
    writer = csv.DictWriter(out, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
with (root / 'seeds.csv').open('w', newline='') as out:
    writer = csv.writer(out)
    writer.writerow(['suite','arm','per_run','mean_pass','sd_pass','min_pass','max_pass','collisions','mean_tracking_m'])
    for name in ('summary','repeat','learning'):
        for arm in ('A','B','BC','C'):
            subset = [r for r in rows if r['suite']==name and r['arm']==arm
                      and (name!='learning' or r['epoch']=='0')]
            if not subset:
                continue
            counts = [sum(int(r['pass']) for r in subset if r['init']==seed)
                      for seed in sorted({r['init'] for r in subset})]
            assert len(counts)==5 and len(subset)==10
            if arm=='A':
                assert len(set(counts))==1
            row = [name if name!='learning' else 'before_rl', arm, int(subset[0]['n'])*2,
                   statistics.mean(counts), round(statistics.stdev(counts),2),min(counts),max(counts),
                   sum(int(r['collisions']) for r in subset),
                   round(statistics.mean(float(r['tracking_m']) for r in subset),3)]
            print(*row)
            writer.writerow(row)
