"""Package the logged positions without re-simulating the course."""
from pathlib import Path
import csv
import json
import sys

root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / 'policies' / 'formation'
def read(name):
    with (root / (name + '.csv')).open(encoding='utf8', newline='') as f:
        return list(csv.DictReader(f))

data = {}
for row in read('holdout'):
    key = row['group'] + '-' + row['mode']
    frames, towers = [], []
    for p in read(key):
        i = int(p['id'])
        if i < 0:
            towers.append([float(p[k]) for k in ('x','y','z')])
            continue
        if i == 0:
            frames.append([round(float(p[k]),2) for k in ('shape','clearance','gap')]
                          + [[None]*4, int(p['offline']), int(p['rejoined'])])
        frames[-1][3][i] = [round(float(p[k]), 3 if k=='heading' else 2) for k in ('x','y','tx','ty','heading','signal')]
    assert len(frames)==581 and len(towers)==2
    data[key] = dict(row=row, frames=frames, towers=towers)
out = Path(__file__).with_name('formation.html').read_text(encoding='utf8')
(root / 'replay.html').write_text(out.replace('/*DATA*/', json.dumps(data, separators=(',',':')).replace('<',r'\u003c')), encoding='utf8')
