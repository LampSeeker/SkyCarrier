"""Pack the survey traces and measured evaluation tables into one offline page."""
import csv
import json
from pathlib import Path
import sys

here = Path(__file__).resolve().parent
root = Path(sys.argv[1]) if len(sys.argv) > 1 else here / 'policies' / 'choice'


def rows(key):
    with (root / (key + '.csv')).open(encoding='utf8', newline='') as stream:
        return list(csv.DictReader(stream))


def frames(key):
    with (root / (key + '.csv')).open(encoding='utf8', newline='') as stream:
        records = csv.reader(stream)
        next(records)
        points = [[round(float(v), 2) for v in row] for row in records]
    if len(points) != 390 or any(len(frame) != 24 for frame in points):
        raise ValueError('Unexpected survey trace in ' + key)
    return points


data = {key: rows(key) for key in ('summary', 'repeat', 'learning')}
for arm in ('A', 'B', 'C', 'BC'):
    for condition in ('normal', 'stress'):
        key = arm + '-' + condition
        data[key] = frames(key)

page = (here / 'choice.html').read_text(encoding='utf8')
payload = json.dumps(data, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
(root / 'replay.html').write_text(page.replace('/*DATA*/', payload), encoding='utf8')
