"""Fetch evaluator receipts and small live trajectory snapshots for the local dashboard."""
import csv
import json
from pathlib import Path
import sys

suite=Path(sys.argv[1]).expanduser()
live=json.loads((suite/'ops/live.json').read_text())
scores={p.stem:json.loads(p.read_text()) for p in (suite/'scores').glob('*.json')}
tracks={}
for seed in set(scores) | {str(r['seed']) for r in live['active']}:
    root=suite/'runs'/seed
    path=root/'headings.csv'
    if not path.is_file():
        continue
    points=[]
    with path.open() as stream:
        for i,r in enumerate(csv.reader(stream)):
            if not i or len(r)!=4:
                continue
            try:
                point=list(map(float,r))
            except ValueError:
                continue
            if not points or point[0]-points[-1][0]>=1:
                points.append(point)
        if points and point[0]>points[-1][0]:
            points.append(point)
    ids=[]
    if (root/'events.jsonl').exists():
        for line in (root/'events.jsonl').read_text().splitlines():
            try:
                event=json.loads(line)
            except ValueError:
                continue
            if 'ids' in event:
                ids=event['ids']
    tracks[seed]=dict(points=[[round(a,3) for a in row] for row in points],ids=ids)
print(json.dumps(dict(live=live,scores=scores,tracks=tracks),separators=(',',':')))
