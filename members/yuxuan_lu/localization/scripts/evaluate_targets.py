#!/usr/bin/env python3
"""Offline evaluator; use --help. Requires an independently fixed map/world alignment."""
import argparse,csv,json
from pathlib import Path
from g13_localization.evaluation import score_targets

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--records',required=True,type=Path)
    p.add_argument('--truth',required=True,type=Path)
    p.add_argument('--alignment',required=True,type=Path,
        help='JSON with x,y,z,yaw for world_from_map, plus method explaining independent calibration')
    p.add_argument('--tolerance',required=True,type=float)
    p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();alignment=json.loads(a.alignment.read_text())
    if not alignment.get('method'):p.error('alignment requires documented independent method')
    with a.records.open(newline='') as f:rows=list(csv.DictReader(f))
    result=score_targets(rows,json.loads(a.truth.read_text()),alignment,a.tolerance)
    result['alignment']=alignment
    with a.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result,indent=2,allow_nan=False))
if __name__=='__main__':main()
