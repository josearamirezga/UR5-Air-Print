"""Export the process geometry of a recorded ROS layer for the MATLAB study.

No STL reader is duplicated. Input is the route.csv written by RunRecord.
MATLAB rebuilds planar transfers and timing; this is not the full ROS trajectory.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route',type=Path)
    parser.add_argument('--layer',type=int,default=1)
    parser.add_argument('--output',type=Path,default=Path(__file__).parent/'input')
    args=parser.parse_args()
    rows=list(csv.DictReader(args.route.open(encoding='utf8')))
    chosen=[r for r in rows if int(r['layer'])==args.layer and r['phase'] in ('approach','trace')]
    if not chosen: parser.error('No process strokes found on this layer.')
    args.output.mkdir(parents=True,exist_ok=True)
    dest=args.output/'ros_layer.csv'
    with dest.open('w',newline='',encoding='utf8') as f:
        writer=csv.writer(f)
        writer.writerow(['stroke','kind','x_part_m','y_part_m'])
        for r in chosen:
            writer.writerow([r['stroke'],1 if r['kind']=='contour' else 2,r['x_m'],r['y_m']])
    manifest={
        'source':'ROS RunRecord route.csv',
        'source_route_sha256':hashlib.sha256(args.route.read_bytes()).hexdigest(),
        'export_sha256':hashlib.sha256(dest.read_bytes()).hexdigest(),
        'layer':args.layer,'source_layer_height_m':float(chosen[0]['z_m']),
        'strokes':len(set(r['stroke'] for r in chosen)), 'points':len(chosen),
        'kind_codes':{'1':'contour','2':'infill'},
        'mapping':'x=0.46+x_part; z=0.35+y_part. Transfers and timing rebuilt in MATLAB.',
        'note':'A vertical-plane reorientation of one slice, not the complete 3D UR5 trajectory.'}
    (args.output/'source.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf8')
    print(json.dumps(manifest,indent=2))

if __name__=='__main__':main()
