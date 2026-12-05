"""Recompute MATLAB metrics and FK using independent 2D homogeneous transforms."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import numpy as np

def read(path):
    if not path.exists():
        path=path.with_suffix('.csv.gz')
    return np.genfromtxt(path,delimiter=',',names=True,encoding='utf8')

def csv_digest(path):
    if path.exists():
        data=path.read_bytes()
    else:
        with gzip.open(path.with_suffix('.csv.gz'),'rb') as f:
            data=f.read()
    return hashlib.sha256(data).hexdigest()

def verify(root):
    summary=json.loads((root/'summary.json').read_text())
    p=summary['parameters']; checks={}
    for key,filename in [('nominal','nominal.csv'),('pid_only','pid_only.csv'),('heavier_distal','heavier_distal.csv')]:
        a=read(root/filename); process=a['phase']==1
        q=np.column_stack([a[f'q{i}_rad'] for i in (1,2,3)])
        ref=np.column_stack([a[f'ref_q{i}_rad'] for i in (1,2,3)])
        e=ref-q; rms=np.sqrt(np.mean(e[process]**2,axis=0)); peak=np.max(abs(e[process]),axis=0)
        tcp=np.hypot(a['x_m']-a['ref_x_m'],a['z_m']-a['ref_z_m'])
        stats=summary[key]
        np.testing.assert_allclose(rms,stats['joint_rms_rad'],rtol=1e-8,atol=1e-12)
        np.testing.assert_allclose(peak,stats['joint_peak_rad'],rtol=1e-8,atol=1e-12)
        np.testing.assert_allclose([np.sqrt(np.mean(tcp[process]**2)),max(tcp[process])],
                                   [stats['tcp_timed_rms_m'],stats['tcp_timed_peak_m']],rtol=1e-8,atol=1e-12)
        assert len(np.unique(a['stroke'][process]))==summary['source']['strokes']
        peak_torque=np.array([max(abs(a[f'tau{i}_Nm'])) for i in (1,2,3)])
        assert np.all(peak_torque<=np.array(p['torque_limit_Nm'])+1e-10)
        # An alternative FK implementation, evaluated across the full run.
        residual=0.
        for k in np.linspace(0,len(a)-1,101,dtype=int):
            T=np.eye(3); T[1,2]=p['shoulder_height_m']
            for theta,length in zip(q[k],p['length_m']):
                c,s=np.cos(theta),np.sin(theta)
                T=T@np.array([[c,-s,length*c],[s,c,length*s],[0,0,1]])
            residual=max(residual,float(np.linalg.norm(T[:2,2]-[a['x_m'][k],a['z_m'][k]])))
        assert residual<1e-10
        checks[key]={'csv_sha256':csv_digest(root/filename),
                     'samples':len(a),'process_samples':int(sum(process)),
                     'fk_max_difference_m':residual,'joint_rms_rad':rms.tolist(),
                     'tcp_timed_rms_m':float(np.sqrt(np.mean(tcp[process]**2))),'passed':True}
    (root/'independent_checks.json').write_text(json.dumps(checks,indent=2)+'\n',encoding='utf8')
    print(json.dumps(checks,indent=2))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results',type=Path)
    verify(parser.parse_args().results)
