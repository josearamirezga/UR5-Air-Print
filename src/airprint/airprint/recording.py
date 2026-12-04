"""Stream simulation measurements independently of RViz's refresh rate."""
from contextlib import ExitStack
import csv
import gzip
import math
import numpy as np

from .toolpath import SPEED, TRAVEL


class Recording:
    def __init__(self, directory, plan, origin, metrics):
        self.directory = directory
        self.metrics = metrics
        self.origin = origin
        self.files = ExitStack()
        self.samples = self.joints = self.commands = None
        self.first = None
        self.kind = {}
        self.lines = {}
        self.stats = {}
        metrics.update(pattern=plan.mode, layer_mm=plan.layer_mm, spacing_mm=plan.spacing_mm,
                       speed_m_s=SPEED, lift_m=TRAVEL, workpiece_origin_m=origin.tolist(),
                       infill_strokes=plan.infill_strokes, strokes=plan.strokes,
                       contour_length_m=plan.contour_length_m, infill_length_m=plan.infill_length_m,
                       geometric_error="nearest point on active stroke, 3D, equally weighted trace samples",
                       completed_infill_strokes=0)
        with (directory/'route.csv').open('w', newline='') as f:
            rows = csv.writer(f)
            rows.writerow(['layer','stroke','kind','phase','x_m','y_m','z_m'])
            for t in plan.targets:
                rows.writerow([t.layer,t.contour,t.kind,t.phase,*t.xyz])
                self.kind[t.contour] = t.kind
                if t.phase in ('approach','trace'):
                    self.lines.setdefault(t.contour, []).append(t.xyz)
        for stroke, points in self.lines.items():
            xyz = np.asarray(points)
            v = np.diff(xyz, axis=0)
            self.lines[stroke] = xyz[:-1], v, np.maximum(np.sum(v*v,axis=1),1e-20)

    def table(self, name, header):
        f = self.files.enter_context(gzip.open(self.directory/name, 'wt', newline='', compresslevel=1))
        writer = csv.writer(f)
        writer.writerow(header)
        return writer

    def command(self, phase, layer, stroke, names, t, q, tcp):
        if self.commands is None:
            self.commands = self.table('commands.csv.gz',
                ['phase','layer','stroke','trajectory_s','fk_x_m','fk_y_m','fk_z_m',*names])
        self.commands.writerow([phase,layer,stroke,t,*(tcp-self.origin),*q])

    def joint_feedback(self, stamp, phase, layer, stroke, names, actual, desired):
        if self.joints is None:
            self.joints = self.table('joints.csv.gz',
                ['clock_s','phase','layer','stroke',*names,*['ref_'+n for n in names]])
        self.joints.writerow([stamp,phase,layer,stroke,*actual,*desired])

    def sample(self, stamp, phase, layer, stroke, tcp, names, q, target=None, base=None,
               closest=None):
        if self.samples is None:
            self.first = stamp
            self.samples = self.table('samples.csv.gz',
                ['clock_s','phase','layer','stroke','kind','x_m','y_m','z_m',
                 'ref_x_m','ref_y_m','ref_z_m','geometric_error_m','timed_error_m',
                 *names,*(['base_x','base_y','base_z','qw','qx','qy','qz'] if base is not None else [])])
        self.metrics['sim_seconds'] = stamp-self.first
        kind = self.kind.get(stroke,'')
        xyz = tcp-self.origin
        geometric = timed = ''
        if phase == 'trace':
            if closest is None:
                a,v,vv = self.lines[stroke]
                u = np.clip(np.einsum('ij,ij->i',xyz-a,v)/vv,0,1)
                geometric = float(np.min(np.linalg.norm(xyz-a-u[:,None]*v,axis=1)))
            else:
                geometric = float(np.linalg.norm(tcp-closest))
            if target is not None:
                timed = float(np.linalg.norm(tcp-target))
            for label, error in (('geometric',geometric), ('timed',timed)):
                if error == '': continue
                stats = self.stats.setdefault(label,{}).setdefault(kind,dict(samples=0,sum_sq=0.,peak_m=-1.))
                stats['samples'] += 1
                stats['sum_sq'] += error*error
                if error > stats['peak_m']:
                    stats.update(peak_m=error,layer=layer,stroke=stroke,clock_s=stamp,xyz_m=xyz.tolist())
        ref = target if target is not None else closest
        row = [stamp,phase,layer,stroke,kind,*xyz,
               *(ref-self.origin if ref is not None else ('','','')),geometric,timed,*q]
        if base is not None: row.extend(base)
        self.samples.writerow(row)

    def finish(self):
        self.files.close()
        for groups in self.stats.values():
            for stats in groups.values():
                stats['rms_m'] = math.sqrt(stats.pop('sum_sq') / stats['samples'])
        self.metrics['tracking'] = self.stats
