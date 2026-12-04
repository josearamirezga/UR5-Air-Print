"""Audit a planar Ethernet cell at joint interpolation samples and plot its TCP route."""
import csv
from itertools import product
import json
from pathlib import Path
import sys

import numpy as np
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor

ink,green,orange,slate,gray='#183447','#18785E','#BA5321','#627887','#CCD7DA'
plan_dir = Path(sys.argv[1])
pdfpath = Path(sys.argv[2])
meta=json.loads((plan_dir/'plan.json').read_text())
setup=meta['setup']
table = 1000*np.array(setup['table_points_m'])
half=np.array(setup['gripper_m'])*[500,500,1000]
corners=np.array(list(product([-half[0],half[0]],[-half[1],half[1]],[0.,half[2]])))
assert np.max(np.abs(table[:,2]-table[0,2]))<1e-6
assert np.allclose(table[0,:2],[160.,-760.])
assert np.allclose(table[1,:2],[830.,-760.]) and np.allclose(table[2,:2],[160.,-120.])

def fk(q):
    T=np.eye(4)
    lengths=[0,-425,-392.25,0,0,0]
    offsets=[89.159,0,0,109.15,94.65,82.3]
    twists=[np.pi/2,0,0,np.pi/2,-np.pi/2,0]
    for a,d,h,t in zip(lengths,offsets,twists,q):
        c,s,c2,s2=np.cos(t),np.sin(t),np.cos(h),np.sin(h)
        T=T@np.array([[c,-s*c2,s*s2,a*c],[s,c*c2,-c*s2,a*s],[0,s2,c2,d],[0,0,0,1]])
    return T[:3,3]+174*T[:3,2], corners@T[:3,:3].T+T[:3,3]

def hull(points):
    """Projected convex envelope of the sampled gripper corners."""
    pts=sorted(set(map(tuple,points)))
    def chain(seq):
        part=[]
        for p in seq:
            while len(part)>1:
                a,b=part[-2:]
                area=(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])
                if area>0:break
                part.pop()
            part.append(p)
        return part[:-1]
    return chain(pts)+chain(reversed(pts))

q=np.array(meta['start_q'])
pos,box=fk(q)
poslist=[pos]
boxes=[box]
colors=[]
max_residual=0
with (plan_dir/'planned.csv').open() as file:
    for row in csv.DictReader(file):
        goal=np.array([float(row[f'q{i}_rad']) for i in range(1,7)])
        color=slate
        if row['phase']=='trace':
            color=orange if row['kind']=='infill' else green
        steps=max(1,int(np.ceil(np.max(np.abs(goal-q))/.007)))
        for s in range(1,steps+1):
            xyz,box=fk(q+(goal-q)*s/steps)
            poslist.append(xyz)
            boxes.append(box)
            colors.append(color)
        ref=1000*np.array([float(row[f'{ax}_m']) for ax in 'xyz'])
        max_residual=max(max_residual,np.linalg.norm(ref-xyz))
        q=goal

boxes=np.array(boxes).reshape(-1,3)
assert max_residual<.03
clearance=boxes[:,2].min()-table[0,2]
edge_margin=np.min([boxes[:,:2].min(axis=0)-table[:,:2].min(axis=0),
                    table[:,:2].max(axis=0)-boxes[:,:2].max(axis=0)])
print('Sample count',len(poslist),'min clearance (mm)',clearance,'min edge margin (mm)',edge_margin,'max XYZ residual (mm)',max_residual, sorted(set(colors)))

c=Canvas(str(pdfpath),pagesize=(486,236))
c.setTitle("Nominal UR5 tool envelope in the Ethernet cell")
c.setAuthor("José Abel Ramírez García")
def line(xy,stroke=ink,w=.6,fill=None):
    path=c.beginPath()
    path.moveTo(*xy[0])
    for p in xy[1:]:path.lineTo(*p)
    if fill:
        path.close()
        c.setFillColor(HexColor(fill))
    c.setLineWidth(w)
    c.setStrokeColor(HexColor(stroke))
    c.drawPath(path,stroke=1,fill=int(fill is not None))

def label(x,y,text,size=9,anchor='l',color=ink,bold=False):
    c.setFont('Helvetica-Bold' if bold else 'Helvetica',size)
    c.setFillColor(HexColor(color))
    {'l':c.drawString,'c':c.drawCentredString,'r':c.drawRightString}[anchor](x,y,text)

def rect(l,b,r,t,fill,stroke):
    line([(l,b),(r,b),(r,t),(l,t)],stroke,.6,fill)

def view(axes,proj):
    edge=hull(boxes[:,axes])
    line([proj(*p) for p in edge], '#94AAB7',.6,'#DAE5E9')
    points=[proj(*p[axes]) for p in poslist]
    path=[points[0]]
    previous=colors[0]
    for point,col in zip(points[1:],colors):
        if col!=previous:
            line(path,previous,.65)
            path=[path[-1]]
        path.append(point)
        previous=col
    line(path,previous,.65)
    x,y=points[0]
    c.setFillColor(HexColor(ink))
    c.circle(x,y,2,stroke=0,fill=1)
    label(x+4,y+1,'Ready',8)

def top(x,y):return 42+(x-160)*.265,43+(y+760)*.265
label(42,223,'Plan view',11,bold=True)
rect(*top(160,-760),*top(830,-120),'#FAFBFB',slate)
for x in [160,400,600,830]:
    tx,ty=top(x,-760)
    label(tx,ty-12,str(x),8,'c',slate)
for y in [-760,-600,-400,-120]:
    tx,ty=top(160,y)
    label(tx-5,ty-2,str(y),8,'r',slate)
label(130,19,'Base X (mm)',9,'c')
c.saveState();c.translate(9,128);c.rotate(90);label(0,0,'Base Y (mm)',9,'c');c.restoreState()
view([0,1],top)
label(183,51,'Table',8,color=slate)

def side(y,z):return (276+(y+760)*.295,65+z*.295)
label(276,223,'Side view',11,bold=True)
rect(*side(-760,-24.063),*side(-120,25.937),'#E9E8E2',slate)
label(427,62,'Table',8,color=slate)
line([side(-760,0),side(-760,435)],slate)
for x in [-760,-600,-400,-120]:
    tx,ty=side(x,0)
    label(tx,ty-20,str(x),8,'c',slate)
for z in [0,100,200,300,400]:
    tx,ty=side(-760,z)
    label(tx-5,ty-2,str(z),8,'r',slate)
label(370,32,'Base Y (mm)',9,'c')
c.saveState();c.translate(248,127);c.rotate(90);label(0,0,'Base Z (mm)',9,'c');c.restoreState()
view([1,2],side)
line([(340,73),(340,111)],slate)
for height in (73,111):line([(337,height),(343,height)],slate)
label(334,90,f'{clearance:.1f} mm',8,'r')
rect(62,1,75,9,'#DAE5E9','#94AAB7')
label(81,2,'Gripper envelope',8.6)
for x,txt,col in [(181,'TCP transfers',slate),(271,'Contours',green),(351,'Infill',orange)]:
    line([(x,6),(x+15,6)],col,1.5)
    label(x+20,2,txt,8.6)
c.showPage();c.save()
