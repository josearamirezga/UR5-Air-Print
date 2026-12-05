"""Render measured planar study histories; never synthesize result curves."""
from pathlib import Path
import argparse
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from verify_results import read

def main(root):
    a=read(root/'nominal.csv')
    s=json.loads((root/'summary.json').read_text()); p=s['parameters']
    green,orange,gray='#376541','#A65323','#666666'
    plt.rcParams.update({'font.size':9,'axes.titlesize':10,'axes.titleweight':'bold',
                         'axes.spines.top':False,'axes.spines.right':False,
                         'legend.frameon':False,'pdf.fonttype':42})
    def finish(fig,name):
        fig.savefig(root/(name+'.pdf'),bbox_inches='tight',facecolor='white')
        fig.savefig(root/(name+'.png'),bbox_inches='tight',facecolor='white',dpi=160)
        plt.close(fig)
    process=a['phase']==1
    fig,axes=plt.subplots(1,2,figsize=(7.3,2.65),layout='constrained')
    for kind,col,label in [(1,green,'Contour'),(2,orange,'Infill')]:
        select=process&(a['kind']==kind)
        axes[0].plot((a['ref_x_m'][select]-.46)*1000,(a['ref_z_m'][select]-.35)*1000,'.',ms=.6,color=gray)
        axes[0].plot((a['x_m'][select]-.46)*1000,(a['z_m'][select]-.35)*1000,'.',ms=.65,color=col,label=label)
    axes[0].set(aspect='equal',xlabel='X from slice origin (mm)',ylabel='Z from slice origin (mm)',title='Rotated ROS layer · actual TCP')
    axes[0].legend(markerscale=7,loc='upper center',bbox_to_anchor=(.5,-.22),ncol=2)
    for key,filename,col,label in [('nominal','nominal.csv',green,'PID + gravity'),('pid_only','pid_only.csv',gray,'PID only'),('heavier_distal','heavier_distal.csv',orange,'Distal mass +20%')]:
        d=read(root/filename)
        err=1000*np.hypot(d['x_m']-d['ref_x_m'],d['z_m']-d['ref_z_m']); err[d['phase']!=1]=np.nan
        axes[1].plot(d['time_s'],err,color=col,lw=.7,label=label)
    axes[1].set(xlabel='Time (s)',ylabel='Timed TCP error (mm)',title='Same references and gains')
    axes[1].legend(fontsize=7.8,loc='upper right')
    for ax in axes:ax.grid(color='#E4E4E4',lw=.5)
    finish(fig,'planar_tracking')
    fig,axes=plt.subplots(3,3,figsize=(7.5,6.0),sharex=True,layout='constrained')
    for j in range(1,4):
        c=j-1; ref=a[f'ref_q{j}_rad']; actual=a[f'q{j}_rad']; t=a['time_s']
        axes[0,c].plot(t,np.degrees(ref),color=gray,lw=1.3,label='Reference')
        axes[0,c].plot(t,np.degrees(actual),color=green,lw=.7,ls='--',label='Simulated')
        axes[0,c].set(title=['Shoulder','Elbow','Wrist'][c])
        axes[1,c].plot(t,1000*(ref-actual),color=green,lw=.65)
        axes[2,c].plot(t,a[f'tau{j}_Nm'],color=orange,lw=.7)
        axes[2,c].set_xlabel('Time (s)')
        for row in range(3):axes[row,c].grid(color='#E4E4E4',lw=.5)
        axes[2,c].text(.02,.95,f'Limit: ±{p["torque_limit_Nm"][c]:g} N·m',transform=axes[2,c].transAxes,va='top',fontsize=8)
    axes[0,0].set_ylabel('Angle (deg)'); axes[1,0].set_ylabel('Reference − actual (mrad)'); axes[2,0].set_ylabel('Applied torque (N·m)')
    axes[0,0].legend(fontsize=7)
    finish(fig,'planar_joints')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('results',type=Path)
    main(parser.parse_args().results)
