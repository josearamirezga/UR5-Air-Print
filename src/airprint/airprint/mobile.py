import math
import numpy as np
import mujoco as mj
from .model import DT, WORK, FRICTION, NOZZLE_MASS
from .toolpath import SPEED
from .walker import Walker, spawn, smooth, TILT_LIMIT, GAINS


def preflight(w,plan,offset=None,check=lambda:None):
    """Check the entire inter-contour route in a separate physics state."""
    probe=mj.MjData(w.m); probe.qpos[:]=w.d.qpos
    if offset is not None:
        probe.qpos[:3]=[offset,0,.565]; probe.qpos[3:7]=[1,0,0,0]
    old=w.arm.copy()
    w.arm=np.array([0.,2.55,-1.7,.7,0.,0.])
    previous=None
    try:
        for target in plan.targets:
            check()
            end=WORK+target.xyz
            n=max(1,math.ceil(np.linalg.norm(end-previous)/.005)) if previous is not None else 1
            start=previous if previous is not None else end
            for f in range(1,n+1):
                p=start+(end-start)*f/n
                q,err,down=w.direction_ik(p,probe,50)
                if err>.0004 or down<.9995: raise ValueError(f"unreachable layer {target.layer}, contour {target.contour}, residual {err:.4f} m")
                w.arm=q;probe.qpos[w.qa[-6:]]=q
                mj.mj_fwdPosition(w.m,probe)
                for c in probe.contact:
                    if w.last_geom not in (c.geom1,c.geom2) and c.dist < -.0001:
                        raise ValueError(f"collision on layer {target.layer}: {w.m.geom(c.geom1).name}, {w.m.geom(c.geom2).name}")
            previous=end
    finally: w.arm=old


def mobile_run(plan,initial,update,check,metrics,record=None):
    w=Walker(initial)
    def capture(phase,layer=0,stroke=0,target=None):
        if record is None:return
        stamp=w.d.time
        q=w.d.qpos[w.qa]
        record.sample(stamp,phase,layer,stroke,w.tcp,w.names,q,target=target,base=w.d.qpos[:7])
        if round(stamp/DT)%8==1:
            record.joint_feedback(stamp,phase,layer,stroke,w.names,q,w.desired)
    metrics.update(engine="MuJoCo "+mj.__version__,model_revision="learning-compliance c760e1d",spawn=list(initial),
                   dt_s=DT,friction=FRICTION,nozzle_kg=NOZZLE_MASS,mass_kg=w.mass,gains=GAINS,
                   error_metric='measured TCP distance to time-indexed commanded position')
    errors=[]
    for dock in (.10,.14,.06):
        try: preflight(w,plan,dock,check);break
        except ValueError as err: errors.append(str(err))
    else: raise ValueError("No feasible docking pose: "+"; ".join(errors))
    metrics['dock_target_x_m']=dock
    for k,phase in enumerate(w.navigate(dock)):
        if k%8==0:
            capture(phase)
            check();update(phase,0,0,w,None,None)
    metrics['dock_position_error_m']=float(np.linalg.norm(w.d.qpos[:2]-[dock,0]))
    if metrics['dock_position_error_m']>.05:raise RuntimeError("Docking position error exceeds 50 mm")
    preflight(w,plan,check=check)
    ready=0
    for _ in range(round(8/DT)):
        w.step(w.xy,w.yaw,w.nominal_feet)
        capture('settling')
        tilt,margin,loads=w.balance()
        ready=ready+1 if tilt<=TILT_LIMIT and margin>=.02 and min(loads)>5 else 0
        if ready*DT>=1.:break
    else: raise RuntimeError("Contact, tilt or support margin did not settle")
    p=WORK+plan.targets[0].xyz
    old=w.arm.copy()
    w.arm=np.array([0.,2.55,-1.7,.7,0.,0.])
    q,err,down=w.direction_ik(p,w.d,60)
    if err>.0004 or down<.9995: raise RuntimeError("Measured docking pose cannot reach first approach")
    loaded_steps=0
    def advance_stability_counter(previous):
        tilt,margin,loads=w.balance()
        return previous+1 if tilt<=TILT_LIMIT and margin>=.02 and min(loads)>5 else 0
    for k in range(750):
        t=(k+1)/750;w.arm=old+(q-old)*smooth(t)
        w.step(w.xy,w.yaw,w.nominal_feet)
        capture('deploy',1,1)
        loaded_steps=advance_stability_counter(loaded_steps)
        if k%8==0:check();update("approach",1,1,w,None,None)
    for k in range(round(8/DT)):
        w.step(w.xy,w.yaw,w.nominal_feet,target=p)
        capture('settling',1,1,p)
        loaded_steps=advance_stability_counter(loaded_steps)
        if k>=124 and loaded_steps*DT>=1.:break
        if k%8==0:check();update("settling",1,1,w,None,None)
    else:raise RuntimeError("Deployed arm did not maintain four loaded feet and stable balance for one second")
    metrics['stable_before_print_s']=loaded_steps*DT
    reference=w.foot.copy()
    metrics.update(max_slip_m=0.,max_tilt_deg=0.,min_margin_m=1.,min_contact_n=1e4,min_floor_m=1.,
                   samples=0,squared_error_sum=0.,peak_error_m=0.,completed_contours=0)
    previous=p.copy()
    for target in plan.targets:
        check()
        end=WORK+target.xyz
        n=max(1,math.ceil(np.linalg.norm(end-previous)/(SPEED*DT)))
        for k in range(1,n+1):
            p=previous+(end-previous)*(k/n)
            try:
                w.step(w.xy,w.yaw,w.nominal_feet,target=p)
            except RuntimeError as exc:
                raise RuntimeError(f"Layer {target.layer}, contour {target.contour}: {exc}") from exc
            capture(target.phase,target.layer,target.contour,p)
            tilt,margin,loads=w.balance()
            slip=float(max(np.linalg.norm(w.foot[:,:2]-reference[:,:2],axis=1)))
            cylinder=w.m.geom('nozzle_0').id
            zaxis=w.d.geom_xmat[cylinder].reshape(3,3)[2,2]
            floor=float(w.d.geom_xpos[cylinder,2]-.055*abs(zaxis)-.006*math.sqrt(max(0,1-zaxis*zaxis)))
            metrics['max_slip_m']=max(metrics['max_slip_m'],slip)
            metrics['max_tilt_deg']=max(metrics['max_tilt_deg'],math.degrees(tilt))
            metrics['min_margin_m']=min(metrics['min_margin_m'],margin)
            metrics['min_contact_n']=min(metrics['min_contact_n'],float(min(loads)))
            metrics['min_floor_m']=min(metrics['min_floor_m'],floor)
            reason=None
            if min(loads)<1:reason=f"Foot lost contact ({min(loads):.2f} N)"
            elif tilt>TILT_LIMIT:reason=f"Body tilt exceeded 2 degrees ({math.degrees(tilt):.2f})"
            elif margin<.02:reason=f"Support margin fell below 20 mm ({margin*1000:.2f} mm)"
            elif floor<.05:reason=f"Nozzle floor clearance fell below 50 mm ({floor*1000:.2f} mm)"
            elif slip>.005:reason=f"Foot slip exceeded 5 mm ({slip*1000:.2f} mm)"
            if reason:raise RuntimeError(f"Layer {target.layer}, contour {target.contour}: {reason}")
            if target.phase=="trace":
                err=float(np.linalg.norm(w.tcp-p));metrics['samples']+=1;metrics['squared_error_sum']+=err*err
                metrics['peak_error_m']=max(metrics['peak_error_m'],err)
            if k%8==0 or k==n:
                check();update(target.phase,target.layer,target.contour,w,p,w.tcp)
        previous=end
        if target.phase=="retract":
            key='completed_infill_strokes' if target.kind=='infill' else 'completed_contours'
            metrics[key]=metrics.get(key,0)+1
    metrics['sim_seconds']=w.d.time
    metrics['rms_error_m']=math.sqrt(metrics['squared_error_sum']/metrics['samples'])
    metrics['max_effort_fraction']=w.peak_ratio
    metrics['unintended_contacts']=len(w.bad_contacts)
    if metrics['rms_error_m']>.002 or metrics['peak_error_m']>.005: raise RuntimeError("Mobile TCP tracking tolerance exceeded")
