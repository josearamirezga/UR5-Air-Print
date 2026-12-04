"""Local validation client. The Windows machine owns both robot-facing sockets."""
from pathlib import Path
import hashlib, json, os, subprocess, sys, time, urllib.request, urllib.error
from math import hypot,dist,isfinite
from itertools import groupby
from profile_air import PHOTO_Z,ROTATION,validate
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"src/airprint"))
from airprint.toolpath import slice_job

def wake_planner():
    if os.name!="nt":return
    url="http://127.0.0.1:48651/health"
    def available():
        try:
            with urllib.request.urlopen(url,timeout=1) as reply:return json.load(reply).get("planner")=="CB3"
        except (OSError,ValueError):return False
    if available():return
    exe=Path(os.environ.get("ProgramFiles",r"C:\Program Files"))/"Oracle/VirtualBox/VBoxManage.exe"
    opts=dict(capture_output=True,text=True,creationflags=subprocess.CREATE_NO_WINDOW)
    info=subprocess.run([exe,"showvminfo","ROS 2 Jazzy","--machinereadable"],timeout=15,**opts)
    if 'VMState="poweroff"' in info.stdout or 'VMState="saved"' in info.stdout:
        boot=subprocess.run([exe,"startvm","ROS 2 Jazzy","--type","headless"],timeout=40,**opts)
        if boot.returncode:raise ValueError("Could not start ROS 2 Jazzy: "+boot.stderr.strip())
    elif 'VMState="running"' not in info.stdout:raise ValueError("Start or resume the ROS 2 Jazzy VM to validate the route")
    end=time.monotonic()+85
    while time.monotonic()<end:
        if available():return
        time.sleep(1)
    raise ValueError("Ubuntu is running. Check the airprint-planner service and localhost port 48651")

def compact_contours(targets, tolerance_mm=.1):
    """Keep corners and complete loops while removing redundant short segments."""
    result=[]
    for phase,items in groupby(targets,key=lambda t:(t.phase,t.contour)):
        group=list(items)
        if phase[0]!="trace" or group[0].kind=="infill" or len(group)<6 or tolerance_mm==0:
            result.extend(group);continue
        loop=[result[-1],*group]
        keep={0,len(loop)-1};pending=[(0,len(loop)-1)]
        while pending:
            a,b=pending.pop()
            if b<=a+1:continue
            x,y,_=loop[a].xyz;ex,ey,_=loop[b].xyz;dx=ex-x;dy=ey-y;dd=dx*dx+dy*dy
            worst,index=0.,a
            for i in range(a+1,b):
                px,py,_=loop[i].xyz
                t=max(0.,min(1.,((px-x)*dx+(py-y)*dy)/dd)) if dd else 0.
                error=hypot(px-x-t*dx,py-y-t*dy)
                if error>worst:worst,index=error,i
            if worst>tolerance_mm/1000:
                keep.add(index);pending.extend(((a,index),(index,b)))
        kept=[loop[i] for i in sorted(keep)]
        # Keep tiny features and resist changes in loop area or perimeter.
        def geometry(items):
            area=sum(a.xyz[0]*b.xyz[1]-a.xyz[1]*b.xyz[0] for a,b in zip(items,items[1:]))
            length=sum(dist(a.xyz,b.xyz) for a,b in zip(items,items[1:]))
            return area,length
        area,length=geometry(loop);new_area,new_len=geometry(kept)
        if len(kept)<5 or abs(area-new_area)>.02*abs(area) or length-new_len>.01*length:
            result.extend(group)
        else:result.extend(kept[1:])
    return result

def input_hash(source):
    data=b"builtin:square" if source=="square" else Path(source).read_bytes()
    return hashlib.sha256(data).hexdigest()


def prepare(source,units,setup,start,live=False,*,mode="contours",layer_mm=1.,
            spacing_mm=1.,tolerance_mm=.1,local=False):
    validate(setup,live)
    if not isfinite(tolerance_mm) or not 0 <= tolerance_mm <= .1:
        raise ValueError("Contour tolerance must be between 0 and 0.1 mm")
    if max(abs(x-y) for x,y in zip(start,setup["ready_q"]))>.025:
        raise ValueError("Bring the arm to the surveyed ready joints before validating")
    digest=input_hash(source)
    plan=slice_job(source,units,mode=mode,layer_mm=layer_mm,spacing_mm=spacing_mm)
    if input_hash(source)!=digest:
        raise ValueError("Input changed during slicing. Preview again")
    if not plan.contours:raise ValueError("No printable contours")
    # Preserve exact slice boundaries next to a clipped hatch.
    tolerance_mm=tolerance_mm if plan.mode=="contours" else 0.
    compact=compact_contours(plan.targets,tolerance_mm)
    points=[t.xyz for t in compact]
    first_z=points[0][2]-.035
    x0,x1,y0,y1=setup["clear_xy_m"]
    halfx,halfy=setup["gripper_m"][0]/2,setup["gripper_m"][1]/2
    # Keep the entire rotating jaw footprint inside the surveyed rectangle.
    pad=hypot(halfx,halfy)
    ix=(x0+pad-min(p[0] for p in points),x1-pad-max(p[0] for p in points))
    iy=(y0+pad-min(p[1] for p in points),y1-pad-max(p[1] for p in points))
    if ix[0]>ix[1] or iy[0]>iy[1]:raise ValueError("Part and gripper exceed the surveyed clear patch")
    order={"travel":1,"approach":2,"trace":3,"retract":4}
    reasons=[]
    if local:
        from planner_service import preflight
    else:
        wake_planner()
    for fx,fy in ((.5,.5),(.25,.5),(.75,.5),(.5,.25),(.5,.75)):
        x=ix[0]+fx*(ix[1]-ix[0]);y=iy[0]+fy*(iy[1]-iy[0])
        if hypot(x,y)>=.8015:continue
        targets=[[order[t.phase],t.layer,t.contour,[x+t.xyz[0],y+t.xyz[1],PHOTO_Z+t.xyz[2]-first_z]] for t in compact]
        req=dict(setup=setup,live=live,start_q=start,rotation=ROTATION,targets=targets)
        try:
            if local:
                out=preflight(req)
            else:
                data=json.dumps(req,allow_nan=False).encode()
                request=urllib.request.Request("http://127.0.0.1:48651/validate",data,{"Content-Type":"application/json"})
                with urllib.request.urlopen(request,timeout=300) as response: out=json.load(response)
        except urllib.error.HTTPError as e:
            reasons.append(json.load(e)["error"]);continue
        except ValueError as e:
            reasons.append(str(e));continue
        except OSError as e:raise ValueError(f"Ubuntu MoveIt planner unavailable on localhost:48651 ({e})") from e
        if not 0<len(out["rows"])<=200000:raise ValueError("Route exceeds the pendant job size limit")
        kinds={t.contour:t.kind for t in compact if t.phase=="trace"}
        if {r[2] for r in out["rows"] if r[0]==3} != set(kinds):
            raise ValueError("A stroke is too short for the joint planner to resolve")
        out.update(center=[x,y],contours=plan.contours,layers=len(plan.heights_mm),length_m=plan.length_m,
                   strokes=plan.strokes,infill_strokes=plan.infill_strokes,stroke_kinds=kinds,
                   contour_length_m=plan.contour_length_m,infill_length_m=plan.infill_length_m,
                   start_q=list(start),source=Path(source).name,input_sha256=digest,units=units,
                   mode=plan.mode,layer_mm=plan.layer_mm,spacing_mm=plan.spacing_mm,
                   tolerance_mm=tolerance_mm,layer_offsets_mm=plan.adjustments_mm,
                   workpiece_origin_m=[x,y,PHOTO_Z-first_z],tool_rotation_rad=ROTATION,
                   setup={k:v for k,v in setup.items() if k!="calibration_yaml"},
                   factory_calibration=bool(setup["calibration_yaml"]))
        return out
    raise ValueError("No validated inward center. "+ " | ".join(dict.fromkeys(reasons)))
