"""Check the live operator's preflight and connection failures without physical equipment."""
import argparse,copy,json,socket,threading,time
from pathlib import Path
from profile_air import BUILD,example
from planner import prepare,ROOT
from link import Link,line,numbers,packet
from peer import run_peer,send
def wait(f,timeout=15):
    end=time.monotonic()+timeout
    while not f():
        if time.monotonic()>end:raise AssertionError("Timed out")
        time.sleep(.01)
def rejection(fn,expected):
    try:fn()
    except (ValueError,OSError) as e:
        if expected.lower() not in str(e).lower():raise
        return str(e)
    raise AssertionError("Expected rejection: "+expected)
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=ROOT/"results/ur5-live")
    parser.add_argument("--stl",type=Path,help="Validate and rehearse this mesh in both modes")
    args=parser.parse_args()
    out=args.out
    p=example();e={};src=ROOT/"src/airprint/assets/printer_test.stl"
    square=prepare("square","mm",p,p["ready_q"])
    jobs={"square":square}
    if args.stl:
        for mode in ("contours","infill"):
            jobs[mode]=prepare(args.stl,"mm",p,p["ready_q"],mode=mode)
    elif src.is_file():
        full=prepare(src,"mm",p,p["ready_q"])
        assert (full["layers"],full["contours"])==(60,281)
        jobs["printer_test"]=full
    else:
        jobs["infill"]=prepare("square","mm",p,p["ready_q"],mode="infill",spacing_mm=10.)
    for j in jobs.values():
        seen={r[2] for r in j["rows"] if r[0]==3}
        assert len(seen)==j["strokes"]
        assert abs(min(r[4][2] for r in j["rows"] if r[0]==3)-.158593190160)<.00001
        assert j["min_clearance_m"]>.05 and j["min_jacobian_ratio"]>=.02
    for name,job in jobs.items():
        e[name]={k:job[k] for k in ("layers","contours","infill_strokes","length_m","center","samples","min_clearance_m","min_jacobian_ratio","min_joint_margin_rad","factory_calibration")}
        e[name]["joint_targets"]=len(job["rows"])
    high=copy.deepcopy(p)
    for t in high["table_points_m"]:t[2]=.14
    e["table_rejection"]=rejection(lambda:prepare("square","mm",high,high["ready_q"]),"clearance")
    singular=copy.deepcopy(p);singular["ready_q"][4]=0
    e["singularity_rejection"]=rejection(lambda:prepare("square","mm",singular,singular["ready_q"]),"singularity")
    fixture=copy.deepcopy(p);fixture["fixtures"]=[dict(center_m=[.432,-.451,.18],size_m=[.32,.32,.22])]
    e["fixture_rejection"]=rejection(lambda:prepare("square","mm",fixture,fixture["ready_q"]),"collision")
    e["live_confirmation"]=rejection(lambda:prepare("square","mm",p,p["ready_q"],True),"confirm")
    ports=(50981,50980)
    l=Link("127.0.0.1","127.0.0.1",ports,backend="loopback",record_dir=out/"runs")
    l.listen()
    try:
        other=Link(l.ip,l.peer,ports)
        try:other.listen()
        except OSError:e["port_conflict"]=True
        else:raise AssertionError("Double bind")
        with socket.create_connection((l.ip,ports[0])) as invalid:
            invalid.sendall(b"AIRPRINT C 1234\n");wait(lambda:"incompatible" in l.status)
        e["wrong_build"]=True
        c=socket.create_connection((l.ip,ports[0]));cf=c.makefile("rb")
        c.sendall(f"AIRPRINT C {BUILD}\n".encode());nonce=int(line(cf).strip("()"))
        d=socket.create_connection((l.ip,ports[1]));df=d.makefile("rb")
        d.sendall(f"AIRPRINT D {BUILD} {nonce}\n".encode());line(df)
        send(c,[nonce,0,0,0,0,*p["ready_q"],.46,-.22,.198,BUILD]);numbers(line(cf),16)
        gen=l.generation;l.start(square,gen);send(d,[nonce,l.job_id,2])
        wait(lambda:not l.clients);e["out_of_order_rejection"]=l.status
        cf.close();df.close();c.close();d.close()
        stop=threading.Event()
        def peer():
            try:run_peer(l.ip,ports,p["ready_q"],stop,delay=0)
            except (ConnectionError,OSError):pass
        t=threading.Thread(target=peer,daemon=True);t.start();wait(lambda:l.q and len(l.clients)==2)
        e["stale_session"]=rejection(lambda:l.start(square,gen),"session changed")
        for name,j in jobs.items():
            l.start(j,l.generation);wait(lambda:not l.running,150)
            assert l.state==4 and l.done==len(j["rows"]),(l.status,l.done)
            l.recorder.wait()
            summary=l.recorder.summary
            assert summary["completed_strokes"]==dict(contour=j["contours"],infill=j["infill_strokes"])
            e[name]["rehearsal_acknowledged"]=l.done
        stop.set();t.join(1)
    finally:l.close()
    out.mkdir(parents=True,exist_ok=True)
    (out/"acceptance.json").write_text(json.dumps(e,indent=2));print(json.dumps(e,indent=2))
if __name__=="__main__":main()
