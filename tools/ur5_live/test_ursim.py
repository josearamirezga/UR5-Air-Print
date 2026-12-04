"""Integration test, exclusively for the isolated Docker simulator."""
import argparse,json,socket,subprocess,time
from pathlib import Path
from link import Link
from planner import prepare,ROOT
from profile_air import example,BUILD
from recording import utc_now,write_json
def wait(predicate,seconds,label):
    until=time.monotonic()+seconds
    while not predicate():
        if time.monotonic()>until:raise TimeoutError(label)
        time.sleep(.04)
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    source=parser.add_mutually_exclusive_group()
    source.add_argument("--stl")
    source.add_argument("--full",action="store_true")
    parser.add_argument("--mode",choices=["contours","infill"],default="contours")
    parser.add_argument("--layer-mm",type=float,default=1.)
    parser.add_argument("--spacing-mm",type=float,default=1.)
    parser.add_argument("--record-dir",type=Path,default=Path.home()/"ursim_runs")
    args=parser.parse_args()
    benchmark=ROOT/"src/airprint/assets/printer_test.stl"
    if args.full and not benchmark.is_file():
        parser.error("--full requires the local printer_test.stl. Use --stl /path/to/part.stl instead.")
    if args.stl and not Path(args.stl).is_file():
        parser.error("The requested STL file does not exist")
    inspect=lambda *args:json.loads(subprocess.check_output(["docker",*args]))[0]
    net=inspect("network","inspect","airprint-lab")
    sim=inspect("inspect","airprint-ursim-3158")
    if (not net["Internal"] or sim["Config"]["Image"]!="universalrobots/ursim_cb3:3.15.8"
        or sim["NetworkSettings"]["Networks"]["airprint-lab"]["IPAddress"]!="192.168.10.2"
        or net["IPAM"]["Config"][0]["Gateway"]!="192.168.10.1"):
        raise RuntimeError("An isolated URSim network is required")
    p=example();host="192.168.10.1";ip="192.168.10.2"
    args.record_dir.mkdir(parents=True,exist_ok=True)
    startup=args.record_dir/f"dashboard-{time.time_ns()}.json"
    exchanges=[]
    def dash(cmd):
        with socket.create_connection((ip,29999),5) as s,s.makefile("rb") as f:
            f.readline();s.sendall((cmd+"\n").encode())
            result=f.readline().decode().strip()
        exchanges.append(dict(received_utc=utc_now(),command=cmd,reply=result))
        write_json(startup,exchanges)
        return result
    print(dash("PolyscopeVersion"),flush=True);dash("stop")
    with socket.socket() as ready:
        ready.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);ready.bind((host,50102));ready.listen();ready.settimeout(50)
        script="def stage_sim():\n  set_tcp(p[0,0,.174,0,0,0])\n  movej("+str(p["ready_q"])+",a=1.2,v=.9)\n  socket_open(\"192.168.10.1\",50102,\"ready\")\n  socket_send_line(\"ready\",\"ready\")\n  socket_close(\"ready\")\nend\n"
        with socket.create_connection((ip,30002),5) as s:s.sendall(script.encode())
        c,_=ready.accept();c.close()
    link=Link(host,ip,backend="ursim",record_dir=args.record_dir)
    try:
        link.listen();time.sleep(.5)
        print(dash(f"load /ursim/programs/UR5_AirPrint_{BUILD}/UR5_AirPrint_{BUILD}.urp"),flush=True)
        for attempt in range(4):
            time.sleep(2)
            response=dash("play")
            print(response,flush=True)
            print(dash("robotmode"),dash("running"),flush=True)
            if response.lower()!="failed to execute: play":
                if "starting program" not in response.lower():
                    raise RuntimeError(f"Unexpected play response {response}. See {startup}")
                break
        else:
            raise RuntimeError(f"URSim rejected all four play requests. See {startup}")
        wait(lambda:len(link.clients)==2 and link.q,40,"handshake: "+link.status)
        print("CONNECTED",link.q,link.tcp,flush=True)
        sources=[args.stl or "square"]
        if args.full:sources.append(str(benchmark))
        for source in sources:
            j=prepare(source,"mm",p,list(link.q),mode=args.mode,layer_mm=args.layer_mm,
                      spacing_mm=args.spacing_mm,local=True)
            link.start(j,link.generation)
            print("RECORD",link.recorder.folder,flush=True)
            wait(lambda:link.state in (1,3,4,8) or not link.running,10,"start not acknowledged")
            if source=="square":
                link.command(2);wait(lambda:link.state==3 or not link.running,15,"pause failed")
                if link.state!=3:raise RuntimeError(f"Fault before pause: {link.status}")
                link.command(3)
            end=time.monotonic()+max(3300,len(j["rows"])*2)
            previous=0
            while link.running and time.monotonic()<end:
                if link.done//100>previous:previous=link.done//100;print("joint targets",link.done,len(j["rows"]),flush=True)
                time.sleep(.1)
            if link.state!=4 or link.done!=len(j["rows"]):raise RuntimeError(f"{link.status}, code={link.fault}, target {link.done}/{len(j['rows'])}")
            link.recorder.wait()
            print("COMPLETE",link.recorder.summary_path,flush=True)
    finally:link.close();dash("stop")
if __name__=="__main__":main()
