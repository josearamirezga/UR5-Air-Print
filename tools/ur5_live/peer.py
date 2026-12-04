"""Loopback rehearsal of the CB3 wire protocol. All reported poses are synthetic."""
import socket,threading,time
from link import BUILD,line,numbers
def send(s,values):s.sendall((str(list(values))+"\n").encode())
def run_peer(ip,ports,ready,stop,delay=.015,build=BUILD):
    with socket.create_connection((ip,ports[0]),timeout=3) as c, c.makefile("rb") as cf:
        c.sendall(f"AIRPRINT C {build}\n".encode())
        nonce=int(line(cf).strip("()"))
        with socket.create_connection((ip,ports[1]),timeout=3) as d,d.makefile("rb") as df:
            d.sendall(f"AIRPRINT D {build} {nonce}\n".encode());line(df)
            lock=threading.Lock()
            s=dict(job=0,done=0,phase=0,total=0,q=list(ready),xyz=[.4694,-.2205,.1981])
            def transfer():
                try:
                    while not stop.is_set():
                        with lock:
                            req=s["done"]+1 if s["phase"]==1 else 0;j=s["job"]
                        send(d,[nonce,j,req]);row=numbers(line(df),14)
                        if row[:3]!=[nonce,j if req else 0,req]:return
                        if req:
                            if delay:time.sleep(delay)
                            with lock:
                                if s["phase"] in (1,3) and s["job"]==j:
                                    s.update(done=req,q=row[4:10],xyz=row[10:13])
                                    if req==s["total"]:s["phase"]=4
                        else:time.sleep(.035)
                except (OSError,ConnectionError,ValueError):pass
            t=threading.Thread(target=transfer,daemon=True);t.start()
            try:
                while not stop.is_set():
                    with lock:report=[nonce,s["job"],s["done"],s["phase"],0,*s["q"],*s["xyz"],BUILD]
                    send(c,report);cmd=numbers(line(cf),16);_,j,op,total=cmd[:4]
                    with lock:
                        if op==1 and j!=s["job"]:s.update(job=j,done=0,phase=1,total=total)
                        elif op==2 and s["phase"]==1:s["phase"]=3
                        elif op==3 and s["phase"]==3:s["phase"]=1
                        elif op==4:s["phase"]=5
                    time.sleep(.06)
            finally:stop.set();t.join(timeout=.3)
