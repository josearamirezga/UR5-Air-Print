"""Two-socket CB3 connection. Holds one immutable, validated job per session."""
import ast
import math
import secrets
import socket
import threading
import time
from profile_air import BUILD
from recording import RunRecorder

def packet(items):
    if not all(math.isfinite(x) for x in items):raise ValueError("Non-finite protocol value")
    return ("("+",".join(format(x,".12g") for x in items)+")\n").encode("ascii")

def line(stream):
    data=stream.readline(1100)
    if not data or not data.endswith(b"\n"):raise ConnectionError("Connection closed or message truncated")
    return data.decode("ascii").strip()

def numbers(message,n):
    v=ast.literal_eval(message)
    if not isinstance(v,(list,tuple)) or len(v)!=n or not all(type(x) in (int,float) and math.isfinite(x) for x in v):
        raise ValueError("Malformed telemetry")
    return list(v)

class Link:
    def __init__(self,ip,peer,ports=(50001,50000),*,backend="physical",record_dir=None):
        self.ip=ip;self.peer=peer;self.ports=ports;self.lock=threading.RLock()
        self.backend=backend;self.record_dir=record_dir;self.recorder=None
        self.listeners=[];self.clients={};self.open=False;self.nonce=0;self.job=None
        self.status="Disconnected";self.q=None;self.tcp=None;self.state=0;self.done=0;self.fault=0
        self.running=False;self.op=0;self.job_id=0;self.next_row=1;self.last_tick=0.;self.generation=0
    def listen(self):
        with self.lock:
            if self.open:return
            try:
                for port in self.ports:
                    s=socket.socket();self.listeners.append(s)
                    if hasattr(socket,"SO_EXCLUSIVEADDRUSE"):s.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
                    s.bind((self.ip,port));s.listen(2);s.settimeout(.3)
            except OSError:
                for s in self.listeners:s.close()
                self.listeners=[];raise
            self.open=True;self.status="Listening • press Play on pendant"
            for s,role in zip(self.listeners,("C","D")):
                threading.Thread(target=self.accept,args=(s,role),daemon=True).start()
    def drop(self,why):
        with self.lock:
            if self.running:self.recorder.finish("disconnected",why)
            for s in self.clients.values():
                try:s.shutdown(socket.SHUT_RDWR)
                except OSError:pass
                s.close()
            self.clients.clear();self.running=False;self.job=None;self.q=None;self.tcp=None;self.op=0;self.state=0
            self.fault=0
            self.generation+=1;self.status=why
    def close(self):
        with self.lock:
            self.open=False;self.drop("Disconnected")
            for s in self.listeners:s.close()
            self.listeners=[]
        if self.recorder:self.recorder.worker.join()
    def accept(self,listener,role):
        while self.open:
            try:c,addr=listener.accept()
            except socket.timeout:continue
            except OSError:return
            if addr[0]!=self.peer:c.close();continue
            threading.Thread(target=self.serve,args=(c,role),daemon=True).start()
    def serve(self,c,role):
        try:
            c.settimeout(3);c.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
            with c.makefile("rb") as f:
                hello=line(f).split()
                if hello[:3]!=["AIRPRINT",role,str(BUILD)]:
                    with self.lock:
                        if not self.clients:self.status="Rejected incompatible pendant program"
                    return
                with self.lock:
                    if not self.open or role in self.clients:return
                    if role=="D" and ("C" not in self.clients or len(hello)!=4 or float(hello[3])!=self.nonce):return
                    self.clients[role]=c
                    if role=="C":
                        self.nonce=secrets.randbelow(90000)+10000;self.generation+=1;self.last_tick=time.monotonic()
                        c.sendall(packet([self.nonce]));self.status="Control connected • waiting for data channel"
                    else:c.sendall(packet([self.nonce]));self.status="Connected • idle"
                if role=="C":self.control(c,f)
                else:self.data(c,f)
        except (OSError,ValueError,TypeError,SyntaxError,IndexError,ConnectionError) as e:
            with self.lock:
                if self.clients.get(role) is c:self.drop(f"Disconnected • {e}")
        finally:
            with self.lock:
                if self.clients.get(role) is c:self.drop("Disconnected • pendant session ended")
            c.close()
    def control(self,c,f):
        c.settimeout(2.2)
        while self.open:
            msg=numbers(line(f),15)
            nonce,job_id,done,state,err=msg[:5]
            with self.lock:
                if nonce!=self.nonce or self.clients.get("C") is not c:raise ValueError("Stale control session")
                if msg[14]!=BUILD:raise ValueError("Program version mismatch")
                self.last_tick=time.monotonic();self.q=msg[5:11];self.tcp=msg[11:14]
                if job_id==self.job_id:
                    if self.running:
                        if done!=int(done) or not self.done<=done<=len(self.job["rows"]):
                            raise ValueError("Invalid completed-row count")
                        self.recorder.sample(self.last_tick,int(done),int(state),int(err),self.q,self.tcp)
                        if state==4 and (done!=len(self.job["rows"]) or err):
                            raise ValueError("Incomplete or faulted completion report")
                    self.done=int(done);self.state=int(state);self.fault=int(err)
                    if state in (4,5,8):
                        self.status={4:"Trace complete",5:"Stopped • validate a new job",8:f"Pendant fault {int(err)}"}[state]
                        if self.running:self.recorder.finish({4:"completed",5:"stopped",8:"fault"}[state],self.status)
                        self.running=False;self.op=0
                    elif state in (1,2,3):
                        if self.op==1:self.op=0
                        self.status="Paused at waypoint" if state==3 else ("Pausing at waypoint" if self.op==2 else "Tracing")
                reply=[self.nonce,self.job_id,self.op,len(self.job["rows"]) if self.job else 0]
                reply+=(self.job["start_q"]+self.job["bounds"]) if self.job else [0]*12
                c.sendall(packet(reply))
    def data(self,c,f):
        # The data peer sends keepalives even while idle, independently of motion.
        c.settimeout(2.2)
        while self.open:
            nonce,job_id,idx=numbers(line(f),3)
            with self.lock:
                if self.clients.get("D") is not c or nonce!=self.nonce:raise ValueError("Stale data session")
                if idx==0:c.sendall(packet([self.nonce,0,0,0]+[0]*10));continue
                if not self.running or job_id!=self.job_id or idx!=self.next_row or int(idx)!=idx:raise ValueError("Out-of-order job data")
                phase,layer,contour,q,p,speed=self.job["rows"][int(idx)-1]
                c.sendall(packet([nonce,job_id,idx,phase,*q,*p,speed]));self.next_row+=1
    def check_ready(self,job,gen):
        if len(self.clients)!=2 or self.q is None or gen!=self.generation or self.running or self.fault:
            raise ValueError("Session changed or robot busy. Validate again")
        if max(abs(a-b) for a,b in zip(self.q,job["start_q"]))>.025:raise ValueError("Ready joints changed. Validate again")

    def start(self,job,gen):
        with self.lock:
            self.check_ready(job,gen)
            previous=self.recorder
        if previous:previous.wait()
        # Prepare the files outside the socket lock, then recheck the live session.
        recorder=RunRecorder(job,self.backend,self.record_dir)
        with self.lock:
            try:self.check_ready(job,gen)
            except ValueError as exc:
                recorder.finish("rejected",str(exc))
                raise
            self.recorder=recorder
            self.job=job;self.job_id=(self.job_id%99999)+1;self.op=1;self.next_row=1
            self.done=0;self.running=True;self.state=0;self.status="Starting trace"
    def command(self,op):
        with self.lock:
            if self.running:self.op=op
