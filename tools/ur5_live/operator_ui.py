"""Windows operator for an empty-gripper UR5 air trace."""
import json, math, os, queue, threading
from pathlib import Path
import tkinter as tk
from tkinter import ttk,filedialog,messagebox
from profile_air import BUILD,PHOTO_Z,example,validate
from planner import prepare,ROOT,input_hash
from airprint.toolpath import PATTERNS
from link import Link
from peer import run_peer
from recording import runs_folder

from ethernet import PC, ROBOT, address, preferences, remember

INK="#343c48"; MINT="#25836d"; PAPER="#f5f6f8"; MUTED="#686078"
INFILL="#375eb3"; TRAVEL="#997744"
class Operator:
    def __init__(self,root):
        self.root=root
        root.title("UR5 air print")
        root.geometry(f"{min(1220,root.winfo_screenwidth()-48)}x{min(780,root.winfo_screenheight()-90)}")
        root.minsize(920,600)
        style=ttk.Style(root)
        style.theme_use("clam")
        style.configure("Title.TLabel",font=("Segoe UI",18,"bold"))
        style.configure("TLabel",font=("Segoe UI",10))
        style.configure("TButton",padding=(9,6))
        style.configure("Batch.TButton",font=("Segoe UI",11,"bold"),foreground="white",background="#24564d")
        style.map("Batch.TButton",background=[("disabled","#626e6c"),("active","#173e38")])
        self.link=None;self.peer_stop=None;self.job=None;self.validating=False;self.rev=0;self.job_gen=-1
        self.preview_points={};self.events=queue.Queue();self.prefs=preferences();self.last_terminal=None
        self.live_host=self.prefs.get("host",PC)
        self.host=tk.StringVar(value=self.live_host)
        self.robot=tk.StringVar(value=self.prefs.get("robot",ROBOT))
        self.setup=example();self.setup.update(self.prefs.get("setup",{}));self.setup["surveyed"]=False
        self.mode=tk.StringVar(value="Demonstration Ethernet")
        self.source=tk.StringVar(value="square");self.units=tk.StringVar(value=self.prefs.get("units","mm"))
        self.pattern=tk.StringVar(value="Contours only")
        self.layer_mm=tk.StringVar(value="1")
        self.spacing_mm=tk.StringVar(value="1")
        self.tolerance_mm=tk.StringVar(value="0.1")
        self.exact_mm=tk.StringVar(value="0")
        self.preview_layer=tk.StringVar(value="1")
        self.recording=tk.StringVar()
        self.last_folder=None
        self.confirm=tk.BooleanVar(value=False);self.status=tk.StringVar(value="Disconnected")
        self.progress=tk.StringVar(value="Select a job, then preview its route.");self.metrics=tk.StringVar(value="Route awaiting validation")
        self.net=tk.StringVar();self.summary=tk.StringVar();self.actual=tk.StringVar(value="Waiting for robot telemetry")
        head=ttk.Frame(root,padding=12);head.pack(fill="x")
        ttk.Label(head,text="UR5 air print",style="Title.TLabel").pack(side="left")
        self.mode_label=ttk.Label(head,foreground="#a43b26");self.mode_label.pack(side="left",padx=22)
        self.stop_btn=tk.Button(head,text="STOP MOTION",font=("Segoe UI",12,"bold"),bg="#b82d3c",fg="white",command=lambda:self.link and self.link.command(4))
        self.stop_btn.pack(side="right")
        ttk.Label(root,text="PC Stop is an operational stop. Use the physical emergency stop for emergencies.",foreground="#823044",padding=(14,0,0,8)).pack(anchor="w")
        conn=ttk.Frame(root,padding=(12,0,12,8));conn.pack(fill="x")
        ttk.Label(conn,text="Connection").pack(side="left")
        self.choose=ttk.Combobox(conn,textvariable=self.mode,values=("Demonstration Ethernet","Loopback rehearsal"),state="readonly",width=23)
        self.choose.pack(side="left",padx=(6,16))
        self.choose.bind("<<ComboboxSelected>>",lambda _:self.change_mode())
        ttk.Label(conn,text="PC Ethernet address").pack(side="left")
        self.host_entry=ttk.Entry(conn,textvariable=self.host,width=16);self.host_entry.pack(side="left",padx=6)
        self.connect_btn=ttk.Button(conn,text="Connect PC",command=self.connect);self.connect_btn.pack(side="left")
        ttk.Button(conn,text="Open records",command=self.open_records).pack(side="right")
        ttk.Label(root,textvariable=self.progress,relief="sunken",padding=8,wraplength=1200).pack(fill="x",side="bottom")
        main=ttk.Panedwindow(root,orient="horizontal");main.pack(fill="both",expand=True,padx=12,pady=4)
        leftpane=ttk.Frame(main,padding=8);self.tabs=ttk.Notebook(main)
        main.add(leftpane,weight=1);main.add(self.tabs,weight=3)
        lefttabs=ttk.Notebook(leftpane);lefttabs.pack(fill="both",expand=True)
        left=ttk.Frame(lefttabs,padding=10);lefttabs.add(left,text="Print job")
        run=ttk.Frame(self.tabs,padding=12);settings=ttk.Frame(self.tabs,padding=14)
        self.tabs.add(run,text="Trace preview");self.tabs.add(settings,text="Connection & cell settings")
        ttk.Label(left,text="STL file or square").pack(anchor="w",pady=(0,2))
        self.path=ttk.Entry(left,textvariable=self.source,width=32);self.path.pack(fill="x")
        files=ttk.Frame(left);files.pack(fill="x",pady=5)
        self.browse=ttk.Button(files,text="Browse STL…",command=self.pick);self.browse.pack(side="left")
        self.unitbox=ttk.Combobox(files,textvariable=self.units,values=("mm","cm","in","m"),width=5,state="readonly");self.unitbox.pack(side="right")
        ttk.Label(files,text="Units ").pack(side="right")
        self.pattern_box=ttk.Combobox(left,textvariable=self.pattern,values=list(PATTERNS),state="readonly")
        self.pattern_box.pack(fill="x",pady=(3,6))
        fields=ttk.Frame(left)
        fields.pack(fill="x")
        def field(row,label,value):
            ttk.Label(fields,text=label).grid(row=row,column=0,sticky="w")
            widget=ttk.Entry(fields,textvariable=value,width=7)
            widget.grid(row=row,column=1,padx=6,pady=2)
            return widget
        self.layer_box=field(0,"Layer height (mm)",self.layer_mm)
        self.spacing_box=field(1,"Infill spacing (mm)",self.spacing_mm)
        self.tolerance_box=field(2,"Contour tolerance (mm)",self.tolerance_mm)
        self.preview_btn=ttk.Button(left,text="Preview and validate",command=self.preview);self.preview_btn.pack(fill="x",pady=6)
        self.start_btn=ttk.Button(left,text="Start trace",style="Batch.TButton",command=self.start);self.start_btn.pack(fill="x",pady=(0,3))
        self.pause_btn=ttk.Button(left,text="Pause",command=self.pause);self.pause_btn.pack(fill="x")
        self.bar=ttk.Progressbar(left);self.bar.pack(fill="x",pady=(8,2))
        legend=ttk.Frame(run)
        legend.pack(fill="x")
        ttk.Label(legend,text="Layer").pack(side="left")
        self.layer_selector=ttk.Combobox(legend,textvariable=self.preview_layer,width=5,state="disabled")
        self.layer_selector.pack(side="left",padx=(4,12))
        self.layer_selector.bind("<<ComboboxSelected>>",lambda _:self.draw())
        for label,color in [("━ Contour",MINT),("━ Infill",INFILL),("┄ Raised travel",TRAVEL)]:
            ttk.Label(legend,text=label,foreground=color).pack(side="left",padx=3)
        ttk.Label(run,textvariable=self.metrics,justify="left",foreground=INK).pack(anchor="w",pady=(5,0))
        ttk.Label(run,textvariable=self.recording,wraplength=460,foreground=MUTED).pack(side="bottom",anchor="w")
        ttk.Label(run,textvariable=self.actual).pack(side="bottom",anchor="w")
        self.canvas=tk.Canvas(run,bg=PAPER,highlightthickness=1,highlightbackground="#c7cbd0",height=180)
        self.canvas.pack(fill="both",expand=True,pady=(8,6));self.canvas.bind("<Configure>",lambda _:self.draw())
        ttk.Label(settings,text="Demonstration Ethernet",font=("Segoe UI",14,"bold")).pack(anchor="w")
        netrow=ttk.Frame(settings);netrow.pack(anchor="w",pady=(6,0))
        ttk.Label(netrow,text="Expected UR5 address").pack(side="left")
        self.peer_entry=ttk.Entry(netrow,textvariable=self.robot,width=16);self.peer_entry.pack(side="left",padx=6)
        self.export_btn=ttk.Button(netrow,text="Export matching URP…",command=self.export_urp);self.export_btn.pack(side="left")
        ttk.Label(settings,textvariable=self.net,justify="left",wraplength=565).pack(anchor="w",pady=(6,10))
        ttk.Separator(settings).pack(fill="x")
        ttk.Label(settings,text="Empty Robotiq gripper",font=("Segoe UI",14,"bold")).pack(anchor="w",pady=(12,3))
        ttk.Label(settings,textvariable=self.summary,justify="left",wraplength=575).pack(anchor="w")
        ttk.Label(settings,text="The assumed surface comes from destination pallet TCP positions plus a 20 mm allowance. Verify the work area, jaw clearance, and any objects at the lab.",wraplength=565,foreground=MUTED).pack(anchor="w",pady=8)
        buttons=ttk.Frame(settings);buttons.pack(anchor="w")
        self.edit_btn=ttk.Button(buttons,text="Edit cell assumptions…",command=self.edit);self.edit_btn.pack(side="left")
        self.cal_btn=ttk.Button(buttons,text="Import optional calibration…",command=self.calibration);self.cal_btn.pack(side="left",padx=5)
        self.ready_btn=ttk.Button(settings,text="Use current joints as ready",command=self.capture_ready);self.ready_btn.pack(anchor="w",pady=(4,0))
        self.check=ttk.Checkbutton(settings,text="I checked the 174 mm TCP, empty jaws, work area and ready pose.",variable=self.confirm,command=self.changed);self.check.pack(anchor="w",pady=12)
        for var in (self.host,self.robot):var.trace_add("write",lambda *_:self.network_changed())
        for var in (self.source,self.units,self.pattern,self.layer_mm,self.spacing_mm,self.tolerance_mm):
            var.trace_add("write",lambda *_:self.changed())
        self.change_mode();root.protocol("WM_DELETE_WINDOW",self.close);self.tick()
    def network_changed(self):
        if self.live():self.live_host=self.host.get()
        self.changed()

    def open_records(self):
        try:
            folder=self.last_folder or runs_folder()
            folder.mkdir(parents=True,exist_ok=True)
            os.startfile(folder)
        except OSError as exc:messagebox.showerror("Run records",str(exc),parent=self.root)

    def export_urp(self):
        from make_bundle import export_endpoint,local_template
        try:
            host,peer=self.endpoints()
            template=local_template()
            if not template.is_file():
                template=filedialog.askopenfilename(parent=self.root,title="Select local CB3 template beside default.installation and default.variables",filetypes=[("PolyScope program","*.urp")])
                if not template:return
            folder=filedialog.askdirectory(title="Choose a parent folder for the new pendant bundle",parent=self.root)
            if folder:
                result=export_endpoint(Path(folder),host,peer,template)
                self.progress.set(f"Matching pendant files saved to {result}")
        except (ValueError,OSError) as exc:messagebox.showerror("Export matching URP",str(exc),parent=self.root)

    def endpoints(self):
        host,peer=address(self.live_host),address(self.robot.get())
        if host==peer:raise ValueError("Use distinct addresses for the PC and the UR5.")
        return host,peer

    def live(self):return self.mode.get()=="Demonstration Ethernet"
    def changed(self):
        self.rev+=1;self.job=None;self.preview_points={};self.bar.configure(value=0)
        self.layer_selector.configure(state="disabled",values=());self.preview_layer.set("1")
        infill=PATTERNS[self.pattern.get()]=="infill"
        self.tolerance_box.configure(textvariable=self.exact_mm if infill else self.tolerance_mm)
        self.metrics.set("Route awaiting validation");self.draw();self.refresh_settings()
        self.root.after_idle(lambda:self.path.xview_moveto(1.))
    def refresh_settings(self):
        self.net.set(f"Windows PC  {self.live_host}     •     UR5  {self.robot.get()}     •     /24"+chr(10)
                     +"Control  50001     •     Data  50000     •     Heartbeat  250 ms     •     Timeout  2 s"+chr(10)
                     +"Pendant Play connects. Start trace begins the validated route.")
        p=self.setup;box=p["clear_xy_m"]
        dims=" × ".join(f"{v*1000:.0f}" for v in p["gripper_m"])
        self.summary.set(f"First trace Z   {PHOTO_Z*1000:.3f} mm in Base       Raised travel   +35 mm\nCandidate center   X {(box[0]+box[1])*500:.1f}, Y {(box[2]+box[3])*500:.1f} mm       Required table clearance   50 mm\nAssumed tool envelope   {dims} mm       Table reference   Z {p['table_points_m'][0][2]*1000:.1f} mm\nTCP   174 mm       Payload   0.92 kg\nJoint-only motion       Trace target   100 mm/s       Travel target   160 mm/s\nCalibration   {'Imported factory YAML' if p['calibration_yaml'] else 'Nominal UR5 + pendant forward-kinematics cross-check'}\nModeled fixtures   {len(p['fixtures'])}       Motion enabled   On       Automatic trace enabled   On")
    def capture_ready(self):
        if self.link and self.link.q and not self.link.running:
            self.setup["ready_q"]=list(self.link.q);self.confirm.set(False);self.changed();self.prefs_save()
            self.progress.set("Current joints saved as the ready pose. Preview to verify the approach and return.")
    def change_mode(self):
        if self.link:self.disconnect()
        self.host.set(self.live_host if self.live() else "127.0.0.1")
        self.confirm.set(False);self.changed();self.progress.set("Select a job, then preview its route.")
    def disconnect(self):
        if self.peer_stop:self.peer_stop.set()
        if self.link:
            self.link.close()
            if self.link.recorder:self.show_record(self.link.recorder)
        self.link=None;self.last_terminal=None;self.actual.set("Waiting for robot telemetry");self.status.set("Disconnected");self.connect_btn.configure(text="Connect PC");self.changed()
    def connect(self):
        if self.link and self.link.open:self.disconnect();return
        try:
            ip,peer=self.endpoints() if self.live() else ("127.0.0.1","127.0.0.1")
            if self.live():self.prefs_save()
            self.link=Link(ip,peer,backend="physical" if self.live() else "loopback");self.link.listen()
            if not self.live():
                self.peer_stop=threading.Event()
                threading.Thread(target=run_peer,args=(ip,self.link.ports,self.setup["ready_q"],self.peer_stop),daemon=True).start()
            self.connect_btn.configure(text="Disconnect")
        except (OSError,ValueError) as e:self.status.set("Could not bind Ethernet");self.progress.set(f"{e}. Check the adapter address and close other listeners on ports 50000/50001.");self.link=None
    def pick(self):
        name=filedialog.askopenfilename(initialdir=ROOT/"src/airprint/assets",filetypes=[("STL mesh","*.stl"),("All files","*")])
        if name:self.source.set(name)
    def prefs_save(self):
        host,peer=self.endpoints()
        remember(setup=dict(self.setup,surveyed=False),units=self.units.get(),host=host,robot=peer)
    def edit(self):
        w=tk.Toplevel(self.root);w.title("Cell assumptions • metres and radians");w.transient(self.root);w.grab_set()
        ttk.Label(w,text="Table points are one corner, its X edge, and its Y edge. Fixtures use center_m and size_m.",wraplength=620,padding=8).pack(anchor="w")
        txt=tk.Text(w,width=74,height=25);txt.pack();p=dict(self.setup);p.pop("calibration_yaml");p.pop("surveyed");txt.insert("1.0",json.dumps(p,indent=2))
        def save():
            try:
                new=json.loads(txt.get("1.0","end"));new.update(calibration_yaml=self.setup["calibration_yaml"],surveyed=False)
                validate(new,False);self.setup=new;self.confirm.set(False);self.changed();self.prefs_save();w.destroy()
            except Exception as e:messagebox.showerror("Cell settings",str(e),parent=w)
        ttk.Button(w,text="Save cell settings",command=save).pack(pady=6)
    def calibration(self):
        n=filedialog.askopenfilename(filetypes=[("UR calibration","*.yaml *.yml")])
        if n:self.setup["calibration_yaml"]=Path(n).read_text();self.confirm.set(False);self.changed();self.prefs_save()
    def preview(self):
        self.changed()
        revision=self.rev;link=self.link;gen=link.generation if link else -1
        p=dict(self.setup,surveyed=self.confirm.get());live=self.live()
        q=list(link.q) if link and link.q else list(p["ready_q"])
        src=self.source.get().strip();unit=self.units.get()
        mode=PATTERNS[self.pattern.get()]
        try:
            options=dict(mode=mode,layer_mm=float(self.layer_mm.get()),
                         spacing_mm=float(self.spacing_mm.get()) if mode=="infill" else 1.,
                         tolerance_mm=float(self.tolerance_mm.get()) if mode=="contours" else 0.)
        except ValueError:
            self.progress.set("Enter a numeric value for each enabled slicing field.")
            return
        self.validating=True;self.job=None;self.progress.set("Connecting to the Ubuntu planner and checking the complete joint route…")
        def task():
            try:job=prepare(src,unit,p,q,live and p["surveyed"],**options);err=""
            except Exception as e:job=None;err=str(e)
            self.events.put((revision,link,gen,job,err))
        threading.Thread(target=task,daemon=True).start()
    def start(self):
        try:
            if not self.job or not self.link:raise ValueError("Validate a route in this session")
            if self.live() and not self.confirm.get():raise ValueError("Confirm the cell assumptions in Settings")
            if input_hash(self.source.get().strip())!=self.job["input_sha256"]:
                self.changed()
                raise ValueError("The mesh changed. Preview and validate it again.")
            self.link.start(self.job,self.job_gen)
        except Exception as e:self.progress.set(str(e))
    def pause(self):
        if self.link:self.link.command(3 if self.link.state==3 else 2)
    def draw(self):
        c=self.canvas;c.delete("all");w=max(100,c.winfo_width());h=max(100,c.winfo_height())
        for i in range(0,w,32):c.create_line(i,0,i,h,fill="#e2e5e9")
        for i in range(0,h,32):c.create_line(0,i,w,i,fill="#e2e5e9")
        if not self.preview_points:
            c.create_text(w/2,h/2,text="Preview a job to see the trace",fill=MUTED);return
        pts=self.preview_points[int(self.preview_layer.get())]
        xs=[p[2] for p in pts];ys=[p[3] for p in pts]
        ax,bx,ay,by=min(xs),max(xs),min(ys),max(ys);s=min((w-60)/max(.01,bx-ax),(h-55)/max(.01,by-ay))
        old=None
        c.create_text(12,10,anchor="nw",fill=INK,text=f"Base XY (mm)    X  {ax*1000:.1f} … {bx*1000:.1f}     Y  {ay*1000:.1f} … {by*1000:.1f}")
        for phase,kind,x,y in pts:
            here=(w/2+(x-(ax+bx)/2)*s,h/2+10-(y-(ay+by)/2)*s)
            if phase==3 and old:
                c.create_line(*old,*here,fill=MINT if kind=="contour" else INFILL,width=2,tags=kind)
            elif phase==1 and old:
                c.create_line(*old,*here,fill=TRAVEL,dash=(4,4),tags="travel")
            old=here
        c.tag_raise("infill");c.tag_raise("contour")

    def show_plan(self,job):
        previous=None
        for phase,layer,stroke,_,pos,_ in job["rows"]:
            if not layer:continue
            if layer not in self.preview_points:
                self.preview_points[layer]=[previous] if previous else []
            previous=(phase,job["stroke_kinds"][stroke],*pos[:2])
            self.preview_points[layer].append(previous)
        self.layer_selector.configure(values=list(self.preview_points),state="readonly")
        self.preview_layer.set(str(next(iter(self.preview_points))))
        self.metrics.set(f"{job['layers']} layers   ·   {job['contours']} contours   ·   {job['infill_strokes']} infill strokes\n"
                         f"Predicted min clearance {1000*job['min_clearance_m']:.1f} mm   ·   joint margin {math.degrees(job['min_joint_margin_rad']):.1f}°\n"
                         f"Worst Jacobian ratio {job['min_jacobian_ratio']:.3f}   ·   contour tolerance {job['tolerance_mm']:g} mm")
        self.draw()

    def show_record(self,rec):
        self.last_folder=rec.folder
        if rec.error:self.recording.set(rec.error)
        elif rec.worker.is_alive():self.recording.set(f"Recording   {rec.folder.name}")
        else:
            stat=rec.summary["sampled_cross_track"]["all"]
            label="No unambiguous trace samples"
            if stat["samples"]:
                label=(f"Sampled RMS {stat['rms_error_m']*1000:.3f} mm   ·   "
                       f"peak {stat['peak_error_m']*1000:.3f} mm   ·   {stat['samples']} samples")
            self.recording.set(f"Saved {rec.summary['backend']} run   {rec.folder.name}\n{label}")
    def tick(self):
        try:
            while True:
                rev,link,gen,job,err=self.events.get_nowait();self.validating=False
                if rev!=self.rev or link is not self.link:continue
                if err:self.progress.set(err);self.metrics.set("Validation failed");continue
                self.job=job;self.job_gen=gen
                self.show_plan(job)
                self.progress.set(f"Validated {job['samples']:,} robot configurations.")
        except queue.Empty:pass
        l=self.link;busy=bool(l and l.running)
        if l:
            if l.recorder:self.show_record(l.recorder)
            self.status.set(l.status)
            if l.tcp:self.actual.set(f"{'Measured' if self.live() else 'Rehearsal'} TCP     X {1000*l.tcp[0]:.1f}     Y {1000*l.tcp[1]:.1f}     Z {1000*l.tcp[2]:.1f} mm")
            elif not l.q:self.actual.set("Waiting for robot telemetry")
            if l.state in (5,8) and self.last_terminal!=(l.generation,l.job_id,l.state):
                self.last_terminal=(l.generation,l.job_id,l.state)
                self.job=None;self.metrics.set("Revalidate from the current ready pose.")
                self.progress.set(l.status)
            current_job=l.job
            if current_job and current_job is self.job:
                rows=current_job["rows"];i=min(max(0,l.done),len(rows)-1);r=rows[i]
                self.bar.configure(maximum=len(rows),value=l.done)
                details=f"layer {r[1]}   {current_job['stroke_kinds'][r[2]]} {r[2]}" if r[1] else "return to ready"
                self.progress.set(f"{l.status}   ·   {details}   ·   {l.done:,} / {len(rows):,} joint targets")
                if busy and r[1] and str(r[1])!=self.preview_layer.get():
                    self.preview_layer.set(str(r[1]));self.draw()
        self.choose.configure(state="disabled" if busy else "readonly")
        for b in (self.path,self.browse,self.edit_btn,self.cal_btn,self.check,self.connect_btn):b.configure(state="disabled" if busy else "normal")
        self.unitbox.configure(state="disabled" if busy else "readonly")
        self.pattern_box.configure(state="disabled" if busy else "readonly")
        infill=PATTERNS[self.pattern.get()]=="infill"
        self.layer_box.configure(state="disabled" if busy else "normal")
        self.spacing_box.configure(state="disabled" if busy or not infill else "normal")
        self.tolerance_box.configure(state="disabled" if busy or infill else "normal")
        self.ready_btn.configure(state="normal" if l and l.q and not busy and self.live() else "disabled")
        self.preview_btn.configure(state="disabled" if busy or self.validating else "normal")
        ready=self.job and l and l.q and len(l.clients)==2 and self.job_gen==l.generation and not busy and not l.fault and (not self.live() or self.confirm.get())
        self.start_btn.configure(state="normal" if ready else "disabled")
        listening=bool(l and l.open)
        self.host_entry.configure(state="normal" if self.live() and not listening else "disabled")
        self.peer_entry.configure(state="normal" if self.live() and not listening else "disabled")
        self.export_btn.configure(state="disabled" if busy else "normal")
        color="#28623d" if l and l.q and not l.fault else ("#81570f" if listening else "#a43b26")
        mode="LIVE" if self.live() else "LOOPBACK REHEARSAL"
        self.mode_label.configure(text=f"{mode}  ·  {self.status.get()}",foreground=color)
        self.pause_btn.configure(text="Continue" if l and l.state==3 else "Pause",state="normal" if busy else "disabled")
        self.tick_id=self.root.after(100,self.tick)
    def close(self):
        try:self.prefs_save()
        except (OSError,ValueError):pass
        if getattr(self,"tick_id",None):self.root.after_cancel(self.tick_id)
        if self.link:self.link.close()
        if self.peer_stop:self.peer_stop.set()
        self.root.destroy()
if __name__=="__main__":
    root=tk.Tk()
    app=Operator(root)
    root.mainloop()
