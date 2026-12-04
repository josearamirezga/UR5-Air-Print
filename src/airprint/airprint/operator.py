"""Local operator front end, adapted from the handoff's start/stop/progress workflow."""
import json
from pathlib import Path
import time
import os
import signal
import subprocess
import tkinter as tk
from tkinter import filedialog,ttk
import rclpy
from rclpy.action import ActionClient
from std_msgs.msg import String
from airprint_interfaces.action import TraceJob
from .model import assets
from .toolpath import PATTERNS, validate_settings


def main():
    rclpy.init();node=rclpy.create_node('print_operator')
    initial=node.declare_parameter('mode','mobile').value
    app=tk.Tk();app.title('STL air trace');app.minsize(540,420)
    box=ttk.Frame(app,padding=18);box.pack(fill='both',expand=True);box.columnconfigure(1,weight=1)
    mode=tk.StringVar(value={'mobile':'Walking B1 + Z1','fixed':'Fixed UR5'}[initial])
    modes={'Walking B1 + Z1':'mobile','Fixed UR5':'fixed'}
    path=tk.StringVar(value='square');units=tk.StringVar(value='mm')
    pattern = tk.StringVar(value='Contours only')
    layer_mm = tk.StringVar(value='1')
    spacing_mm = tk.StringVar(value='1')
    status=tk.StringVar();progress=tk.StringVar(value='Ready to select a job')
    links={};clients={};handle=None;pending=False;closing=False;child=None;started=None;switching=False
    for key in modes.values():
        clients[key]=ActionClient(node,TraceJob,'/airprint/'+key+'/trace')
        node.create_subscription(String,'/airprint/'+key+'/status',lambda msg,k=key:links.update({k:(time.monotonic(),json.loads(msg.data))}),5)
    def row(i,text,widget):
        ttk.Label(box,text=text).grid(row=i,column=0,sticky='w',pady=5)
        widget.grid(row=i,column=1,sticky='ew',padx=8)
    choose=ttk.Combobox(box,textvariable=mode,values=list(modes),state='readonly')
    path_entry = ttk.Entry(box, textvariable=path)
    row(0,'Robot',choose);row(1,'STL or square',path_entry)
    def browse():
        filename=filedialog.askopenfilename(initialdir=assets(),filetypes=[('STL meshes','*.stl'),('All files','*')])
        if filename:path.set(filename)
    browse_btn = ttk.Button(box, text='Browse…', command=browse)
    browse_btn.grid(row=1, column=2)
    unit_box = ttk.Combobox(box, textvariable=units, values=('mm','cm','in','m'), state='readonly')
    pattern_box = ttk.Combobox(box, textvariable=pattern, values=list(PATTERNS), state='readonly')
    layer_entry = ttk.Entry(box, textvariable=layer_mm)
    spacing_entry = ttk.Entry(box, textvariable=spacing_mm)
    row(2, 'STL units', unit_box)
    row(3, 'Trace mode', pattern_box)
    row(4, 'STL layer height (mm)', layer_entry)
    row(5, 'Hatch spacing (mm)', spacing_entry)
    ttk.Label(box,textvariable=status).grid(row=6,column=0,columnspan=3,sticky='w',pady=8)
    bar=ttk.Progressbar(box);bar.grid(row=7,column=0,columnspan=3,sticky='ew')
    ttk.Label(box,textvariable=progress,wraplength=510).grid(row=8,column=0,columnspan=3,sticky='w',pady=8)
    def feedback(msg):
        f = msg.feedback
        if f.contour:
            progress.set(f'{f.phase}   •   layer {f.layer}/{f.total_layers}   •   '
                         f'stroke {f.contour}/{f.total_contours} ({f.kind})')
        else:
            progress.set(f.phase)
        bar.configure(maximum=max(1,f.total_contours),value=f.contour)
    def complete(f):
        nonlocal handle,pending
        try:
            result=f.result().result;progress.set(result.message+'  '+result.summary_path)
        except Exception as e:progress.set(str(e))
        handle=None;pending=False
        if closing:app.quit()
    def accepted(f):
        nonlocal handle,pending
        handle=f.result()
        if not handle.accepted:
            handle=None;pending=False;progress.set('Job rejected by simulation')
            if closing:app.quit()
            return
        handle.get_result_async().add_done_callback(complete)
        if closing:handle.cancel_goal_async()
    def start():
        nonlocal pending
        p=path.get().strip()
        if p!='square' and not Path(p).is_file():progress.set('Choose an existing STL file');return
        style = PATTERNS[pattern.get()]
        try:
            height = float(layer_mm.get()) if p != 'square' else 1.
            pitch = float(spacing_mm.get()) if style == 'infill' else 1.
            validate_settings(style, height, pitch)
        except ValueError as error:
            progress.set(str(error))
            return
        pending=True;bar.configure(value=0);progress.set('Preparing toolpath')
        goal = TraceJob.Goal(stl=p, units=units.get(), pattern=style, layer_mm=height, spacing_mm=pitch)
        clients[modes[mode.get()]].send_goal_async(goal, feedback_callback=feedback).add_done_callback(accepted)
    def stop():
        if handle:handle.cancel_goal_async();progress.set('Stop requested')
    def close():
        nonlocal closing
        if pending:closing=True;stop()
        else:app.quit()
    def connect():
        nonlocal child,started,switching
        key=modes[mode.get()]
        other='mobile' if key=='fixed' else 'fixed'
        if child and child.poll() is None:
            if started==key or switching:return
            switching=True
            os.killpg(child.pid,signal.SIGINT)
            progress.set('Closing previous simulator')
            def wait_for_exit():
                nonlocal switching
                if child.poll() is None:
                    app.after(250,wait_for_exit)
                    return
                links.pop(started,None)
                switching=False
                connect()
            app.after(250,wait_for_exit);return
        if other in links and time.monotonic()-links[other][0]<3.:
            progress.set('Close the other externally launched simulation before switching robots.');return
        started=key
        child=subprocess.Popen(['ros2','launch','airprint',key+'.launch.py','ui:=false'],start_new_session=True)
        progress.set('Starting '+mode.get())
    start_btn=ttk.Button(box,text='Start trace',command=start);start_btn.grid(row=9,column=0,sticky='w')
    stop_btn=ttk.Button(box,text='Stop',command=stop);stop_btn.grid(row=9,column=1,sticky='w')
    connect_btn=ttk.Button(box,text='Connect simulator',command=connect);connect_btn.grid(row=9,column=2)
    def refresh():
        for _ in range(10):rclpy.spin_once(node,timeout_sec=0.)
        key=modes[mode.get()];ts,s=links.get(key,(0,{}));online=time.monotonic()-ts<3.
        ready=online and s.get('ready') and clients[key].server_is_ready()
        connect_btn.configure(state='disabled' if online or pending or switching else 'normal')
        status.set(('Simulation connected • '+s['phase'] if ready else 'Waiting for '+key+' simulation and controller'))
        start_btn.configure(state='normal' if ready and not pending else 'disabled')
        choose.configure(state='disabled' if pending or switching else 'readonly');stop_btn.configure(state='normal' if handle else 'disabled')
        for widget in (path_entry, browse_btn, pattern_box, unit_box):
            widget.state(['disabled' if pending else '!disabled'])
        layer_entry.state(['disabled' if pending or path.get().strip() == 'square' else '!disabled'])
        spacing_entry.state(['disabled' if pending or PATTERNS[pattern.get()] != 'infill' else '!disabled'])
        app.after(50,refresh)
    app.protocol('WM_DELETE_WINDOW',close);app.after(10,refresh);app.mainloop()
    if child and child.poll() is None:os.killpg(child.pid,signal.SIGINT)
    node.destroy_node();rclpy.try_shutdown()
