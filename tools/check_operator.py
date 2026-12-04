"""Drive the actual Tk buttons against the isolated ROS simulated peer."""
import sys
import time
import tkinter as tk
from tkinter import ttk
from airprint import operator

cancel="--cancel" in sys.argv
sys.argv=sys.argv[:1]
original=tk.Tk.mainloop
outcome=[]
def drive(app,*args,**kwargs):
    start=time.monotonic();sent=False;stopped=False
    def walk(w):
        yield w
        for a in w.winfo_children():yield from walk(a)
    def tick():
        nonlocal sent,stopped
        widgets=list(walk(app))
        buttons={w.cget('text'):w for w in widgets if isinstance(w,ttk.Button)}
        def enabled(name):return name in buttons and not buttons[name].instate(['disabled'])
        if not sent and enabled('Start trace'):
            buttons['Start trace'].invoke();sent=True
        elif cancel and not stopped and enabled('Stop'):
            buttons['Stop'].invoke();stopped=True
        texts=[str(w.cget('text')) for w in widgets if isinstance(w,ttk.Label)]
        expected='Operator cancelled' if cancel else 'Simulated peer complete'
        if any(expected in text for text in texts):
            outcome.append(expected);app.quit();return
        if time.monotonic()-start>60:app.quit();return
        app.after(30,tick)
    app.after(30,tick);return original(app,*args,**kwargs)
tk.Tk.mainloop=drive
operator.main()
assert outcome,'Operator window did not report expected result'
print(outcome[0])
