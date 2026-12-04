"""Report figures for verified recordings. Invoked by verify_run.py --plots."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator


INK = "#000000"
GREEN = "#376541"
ORANGE = "#A65323"
SLATE = "#666666"
CHARCOAL = "#333333"
BROWN = "#805534"


def save(fig, path):
    fig.savefig(path, facecolor="white")
    plt.close(fig)


def grid(ax):
    ax.set_axisbelow(True)
    ax.grid(color="#E4E4E4", linewidth=.5)
    ax.tick_params(length=2)


def tracking_plot(path, by_layer, lines, measured):
    fig, (a, b) = plt.subplots(1, 2, figsize=(6.65, 2.55), width_ratios=[1.24, 1])
    fig.subplots_adjust(left=.085, right=.97, top=.82, bottom=.29, wspace=.33)
    legend = [Line2D([], [], color=SLATE, label="Planned")]
    for sid, line in lines.items():
        if line["layer"] == 1:
            a.plot(*(line["xyz"][:, :2]*1000).T, color=SLATE, lw=.7)
    for kind, color in (("contour", GREEN), ("infill", ORANGE)):
        found = [p for sid, p in measured.items() if lines[sid]["kind"] == kind]
        if not found:
            continue
        xy = np.concatenate(found)[:, :2]*1000
        a.scatter(*xy.T, s=.85, color=color, linewidths=0, zorder=4)
        legend.append(Line2D([], [], ls="", marker="o", markersize=3, color=color, label=kind.title()))
    a.set(aspect="equal", xlabel="X (mm)", ylabel="Y (mm)", title="Layer 1 · sampled tool positions")
    a.legend(handles=legend, ncol=3, loc="upper center", bbox_to_anchor=(.5,-.35))
    ids = list(by_layer)
    for field, label, color, marker in [("rms_m","RMS",GREEN,"o"), ("peak_m","Peak",ORANGE,"s")]:
        b.plot(ids, [by_layer[i][field]*1000 for i in ids],
               color=color, marker=marker, ms=3.2, lw=.92, label=label)
    b.set(xlabel="Layer", ylabel="Distance (mm)", title="Distance to active stroke", ylim=(0,None))
    b.set_xticks(np.unique(np.linspace(ids[0], ids[-1], min(5,len(ids)), dtype=int)))
    b.yaxis.set_major_locator(MaxNLocator(4))
    b.legend(ncol=2, loc="upper center", bbox_to_anchor=(.5,-.35))
    for ax in (a,b):
        grid(ax)
    save(fig, path)


def joints_plot(path, joints):
    # Offsetting both series by the same initial reference retains joint error.
    times = joints[:,0] - joints[0,0]
    fig, axes = plt.subplots(2, 3, figsize=(6.65,3.35), sharex=True)
    fig.subplots_adjust(left=.115, right=.975, top=.79, bottom=.16, wspace=.35, hspace=.46)
    for i, ax in enumerate(axes.flat):
        actual = joints[:,1+i]
        reference = joints[:,7+i]
        ax.plot(times, 1000*(actual-reference[0]), color=GREEN, lw=1.35, label="Measured")
        ax.plot(times, 1000*(reference-reference[0]), color=ORANGE, lw=.92, ls="--", label="Desired")
        if np.max(np.abs(ax.get_ylim())) < .25:
            ax.set_ylim(-.25,.25)
        ax.set_title(f"Joint {i+1}", pad=4)
        ax.yaxis.set_major_locator(MaxNLocator(3))
        ax.xaxis.set_major_locator(MaxNLocator(4))
        grid(ax)
    fig.text(.03,.94,"First contour · arm joint feedback", weight="bold", size=10)
    fig.legend(*axes.flat[0].get_legend_handles_labels(), loc="upper right", ncol=2)
    fig.supylabel("Change from initial reference (mrad)", fontsize=9, x=.014, y=.47)
    fig.supxlabel("Elapsed simulation time on first contour (s)", fontsize=9, y=.016)
    save(fig, path)


def route_plot(path, route, approach):
    """Orthographic projections of every command, separating the larger lead-in."""
    colors = dict(contour=GREEN, infill=ORANGE, travel=SLATE, approach=BROWN, retract=CHARCOAL)
    points = np.array([[float(row[k+"_m"])*1000 for k in "xyz"] for row in route])
    types = np.array([r["kind"] if r["phase"]=="trace" else r["phase"] for r in route[1:]])
    count = 2 if approach is None else 3
    fig, axes = plt.subplots(1, count, figsize=(6.65,2.88))
    fig.subplots_adjust(left=.081, right=.985, top=.85, bottom=.265, wspace=.55)
    if approach is not None:
        ax = axes[0]
        xy = approach[:,[0,2]]*1000
        ax.plot(*xy.T, color=BROWN, lw=1.4)
        ax.scatter(*xy[0], color=INK, s=14, zorder=4)
        ax.scatter(*xy[-1], color=GREEN, marker="s", s=14, zorder=4)
        ax.set(title="Initial approach", ylabel="Z (mm)")
    for ax, ivert, title in zip(axes[-2:], [1,2], ["Plan view", "Front view"]):
        xy = points[:,[0,ivert]]
        chunks = np.stack((xy[:-1],xy[1:]),axis=1)
        for kind in ("travel","approach","retract","infill","contour"):
            segments = chunks[types==kind]
            ax.add_collection(LineCollection(segments, linewidths=.44, colors=colors[kind],
                                alpha=.75 if kind in ("infill","contour") else .36))
        ax.autoscale_view()
        ax.set(title=title, ylabel="Y (mm)" if ivert==1 else "Z (mm)", aspect="equal")
    for ax in axes:
        ax.set_xlabel("X (mm)")
        ax.xaxis.set_major_locator(MaxNLocator(3))
        ax.yaxis.set_major_locator(MaxNLocator(4))
        grid(ax)
    handles = [Line2D([],[],color=v,label=k.title()) for k,v in colors.items() if k in types]
    if approach is not None:
        for label,color,mark in (("Start",INK,"o"),("First point",GREEN,"s")):
            handles.append(Line2D([],[],ls="",marker=mark,ms=3.5,color=color,label=label))
    fig.legend(handles=handles,loc="lower center",ncol=len(handles), columnspacing=.7)
    save(fig,path)


def plot_run(output, checks, route, lines, observed, first, approach):
    style = {"font.size":8.6, "axes.titlesize":9.5, "axes.titleweight":"bold",
             "text.color":INK, "axes.labelcolor":INK, "xtick.color":INK, "ytick.color":INK,
             "axes.edgecolor":SLATE, "axes.linewidth":.5, "pdf.fonttype":42,
             "legend.fontsize":8.1, "legend.frameon":False, "legend.handlelength":1.25,
             "legend.columnspacing":.85, "axes.spines.right":False, "axes.spines.top":False}
    with plt.rc_context(style):
        tracking_plot(output/"tracking.pdf",checks["tracking"]["geometric"]["by_layer"],lines,observed)
        if len(first):
            joints_plot(output/"joints.pdf", first)
        route_plot(output/"route.pdf",route,approach)
