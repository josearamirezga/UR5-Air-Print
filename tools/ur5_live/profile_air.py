"""Cell measurements use controller Base coordinates and metres."""
from copy import deepcopy
from math import isfinite, sqrt

BUILD = 71125
PHOTO_Z = .158593190160
ROTATION = [2.218885984961,2.188290815331,.016211700064]
DEMO = {
    "table_points_m":[[.16,-.76,.025937],[.83,-.76,.025937],[.16,-.12,.025937]],
    "table_thickness_m":.05, "clear_xy_m":[.272209,.592209,-.610894,-.290894],
    # Lab cell envelopes from the archived pallet demonstration.
    "fixtures":[
        {"name":"cylinder pallet / contents","center_m":[.4322345,-.3504174,.0434322],"size_m":[.1850891,.1850582,.1250513]},
        {"name":"cube pallet / contents","center_m":[.432175,-.550447,.0434354],"size_m":[.1850357,.1851233,.1250781]},
        {"name":"source pallet / contents","center_m":[-.6435458,-.1136231,.0475752],"size_m":[.2637891,.3367735,.1250347]},
        {"name":"camera dock","center_m":[.6486944,-.2987148,.0775],"size_m":[.16,.16,.205]},
        {"name":"inspection fixture","center_m":[.6486118,-.501164,.0475],"size_m":[.16,.16,.145]}
    ], "gripper_m":[.10,.085,.174],
    "ready_q":[2.47724867,-1.51197654,1.66148567,-1.71261627,-1.54475671,.90251064],
    "jaw_opening_mm":45., "tcp_m":[0,0,.174,0,0,0],"payload_kg":.92,
    "cog_m":[0,0,.058], "calibration_yaml":"", "surveyed":False,
}
def example(live=False):
    p=deepcopy(DEMO)
    return p

def vector(a,n):
    if not isinstance(a,list) or len(a)!=n or not all(type(x) in (int,float) and isfinite(x) for x in a):
        raise ValueError(f"Expected {n} finite numbers")
    return a

def validate(p,live):
    if live and p.get("surveyed") is not True:
        raise ValueError("Confirm the empty jaws, TCP, clear patch and ready pose at the cell")
    x0,x1,y0,y1=vector(p["clear_xy_m"],4)
    if not (x0<x1 and y0<y1):raise ValueError("Clear patch requires xmin < xmax and ymin < ymax")
    dims=vector(p["gripper_m"],3)
    if not all(0<x<=.5 for x in dims) or not 0<p["table_thickness_m"]<=1:raise ValueError("Invalid tool or table size")
    if abs(dims[2]-.174)>.10 or vector(p["tcp_m"],6)!=[0,0,.174,0,0,0]:raise ValueError("This bundle uses the 174 mm axial TCP")
    if not 0<=p["jaw_opening_mm"]<=150 or p["payload_kg"]!=.92 or vector(p["cog_m"],3)!=[0,0,.058]:
        raise ValueError("This release assumes an empty gripper at 0.92 kg and 58 mm CoG")
    vector(p["ready_q"],6)
    if len(p["table_points_m"])!=3:raise ValueError("Record three table corners")
    a,b,c=[vector(x,3) for x in p["table_points_m"]]
    u=[x-y for x,y in zip(b,a)];v=[x-y for x,y in zip(c,a)]
    dot=lambda l,r:sum(x*y for x,y in zip(l,r))
    if min(dot(u,u),dot(v,v))<.01 or abs(dot(u,v))>.02*sqrt(dot(u,u)*dot(v,v)):
        raise ValueError("Specify adjacent perpendicular table edges of at least 100 mm")
    for f in p["fixtures"]:
        vector(f["center_m"],3)
        if min(vector(f["size_m"],3))<=0:raise ValueError("Fixture dimensions must be positive")
    return p
