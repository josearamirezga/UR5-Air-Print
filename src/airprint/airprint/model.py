"""Use the same kinematic tree for contact simulation and RViz."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

LEGS = ("FR","FL","RR","RL")
TABLE = np.array([.78,0.,.48])
WORK = TABLE + [0,0,.035]
DT = .004
FRICTION = .85
NOZZLE_MASS = .12
SUB = ET.SubElement


def assets():
    local = Path(__file__).resolve().parents[1]/"assets"
    if local.is_dir(): return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("airprint"))/"assets"


def fmt(v):
    return " ".join(f"{x:.10g}" for x in v)


def description():
    src = (assets()/"b1/b1_plus_z1.urdf").read_text()
    root = ET.fromstring(src.replace("<robot name=", '<robot xmlns:xacro="urn:xacro" name=',1))
    materials=set()
    for el in list(root):
        if el.tag not in ("link","joint","material") or el.get("name") in ("gripperStator","gripperMover","jointGripper"):
            root.remove(el)
        elif el.tag=="material":
            if el.get("name") in materials:root.remove(el)
            materials.add(el.get("name"))
    for mesh in root.findall(".//mesh"):
        mesh.set("filename",mesh.get("filename").replace("../meshes/","package://airprint/assets/b1/meshes/"))
    link=SUB(root,"link",name="nozzle")
    for kind in ["visual","collision"]:
        node=SUB(link,kind)
        SUB(node,"origin",xyz=".055 0 0",rpy="0 1.57079632679 0")
        SUB(SUB(node,"geometry"),"cylinder",radius=".006",length=".11")
    inert=SUB(link,"inertial")
    SUB(inert,"origin",xyz=".055 0 0")
    SUB(inert,"mass",value=str(NOZZLE_MASS))
    SUB(inert,"inertia",ixx=".000003",iyy=".00013",izz=".00013",ixy="0",ixz="0",iyz="0")
    j=SUB(root,"joint",name="nozzle_mount",type="fixed")
    SUB(j,"parent",link="link06"); SUB(j,"child",link="nozzle"); SUB(j,"origin",xyz=".051 0 0")
    # Add conservative contact shapes where the research model only has visual geometry.
    for name,xyz,size in [('link00','0 0 .023','.072 .072 .046'),('link01','0 0 .02','.055 .055 .04'),
                          ('link04','.032 0 0','.064 .044 .044'),('link05','.024 0 0','.048 .042 .042')]:
        link=root.find(f"link[@name='{name}']")
        node=SUB(link,"collision");SUB(node,"origin",xyz=xyz);SUB(SUB(node,"geometry"),"box",size=size)
    for leg in LEGS:
        c=SUB(root.find(f"link[@name='{leg}_calf']"),"collision")
        SUB(c,"origin",xyz="0 0 -.17"); SUB(SUB(c,"geometry"),"cylinder",radius=".022",length=".32")
    return root


def make_model():
    import mujoco as mj
    root=description()
    scene=ET.Element("mujoco",model="B1 + Z1")
    SUB(scene,"compiler",angle="radian",balanceinertia="true")
    SUB(scene,"option",timestep=str(DT),integrator="implicitfast",cone="elliptic")
    default=SUB(scene,"default")
    SUB(default,"geom",friction=f"{FRICTION} .01 .002",solref=".012 1",condim="3")
    world=SUB(scene,"worldbody")
    SUB(world,"geom",name="floor",type="plane",size="0 0 .1")
    SUB(world,"geom",name="table",type="box",size=".14 .15 .24",pos=fmt(TABLE-[0,0,.24]))
    contact=SUB(scene,"contact")
    actuators=SUB(scene,"actuator")
    tree={link.get("name"):link for link in root.findall("link")}
    def origin(element):
        ori=element.find("origin")
        if ori is None:return {}
        rpy=np.fromstring(ori.get("rpy","0 0 0"),sep=" ")
        q=Rotation.from_euler('xyz',rpy).as_quat()
        return dict(pos=ori.get("xyz","0 0 0"),quat=fmt(q[[3,0,1,2]]))
    def add(name,parent,joint=None):
        body=SUB(parent,"body",name=name,**(origin(joint) if joint is not None else {}))
        if joint is None: SUB(body,"freejoint",name="floating")
        elif joint.get("type")=="revolute":
            limit=joint.find("limit"); j=joint.get("name"); effort=limit.get("effort")
            SUB(body,"joint",name=j,type="hinge",axis=joint.find("axis").get("xyz"),range=limit.get("lower")+" "+limit.get("upper"),damping=".7",armature=".055")
            SUB(actuators,"motor",name=j,joint=j,ctrlrange="-"+effort+" "+effort)
        link=tree[name]; inert=link.find("inertial")
        if inert is not None:
            inertia=inert.find("inertia")
            SUB(body,"inertial",pos=origin(inert).get("pos","0 0 0"),mass=inert.find("mass").get("value"),
                fullinertia=" ".join(inertia.get(k) for k in ("ixx","iyy","izz","ixy","ixz","iyz")))
        for k,col in enumerate(link.findall("collision")):
            geom=col.find("geometry")[0]; typ=geom.tag
            if typ=="box": size=np.fromstring(geom.get("size"),sep=" ")/2
            elif typ=="cylinder": size=[float(geom.get("radius")),float(geom.get("length"))/2]
            else: size=[float(geom.get("radius"))]
            SUB(body,"geom",name=f"{name}_{k}",type=typ,size=fmt(size),**origin(col))
        if name.endswith("_foot"): SUB(body,"site",name=name,pos="0 0 0",size=".005")
        if name=="nozzle": SUB(body,"site",name="tcp",pos=".11 0 0",size=".003")
        for child in root.findall(f"joint[parent]"):
            if child.find("parent").get("link")==name: add(child.find("child").get("link"),body,child)
    add("base",world)
    # Mount contacts and the adjacent housings overlap by construction.
    for a,b in [('trunk','link00'),('trunk','link01'),('link02','link04'),('link04','link06')]:
        SUB(contact,"exclude",body1=a,body2=b)
    return mj.MjModel.from_xml_string(ET.tostring(scene,encoding="unicode"))
