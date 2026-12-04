"""MoveIt planning on the guest NAT interface, reachable on Windows loopback."""
import json, math, os, subprocess, tempfile, threading
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory,get_package_prefix
from profile_air import validate
gate=threading.Lock()
def preflight(r):
    p=validate(r["setup"],r["live"])
    if not 0<len(r["targets"])<=200000:raise ValueError("Unsupported target count")
    desc=Path(get_package_share_directory("ur_description"))
    with tempfile.TemporaryDirectory() as tmp:
        d=Path(tmp);cal=desc/"config/ur5/default_kinematics.yaml"
        if p["calibration_yaml"]:
            k=yaml.safe_load(p["calibration_yaml"])["kinematics"]
            cleaned={}
            for j in ("shoulder","upper_arm","forearm","wrist_1","wrist_2","wrist_3"):
                cleaned[j]={f:float(k[j][f]) for f in ("x","y","z","roll","pitch","yaw")}
                if not all(math.isfinite(i) for i in cleaned[j].values()):raise ValueError("Invalid calibration value")
            h=str(k["hash"])
            if not h.startswith("calib_") or not h[6:].isdigit():raise ValueError("Missing factory calibration hash")
            if r["live"] and h==yaml.safe_load(cal.read_text())["kinematics"]["hash"]:raise ValueError("Factory calibration required for live validation")
            cleaned["hash"]=h;cal=d/"calibration.yaml";cal.write_text(yaml.safe_dump({"kinematics":cleaned}))
        u=ET.fromstring(subprocess.check_output(["xacro",desc/"urdf/ur.urdf.xacro","name:=ur","ur_type:=ur5","kinematics_params:="+str(cal)]))
        dims=p["gripper_m"]
        gr=ET.fromstring('<link name="print_gripper"><collision><origin/><geometry><box/></geometry></collision></link>')
        gr.find("collision/origin").set("xyz",f"0 0 {dims[2]/2}");gr.find(".//box").set("size"," ".join(map(str,dims)))
        u.append(gr)
        for par,child,z in [("tool0","print_gripper",0),("print_gripper","print_tcp",.174)]:
            if child=="print_tcp":ET.SubElement(u,"link",name=child)
            j=ET.SubElement(u,"joint",type="fixed",name=child+"_mount")
            ET.SubElement(j,"parent",link=par);ET.SubElement(j,"child",link=child);ET.SubElement(j,"origin",xyz=f"0 0 {z}")
        ET.ElementTree(u).write(d/"arm.urdf")
        srdf=Path(get_package_share_directory("ur_moveit_config"))/"srdf/ur.srdf.xacro"
        (d/"arm.srdf").write_bytes(subprocess.check_output(["xacro",srdf,"name:=ur","tf_prefix:="]))
        exe=Path(get_package_prefix("airprint_preflight"))/"lib/airprint_preflight/check_route"
        proc=subprocess.run([exe,d/"arm.urdf",d/"arm.srdf"],input=json.dumps(r),capture_output=True,text=True,timeout=240)
        if proc.returncode:raise ValueError((proc.stderr.strip().splitlines() or ["MoveIt worker failed"])[-1])
        out=json.loads(proc.stdout.strip().splitlines()[-1]);out["calibration"]=yaml.safe_load(cal.read_text())["kinematics"]["hash"]
        return out
class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path!="/health":
            self.send_error(404);return
        data=b'{"planner":"CB3"}';self.send_response(200);self.send_header("Content-Length",str(len(data)))
        self.end_headers();self.wfile.write(data)
    def do_POST(self):
        try:
            if self.path!="/validate" or self.client_address[0] not in ("127.0.0.1","10.0.2.2","10.0.2.15"):raise ValueError("Local planner clients only")
            n=int(self.headers.get("Content-Length","0"))
            if not 0<n<=32_000_000:raise ValueError("Invalid request size")
            with gate:result=preflight(json.loads(self.rfile.read(n)))
            code=200
        except Exception as e:code=422;result={"error":str(e)}
        data=json.dumps(result,allow_nan=False).encode();self.send_response(code)
        self.send_header("Content-Type","application/json");self.send_header("Content-Length",str(len(data)));self.end_headers();self.wfile.write(data)
if __name__=="__main__":ThreadingHTTPServer((os.getenv("AIRPRINT_BIND","10.0.2.15"),48651),Handler).serve_forever()
