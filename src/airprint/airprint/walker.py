"""Free-base rigid-body simulation. Only the 18 joint motors receive commands."""
import math
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from .model import LEGS, DT, FRICTION, WORK, TABLE, make_model

OFFSETS=np.array([[.3455,-.19875],[.3455,.19875],[-.3455,-.19875],[-.3455,.19875]])
HEIGHT=.565
TUCK=np.array([0,.4,-.6,-.3,0,0])
GAINS=dict(leg_kp=[680,740,780],leg_kd=[12,14,16],arm_kp=[450,530,450,210,160,100],arm_kd=[16,20,16,9,7,5])
TILT_LIMIT=math.radians(2)


def rot(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


def wrap(a):
    return (a+np.pi)%(2*np.pi)-np.pi


def smooth(t):
    return t*t*(3-2*t)


def leg_angles(feet, xy, yaw, z=HEIGHT, attitude=None):
    rel=np.column_stack(((feet[:,:2]-xy)@rot(yaw),feet[:,2]-z))
    if attitude is not None: rel=rel@attitude
    rel[:,0]-=OFFSETS[:,0]
    side=np.sign(OFFSETS[:,1])
    rel[:,1]-=side*.072
    x,y,h=rel.T
    down=np.sqrt(np.maximum(.001,y*y+h*h-.12675**2))
    hip=wrap(np.arctan2(h,y)-np.arctan2(-down,side*.12675))
    knee=-2*np.arccos(np.clip(np.hypot(x,down)/.70,0,1))
    thigh=np.arctan2(-x,down)-knee*.5
    return np.column_stack((hip,thigh,knee)).ravel()


def spawn(seed):
    rng=np.random.default_rng(seed)
    a=rng.uniform(-np.pi,np.pi)
    xy=TABLE[:2]+rng.uniform(2,3)*np.array([math.cos(a),math.sin(a)])
    return (*xy,rng.uniform(-np.pi,np.pi))


class Walker:
    def __init__(self, initial):
        self.m=make_model(); self.d=mj.MjData(self.m)
        m,d=self.m,self.d
        self.xy=np.array(initial[:2],dtype=float); self.yaw=float(initial[2])
        if np.linalg.norm(self.xy-TABLE[:2])<.85: raise ValueError("Spawn overlaps work station")
        self.nominal_feet=np.column_stack((self.xy+OFFSETS@rot(self.yaw).T, np.full(4,.04)))
        self.foot_ids=np.array([m.site(p+"_foot").id for p in LEGS])
        self.foot_geom=[m.geom(p+"_foot_0").id for p in LEGS]
        self.tcp_id=m.site("tcp").id
        self.trunk=m.body("trunk").id
        self.base=m.body("base").id
        joints=[p+"_"+part+"_joint" for p in LEGS for part in ("hip","thigh","calf")]+[f"joint{i}" for i in range(1,7)]
        self.names=joints
        self.qa=np.array([m.jnt_qposadr[m.joint(j).id] for j in joints])
        self.va=np.array([m.jnt_dofadr[m.joint(j).id] for j in joints])
        self.mot=np.array([m.actuator(j).id for j in joints])
        self.amin,self.amax=m.jnt_range[[m.joint(j).id for j in joints[-6:]]].T
        self.limits=m.actuator_ctrlrange[self.mot,1]
        self.kp=np.r_[np.tile(GAINS['leg_kp'],4),GAINS['arm_kp']]
        self.kd=np.r_[np.tile(GAINS['leg_kd'],4),GAINS['arm_kd']]
        d.qpos[:3]=[*self.xy,HEIGHT];d.qpos[3:7]=[math.cos(self.yaw/2),0,0,math.sin(self.yaw/2)]
        d.qpos[self.qa]=np.r_[leg_angles(self.nominal_feet,self.xy,self.yaw),TUCK]
        self.jac=np.zeros((3,m.nv));self.ang=self.jac.copy()
        self.arm=TUCK.copy();self.bad_contacts=set();self.load=np.zeros(4)
        self.last_geom=m.geom('floor').id
        self.mass=m.body_subtreemass[self.base]
        self.force_norm=np.zeros(4)
        mj.mj_forward(m,d)
        self.ikdata=mj.MjData(m)
        self.dt=DT
        self.peak_ratio=0.

    def direction_ik(self,p,d,iterations=18):
        m=self.m; a=self.qa[-6:]; av=self.va[-6:]; k=self.ikdata
        k.qpos[:]=d.qpos
        k.qpos[a]=self.arm
        for _ in range(iterations):
            mj.mj_kinematics(m,k);mj.mj_comPos(m,k)
            axis=k.site_xmat[self.tcp_id].reshape(3,3)[:,0]
            poserr=p-k.site_xpos[self.tcp_id]; ori=np.cross(axis,[0.,0.,-1.])
            if np.linalg.norm(poserr)<.00008 and axis[2]<-.99999: break
            mj.mj_jacSite(m,k,self.jac,self.ang,self.tcp_id)
            J=np.vstack((self.jac[:,av],.25*(np.eye(3)-np.outer(axis,axis))@self.ang[:,av]))
            e=np.r_[poserr,.25*ori]
            dq=J.T@np.linalg.solve(J@J.T+.000035*np.eye(6),e)
            k.qpos[a]=np.clip(k.qpos[a]+dq/max(1.,max(abs(dq))/.18),self.amin+.001,self.amax-.001)
        mj.mj_kinematics(m,k)
        return k.qpos[a].copy(),np.linalg.norm(k.site_xpos[self.tcp_id]-p),-k.site_xmat[self.tcp_id].reshape(3,3)[2,0]

    @property
    def foot(self): return self.d.site_xpos[self.foot_ids].copy()

    @property
    def tcp(self): return self.d.site_xpos[self.tcp_id].copy()

    def balance(self):
        d=self.d
        angles=Rotation.from_matrix(d.xmat[self.trunk].reshape(3,3)).as_euler("xyz")
        pts=self.foot[[0,1,3,2],:2]
        edges=np.roll(pts,-1,axis=0)-pts; rel=d.subtree_com[self.base,:2]-pts
        sign=np.sign(np.sum(pts[:,0]*np.roll(pts[:,1],-1)-pts[:,1]*np.roll(pts[:,0],-1)))
        margin=min(sign*(edges[:,0]*rel[:,1]-edges[:,1]*rel[:,0])/np.linalg.norm(edges,axis=1))
        return max(abs(angles[:2])),float(margin),self.load.copy()

    def step(self,xy,yaw,feet,stance=(0,1,2,3),target=None):
        m,d=self.m,self.d
        angles=Rotation.from_matrix(d.xmat[self.trunk].reshape(3,3)).as_euler("xyz")
        attitude=Rotation.from_euler("xyz",[angles[0],angles[1],0]).as_matrix()
        # Stance legs provide posture stiffness around the desired level trunk.
        # Swing placement instead uses the measured pose, avoiding accumulated yaw drift.
        leg=leg_angles(feet,xy,yaw).reshape(4,3)
        if len(stance)==3:
            i=next(i for i in range(4) if i not in stance)
            leg[i]=leg_angles(feet,d.qpos[:2],angles[2],d.qpos[2],attitude).reshape(4,3)[i]
        leg=leg.ravel()
        if target is not None: self.arm,_,_=self.direction_ik(target,d,4)
        desired=np.r_[leg,self.arm]
        self.desired=desired
        torque=d.qfrc_bias[self.va]+self.kp*(desired-d.qpos[self.qa])-self.kd*d.qvel[self.va]
        # Distribute weight over supporting feet using the loaded model's actual COM.
        inds=np.array(stance); pos=self.foot[inds]
        lever=pos-d.subtree_com[self.base]
        A=np.zeros((6,3*len(inds)))
        for k,(x,y,z) in enumerate(lever):
            A[:3,3*k:3*k+3]=np.eye(3)
            A[3:,3*k:3*k+3]=[[0,-z,y],[z,0,-x],[-y,x,0]]
        force=np.array([2000,2000,6800])*(np.r_[xy,HEIGHT]-d.qpos[:3])-np.array([480,480,600])*d.qvel[:3]
        force[2]+=self.mass*9.81
        body_error=np.array([-angles[0],-angles[1],wrap(yaw-angles[2])])
        moment=Rotation.from_euler("z",angles[2]).apply([800,900,550]*body_error-[65,78,70]*d.qvel[3:6])
        forces=np.linalg.lstsq(A,np.r_[force,moment],rcond=None)[0].reshape(-1,3)
        for i,(fx,fy,fz) in zip(inds,forces):
            mj.mj_jacSite(m,d,self.jac,None,self.foot_ids[i])
            n=max(0.,fz)
            fxy=np.array([fx,fy])
            fxy*=min(1,FRICTION*n/max(np.linalg.norm(fxy),1e-9))
            torque[:12]-=self.jac[:,self.va[:12]].T@np.r_[fxy,n]
        d.ctrl[self.mot]=np.clip(torque,-self.limits,self.limits)
        self.peak_ratio=max(self.peak_ratio,float(np.max(abs(d.ctrl[self.mot])/self.limits)))
        mj.mj_step(m,d)
        self.load.fill(0.)
        for c in range(d.ncon):
            ct=d.contact[c]; a,b=int(ct.geom1),int(ct.geom2)
            if self.last_geom in (a,b) and (b if a==self.last_geom else a) in self.foot_geom:
                idx=self.foot_geom.index(b if a==self.last_geom else a)
                wrench=np.zeros(6);mj.mj_contactForce(m,d,c,wrench);self.load[idx]+=wrench[0]
            elif ct.dist < -.0001:
                self.bad_contacts.add((m.geom(a).name,m.geom(b).name))
        if self.bad_contacts: raise RuntimeError(f"Unintended collision: {sorted(self.bad_contacts)}")
        if max(abs(angles[:2]))>.42 or d.qpos[2]<.32: raise RuntimeError("Body lost upright stance")

    def hold(self,seconds):
        for _ in range(math.ceil(seconds/DT)):
            self.step(self.xy,self.yaw,self.nominal_feet)
            yield "settling"

    def walk_to(self,goal,final_yaw):
        start=self.xy.copy();start_yaw=self.yaw
        count=max(1,math.ceil(np.linalg.norm(goal-start)/.13),math.ceil(abs(wrap(final_yaw-start_yaw))/.21))
        for k in range(1,count+1):
            end=start+(goal-start)*k/count;heading=start_yaw+wrap(final_yaw-start_yaw)*k/count
            newfeet=end+OFFSETS@rot(heading).T
            for i in (0,3,1,2):
                support=[j for j in range(4) if j!=i]
                # The body shifts toward the centroid of the supporting triangle before lift.
                mid=self.nominal_feet[:,:2].mean(axis=0)
                support_xy=.64*self.nominal_feet[support,:2].mean(axis=0)+.36*mid
                old_xy=self.xy.copy()
                for t in np.linspace(0,1,165):
                    self.xy=old_xy+(support_xy-old_xy)*smooth(t)
                    self.step(self.xy,self.yaw,self.nominal_feet)
                    yield "shifting weight"
                old=self.nominal_feet[i].copy()
                for t in np.linspace(0,1,140):
                    self.nominal_feet[i,:2]=old[:2]+(newfeet[i]-old[:2])*smooth(t)
                    self.nominal_feet[i,2]=.04+.063*math.sin(np.pi*t)**2
                    self.step(self.xy,self.yaw,self.nominal_feet,support)
                    yield "walking"
            old_xy=self.xy.copy();old_yaw=self.yaw
            for t in np.linspace(0,1,150):
                self.xy=old_xy+(end-old_xy)*smooth(t)
                self.yaw=old_yaw+wrap(heading-old_yaw)*smooth(t)
                self.step(self.xy,self.yaw,self.nominal_feet)
                yield "docking"

    def navigate(self,dock):
        yield from self.hold(1.3)
        # Follow a clearance circle around the table, then approach the dock from behind.
        center=TABLE[:2];v=self.xy-center; r=np.linalg.norm(v)
        a=math.atan2(v[1],v[0]); arc=wrap(np.pi-a)
        for angle in np.linspace(a,a+arc,max(2,math.ceil(abs(arc)/.55)+1)):
            goal=center+1.15*np.array([math.cos(angle),math.sin(angle)])
            yaw=math.atan2(*(goal-self.xy)[::-1])
            yield from self.walk_to(goal,yaw)
        yield from self.walk_to(np.array([dock,0.]),0.)
        yield from self.hold(1.4)
