"""Plan on the measured CB3 start state and execute on the Gazebo trajectory controller."""
import math
import time
from itertools import groupby
from queue import SimpleQueue
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import Constraints, JointConstraint, RobotState, AllowedCollisionEntry, PlanningSceneComponents
from moveit_msgs.srv import GetCartesianPath, GetPositionIK, GetMotionPlan, GetPlanningScene, ApplyPlanningScene
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy
from .toolpath import SPEED

ORIGIN=np.array([.46,-.15,.075])
TCP=np.array([0.,0.,.174])
VERTICES=np.array([[x,y,z] for x0,x1,y0,y1,z0,z1 in
                   [(-.036,.036,-.03,.03,0,.10),(-.034,-.018,-.014,.014,.1,.174),(.018,.034,-.014,.014,.1,.174)]
                   for x in (x0,x1) for y in (y0,y1) for z in (z0,z1)])


def frame_kinematics(xml):
    tree=ET.fromstring(xml)
    chain=[];child="tool0"
    while child!="world":
        j=next(j for j in tree.findall('joint') if j.find('child').get('link')==child)
        o=j.find('origin')
        p=np.fromstring(o.get('xyz','0 0 0') if o is not None else '0 0 0',sep=' ')
        r=Rotation.from_euler('xyz',np.fromstring(o.get('rpy','0 0 0') if o is not None else '0 0 0',sep=' ')).as_matrix()
        axis=j.find('axis'); chain.append((j.get('name'),p,r,np.fromstring(axis.get('xyz'),sep=' ') if j.get('type')!='fixed' else None))
        child=j.find('parent').get('link')
    chain.reverse()
    def fk(positions):
        p=np.zeros(3);r=np.eye(3)
        for name,offset,rotation,axis in chain:
            p+=r@offset;r=r@rotation
            if axis is not None:r=r@Rotation.from_rotvec(axis*positions[name]).as_matrix()
        return p+r@TCP,float(np.min((VERTICES@r.T+p)[:,2]))
    return fk


def pose(xyz):
    result=Pose();result.position.x,result.position.y,result.position.z=map(float,xyz+[0,0,.174])
    result.orientation.x=1.;result.orientation.w=0.
    return result


def seconds(d):return d.sec+d.nanosec/1e9


def duration(t):
    n=round(t*1e9)
    return Duration(sec=n//1000000000,nanosec=n%1000000000)


class FixedRobot:
    def __init__(self,node,group):
        self.n=node;self.state=None;self.fk=None;self.state_time=0.
        self.cart=node.create_client(GetCartesianPath,'/compute_cartesian_path',callback_group=group)
        self.ik=node.create_client(GetPositionIK,'/compute_ik',callback_group=group)
        self.ompl=node.create_client(GetMotionPlan,'/plan_kinematic_path',callback_group=group)
        self.get_scene=node.create_client(GetPlanningScene,'/get_planning_scene',callback_group=group)
        self.apply_scene=node.create_client(ApplyPlanningScene,'/apply_planning_scene',callback_group=group)
        self.arm=ActionClient(node,FollowJointTrajectory,'/joint_trajectory_controller/follow_joint_trajectory',callback_group=group)
        self.controllers=node.create_client(ListControllers,'/controller_manager/list_controllers',callback_group=group)
        self.last_controller_check=0.;self.controller_active=False;self.controller_request=None
        node.create_timer(.5,self.poll_controller)
        self.versions={p:ET.parse(Path(get_package_share_directory(p))/'package.xml').getroot().findtext('version')
                       for p in ('ur_description','ur_simulation_gz','ur_moveit_config','moveit_core','gz_sim_vendor')}
        node.create_subscription(JointState,'/joint_states',self.on_state,20,callback_group=group)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String,'/robot_description',self.on_description,qos,callback_group=group)
        self.active=None

    def on_state(self,msg): self.state=msg;self.state_time=time.monotonic()
    def on_description(self,msg): self.fk=frame_kinematics(msg.data)
    def poll_controller(self):
        now=time.monotonic()
        if self.controller_request is not None and self.controller_request.done():
            try:
                self.controller_active=any(c.name=='joint_trajectory_controller' and c.state=='active'
                                           for c in self.controller_request.result().controller)
            except Exception:
                self.controller_active=False
            self.controller_request=None
        if self.controllers.service_is_ready() and self.controller_request is None and now-self.last_controller_check>1:
            self.controller_request=self.controllers.call_async(ListControllers.Request())
            self.last_controller_check=now
    def ready(self):
        now=time.monotonic()
        return self.controller_active and now-self.last_controller_check<8 and self.state is not None and now-self.state_time<8 and self.fk is not None and all(c.service_is_ready() for c in (self.ik,self.ompl,self.cart)) and self.arm.server_is_ready()

    def run(self,plan,update,check,m,record=None):
        def wait(f,t=60):
            until=time.monotonic()+t
            while not f.done():
                check()
                if time.monotonic()>until:raise TimeoutError("MoveIt or trajectory controller timed out")
                time.sleep(.01)
            return f.result()
        def call(client,req):
            r=wait(client.call_async(req))
            if hasattr(r,'error_code') and r.error_code.val!=1:raise RuntimeError(f"MoveIt error {r.error_code.val}")
            return r
        def rs(js):
            s=RobotState();s.joint_state=js;s.is_diff=False;return s
        def current():
            s=self.state
            return self.fk(dict(zip(s.name,s.position)))
        def execute(tr,phase,layer,contour,reference=None):
            feedback=SimpleQueue()
            def drain():
                while not feedback.empty():
                    f=feedback.get().feedback
                    if record and len(f.actual.positions)==len(f.desired.positions)==6:
                        record.joint_feedback(seconds(f.header.stamp),phase,layer,contour,
                                              f.joint_names,f.actual.positions,f.desired.positions)
            if record:
                for pt in tr.points:
                    pos,_=self.fk(dict(zip(tr.joint_names,pt.positions)))
                    record.command(phase,layer,contour,tr.joint_names,seconds(pt.time_from_start),pt.positions,pos)
            if reference is not None:
                a=reference[:-1];v=np.diff(reference,axis=0)
                lengths=np.maximum(np.sum(v*v,axis=1),1e-20)
            goal=FollowJointTrajectory.Goal();goal.trajectory=tr
            gh=wait(self.arm.send_goal_async(goal,feedback_callback=feedback.put))
            if not gh.accepted:raise RuntimeError(f"Gazebo controller rejected trajectory at layer {layer}, contour {contour}")
            self.active=gh;future=gh.get_result_async()
            until=time.monotonic()+max(90,seconds(tr.points[-1].time_from_start)*25+45)
            try:
                previous_stamp=None
                while not future.done():
                    drain()
                    check()
                    if not self.controller_active or time.monotonic()-self.state_time>8 or not self.arm.server_is_ready():
                        raise RuntimeError(f"Lost controller or joint feedback at layer {layer}, contour {contour}")
                    if time.monotonic()>until:raise TimeoutError("No trajectory completion from Gazebo")
                    js=self.state
                    stamp=(js.header.stamp.sec,js.header.stamp.nanosec)
                    if stamp==previous_stamp:time.sleep(.01);continue
                    previous_stamp=stamp
                    actual,clearance=self.fk(dict(zip(js.name,js.position)))
                    m['min_floor_m']=min(m['min_floor_m'],clearance)
                    if clearance<.05:raise RuntimeError(f"Gripper below 50 mm at layer {layer}, contour {contour}")
                    planned=None
                    if reference is not None:
                        t=np.clip(np.einsum('ij,ij->i',actual-a,v)/lengths,0,1)
                        closest=a+t[:,None]*v;dist=np.linalg.norm(actual-closest,axis=1)
                        idx=np.argmin(dist);planned=closest[idx];err=float(dist[idx])
                        if phase=='trace':
                            m['samples']+=1;m['squared_error_sum']+=err**2
                            m['peak_error_m']=max(m['peak_error_m'],err)
                    if record:
                        record.sample(seconds(js.header.stamp),phase,layer,contour,actual,js.name,js.position,closest=planned)
                    update(phase,layer,contour,None,planned,actual)
                    time.sleep(.015)
                outcome=future.result();result=outcome.result
                if outcome.status!=GoalStatus.STATUS_SUCCEEDED or result.error_code:
                    raise RuntimeError(f"Controller interrupted at layer {layer}, contour {contour}: {result.error_string or 'trajectory stopped'} (status {outcome.status}, code {result.error_code})")
            except BaseException:
                cf=gh.cancel_goal_async()
                deadline=time.monotonic()+5
                while not cf.done() and time.monotonic()<deadline:time.sleep(.02)
                raise
            finally:
                self.active=None
                drain()

        m.update(engine='Gazebo Harmonic / MoveIt 2',model='UR5 CB3',package_versions=self.versions,
                 tcp_offset_m=.174,gripper_mass_kg=.45,error_metric='measured TCP distance to active stroke',
                 min_floor_m=10.,samples=0,squared_error_sum=0.,peak_error_m=0.,completed_contours=0)
        if not self.ready():raise RuntimeError("Waiting for MoveIt, joint state and Gazebo controller")
        # The flange and tool0 are fixed frames on the wrist casting. The mounted
        # gripper touches that casting by construction in every configuration.
        get=GetPlanningScene.Request();get.components.components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        matrix=call(self.get_scene,get).scene.allowed_collision_matrix
        for name in ['print_gripper','wrist_3_link']:
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:row.enabled.append(False)
                matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
        i,j=(matrix.entry_names.index(n) for n in ['print_gripper','wrist_3_link'])
        matrix.entry_values[i].enabled[j]=True;matrix.entry_values[j].enabled[i]=True
        apply=ApplyPlanningScene.Request();apply.scene.is_diff=True;apply.scene.robot_state.is_diff=True
        apply.scene.allowed_collision_matrix=matrix
        if not call(self.apply_scene,apply).success:raise RuntimeError("Could not register the rigid gripper mount")
        first=ORIGIN+plan.targets[0].xyz
        req=GetPositionIK.Request();i=req.ik_request
        i.group_name='ur_manipulator';i.ik_link_name='tool0';i.avoid_collisions=True;i.robot_state=rs(self.state)
        i.pose_stamped=PoseStamped();i.pose_stamped.header.frame_id='world';i.pose_stamped.pose=pose(first);i.timeout=duration(2.)
        sol=call(self.ik,req).solution.joint_state
        req=GetMotionPlan.Request();q=req.motion_plan_request;q.start_state=rs(self.state);q.group_name='ur_manipulator'
        q.allowed_planning_time=6.;q.num_planning_attempts=4;q.max_velocity_scaling_factor=.15;q.max_acceleration_scaling_factor=.15
        c=Constraints()
        for name,pos in zip(sol.name,sol.position):
            if name in self.state.name:c.joint_constraints.append(JointConstraint(joint_name=name,position=pos,tolerance_above=.001,tolerance_below=.001,weight=1.))
        q.goal_constraints=[c]
        out=call(self.ompl,req).motion_plan_response
        if out.error_code.val!=1:raise RuntimeError(f"Approach planning failed: {out.error_code.val}")
        initial=out.trajectory.joint_trajectory
        def clearance_check(tr):
            last=None
            for point in tr.points:
                end=np.array(point.positions)
                n=1 if last is None else max(1,math.ceil(max(abs(end-last))/math.radians(.5)))
                for j in range(1,n+1):
                    q=end if last is None else last+(end-last)*(j/n)
                    if self.fk(dict(zip(tr.joint_names,q)))[1]<.05:raise RuntimeError("Planned gripper floor clearance below 50 mm")
                last=end
        clearance_check(initial);execute(initial,'approach',1,1)
        prev=first
        for _,targets in groupby(plan.targets[1:],key=lambda t:(t.layer,t.contour,t.phase)):
            check();group=list(targets);target=group[-1];end=ORIGIN+target.xyz
            if len(group)==1 and np.linalg.norm(end-prev)<1e-10:continue
            req=GetCartesianPath.Request();req.header.frame_id='world';req.group_name='ur_manipulator'
            req.link_name='tool0';req.start_state=rs(self.state);req.avoid_collisions=True;req.max_step=.003
            req.max_velocity_scaling_factor=1.;req.max_acceleration_scaling_factor=1.
            req.waypoints=[pose(ORIGIN+t.xyz) for t in group]
            r=call(self.cart,req)
            if r.fraction<.99999:raise RuntimeError(f"Incomplete Cartesian path at layer {target.layer} contour {target.contour}")
            tr=r.solution.joint_trajectory;clearance_check(tr)
            # Retiming gives each Cartesian sample at least its commanded travel time.
            last=prev;elapsed=0.;old_time=0.
            for point in tr.points:
                pos,_=self.fk(dict(zip(tr.joint_names,point.positions)))
                orig=seconds(point.time_from_start);elapsed+=max(.015,orig-old_time,np.linalg.norm(pos-last)/SPEED)
                old_time=orig;last=pos
                point.time_from_start=duration(elapsed);point.velocities=[];point.accelerations=[]
            execute(tr,target.phase,target.layer,target.contour,np.array([prev]+[ORIGIN+t.xyz for t in group]))
            if np.linalg.norm(current()[0]-end)>.005:raise RuntimeError(f"Fixed TCP missed waypoint at layer {target.layer}, contour {target.contour}")
            if target.phase=='retract':
                key='completed_infill_strokes' if target.kind=='infill' else 'completed_contours'
                m[key]=m.get(key,0)+1
            prev=end
        m['rms_error_m']=math.sqrt(m['squared_error_sum']/max(1,m['samples']))
