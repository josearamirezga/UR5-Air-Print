"""ROS interface shared by the contact simulation and Gazebo/MoveIt."""
import datetime
import hashlib
import json
import math
from pathlib import Path
import threading
import time
import uuid
import numpy as np
import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Point,TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker,MarkerArray
from airprint_interfaces.action import TraceJob
from .toolpath import slice_job,UNITS
from .model import assets,WORK,TABLE
from .fixed import ORIGIN
from .recording import Recording


class Cancelled(Exception): pass


def point(p):return Point(x=float(p[0]),y=float(p[1]),z=float(p[2]))


class Server(Node):
    def __init__(self):
        super().__init__('airprint_server')
        self.mode=self.declare_parameter('mode','mobile').value
        self.seed=self.declare_parameter('seed',0).value
        self.spawn=self.declare_parameter('spawn_pose','').value
        self.fake=self.declare_parameter('simulated_peer',False).value
        self.group=ReentrantCallbackGroup();self.gate=threading.Lock()
        self.fixed=None;self.walker=None
        if self.mode=='fixed' and not self.fake:
            from .fixed import FixedRobot
            self.fixed=FixedRobot(self,self.group)
        self.tf=TransformBroadcaster(self)
        self.workpiece_tf=StaticTransformBroadcaster(self)
        workpiece=TransformStamped()
        workpiece.header.frame_id='world';workpiece.child_frame_id='workpiece'
        workpiece.header.stamp=self.get_clock().now().to_msg()
        workpiece.transform.rotation.w=1.
        origin=WORK if self.mode=='mobile' else ORIGIN
        workpiece.transform.translation.x,workpiece.transform.translation.y,workpiece.transform.translation.z=map(float,origin)
        self.workpiece_tf.sendTransform(workpiece)
        self.joints=self.create_publisher(JointState,'/joint_states',5)
        if self.mode=='mobile' and not self.fake:
            from .walker import Walker,spawn
            self.walker=Walker(tuple(map(float,self.spawn.split(','))) if self.spawn else spawn(self.seed))
        self.markers=self.create_publisher(MarkerArray,'/airprint/markers',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cache={};self.active=None;self.sequence=0;self.phase='idle'
        self.status=self.create_publisher(String,'/airprint/'+self.mode+'/status',5)
        self.create_timer(.5,self.heartbeat,callback_group=self.group)
        self.action=ActionServer(self,TraceJob,'/airprint/'+self.mode+'/trace',self.run,
            goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self.group)

    def heartbeat(self):
        ready=self.fixed is None or self.fixed.ready()
        self.status.publish(String(data=json.dumps(dict(ready=ready,phase=self.phase))))
        if self.walker is not None and self.active is None:self.robot(self.walker)

    def accept(self,goal):
        if goal.units not in UNITS or not goal.stl or self.fixed is not None and not self.fixed.ready():
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT if self.gate.acquire(False) else GoalResponse.REJECT

    def robot(self,w):
        stamp=self.get_clock().now().to_msg();d=w.d
        s=JointState();s.header.stamp=stamp;s.name=w.names;s.position=d.qpos[w.qa].tolist()
        self.joints.publish(s)
        t=TransformStamped();t.header.frame_id='world';t.child_frame_id='base';t.header.stamp=stamp
        t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,d.qpos[:3])
        t.transform.rotation.w,t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z=map(float,d.qpos[3:7])
        self.tf.sendTransform(t)

    def marker(self,ns,num,kind,rgb,width):
        m=Marker();m.header.frame_id='world';m.ns=ns;m.id=num;m.type=kind
        m.pose.orientation.w=1.;m.scale.x=width;m.color.r,m.color.g,m.color.b=rgb;m.color.a=1.
        self.cache[(ns,num)]=m;return m

    def run(self,goal):
        self.active=goal;result=TraceJob.Result();out=Path.home()/'ros_print_runs'
        request=goal.request
        start=time.monotonic()
        out=out/(datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+self.mode+'-'+uuid.uuid4().hex[:8])
        record=None
        metrics=dict(mode=self.mode,stl=Path(request.stl).name,units=request.units,simulated_peer=self.fake,
                     started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),pattern=request.pattern)
        def check():
            if goal.is_cancel_requested or not rclpy.ok():raise Cancelled("Operator cancelled the job")
        try:
            out.mkdir(parents=True)
            self.phase='slicing'
            source=b'square' if request.stl=='square' else Path(request.stl).read_bytes()
            metrics['input_sha256']=hashlib.sha256(source).hexdigest()
            plan=slice_job(request.stl,request.units,request.pattern,request.layer_mm,request.spacing_mm)
            check()
            metrics.update(layers=len(plan.heights_mm),contours=plan.contours,length_m=plan.length_m,
                           dimensions_mm=plan.dimensions_mm,scale=plan.scale,layer_offsets_mm=plan.adjustments_mm)
            origin=WORK if self.mode=='mobile' else ORIGIN
            record=Recording(out,plan,origin,metrics)
            self.cache.clear();clear=Marker();clear.action=Marker.DELETEALL
            self.markers.publish(MarkerArray(markers=[clear]))
            refs={'contour':self.marker('planned',0,Marker.LINE_LIST,(.52,.56,.62),.0008),
                  'travel':self.marker('transfers',0,Marker.LINE_LIST,(.44,.58,.82),.00025)}
            refs['travel'].color.a=.32
            if plan.infill_strokes:
                refs['infill']=self.marker('planned_infill',0,Marker.LINE_LIST,(.72,.52,.32),.00035)
            prev=None
            for t in plan.targets:
                xyz=origin+t.xyz
                if prev is not None:
                    refs[t.kind if t.phase=='trace' else 'travel'].points.extend([point(prev),point(xyz)])
                prev=xyz
            if self.mode=='mobile':
                table=self.marker('station',0,Marker.CUBE,(.27,.24,.2),.28)
                table.scale.y=.30;table.scale.z=TABLE[2];table.pose.position=point(TABLE-[0,0,TABLE[2]/2])
            self.markers.publish(MarkerArray(markers=list(self.cache.values())))
            last_pub=0.;last_draw=0.;last_phase=None;bead=None;last_xyz=None
            def update(phase,layer,contour,w,planned,actual):
                nonlocal last_pub,last_draw,last_phase,bead,last_xyz
                now=time.monotonic()
                kind=record.kind.get(contour,'')
                if actual is not None:
                    if phase=='trace':
                        if last_phase!=('trace',contour) or bead is None:
                            if kind=='infill':
                                bead=self.marker('measured_infill',contour,Marker.LINE_STRIP,(1.,.47,.12),.0005)
                            else:
                                bead=self.marker('measured',contour,Marker.LINE_STRIP,(.04,.86,.45),.0007 if plan.infill_strokes else .0015)
                            if last_xyz is not None:bead.points.append(point(last_xyz))
                        if not bead.points or last_xyz is None or np.linalg.norm(actual-last_xyz)>.00001:bead.points.append(point(actual))
                    last_xyz=np.array(actual)
                if now-last_pub>.08 or (phase,contour)!=last_phase:
                    self.phase=phase
                    metrics.update(last_phase=phase,last_layer=layer,last_contour=contour)
                    goal.publish_feedback(TraceJob.Feedback(phase=phase,kind=kind,layer=layer,contour=contour,total_layers=len(plan.heights_mm),total_contours=plan.strokes))
                    if w is not None:self.walker=w;self.robot(w)
                    last_pub=now
                if now-last_draw>.15 and bead is not None and self.markers.get_subscription_count():
                    self.markers.publish(MarkerArray(markers=[bead]));last_draw=now
                if last_phase and last_phase[0]=='trace' and phase!='trace' and bead is not None:
                    self.markers.publish(MarkerArray(markers=[bead]))
                last_phase=(phase,contour)
            if self.fake:
                for t in plan.targets:
                    check();update(t.phase,t.layer,t.contour,None,None,None);time.sleep(.06)
            elif self.mode=='mobile':
                from .mobile import mobile_run,spawn
                initial=tuple(map(float,self.spawn.split(','))) if self.spawn else spawn(self.seed)
                mobile_run(plan,initial,update,check,metrics,record)
            else:self.fixed.run(plan,update,check,metrics,record)
            check();result.passed=True;result.message='Simulated peer complete' if self.fake else 'Trace complete'
        except Cancelled as e:result.message=str(e)
        except Exception as e:
            result.message=str(e);self.get_logger().error(str(e))
        finally:
            try:
                if record: record.finish()
                metrics.update(passed=result.passed,message=result.message,elapsed_s=time.monotonic()-start,
                               cancelled=goal.is_cancel_requested)
                file=out/'summary.json';file.write_text(json.dumps(metrics,indent=2));result.summary_path=str(file)
            except OSError as e:result.passed=False;result.message+=f"; cannot save summary: {e}"
            try:
                if self.cache:self.markers.publish(MarkerArray(markers=list(self.cache.values())))
                if goal.is_cancel_requested:goal.canceled()
                elif result.passed:goal.succeed()
                else:goal.abort()
            finally:self.phase='idle';self.active=None;self.gate.release()
        return result


def main():
    rclpy.init();node=Server();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt: pass
    finally:executor.shutdown();node.destroy_node();rclpy.try_shutdown()
