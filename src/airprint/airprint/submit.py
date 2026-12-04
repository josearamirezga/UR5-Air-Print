"""Submit the same action as the UI. Exit nonzero on rejection or failure."""
import argparse
import rclpy
from rclpy.action import ActionClient
from airprint_interfaces.action import TraceJob
from .toolpath import PATTERNS, validate_settings


def main():
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['mobile','fixed']);p.add_argument('stl');p.add_argument('--units',default='mm')
    p.add_argument('--pattern', choices=PATTERNS.values(), default='contours',
                   help='infill adds alternating hatch strokes to the perimeters')
    p.add_argument('--layer-mm', type=float, default=1., help='STL layer height in mm')
    p.add_argument('--spacing-mm', type=float, default=1., help='infill row spacing in mm')
    p.add_argument('--cancel-after',type=float);p.add_argument('--cancel-phase');a=p.parse_args()
    try:
        validate_settings(a.pattern, a.layer_mm, a.spacing_mm)
    except ValueError as error:
        p.error(str(error))
    import time
    rclpy.init();n=rclpy.create_node('submit_trace');c=ActionClient(n,TraceJob,'/airprint/'+a.mode+'/trace')
    try:
        if not c.wait_for_server(timeout_sec=180):raise RuntimeError('Action server unavailable')
        last_phase=['']
        def observe(msg):last_phase[0]=msg.feedback.phase
        goal = TraceJob.Goal(stl=a.stl, units=a.units, pattern=a.pattern,
                             layer_mm=a.layer_mm, spacing_mm=a.spacing_mm)
        f = c.send_goal_async(goal, feedback_callback=observe)
        rclpy.spin_until_future_complete(n, f)
        gh = f.result()
        if not gh.accepted:raise RuntimeError('Job rejected')
        r=gh.get_result_async();start=time.monotonic();cancelled=False
        while not r.done():
            rclpy.spin_once(n,timeout_sec=.1)
            if not cancelled and ((a.cancel_after and time.monotonic()-start>a.cancel_after) or last_phase[0]==a.cancel_phase):
                gh.cancel_goal_async();cancelled=True
        result=r.result();print(result.status,result.result)
        if a.cancel_phase or a.cancel_after:
            if not cancelled or result.status!=5:raise SystemExit(1)
        elif not result.result.passed:raise SystemExit(1)
    finally:n.destroy_node();rclpy.try_shutdown()
