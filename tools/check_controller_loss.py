"""Exercise controller deactivation during a fixed-arm trace in the project Gazebo simulation."""
import json
import time
import rclpy
from action_msgs.msg import GoalStatus
from airprint_interfaces.action import TraceJob
from controller_manager_msgs.srv import SwitchController
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("fixed_controller_fault_test")
    client = ActionClient(node, TraceJob, "/airprint/fixed/trace")
    switch = node.create_client(SwitchController, "/controller_manager/switch_controller")
    name = "joint_trajectory_controller"
    state = {"clock": False, "ready": False, "phase": None}

    def wait_for(condition, seconds):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Timed out waiting for simulation: {state}")
            rclpy.spin_once(node, timeout_sec=.1)

    def change(activate):
        request = SwitchController.Request()
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 5
        if activate:
            request.activate_controllers = [name]
        else:
            request.deactivate_controllers = [name]
        future = switch.call_async(request)
        wait_for(future.done, 20)
        assert future.result().ok, future.result().message

    node.create_subscription(Clock, "/clock", lambda _: state.update(clock=True), qos_profile_sensor_data)
    node.create_subscription(String, "/airprint/fixed/status",
                             lambda message: state.update(ready=json.loads(message.data)["ready"]), 5)
    try:
        wait_for(lambda: state["clock"] and state["ready"] and client.server_is_ready(), 120)
        goal = TraceJob.Goal(stl="square", units="mm")
        sent = client.send_goal_async(goal, feedback_callback=lambda msg: state.update(phase=msg.feedback.phase))
        wait_for(sent.done, 10)
        handle = sent.result()
        assert handle.accepted
        result = handle.get_result_async()
        wait_for(lambda: state["phase"] == "trace", 120)
        change(False)
        try:
            wait_for(result.done, 45)
            outcome = result.result()
            assert outcome.status == GoalStatus.STATUS_ABORTED, outcome
            assert not outcome.result.passed and "controller" in outcome.result.message.lower(), outcome
            wait_for(lambda: not state["ready"], 10)
            print(json.dumps({"passed": True, "message": outcome.result.message,
                              "aborted_summary": outcome.result.summary_path}, indent=2))
        finally:
            change(True)
            wait_for(lambda: state["ready"], 15)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
