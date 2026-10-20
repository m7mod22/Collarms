#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Float32
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.msg import RobotState


class CollisionMonitor(Node):
    def __init__(self):
        super().__init__("collision_monitor")

        # Parameters
        self.declare_parameter("check_rate_hz", 10.0)
        rate = self.get_parameter("check_rate_hz").value

        # Latest joint state (filled by the subscriber)
        self.latest = None
        self.waiting = False  # True while a service call is in flight

        self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)
        self.pub_state = self.create_publisher(String, "/safety_state", 10)
        self.pub_dist = self.create_publisher(Float32, "/min_distance", 10)

        self.cli = self.create_client(GetStateValidity, "/check_state_validity")
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info("collision_monitor started")

    def on_joint_state(self, msg: JointState):
        self.latest = msg

    def tick(self):
        # No joint state yet -> we can't judge, publish UNKNOWN
        if self.latest is None:
            self.publish("UNKNOWN")
            return
        # move_group not up -> UNKNOWN (gate.py treats it as "block")
        if not self.cli.service_is_ready():
            self.publish("UNKNOWN")
            return
        # Don't pile up requests if the previous one hasn't returned
        if self.waiting:
            return

        req = GetStateValidity.Request()
        req.robot_state = RobotState()
        req.robot_state.joint_state = self.latest
        req.group_name = ""  # empty = check the whole robot (both arms)

        self.waiting = True
        self.cli.call_async(req).add_done_callback(self.on_response)

    def on_response(self, future):
        self.waiting = False
        try:
            res = future.result()
        except Exception as e:
            self.get_logger().error(f"service call failed: {e}")
            self.publish("UNKNOWN")
            return
        self.publish("SAFE" if res.valid else "COLLISION")

    def publish(self, state: str):
        self.pub_state.publish(String(data=state))
        self.pub_dist.publish(Float32(data=-1.0))  # placeholder, not available yet


def main():
    rclpy.init()
    node = CollisionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()