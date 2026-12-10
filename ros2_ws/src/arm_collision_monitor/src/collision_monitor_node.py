#!/usr/bin/env python3
"""ROS2 Collision Monitor Node for Dual Robotic Arm System.

Subscribes to:
  - /joint_states (sensor_msgs/JointState)
Publishes to:
  - /safety_state (std_msgs/String: SAFE / SLOW / STOP)
  - /inter_arm_distance (std_msgs/Float32: minimum distance in mm)

Calculates the minimum distance between Arm A and Arm B link segments in real-time (50 Hz).
Governs gate safety state transitions.
"""

import math
import sys
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String

# Import standalone kinematics from app.core
from app.core.kinematics import ArmKinematicParams, ArmKinematics


def distance_between_segments(p1, p2, p3, p4) -> float:
    """Calculates minimum distance between 3D line segment (p1->p2) and (p3->p4)."""
    import numpy as np

    u = np.array(p2) - np.array(p1)
    v = np.array(p4) - np.array(p3)
    w = np.array(p1) - np.array(p3)

    a = float(np.dot(u, u))
    b = float(np.dot(u, v))
    c = float(np.dot(v, v))
    d = float(np.dot(u, w))
    e = float(np.dot(v, w))
    D = a * c - b * b

    sD, tD = D, D
    sN = b * e - c * d
    tN = a * e - b * d

    if D < 1e-6:
        sN = 0.0
        sD = 1.0
        tN = e
        tD = c
    else:
        if sN < 0.0:
            sN = 0.0
            tN = e
            tD = c
        elif sN > sD:
            sN = sD
            tN = e + b
            tD = c

    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN = -d
            sD = a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN = -d + b
            sD = a

    sc = 0.0 if abs(sN) < 1e-6 else sN / sD
    tc = 0.0 if abs(tN) < 1e-6 else tN / tD

    dP = w + (sc * u) - (tc * v)
    return float(np.linalg.norm(dP))


class CollisionMonitorNode(Node):
    """Monitors inter-arm clearance and publishes safety states."""

    def __init__(self) -> None:
        super().__init__("collision_monitor_node")

        # Declare parameters matching arms.yaml
        self.declare_parameter("distance_safe_mm", 150.0)
        self.declare_parameter("distance_slow_mm", 150.0)
        self.declare_parameter("distance_danger_mm", 90.0)
        self.declare_parameter("distance_stop_mm", 50.0)

        self.dist_safe = self.get_parameter("distance_safe_mm").value
        self.dist_slow = self.get_parameter("distance_slow_mm").value
        self.dist_danger = self.get_parameter("distance_danger_mm").value
        self.dist_stop = self.get_parameter("distance_stop_mm").value

        # Kinematics instances for cell-frame forward transforms
        self.kin_a = ArmKinematics(
            ArmKinematicParams(
                arm_name="arm_a",
                base_x=-250.0,
                base_y=0.0,
                base_z=0.0,
                base_roll=0.0,
                base_pitch=0.0,
                base_yaw=0.0,
            )
        )
        self.kin_b = ArmKinematics(
            ArmKinematicParams(
                arm_name="arm_b",
                base_x=250.0,
                base_y=0.0,
                base_z=0.0,
                base_roll=0.0,
                base_pitch=0.0,
                base_yaw=180.0,
            )
        )

        self.arm_a_joints: List[float] = [0.0] * 6
        self.arm_b_joints: List[float] = [0.0] * 6

        # Publishers
        self.pub_safety = self.create_publisher(String, "/safety_state", 10)
        self.pub_dist = self.create_publisher(Float32, "/inter_arm_distance", 10)

        # Subscriber
        self.sub_joints = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10
        )

        # 50 Hz evaluation timer
        self.timer = self.create_timer(0.02, self._evaluate_clearance)
        self.get_logger().info("Collarms Collision Monitor Node started (50 Hz).")

    def _on_joint_state(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        for i in range(1, 7):
            name_a = f"arm_a_joint_{i}"
            if name_a in name_to_pos:
                self.arm_a_joints[i - 1] = math.degrees(name_to_pos[name_a])

            name_b = f"arm_b_joint_{i}"
            if name_b in name_to_pos:
                self.arm_b_joints[i - 1] = math.degrees(name_to_pos[name_b])

    def _evaluate_clearance(self) -> None:
        # Get frame origins in world coordinates for Arm A
        transforms_a = self.kin_a.forward_kinematics_transforms(self.arm_a_joints)
        t_base_a = self.kin_a.params.base_matrix()
        pts_a = [(t_base_a @ t)[:3, 3] for t in transforms_a]

        # Get frame origins in world coordinates for Arm B
        transforms_b = self.kin_b.forward_kinematics_transforms(self.arm_b_joints)
        t_base_b = self.kin_b.params.base_matrix()
        pts_b = [(t_base_b @ t)[:3, 3] for t in transforms_b]

        # Calculate minimum distance between all arm segments
        min_distance = float("inf")
        # Segments for Arm A: link 1-2, 2-3, 3-4, 4-6
        for i in range(1, len(pts_a) - 1):
            seg_a_start, seg_a_end = pts_a[i], pts_a[i + 1]
            for j in range(1, len(pts_b) - 1):
                seg_b_start, seg_b_end = pts_b[j], pts_b[j + 1]
                dist = distance_between_segments(seg_a_start, seg_a_end, seg_b_start, seg_b_end)
                if dist < min_distance:
                    min_distance = dist

        # Convert centerline distance to surface-to-surface air gap (mm)
        min_distance = max(0.0, min_distance - 95.0)

        # Publish minimum distance (mm)
        dist_msg = Float32()
        dist_msg.data = float(min_distance)
        self.pub_dist.publish(dist_msg)

        # Determine Safety State
        state_msg = String()
        if min_distance <= self.dist_stop:
            state_msg.data = "STOP"
        elif min_distance <= self.dist_danger:
            state_msg.data = "DANGER"
        elif min_distance <= self.dist_slow:
            state_msg.data = "CLOSE"
        else:
            state_msg.data = "SAFE"

        self.pub_safety.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CollisionMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
