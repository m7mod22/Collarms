"""ROS2 Client Bridge and Collision Safety Evaluator.

Zero-Qt architectural layer providing:
- CollisionCalculator: Line-segment to line-segment 3D clearance evaluation across all arm links.
- RosClientBridge: Thread-safe bridge connecting CommandGate to ROS2 topics (/safety_state, /inter_arm_distance, /joint_states).
- Automatic standalone simulation fallback when rclpy is not running.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

from app.core.gate import CommandGate, SafetyState
from app.core.kinematics import ArmKinematicParams, ArmKinematics, default_ready_angles

logger = logging.getLogger(__name__)


def distance_between_segments(p1: np.ndarray, p2: np.ndarray, p3: np.ndarray, p4: np.ndarray) -> float:
    """Calculates the shortest distance between 3D line segment (p1->p2) and (p3->p4)."""
    u = p2 - p1
    v = p4 - p3
    w = p1 - p3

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


class CollisionCalculator:
    """Computes inter-arm clearance and maps distance to SafetyState."""

    def __init__(
        self,
        distance_safe_mm: float = 150.0,
        distance_slow_mm: float = 150.0,
        distance_danger_mm: float = 90.0,
        distance_stop_mm: float = 50.0,
        link_radius_mm: float = 47.5,
    ) -> None:
        self.distance_safe_mm = distance_safe_mm
        self.distance_slow_mm = distance_slow_mm
        self.distance_danger_mm = distance_danger_mm
        self.distance_stop_mm = distance_stop_mm
        self.link_radius_mm = link_radius_mm

        # Kinematics instances with workcell mounting transforms (matching robot.urdf)
        self.kin_a = ArmKinematics(
            ArmKinematicParams(
                arm_name="arm_a",
                base_x=-500.0,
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
                base_x=500.0,
                base_y=0.0,
                base_z=0.0,
                base_roll=0.0,
                base_pitch=0.0,
                base_yaw=180.0,
            )
        )

    def compute_minimum_distance_mm(
        self, joint_angles_a_deg: List[float], joint_angles_b_deg: List[float]
    ) -> float:
        """Calculates minimum distance between all active arm segments in cell coordinates."""
        transforms_a = self.kin_a.forward_kinematics_transforms(joint_angles_a_deg)
        t_base_a = self.kin_a.params.base_matrix()
        pts_a = [(t_base_a @ t)[:3, 3] for t in transforms_a]

        transforms_b = self.kin_b.forward_kinematics_transforms(joint_angles_b_deg)
        t_base_b = self.kin_b.params.base_matrix()
        pts_b = [(t_base_b @ t)[:3, 3] for t in transforms_b]

        min_dist = float("inf")
        # Evaluate segments: 1-2 (upper arm), 2-3 (forearm), 3-4, 4-6 (wrist/flange)
        for i in range(1, len(pts_a) - 1):
            p1, p2 = pts_a[i], pts_a[i + 1]
            for j in range(1, len(pts_b) - 1):
                p3, p4 = pts_b[j], pts_b[j + 1]
                dist = distance_between_segments(p1, p2, p3, p4)
                if dist < min_dist:
                    min_dist = dist

        return max(0.0, min_dist - (2.0 * self.link_radius_mm))

    def evaluate_safety_state(self, distance_mm: float) -> SafetyState:
        """Categorizes clearance distance into SAFE, CLOSE, DANGER, or STOP."""
        if distance_mm <= self.distance_stop_mm:
            return SafetyState.STOP
        if distance_mm <= self.distance_danger_mm:
            return SafetyState.DANGER
        if distance_mm <= self.distance_slow_mm:
            return SafetyState.CLOSE
        return SafetyState.SAFE


class RosClientBridge:
    """Coordinates ROS2 topic communication with CommandGate."""

    JOINT_NAMES = [
        "arm_a_joint_1", "arm_a_joint_2", "arm_a_joint_3",
        "arm_a_joint_4", "arm_a_joint_5", "arm_a_joint_6",
        "arm_b_joint_1", "arm_b_joint_2", "arm_b_joint_3",
        "arm_b_joint_4", "arm_b_joint_5", "arm_b_joint_6",
    ]

    def __init__(
        self,
        gate: CommandGate,
        enable_ros: bool = True,
        calc: Optional[CollisionCalculator] = None,
    ) -> None:
        self.gate = gate
        self.enable_ros = enable_ros
        self.calc = calc or CollisionCalculator()

        self._lock = threading.RLock()
        link_a = gate.arm_links.get("arm_a") if gate and hasattr(gate, "arm_links") else None
        link_b = gate.arm_links.get("arm_b") if gate and hasattr(gate, "arm_links") else None
        self._arm_a_joints: List[float] = list(getattr(link_a, "current_angles", default_ready_angles("arm_a")))
        self._arm_b_joints: List[float] = list(getattr(link_b, "current_angles", default_ready_angles("arm_b")))

        self._running = False
        self._worker_thread: Optional[threading.Thread] = None
        self._ros_node = None
        self._joint_pub = None
        self._sub_safety = None
        self._sub_dist = None
        self._ros_available = False
        self._ros_safety_state: Optional[SafetyState] = None
        self.gate.set_collision_predictor(self.predict_safety_state)
        if hasattr(self.gate, "set_pair_collision_predictor"):
            self.gate.set_pair_collision_predictor(self.predict_pair_safety_state)

    def predict_pair_safety_state(
        self, q_a_deg: List[float], q_b_deg: List[float]
    ) -> Tuple[SafetyState, float]:
        """Predicts safety state and air-gap distance for an explicit (arm_a, arm_b) pose pair."""
        dist = self.calc.compute_minimum_distance_mm(list(q_a_deg), list(q_b_deg))
        return self.calc.evaluate_safety_state(dist), dist

    def predict_safety_state(
        self, arm_name: str, target_joints_deg: List[float]
    ) -> Tuple[SafetyState, float]:
        """Predicts safety state and air-gap distance if arm_name moves to target_joints_deg."""
        with self._lock:
            q_a = list(target_joints_deg) if arm_name == "arm_a" else list(self._arm_a_joints)
            q_b = list(target_joints_deg) if arm_name == "arm_b" else list(self._arm_b_joints)

        dist = self.calc.compute_minimum_distance_mm(q_a, q_b)
        return self.calc.evaluate_safety_state(dist), dist

    def update_joint_positions(self, arm_name: str, joint_angles_deg: List[float]) -> None:
        """Updates internal joint position state for an arm."""
        with self._lock:
            if arm_name == "arm_a":
                self._arm_a_joints = list(joint_angles_deg)
            elif arm_name == "arm_b":
                self._arm_b_joints = list(joint_angles_deg)

    def step_evaluation(self) -> Tuple[SafetyState, float]:
        """Calculates current clearance, publishes to ROS2, and updates CommandGate."""
        with self._lock:
            q_a = list(self._arm_a_joints)
            q_b = list(self._arm_b_joints)
            ros_state = self._ros_safety_state

        # Baseline internal analytical collision check (immediate 50Hz safety)
        dist = self.calc.compute_minimum_distance_mm(q_a, q_b)
        state = self.calc.evaluate_safety_state(dist)

        # Merge exact MoveIt2 STL mesh collision signal if active
        if ros_state == SafetyState.STOP:
            state = SafetyState.STOP
        elif ros_state == SafetyState.DANGER and state in (SafetyState.SAFE, SafetyState.CLOSE):
            state = SafetyState.DANGER
        elif ros_state in (SafetyState.CLOSE, SafetyState.SLOW) and state == SafetyState.SAFE:
            state = ros_state

        self.gate.set_safety_state(state, min_distance_mm=dist)

        # Publish /joint_states to ROS2 if active
        if self._ros_available and self._joint_pub:
            self._publish_ros_joint_states(q_a, q_b)

        return state, dist

    def _publish_ros_joint_states(self, q_a: List[float], q_b: List[float]) -> None:
        """Publishes sensor_msgs/msg/JointState to /joint_states topic."""
        try:
            from sensor_msgs.msg import JointState

            msg = JointState()
            msg.header.stamp = self._ros_node.get_clock().now().to_msg()
            msg.name = self.JOINT_NAMES
            # Convert degrees to radians for ROS standard
            msg.position = [math.radians(a) for a in q_a] + [math.radians(b) for b in q_b]
            self._joint_pub.publish(msg)
        except Exception as exc:
            logger.debug(f"Failed to publish /joint_states: {exc}")

    def _on_ros_safety_state(self, msg) -> None:
        """Callback for /safety_state from MoveIt collision_monitor_node."""
        state_str = str(msg.data).upper().strip()
        with self._lock:
            if state_str in ("COLLISION", "STOP"):
                self._ros_safety_state = SafetyState.STOP
                self.gate.set_safety_state(SafetyState.STOP, min_distance_mm=self.gate.min_distance_mm)
            elif state_str == "SLOW":
                self._ros_safety_state = SafetyState.SLOW
            elif state_str == "SAFE":
                self._ros_safety_state = SafetyState.SAFE

    def _on_ros_min_distance(self, msg) -> None:
        """Callback for /min_distance from collision_monitor_node."""
        dist = float(msg.data)
        if dist >= 0.0:
            self.gate._min_distance_mm = dist

    def start(self) -> None:
        """Starts background evaluation loop (50 Hz)."""
        with self._lock:
            if self._running:
                return
            self._running = True

            if self.enable_ros:
                self._try_init_ros()

            self._worker_thread = threading.Thread(
                target=self._loop, name="RosClientBridgeWorker", daemon=True
            )
            self._worker_thread.start()

    def stop(self) -> None:
        """Stops background loop and shuts down ROS2 client if running."""
        with self._lock:
            self._running = False
            if self._ros_node:
                try:
                    self._ros_node.destroy_node()
                except Exception:
                    pass
                self._ros_node = None
                self._joint_pub = None
                self._sub_safety = None
                self._sub_dist = None
                self._ros_available = False

        if self._worker_thread and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=1.0)

    def _try_init_ros(self) -> None:
        """Attempts to initialize ROS2 node and topics if rclpy is available."""
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Float32, String

            if not rclpy.ok():
                rclpy.init()

            self._ros_node = Node("collarms_app_bridge")
            self._joint_pub = self._ros_node.create_publisher(JointState, "/joint_states", 10)
            self._sub_safety = self._ros_node.create_subscription(
                String, "/safety_state", self._on_ros_safety_state, 10
            )
            self._sub_dist = self._ros_node.create_subscription(
                Float32, "/min_distance", self._on_ros_min_distance, 10
            )
            self._ros_available = True
            logger.info("ROS2 client bridge initialized (/joint_states, /safety_state, /min_distance).")
        except Exception as exc:
            self._ros_available = False
            logger.info(f"ROS2 not active or rclpy unavailable ({exc}); operating in standalone simulation mode.")

    def _loop(self) -> None:
        """Background 50Hz evaluation thread."""
        while self._running:
            try:
                self.step_evaluation()
                if self._ros_available and self._ros_node:
                    import rclpy
                    rclpy.spin_once(self._ros_node, timeout_sec=0.005)
            except Exception as exc:
                logger.error(f"Error in collision evaluation step: {exc}")
            time.sleep(0.02)
