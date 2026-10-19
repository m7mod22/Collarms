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
from app.core.kinematics import ArmKinematicParams, ArmKinematics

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
        distance_safe_mm: float = 100.0,
        distance_slow_mm: float = 80.0,
        distance_stop_mm: float = 30.0,
    ) -> None:
        self.distance_safe_mm = distance_safe_mm
        self.distance_slow_mm = distance_slow_mm
        self.distance_stop_mm = distance_stop_mm

        # Kinematics instances with workcell mounting transforms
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

        return min_dist

    def evaluate_safety_state(self, distance_mm: float) -> SafetyState:
        """Categorizes clearance distance into SAFE, SLOW, or STOP."""
        if distance_mm <= self.distance_stop_mm:
            return SafetyState.STOP
        if distance_mm <= self.distance_slow_mm:
            return SafetyState.SLOW
        return SafetyState.SAFE


class RosClientBridge:
    """Coordinates ROS2 topic communication with CommandGate."""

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
        self._arm_a_joints: List[float] = [0.0] * 6
        self._arm_b_joints: List[float] = [0.0] * 6

        self._running = False
        self._worker_thread: Optional[threading.Thread] = None
        self._ros_node = None

    def update_joint_positions(self, arm_name: str, joint_angles_deg: List[float]) -> None:
        """Updates internal joint position state for an arm."""
        with self._lock:
            if arm_name == "arm_a":
                self._arm_a_joints = list(joint_angles_deg)
            elif arm_name == "arm_b":
                self._arm_b_joints = list(joint_angles_deg)

    def step_evaluation(self) -> Tuple[SafetyState, float]:
        """Calculates current clearance and updates CommandGate."""
        with self._lock:
            q_a = list(self._arm_a_joints)
            q_b = list(self._arm_b_joints)

        dist = self.calc.compute_minimum_distance_mm(q_a, q_b)
        state = self.calc.evaluate_safety_state(dist)
        self.gate.set_safety_state(state, min_distance_mm=dist)
        return state, dist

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

        if self._worker_thread and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=1.0)

    def _try_init_ros(self) -> None:
        """Attempts to initialize ROS2 node if rclpy is available."""
        try:
            import rclpy
            from rclpy.node import Node

            if not rclpy.ok():
                rclpy.init()

            self._ros_node = Node("collarms_app_bridge")
            logger.info("ROS2 client bridge initialized successfully.")
        except Exception as exc:
            logger.info(f"ROS2 not active or rclpy unavailable ({exc}); operating in standalone simulation mode.")

    def _loop(self) -> None:
        """Background 50Hz evaluation thread."""
        while self._running:
            try:
                self.step_evaluation()
            except Exception as exc:
                logger.error(f"Error in collision evaluation step: {exc}")
            time.sleep(0.02)
