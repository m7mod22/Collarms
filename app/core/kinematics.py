"""Standalone Kinematics Engine for 6-DOF Robotic Arms.

Zero-Qt architectural layer providing:
- CartesianPose and JointPose representations
- Forward Kinematics (FK) for local arm and global workcell frames
- Inverse Kinematics (IK) using Damped Least Squares (Levenberg-Marquardt Jacobian)
- Cartesian incremental jogging (+X, -X, +Y, -Y, +Z, -Z, etc.)
- Linear Cartesian trajectory interpolation (straight-line with SLERP orientation)
- Circular Cartesian arc interpolation (3-point circumcircle)
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Union

import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

logger = logging.getLogger(__name__)


@dataclass
class CartesianPose:
    """Represents a 6-DOF pose in Cartesian space (mm and degrees)."""

    x: float
    y: float
    z: float
    roll: float = 0.0   # Rotation about X in degrees
    pitch: float = 0.0  # Rotation about Y in degrees
    yaw: float = 0.0    # Rotation about Z in degrees

    def to_array(self) -> np.ndarray:
        return np.array([self.x, self.y, self.z, self.roll, self.pitch, self.yaw], dtype=float)

    @classmethod
    def from_array(cls, arr: Union[np.ndarray, List[float]]) -> CartesianPose:
        return cls(
            x=float(arr[0]),
            y=float(arr[1]),
            z=float(arr[2]),
            roll=float(arr[3]) if len(arr) > 3 else 0.0,
            pitch=float(arr[4]) if len(arr) > 4 else 0.0,
            yaw=float(arr[5]) if len(arr) > 5 else 0.0,
        )

    def to_transform_matrix(self) -> np.ndarray:
        """Computes 4x4 homogeneous transformation matrix."""
        mat = np.eye(4, dtype=float)
        rot = R.from_euler("xyz", [self.roll, self.pitch, self.yaw], degrees=True)
        mat[:3, :3] = rot.as_matrix()
        mat[:3, 3] = [self.x, self.y, self.z]
        return mat

    @classmethod
    def from_transform_matrix(cls, mat: np.ndarray) -> CartesianPose:
        """Extracts position and Euler angles (XYZ) from 4x4 matrix."""
        pos = mat[:3, 3]
        rot = R.from_matrix(mat[:3, :3])
        euler = rot.as_euler("xyz", degrees=True)
        return cls(
            x=float(pos[0]),
            y=float(pos[1]),
            z=float(pos[2]),
            roll=float(euler[0]),
            pitch=float(euler[1]),
            yaw=float(euler[2]),
        )

    def distance_to(self, other: CartesianPose) -> float:
        """Euclidean position distance in mm."""
        dx = self.x - other.x
        dy = self.y - other.y
        dz = self.z - other.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)


@dataclass
class JointPose:
    """6-DOF joint angles in degrees."""

    angles: List[float] = field(default_factory=lambda: [0.0] * 6)

    def __post_init__(self) -> None:
        if len(self.angles) != 6:
            raise ValueError(f"JointPose requires exactly 6 angles, got {len(self.angles)}")

    def to_array(self) -> np.ndarray:
        return np.array(self.angles, dtype=float)

    @classmethod
    def from_array(cls, arr: Union[np.ndarray, List[float]]) -> JointPose:
        return cls(angles=[float(a) for a in arr])


@dataclass
class ArmKinematicParams:
    """Geometric link parameters and mounting transform for an arm."""

    arm_name: str
    # Base mounting transform relative to cell frame (0, 0, 0)
    base_x: float = 0.0
    base_y: float = 0.0
    base_z: float = 0.0
    base_roll: float = 0.0
    base_pitch: float = 0.0
    base_yaw: float = 0.0

    # Link lengths (mm) matching URDF geometry
    d1: float = 100.0  # Base to shoulder (base_h 50mm + link_1 50mm)
    a2: float = 200.0  # Upper arm (upper_l)
    a3: float = 200.0  # Forearm (fore_l)
    d4: float = 50.0   # Wrist 1 (wrist_l)
    d5: float = 40.0   # Wrist 2 offset
    d6: float = 100.0  # Tool flange (tool_l)

    # Joint limits (min_deg, max_deg) matching URDF
    joint_limits: List[Tuple[float, float]] = field(
        default_factory=lambda: [
            (-180.0, 180.0),  # J1: Turret Yaw [-3.14, 3.14] rad
            (-90.0, 90.0),    # J2: Shoulder Pitch [-1.57, 1.57] rad
            (-143.2, 143.2),  # J3: Elbow Pitch [-2.5, 2.5] rad
            (-180.0, 180.0),  # J4: Forearm Roll [-3.14, 3.14] rad
            (-103.1, 103.1),  # J5: Wrist Pitch [-1.8, 1.8] rad
            (-180.0, 180.0),  # J6: Wrist Roll [-3.14, 3.14] rad
        ]
    )

    def __post_init__(self) -> None:
        if self.base_x == 0.0:
            if self.arm_name == "arm_a":
                self.base_x = -300.0
            elif self.arm_name == "arm_b":
                self.base_x = 300.0

    def base_matrix(self) -> np.ndarray:
        """Homogeneous transform from cell frame to arm base frame."""
        pose = CartesianPose(
            x=self.base_x,
            y=self.base_y,
            z=self.base_z,
            roll=self.base_roll,
            pitch=self.base_pitch,
            yaw=self.base_yaw,
        )
        return pose.to_transform_matrix()


@dataclass
class TrajectoryWaypoint:
    """A timestamped waypoint along a trajectory."""

    time_s: float
    cartesian_pose: CartesianPose
    joint_angles: List[float]
    linear_velocity_mm_s: float = 0.0


class ArmKinematics:
    """Forward & Inverse Kinematics solver for 6-DOF articulated arms."""

    def __init__(self, params: ArmKinematicParams) -> None:
        self.params = params
        self._t_base = params.base_matrix()
        self._t_base_inv = np.linalg.inv(self._t_base)

    # --- Forward Kinematics ---

    def forward_kinematics_transforms(self, joint_angles_deg: List[float]) -> List[np.ndarray]:
        """Calculates intermediate frame transforms T_0i for i=0..6 in arm local frame."""
        q_rad = [math.radians(a) for a in joint_angles_deg]

        transforms = [np.eye(4, dtype=float)]

        # Joint 1: Rotation q1 about Z, translation d1 along Z
        c1, s1 = math.cos(q_rad[0]), math.sin(q_rad[0])
        t01 = np.array([
            [c1, -s1, 0.0, 0.0],
            [s1,  c1, 0.0, 0.0],
            [0.0, 0.0, 1.0, self.params.d1],
            [0.0, 0.0, 0.0, 1.0],
        ])
        transforms.append(transforms[-1] @ t01)

        # Joint 2: Rotation q2 about Y, translation a2 along Z (shoulder to elbow)
        c2, s2 = math.cos(q_rad[1]), math.sin(q_rad[1])
        t12 = np.array([
            [ c2, 0.0, s2, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-s2, 0.0, c2, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]) @ np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, self.params.a2],
            [0.0, 0.0, 0.0, 1.0],
        ])
        transforms.append(transforms[-1] @ t12)

        # Joint 3: Rotation q3 about Y, translation a3 along Z (elbow to wrist)
        c3, s3 = math.cos(q_rad[2]), math.sin(q_rad[2])
        t23 = np.array([
            [ c3, 0.0, s3, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-s3, 0.0, c3, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]) @ np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, self.params.a3],
            [0.0, 0.0, 0.0, 1.0],
        ])
        transforms.append(transforms[-1] @ t23)

        # Joint 4: Rotation q4 about Z, translation d4 along Z (forearm roll)
        c4, s4 = math.cos(q_rad[3]), math.sin(q_rad[3])
        t34 = np.array([
            [c4, -s4, 0.0, 0.0],
            [s4,  c4, 0.0, 0.0],
            [0.0, 0.0, 1.0, self.params.d4],
            [0.0, 0.0, 0.0, 1.0],
        ])
        transforms.append(transforms[-1] @ t34)

        # Joint 5: Rotation q5 about Y, translation d5 along Z (wrist pitch)
        c5, s5 = math.cos(q_rad[4]), math.sin(q_rad[4])
        t45 = np.array([
            [ c5, 0.0, s5, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-s5, 0.0, c5, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]) @ np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, self.params.d5],
            [0.0, 0.0, 0.0, 1.0],
        ])
        transforms.append(transforms[-1] @ t45)

        # Joint 6: Rotation q6 about Z, translation d6 along Z (wrist roll / flange)
        c6, s6 = math.cos(q_rad[5]), math.sin(q_rad[5])
        t56 = np.array([
            [c6, -s6, 0.0, 0.0],
            [s6,  c6, 0.0, 0.0],
            [0.0, 0.0, 1.0, self.params.d6],
            [0.0, 0.0, 0.0, 1.0],
        ])
        transforms.append(transforms[-1] @ t56)

        return transforms

    def forward_kinematics(self, joint_angles_deg: List[float], frame: str = "local") -> CartesianPose:
        """Calculates end-effector CartesianPose in 'local' arm frame or 'cell' workcell frame."""
        transforms = self.forward_kinematics_transforms(joint_angles_deg)
        t_local = transforms[-1]

        if frame == "cell":
            t_cell = self._t_base @ t_local
            return CartesianPose.from_transform_matrix(t_cell)
        return CartesianPose.from_transform_matrix(t_local)

    # --- Geometric Jacobian ---

    def compute_jacobian(self, joint_angles_deg: List[float]) -> np.ndarray:
        """Computes 6x6 geometric Jacobian J where v = J * q_dot (v in mm/s and rad/s)."""
        transforms = self.forward_kinematics_transforms(joint_angles_deg)
        p_ee = transforms[-1][:3, 3]

        J = np.zeros((6, 6), dtype=float)

        # Axes of rotation for each joint in local base frame:
        # Joint 1: Z axis of Frame 0
        # Joint 2: Y axis of Frame 1
        # Joint 3: Y axis of Frame 2
        # Joint 4: Z axis of Frame 3
        # Joint 5: Y axis of Frame 4
        # Joint 6: Z axis of Frame 5
        axes = [
            transforms[0][:3, 2],  # J1: Z0
            transforms[1][:3, 1],  # J2: Y1
            transforms[2][:3, 1],  # J3: Y2
            transforms[3][:3, 2],  # J4: Z3
            transforms[4][:3, 1],  # J5: Y4
            transforms[5][:3, 2],  # J6: Z5
        ]
        origins = [
            transforms[0][:3, 3],
            transforms[1][:3, 3],
            transforms[2][:3, 3],
            transforms[3][:3, 3],
            transforms[4][:3, 3],
            transforms[5][:3, 3],
        ]

        for i in range(6):
            z_i = axes[i]
            p_i = origins[i]
            # Linear velocity contribution: z_i x (p_ee - p_i)
            J[:3, i] = np.cross(z_i, p_ee - p_i)
            # Angular velocity contribution: z_i
            J[3:, i] = z_i

        return J

    # --- Inverse Kinematics ---

    def inverse_kinematics(
        self,
        target_pose: CartesianPose,
        seed_joints: Optional[List[float]] = None,
        frame: str = "local",
        max_iterations: int = 100,
        pos_tolerance_mm: float = 0.5,
        rot_tolerance_rad: float = 0.05,
    ) -> Tuple[bool, List[float], float]:
        """Solves numerical Inverse Kinematics using Damped Least Squares (DLS).

        Returns:
            (success: bool, joint_angles_deg: List[float], position_error_mm: float)
        """
        # Convert target pose to local frame if given in cell frame
        if frame == "cell":
            target_mat_cell = target_pose.to_transform_matrix()
            target_mat_local = self._t_base_inv @ target_mat_cell
            target_local = CartesianPose.from_transform_matrix(target_mat_local)
        else:
            target_local = target_pose

        target_pos = np.array([target_local.x, target_local.y, target_local.z])
        target_rot = R.from_euler("xyz", [target_local.roll, target_local.pitch, target_local.yaw], degrees=True)

        # Check rough reachability
        max_reach = self.params.d1 + self.params.a2 + self.params.a3 + self.params.d4 + self.params.d5 + self.params.d6 + 50.0
        if np.linalg.norm(target_pos) > max_reach:
            return False, seed_joints or [0.0] * 6, float(np.linalg.norm(target_pos) - max_reach)

        # Candidate seeds to try
        seeds = []
        if seed_joints is not None:
            seeds.append(list(seed_joints))
        seeds.extend([
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, -30.0, 60.0, 0.0, -30.0, 0.0],
            [0.0, 30.0, -60.0, 0.0, 30.0, 0.0],
            [45.0, -20.0, 45.0, 0.0, -25.0, 0.0],
            [-45.0, -20.0, 45.0, 0.0, -25.0, 0.0],
        ])

        best_err = float("inf")
        best_q: List[float] = seeds[0]

        damping = 0.08  # DLS damping factor lambda

        for seed in seeds:
            q = np.array(seed, dtype=float)

            for _ in range(max_iterations):
                # Clamp within joint limits
                for i in range(6):
                    lo, hi = self.params.joint_limits[i]
                    q[i] = max(lo, min(hi, q[i]))

                fk_pose = self.forward_kinematics(q.tolist(), frame="local")
                current_pos = np.array([fk_pose.x, fk_pose.y, fk_pose.z])
                current_rot = R.from_euler("xyz", [fk_pose.roll, fk_pose.pitch, fk_pose.yaw], degrees=True)

                # Position error (mm)
                pos_err = target_pos - current_pos
                pos_err_norm = float(np.linalg.norm(pos_err))

                # Orientation error (rotvec in rad)
                r_diff = target_rot * current_rot.inv()
                rot_err = r_diff.as_rotvec()
                rot_err_norm = float(np.linalg.norm(rot_err))

                total_err = pos_err_norm + rot_err_norm * 10.0
                if total_err < best_err:
                    best_err = total_err
                    best_q = q.tolist()

                if pos_err_norm < pos_tolerance_mm and rot_err_norm < rot_tolerance_rad:
                    return True, q.tolist(), pos_err_norm

                # Error vector e = [dx, dy, dz, wx, wy, wz]
                e = np.concatenate([pos_err, rot_err])

                # Geometric Jacobian
                J = self.compute_jacobian(q.tolist())

                # Damped Least Squares: dq = J^T (J J^T + lambda^2 I)^-1 e
                A = J @ J.T + (damping ** 2) * np.eye(6)
                dq_rad = J.T @ np.linalg.solve(A, e)

                # Convert dq to degrees
                dq_deg = np.degrees(dq_rad)

                # Limit step size per iteration to avoid divergence (max 15 deg per step)
                max_step = 15.0
                step_norm = np.linalg.norm(dq_deg)
                if step_norm > max_step:
                    dq_deg = (dq_deg / step_norm) * max_step

                q += dq_deg

        # If loop finishes without returning, check if best found is within acceptable loose threshold
        final_fk = self.forward_kinematics(best_q, frame="local")
        final_pos = np.array([final_fk.x, final_fk.y, final_fk.z])
        final_err = float(np.linalg.norm(target_pos - final_pos))

        success = final_err <= pos_tolerance_mm
        return success, best_q, final_err


# --- Cartesian Jogging ---

def cartesian_jog(
    kinematics: ArmKinematics,
    current_joints: List[float],
    axis: str,
    step_size_mm: float = 10.0,
    rot_step_deg: float = 5.0,
    frame: str = "local",
) -> Tuple[bool, List[float], float]:
    """Applies an incremental Cartesian jog along an axis and returns new joint angles.

    Supported axes: '+X', '-X', '+Y', '-Y', '+Z', '-Z', '+Rx', '-Rx', '+Ry', '-Ry', '+Rz', '-Rz'
    """
    current_pose = kinematics.forward_kinematics(current_joints, frame=frame)
    target = CartesianPose(
        x=current_pose.x,
        y=current_pose.y,
        z=current_pose.z,
        roll=current_pose.roll,
        pitch=current_pose.pitch,
        yaw=current_pose.yaw,
    )

    axis_upper = axis.upper().strip()
    if axis_upper == "+X":
        target.x += step_size_mm
    elif axis_upper == "-X":
        target.x -= step_size_mm
    elif axis_upper == "+Y":
        target.y += step_size_mm
    elif axis_upper == "-Y":
        target.y -= step_size_mm
    elif axis_upper == "+Z":
        target.z += step_size_mm
    elif axis_upper == "-Z":
        target.z -= step_size_mm
    elif axis_upper == "+RX":
        target.roll += rot_step_deg
    elif axis_upper == "-RX":
        target.roll -= rot_step_deg
    elif axis_upper == "+RY":
        target.pitch += rot_step_deg
    elif axis_upper == "-RY":
        target.pitch -= rot_step_deg
    elif axis_upper == "+RZ":
        target.yaw += rot_step_deg
    elif axis_upper == "-RZ":
        target.yaw -= rot_step_deg
    else:
        raise ValueError(f"Unknown Cartesian jog axis: {axis}")

    return kinematics.inverse_kinematics(target, seed_joints=current_joints, frame=frame)


# --- Trajectory Interpolation ---

def interpolate_linear(
    kinematics: ArmKinematics,
    start_joints: List[float],
    target_pose: CartesianPose,
    linear_speed_mm_s: float = 50.0,
    dt_s: float = 0.05,
    frame: str = "local",
) -> List[TrajectoryWaypoint]:
    """Generates continuous Cartesian straight-line trajectory waypoints with SLERP orientation."""
    start_pose = kinematics.forward_kinematics(start_joints, frame=frame)
    p0 = np.array([start_pose.x, start_pose.y, start_pose.z])
    p1 = np.array([target_pose.x, target_pose.y, target_pose.z])

    dist = float(np.linalg.norm(p1 - p0))
    duration = max(dist / max(linear_speed_mm_s, 1.0), dt_s * 2)
    steps = max(int(duration / dt_s), 2)

    times = np.linspace(0.0, duration, steps + 1)

    r0 = R.from_euler("xyz", [start_pose.roll, start_pose.pitch, start_pose.yaw], degrees=True)
    r1 = R.from_euler("xyz", [target_pose.roll, target_pose.pitch, target_pose.yaw], degrees=True)

    # Use Slerp for orientation interpolation
    key_times = [0.0, duration]
    key_rots = R.from_quat([r0.as_quat(), r1.as_quat()])
    slerp = Slerp(key_times, key_rots)

    interpolated_rots = slerp(times)

    waypoints: List[TrajectoryWaypoint] = []
    current_seed = list(start_joints)

    for i, t in enumerate(times):
        s = t / duration
        # Linear position
        p_interp = p0 + s * (p1 - p0)
        # Slerp orientation
        euler_deg = interpolated_rots[i].as_euler("xyz", degrees=True)

        waypoint_pose = CartesianPose(
            x=float(p_interp[0]),
            y=float(p_interp[1]),
            z=float(p_interp[2]),
            roll=float(euler_deg[0]),
            pitch=float(euler_deg[1]),
            yaw=float(euler_deg[2]),
        )

        success, q_sol, _ = kinematics.inverse_kinematics(
            waypoint_pose, seed_joints=current_seed, frame=frame
        )
        if success:
            current_seed = q_sol

        waypoints.append(
            TrajectoryWaypoint(
                time_s=float(t),
                cartesian_pose=waypoint_pose,
                joint_angles=current_seed,
                linear_velocity_mm_s=linear_speed_mm_s,
            )
        )

    return waypoints


def interpolate_circular(
    kinematics: ArmKinematics,
    start_joints: List[float],
    via_pose: CartesianPose,
    end_pose: CartesianPose,
    speed_mm_s: float = 40.0,
    dt_s: float = 0.05,
    frame: str = "local",
) -> List[TrajectoryWaypoint]:
    """Generates continuous 3-point circular arc waypoints in Cartesian space."""
    start_pose = kinematics.forward_kinematics(start_joints, frame=frame)
    p1 = np.array([start_pose.x, start_pose.y, start_pose.z])
    p2 = np.array([via_pose.x, via_pose.y, via_pose.z])
    p3 = np.array([end_pose.x, end_pose.y, end_pose.z])

    # Vectors
    v12 = p2 - p1
    v13 = p3 - p1

    # Normal to circle plane
    normal = np.cross(v12, v13)
    normal_norm = float(np.linalg.norm(normal))

    # Collinear fallback to linear interpolation
    if normal_norm < 1e-4:
        logger.warning("Via point is collinear with start and end; falling back to linear path.")
        return interpolate_linear(kinematics, start_joints, end_pose, speed_mm_s, dt_s, frame)

    normal /= normal_norm

    # Solve for center of circumcircle C in the plane:
    # (C - p1) . v12 = 0.5 * ||v12||^2
    # (C - p1) . v13 = 0.5 * ||v13||^2
    # (C - p1) . normal = 0
    A = np.array([v12, v13, normal])
    b = np.array([0.5 * np.dot(v12, v12), 0.5 * np.dot(v13, v13), 0.0])
    delta = np.linalg.solve(A, b)
    center = p1 + delta
    radius = float(np.linalg.norm(p1 - center))

    # Basis vectors in circle plane
    u = (p1 - center) / radius
    w = np.cross(normal, u)

    # Angle of p2 and p3 relative to p1
    def angle_of(pt: np.ndarray) -> float:
        d = pt - center
        cos_th = np.clip(np.dot(d, u) / radius, -1.0, 1.0)
        sin_th = np.clip(np.dot(d, w) / radius, -1.0, 1.0)
        th = math.atan2(sin_th, cos_th)
        return th if th >= 0 else th + 2 * math.pi

    theta2 = angle_of(p2)
    theta3 = angle_of(p3)

    # Ensure angle goes in order p1 -> p2 -> p3
    if theta2 > theta3:
        theta3 += 2 * math.pi

    arc_length = radius * theta3
    duration = max(arc_length / max(speed_mm_s, 1.0), dt_s * 2)
    steps = max(int(duration / dt_s), 2)
    times = np.linspace(0.0, duration, steps + 1)

    r0 = R.from_euler("xyz", [start_pose.roll, start_pose.pitch, start_pose.yaw], degrees=True)
    r1 = R.from_euler("xyz", [end_pose.roll, end_pose.pitch, end_pose.yaw], degrees=True)
    slerp = Slerp([0.0, duration], R.from_quat([r0.as_quat(), r1.as_quat()]))
    interpolated_rots = slerp(times)

    waypoints: List[TrajectoryWaypoint] = []
    current_seed = list(start_joints)

    for i, t in enumerate(times):
        s = t / duration
        theta = s * theta3
        # Circle point: C + R * (cos(theta)*u + sin(theta)*w)
        p_interp = center + radius * (math.cos(theta) * u + math.sin(theta) * w)
        euler_deg = interpolated_rots[i].as_euler("xyz", degrees=True)

        waypoint_pose = CartesianPose(
            x=float(p_interp[0]),
            y=float(p_interp[1]),
            z=float(p_interp[2]),
            roll=float(euler_deg[0]),
            pitch=float(euler_deg[1]),
            yaw=float(euler_deg[2]),
        )

        success, q_sol, _ = kinematics.inverse_kinematics(
            waypoint_pose, seed_joints=current_seed, frame=frame
        )
        if success:
            current_seed = q_sol

        waypoints.append(
            TrajectoryWaypoint(
                time_s=float(t),
                cartesian_pose=waypoint_pose,
                joint_angles=current_seed,
                linear_velocity_mm_s=speed_mm_s,
            )
        )

    return waypoints


def compute_circular_via_point(
    start_pose: CartesianPose,
    end_pose: CartesianPose,
    sagitta_mm: float,
    plane_normal: Optional[np.ndarray] = None,
) -> CartesianPose:
    """Computes virtual intermediate point located at perpendicular distance (sagitta) from midpoint of start and end.

    If sagitta_mm == 0, returns midpoint.
    Default plane_normal is [0, 0, 1] (table horizontal plane).
    """
    p1 = np.array([start_pose.x, start_pose.y, start_pose.z])
    p2 = np.array([end_pose.x, end_pose.y, end_pose.z])
    midpoint = (p1 + p2) / 2.0

    chord = p2 - p1
    chord_len = float(np.linalg.norm(chord))
    if chord_len < 1e-4 or abs(sagitta_mm) < 1e-4:
        return CartesianPose(
            x=float(midpoint[0]),
            y=float(midpoint[1]),
            z=float(midpoint[2]),
            roll=(start_pose.roll + end_pose.roll) / 2.0,
            pitch=(start_pose.pitch + end_pose.pitch) / 2.0,
            yaw=(start_pose.yaw + end_pose.yaw) / 2.0,
        )

    if plane_normal is None:
        plane_normal = np.array([0.0, 0.0, 1.0])

    perp = np.cross(plane_normal, chord)
    perp_norm = float(np.linalg.norm(perp))
    if perp_norm < 1e-4:
        perp = np.cross(np.array([1.0, 0.0, 0.0]), chord)
        perp_norm = float(np.linalg.norm(perp))

    perp_unit = perp / perp_norm
    via_pt = midpoint + sagitta_mm * perp_unit

    return CartesianPose(
        x=float(via_pt[0]),
        y=float(via_pt[1]),
        z=float(via_pt[2]),
        roll=(start_pose.roll + end_pose.roll) / 2.0,
        pitch=(start_pose.pitch + end_pose.pitch) / 2.0,
        yaw=(start_pose.yaw + end_pose.yaw) / 2.0,
    )

