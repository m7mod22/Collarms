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

import atexit
import logging
import math
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Union

import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

logger = logging.getLogger(__name__)

_IK_EXECUTOR = ThreadPoolExecutor(max_workers=6, thread_name_prefix="IKSolver")
atexit.register(lambda: _IK_EXECUTOR.shutdown(wait=False))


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
    """Geometric link parameters and mounting transform matching Collarms 6-DOF CAD URDF."""

    arm_name: str
    # Base mounting transform relative to cell frame (0, 0, 0)
    base_x: float = 0.0
    base_y: float = 0.0
    base_z: float = 0.0
    base_roll: float = 0.0
    base_pitch: float = 0.0
    base_yaw: float = 0.0

    # Horizontal reach at zero pose including 200 mm gripper rod (~830.2 mm from J1 center)
    gripper_length_mm: float = 200.0
    reach_mm: float = 830.19
    d1: float = 203.54   # J1->J2 vertical height (base height 22.1 + 203.54 = 225.64 mm)
    a2: float = 305.0    # J2->J3 shoulder-to-elbow length
    a3: float = 244.7    # J3->J5 effective forearm length
    d4: float = 34.0     # J5->J6 wrist offset
    d5: float = 32.4     # J6->LINK7 flange face
    d6: float = 200.0    # Gripper rod length beyond flange

    # Per-joint axis sign (+1 nominal CAD axis, -1 inverted direction)
    joint_signs: Optional[Tuple[int, ...]] = None

    # Joint limits (min_deg, max_deg) measured from horizontal zero posture
    joint_limits: Optional[List[Tuple[float, float]]] = None

    def __post_init__(self) -> None:
        is_arm_b = "b" in self.arm_name.lower()
        if self.base_x == 0.0:
            if not is_arm_b:
                self.base_x = -500.0
            else:
                self.base_x = 500.0
                if self.base_yaw == 0.0:
                    self.base_yaw = 180.0
        if self.joint_signs is None:
            # Arm A inverts J2, J3, J5; Arm B inverts J1, J2, J3, J5
            self.joint_signs = (-1, -1, -1, 1, -1, 1) if is_arm_b else (1, -1, -1, 1, -1, 1)
        if self.joint_limits is None:
            j2_limits = (-30.0, 170.0) if self.joint_signs[1] >= 0 else (-170.0, 30.0)
            j3_limits = (-140.0, 140.0)
            self.joint_limits = [
                (-200.0, 200.0),  # J1: Base Yaw
                j2_limits,        # J2: Shoulder Pitch from horizontal
                j3_limits,        # J3: Elbow Pitch from horizontal
                (-200.0, 200.0),  # J4: Wrist 1 Roll
                (-170.0, 170.0),  # J5: Wrist 2 Pitch
                (-200.0, 200.0),  # J6: Wrist 3 Roll
            ]
        self.reach_mm = 630.19 + float(self.gripper_length_mm)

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


def default_ready_angles(arm_name: str) -> List[float]:
    """Return tucked home/ready joint angles (deg) matching J2/J3 signs."""
    signs = ArmKinematicParams(arm_name=arm_name).joint_signs
    j2_home = -170.0 if signs[1] < 0 else 170.0
    j3_home = 140.0 if signs[2] < 0 else -140.0
    return [0.0, j2_home, j3_home, 0.0, 0.0, 0.0]


@dataclass
class TrajectoryWaypoint:
    """A timestamped waypoint along a trajectory."""

    time_s: float
    cartesian_pose: CartesianPose
    joint_angles: List[float]
    linear_velocity_mm_s: float = 0.0


class ArmKinematics:
    """Forward & Inverse Kinematics solver matching the SolidWorks ARM.urdf CAD model."""

    # Base shift so Joint 1 turret axis sits at (0, 0, 0) in local arm coordinates
    CAD_BASE_SHIFT_XYZ_M = [0.00026366, 0.075, 0.0]

    # Exact joint origins (meters) and CAD->Horizontal zero RPY (rad) from ARM.urdf
    CAD_JOINTS_XYZ = [
        [-0.00026366, -0.075, 0.0221],
        [0.068098, 0.0605, 0.20354],
        [0.2669, -0.0389, 0.1476],
        [-0.033698, 0.04205, -0.0041323],
        [0.24247, 0.033619, 0.032731],
        [0.014206, -0.033653, -0.00086701],
    ]
    CAD_JOINTS_RPY = [
        [0.0, 0.0, 0.0],
        [0.0, 0.505156, 0.0],
        [0.0, -0.383133, 0.0],
        [0.0, 0.0, 0.0],
        [-0.000263, 0.027547, 0.002416],
        [0.0, 0.0, 0.0],
    ]
    # Arm A nominal joint axes in each child link frame (Arbitrary unit 3D vectors)
    CAD_JOINT_AXES = [
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.99256, 0.0, 0.12172],
        [0.01073, -0.99611, -0.087502],
        [0.98883, -0.0024379, 0.14901],
    ]
    CAD_GRIPPER_MOUNT_XYZ = [0.032038, -0.000079, 0.004828]
    CAD_GRIPPER_MOUNT_RPY = [0.016359, 1.421209, 0.014078]

    def __init__(self, params: ArmKinematicParams) -> None:
        self.params = params
        self._t_base = params.base_matrix()
        self._t_base_inv = np.linalg.inv(self._t_base)
        self._signs = tuple(int(s) for s in (params.joint_signs or (1, 1, 1, 1, 1, 1)))

        self._t_base_shift = np.eye(4, dtype=float)
        self._t_base_shift[:3, 3] = np.array(self.CAD_BASE_SHIFT_XYZ_M, dtype=float) * 1000.0

        self._joint_orig_mats: List[np.ndarray] = []
        self._joint_axes_u: List[np.ndarray] = []
        self._joint_skews: List[np.ndarray] = []
        self._joint_skews_sq: List[np.ndarray] = []

        for i in range(6):
            t_orig = np.eye(4, dtype=float)
            t_orig[:3, :3] = R.from_euler("xyz", self.CAD_JOINTS_RPY[i], degrees=False).as_matrix()
            t_orig[:3, 3] = np.array(self.CAD_JOINTS_XYZ[i], dtype=float) * 1000.0
            self._joint_orig_mats.append(t_orig)

            u = np.array(self.CAD_JOINT_AXES[i], dtype=float)
            u /= np.linalg.norm(u)
            if self._signs[i] < 0:
                u = -u
            self._joint_axes_u.append(u)
            k = np.array([
                [0.0, -u[2], u[1]],
                [u[2], 0.0, -u[0]],
                [-u[1], u[0], 0.0],
            ], dtype=float)
            self._joint_skews.append(k)
            self._joint_skews_sq.append(k @ k)

        self._gripper_mount_mat = np.eye(4, dtype=float)
        self._gripper_mount_mat[:3, :3] = R.from_euler("xyz", self.CAD_GRIPPER_MOUNT_RPY, degrees=False).as_matrix()
        self._gripper_mount_mat[:3, 3] = np.array(self.CAD_GRIPPER_MOUNT_XYZ, dtype=float) * 1000.0

        t_grip_tip = np.eye(4, dtype=float)
        t_grip_tip[2, 3] = float(getattr(params, "gripper_length_mm", 200.0))
        self._ee_mat = self._gripper_mount_mat @ t_grip_tip

    def _rodrigues_4x4(self, joint_idx: int, q_rad: float) -> np.ndarray:
        c = math.cos(q_rad)
        s = math.sin(q_rad)
        r3 = np.eye(3, dtype=float) + s * self._joint_skews[joint_idx] + (1.0 - c) * self._joint_skews_sq[joint_idx]
        m = np.eye(4, dtype=float)
        m[:3, :3] = r3
        return m

    # --- Forward Kinematics ---

    def forward_kinematics_transforms(self, joint_angles_deg: List[float]) -> List[np.ndarray]:
        """Return transforms [T_base_link, T_link2..T_link7, T_gripper_mount, T_ee] in local arm frame."""
        t_curr = self._t_base_shift.copy()
        transforms = [t_curr.copy()]

        for i in range(6):
            r_j = self._rodrigues_4x4(i, math.radians(float(joint_angles_deg[i])))
            t_curr = t_curr @ self._joint_orig_mats[i] @ r_j
            transforms.append(t_curr.copy())

        transforms.append(t_curr @ self._gripper_mount_mat)
        transforms.append(t_curr @ self._ee_mat)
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

    def _fk_ee_and_jacobian(self, q_deg: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Single-pass fast computation of local 4x4 EE transform and 6x6 geometric Jacobian."""
        t_curr = self._t_base_shift.copy()
        joint_axes: List[np.ndarray] = []
        joint_origins: List[np.ndarray] = []

        for i in range(6):
            t_pivot = t_curr @ self._joint_orig_mats[i]
            joint_axes.append(t_pivot[:3, :3] @ self._joint_axes_u[i])
            joint_origins.append(t_pivot[:3, 3])

            r_j = self._rodrigues_4x4(i, math.radians(float(q_deg[i])))
            t_curr = t_pivot @ r_j

        t_ee = t_curr @ self._ee_mat
        p_ee = t_ee[:3, 3]

        J = np.zeros((6, 6), dtype=float)
        for i in range(6):
            J[:3, i] = np.cross(joint_axes[i], p_ee - joint_origins[i])
            J[3:, i] = joint_axes[i]

        return t_ee, J

    def compute_jacobian(self, joint_angles_deg: List[float]) -> np.ndarray:
        """Computes 6x6 geometric Jacobian J where v = J * q_dot (v in mm/s and rad/s)."""
        _, J = self._fk_ee_and_jacobian(np.asarray(joint_angles_deg, dtype=float))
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
        """Solves numerical Inverse Kinematics in parallel across candidate seeds using DLS.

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

        target_pos = np.array([target_local.x, target_local.y, target_local.z], dtype=float)
        target_rot_mat = R.from_euler(
            "xyz", [target_local.roll, target_local.pitch, target_local.yaw], degrees=True
        ).as_matrix()

        # Check rough reachability relative to shoulder turret pivot (0, 0, d1)
        shoulder_pivot = np.array([0.0, 0.0, float(getattr(self.params, "d1", 203.54))], dtype=float)
        max_reach = getattr(self.params, "reach_mm", 830.19) + 50.0
        dist_from_shoulder = float(np.linalg.norm(target_pos - shoulder_pivot))
        if dist_from_shoulder > max_reach:
            return False, seed_joints or [0.0] * 6, dist_from_shoulder - max_reach

        # Candidate seeds to solve in parallel
        seeds: List[List[float]] = []
        if seed_joints is not None:
            seeds.append(list(seed_joints))
        s1, s2, s3, _, s5, _ = (self._signs + (1, 1, 1, 1, 1, 1))[:6]
        seeds.extend([
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 45.0 * s2, -30.0 * s3, 0.0, 0.0, 0.0],
            [0.0, 60.0 * s2, -45.0 * s3, 0.0, -15.0 * s5, 0.0],
            [45.0 * s1, 35.0 * s2, -30.0 * s3, 0.0, 0.0, 0.0],
            [-45.0 * s1, 35.0 * s2, -30.0 * s3, 0.0, 0.0, 0.0],
        ])

        damping_sq = 0.08 ** 2
        eye6 = np.eye(6, dtype=float)
        limits = self.params.joint_limits
        seed_ref = np.array(seed_joints, dtype=float) if seed_joints is not None else None

        def _solve_seed(seed: List[float]) -> Tuple[bool, List[float], float, float, float]:
            q = np.array(seed, dtype=float)
            local_best_err = float("inf")
            local_best_pos_err = float("inf")
            local_best_q = q.tolist()

            for _ in range(max_iterations):
                for i in range(6):
                    lo, hi = limits[i]
                    if q[i] < lo:
                        q[i] = lo
                    elif q[i] > hi:
                        q[i] = hi

                t_ee, J = self._fk_ee_and_jacobian(q)
                pos_err = target_pos - t_ee[:3, 3]
                pos_err_norm = float(np.linalg.norm(pos_err))

                r_diff_mat = target_rot_mat @ t_ee[:3, :3].T
                rot_err = R.from_matrix(r_diff_mat).as_rotvec()
                rot_err_norm = float(np.linalg.norm(rot_err))

                total_err = pos_err_norm + rot_err_norm * 10.0
                if total_err < local_best_err:
                    local_best_err = total_err
                    local_best_pos_err = pos_err_norm
                    local_best_q = q.tolist()

                if pos_err_norm < pos_tolerance_mm and rot_err_norm < rot_tolerance_rad:
                    q_list = q.tolist()
                    disp = float(np.linalg.norm(q - seed_ref)) if seed_ref is not None else 0.0
                    return True, q_list, pos_err_norm, total_err, disp

                e = np.concatenate([pos_err, rot_err])
                A = J @ J.T + damping_sq * eye6
                dq_rad = J.T @ np.linalg.solve(A, e)
                dq_deg = np.degrees(dq_rad)

                step_norm = float(np.linalg.norm(dq_deg))
                if step_norm > 15.0:
                    dq_deg = (dq_deg / step_norm) * 15.0

                q += dq_deg

            disp = float(np.linalg.norm(np.array(local_best_q) - seed_ref)) if seed_ref is not None else 0.0
            return (
                local_best_pos_err <= pos_tolerance_mm,
                local_best_q,
                local_best_pos_err,
                local_best_err,
                disp,
            )

        # Solve all candidate seeds in parallel
        results = list(_IK_EXECUTOR.map(_solve_seed, seeds))

        # Prefer converged solution closest to seed_joints (keeps arm configuration smooth);
        # otherwise fall back to lowest total error
        converged = [r for r in results if r[0]]
        if converged:
            if seed_ref is not None:
                best = min(converged, key=lambda r: (r[4], r[3]))
            else:
                best = min(converged, key=lambda r: r[3])
            return True, best[1], best[2]

        best = min(results, key=lambda r: r[3])
        return best[2] <= pos_tolerance_mm, best[1], best[2]

    def solve_position_fixed_wrist(
        self,
        target_xyz_mm: List[float] | Tuple[float, float, float] | np.ndarray,
        fixed_j5_deg: float,
        fixed_j6_deg: float,
        seed_joints: Optional[List[float]] = None,
        frame: str = "local",
        max_iterations: int = 40,
        pos_tolerance_mm: float = 0.5,
    ) -> Tuple[bool, List[float], float]:
        """Hybrid 4+2 IK: holds J5 (Pitch) & J6 (Roll) fixed and solves J1-J4 for XYZ position.

        Returns:
            (success: bool, joint_angles_deg: List[float], position_error_mm: float)
        """
        target_pt = np.asarray(target_xyz_mm, dtype=float).reshape(3)
        if frame == "cell":
            p_hom = np.array([target_pt[0], target_pt[1], target_pt[2], 1.0], dtype=float)
            target_pos = (self._t_base_inv @ p_hom)[:3]
        else:
            target_pos = target_pt

        limits = self.params.joint_limits
        q5 = max(limits[4][0], min(limits[4][1], float(fixed_j5_deg)))
        q6 = max(limits[5][0], min(limits[5][1], float(fixed_j6_deg)))

        q = np.array(seed_joints if seed_joints is not None else [0.0] * 6, dtype=float)
        q_seed_14 = q[:4].copy()
        q[4] = q5
        q[5] = q6

        damping_sq = 0.08 ** 2
        eye3 = np.eye(3, dtype=float)
        eye4 = np.eye(4, dtype=float)

        best_err = float("inf")
        best_q = q.tolist()

        for _ in range(max_iterations):
            for i in range(4):
                lo, hi = limits[i]
                if q[i] < lo:
                    q[i] = lo
                elif q[i] > hi:
                    q[i] = hi
            q[4] = q5
            q[5] = q6

            t_ee, J = self._fk_ee_and_jacobian(q)
            pos_err = target_pos - t_ee[:3, 3]
            err_norm = float(np.linalg.norm(pos_err))

            if err_norm < best_err:
                best_err = err_norm
                best_q = q.tolist()

            if err_norm <= pos_tolerance_mm:
                return True, q.tolist(), err_norm

            # 3x4 positional Jacobian for J1..J4 with null-space posture regularization
            J_pos = J[:3, :4]
            A = J_pos @ J_pos.T + damping_sq * eye3
            J_pinv = J_pos.T @ np.linalg.inv(A)
            dq_task_rad = J_pinv @ pos_err
            null_proj = eye4 - J_pinv @ J_pos
            dq_null_deg = -0.05 * (null_proj @ (q[:4] - q_seed_14))
            dq_deg = np.degrees(dq_task_rad) + dq_null_deg

            step_norm = float(np.linalg.norm(dq_deg))
            if step_norm > 15.0:
                dq_deg = (dq_deg / step_norm) * 15.0

            q[:4] += dq_deg

        # Final clamp & evaluate best candidate
        for i in range(4):
            lo, hi = limits[i]
            best_q[i] = max(lo, min(hi, float(best_q[i])))
        best_q[4] = q5
        best_q[5] = q6
        return best_err <= pos_tolerance_mm, best_q, best_err


@dataclass
class DeltaKinematicParams:
    """Geometric parameters for the 3-DOF passive Delta controller mechanism (mm, deg)."""

    Rb: float = 130.0
    Rp: float = 65.0
    rf: float = 230.0
    re: float = 230.0
    phi_deg: Tuple[float, float, float] = (-90.0, 30.0, 150.0)
    theta_limits_deg: Tuple[float, float] = (0.0, 90.0)
    home_d: Tuple[float, float, float] = (0.0, 0.0, -340.0)


class DeltaKinematics:
    """Forward Kinematics, Inverse Kinematics, and Jacobian for a 3-DOF Delta robot."""

    def __init__(self, params: Optional[DeltaKinematicParams] = None) -> None:
        self.params = params or DeltaKinematicParams()

    def forward_kinematics(self, theta_deg: List[float] | Tuple[float, float, float] | np.ndarray) -> Optional[np.ndarray]:
        """Compute pen platform [x, y, z] in mm from 3 motor angles (deg) via sphere intersection.

        Returns None when the sphere intersection fails or the configuration is degenerate.
        """
        th = np.radians(np.asarray(theta_deg, dtype=float).reshape(3))
        dp = self.params
        phi = np.radians(np.asarray(dp.phi_deg, dtype=float))

        centers = np.zeros((3, 3), dtype=float)
        for i in range(3):
            u = np.array([math.cos(phi[i]), math.sin(phi[i]), 0.0], dtype=float)
            centers[i, :] = (dp.Rb - dp.Rp + dp.rf * math.cos(th[i])) * u + np.array(
                [0.0, 0.0, -dp.rf * math.sin(th[i])], dtype=float
            )

        v12 = centers[1] - centers[0]
        d = float(np.linalg.norm(v12))
        if d < 1e-9:
            return None
        ex = v12 / d

        v13 = centers[2] - centers[0]
        ii = float(np.dot(ex, v13))
        ey = v13 - ii * ex
        ny = float(np.linalg.norm(ey))
        if ny < 1e-9:
            return None
        ey = ey / ny
        jj = float(np.dot(ey, v13))
        if abs(jj) < 1e-9:
            return None
        ez = np.cross(ex, ey)

        x = d / 2.0
        y = (ii * ii + jj * jj) / (2.0 * jj) - (ii / jj) * x
        z2 = dp.re * dp.re - x * x - y * y
        if z2 < 0.0:
            return None
        zs = math.sqrt(z2)

        p1 = centers[0] + x * ex + y * ey + zs * ez
        p2 = centers[0] + x * ex + y * ey - zs * ez
        # Select the suspended pen branch below the base plane
        return p1 if p1[2] < p2[2] else p2

    def inverse_kinematics(self, p_mm: List[float] | Tuple[float, float, float] | np.ndarray) -> Optional[np.ndarray]:
        """Compute 3 Delta motor angles (deg) from pen position [x, y, z] in mm.

        Returns None when unreachable or outside theta_limits_deg.
        """
        p = np.asarray(p_mm, dtype=float).reshape(3)
        dp = self.params
        phi = np.radians(np.asarray(dp.phi_deg, dtype=float))
        th_deg = np.zeros(3, dtype=float)
        th_lo, th_hi = dp.theta_limits_deg

        for i in range(3):
            u = np.array([math.cos(phi[i]), math.sin(phi[i]), 0.0], dtype=float)
            vt = np.array([-math.sin(phi[i]), math.cos(phi[i]), 0.0], dtype=float)
            xr = float(np.dot(u, p))
            yt = float(np.dot(vt, p))
            z = float(p[2])
            a = xr + dp.Rp - dp.Rb
            A = -2.0 * dp.rf * a
            B = 2.0 * dp.rf * z
            C = dp.re * dp.re - dp.rf * dp.rf - a * a - yt * yt - z * z
            rho = math.hypot(A, B)
            if rho < 1e-9 or abs(C) > rho:
                return None
            base = math.atan2(B, A)
            delta = math.acos(max(-1.0, min(1.0, C / rho)))
            cands = (base - delta, base + delta)

            chosen = None
            for cand in cands:
                elbow_outward = (dp.Rb + dp.rf * math.cos(cand)) - (xr + dp.Rp) > 0.0
                if elbow_outward:
                    # Wrap to [-pi, pi]
                    ang_rad = math.atan2(math.sin(cand), math.cos(cand))
                    ang_deg = math.degrees(ang_rad)
                    if th_lo <= ang_deg <= th_hi:
                        chosen = ang_deg
                        break
            if chosen is None:
                return None
            th_deg[i] = chosen

        return th_deg

    def compute_jacobian(self, theta_deg: List[float] | Tuple[float, float, float] | np.ndarray) -> Optional[np.ndarray]:
        """Compute 3x3 Jacobian d(pen_xyz)/d(theta_rad) in mm/rad via central difference."""
        th_deg = np.asarray(theta_deg, dtype=float).reshape(3)
        h_rad = 1e-5
        h_deg = math.degrees(h_rad)
        J = np.zeros((3, 3), dtype=float)
        for i in range(3):
            e = np.zeros(3, dtype=float)
            e[i] = h_deg
            p_plus = self.forward_kinematics(th_deg + e)
            p_minus = self.forward_kinematics(th_deg - e)
            if p_plus is None or p_minus is None:
                return None
            J[:, i] = (p_plus - p_minus) / (2.0 * h_rad)
        return J

    def condition_number(self, theta_deg: List[float] | Tuple[float, float, float] | np.ndarray) -> float:
        """Return Jacobian condition number kappa(J) or inf near singularities."""
        J = self.compute_jacobian(theta_deg)
        if J is None:
            return float("inf")
        try:
            return float(np.linalg.cond(J))
        except np.linalg.LinAlgError:
            return float("inf")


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

