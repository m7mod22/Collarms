"""Unit tests for 6-DOF kinematics engine (FK, IK, Cartesian jog, trajectory interpolation)."""

import math
import pytest
import numpy as np

from app.core.kinematics import (
    CartesianPose,
    JointPose,
    ArmKinematics,
    ArmKinematicParams,
    cartesian_jog,
    interpolate_linear,
    interpolate_circular,
    compute_circular_via_point,
)


@pytest.fixture
def arm_a_kinematics() -> ArmKinematics:
    """Fixture for Arm A with base transform (-250, 0, 0, yaw=0)."""
    params = ArmKinematicParams(
        arm_name="arm_a",
        base_x=-250.0,
        base_y=0.0,
        base_z=0.0,
        base_roll=0.0,
        base_pitch=0.0,
        base_yaw=0.0,
    )
    return ArmKinematics(params)


@pytest.fixture
def arm_b_kinematics() -> ArmKinematics:
    """Fixture for Arm B with base transform (+250, 0, 0, yaw=180)."""
    params = ArmKinematicParams(
        arm_name="arm_b",
        base_x=250.0,
        base_y=0.0,
        base_z=0.0,
        base_roll=0.0,
        base_pitch=0.0,
        base_yaw=180.0,
    )
    return ArmKinematics(params)


class TestCartesianPose:
    def test_pose_matrix_roundtrip(self):
        pose = CartesianPose(x=150.0, y=-50.0, z=300.0, roll=10.0, pitch=-20.0, yaw=45.0)
        mat = pose.to_transform_matrix()
        assert mat.shape == (4, 4)
        recovered = CartesianPose.from_transform_matrix(mat)
        assert pytest.approx(recovered.x, abs=1e-2) == pose.x
        assert pytest.approx(recovered.y, abs=1e-2) == pose.y
        assert pytest.approx(recovered.z, abs=1e-2) == pose.z
        assert pytest.approx(recovered.roll, abs=1e-1) == pose.roll
        assert pytest.approx(recovered.pitch, abs=1e-1) == pose.pitch
        assert pytest.approx(recovered.yaw, abs=1e-1) == pose.yaw

    def test_pose_distance(self):
        p1 = CartesianPose(0, 0, 0, 0, 0, 0)
        p2 = CartesianPose(3, 4, 0, 0, 0, 0)
        assert pytest.approx(p1.distance_to(p2)) == 5.0


class TestForwardKinematics:
    def test_fk_zero_pose_local(self, arm_a_kinematics):
        # At zero angles, CAD arm is fully horizontal along +X with 200 mm gripper rod
        joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        pose_local = arm_a_kinematics.forward_kinematics(joints, frame="local")

        assert isinstance(pose_local, CartesianPose)
        assert pytest.approx(pose_local.x, abs=1.5) == arm_a_kinematics.params.reach_mm
        assert pytest.approx(pose_local.z, abs=1.5) == 225.64

    def test_fk_cell_frame_transform(self, arm_a_kinematics, arm_b_kinematics):
        joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        # Arm A at base_x=-250 facing +X -> horizontal TCP at -250 + 832.5 = +582.5 mm
        pose_a_cell = arm_a_kinematics.forward_kinematics(joints, frame="cell")
        assert pytest.approx(pose_a_cell.x, abs=1.5) == -250.0 + arm_a_kinematics.params.reach_mm

        # Arm B at base_x=+250 facing -X (yaw=180) -> horizontal TCP at +250 - 832.5 = -582.5 mm
        pose_b_cell = arm_b_kinematics.forward_kinematics(joints, frame="cell")
        assert pytest.approx(pose_b_cell.x, abs=1.5) == 250.0 - arm_b_kinematics.params.reach_mm

        # Inverted J2 on both Arm A and Arm B: -35 deg pitches upward to equal height
        p_a_up = arm_a_kinematics.forward_kinematics([0.0, -35.0, 0.0, 0.0, 0.0, 0.0], frame="cell")
        p_b_up = arm_b_kinematics.forward_kinematics([0.0, -35.0, 0.0, 0.0, 0.0, 0.0], frame="cell")
        assert pytest.approx(p_a_up.z, abs=0.5) == p_b_up.z

        # Inverted Arm B J1 (+25 deg) matches Arm A J1 (+25 deg) cell +Y lateral sweep
        p_a_j1 = arm_a_kinematics.forward_kinematics([25.0, 0.0, 0.0, 0.0, 0.0, 0.0], frame="cell")
        p_b_j1 = arm_b_kinematics.forward_kinematics([25.0, 0.0, 0.0, 0.0, 0.0, 0.0], frame="cell")
        assert p_a_j1.y > 0.0
        assert p_b_j1.y > 0.0


class TestInverseKinematics:
    def test_ik_consistency_with_fk(self, arm_a_kinematics):
        # Pick arbitrary valid joint angles within normal workspace
        test_joints = [20.0, -30.0, 45.0, 15.0, -25.0, 10.0]
        target_pose = arm_a_kinematics.forward_kinematics(test_joints, frame="local")

        # Solve IK seeded near zero or with test_joints
        success, solved_joints, err = arm_a_kinematics.inverse_kinematics(
            target_pose,
            seed_joints=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            frame="local"
        )
        assert success is True
        assert err < 0.5  # Position error under 0.5 mm

        # Verify forward kinematics of solved joints reaches target pose
        achieved_pose = arm_a_kinematics.forward_kinematics(solved_joints, frame="local")
        assert pytest.approx(achieved_pose.x, abs=1.0) == target_pose.x
        assert pytest.approx(achieved_pose.y, abs=1.0) == target_pose.y
        assert pytest.approx(achieved_pose.z, abs=1.0) == target_pose.z

    def test_ik_unreachable_target(self, arm_a_kinematics):
        # Target beyond max arm reach (e.g. 5000 mm away)
        out_of_reach = CartesianPose(x=5000.0, y=0.0, z=0.0, roll=0, pitch=0, yaw=0)
        success, solved_joints, err = arm_a_kinematics.inverse_kinematics(out_of_reach, frame="local")
        assert success is False


class TestCartesianJogging:
    def test_jog_z_positive(self, arm_a_kinematics):
        current_joints = [10.0, -20.0, 30.0, 0.0, -10.0, 0.0]
        start_pose = arm_a_kinematics.forward_kinematics(current_joints, frame="local")

        success, new_joints, err = cartesian_jog(
            arm_a_kinematics,
            current_joints=current_joints,
            axis="+Z",
            step_size_mm=15.0,
            frame="local"
        )
        assert success is True
        end_pose = arm_a_kinematics.forward_kinematics(new_joints, frame="local")
        assert pytest.approx(end_pose.z, abs=0.5) == start_pose.z + 15.0
        assert pytest.approx(end_pose.x, abs=0.5) == start_pose.x
        assert pytest.approx(end_pose.y, abs=0.5) == start_pose.y


class TestTrajectoryInterpolation:
    def test_linear_interpolation(self, arm_a_kinematics):
        q_start = [0.0, -60.0, -60.0, 0.0, 0.0, 0.0]
        start_pose = arm_a_kinematics.forward_kinematics(q_start, frame="local")
        target_pose = CartesianPose(
            x=start_pose.x + 40.0,
            y=start_pose.y + 20.0,
            z=start_pose.z - 30.0,
            roll=start_pose.roll,
            pitch=start_pose.pitch,
            yaw=start_pose.yaw,
        )

        waypoints = interpolate_linear(
            arm_a_kinematics,
            start_joints=q_start,
            target_pose=target_pose,
            linear_speed_mm_s=50.0,
            dt_s=0.05,
            frame="local"
        )
        assert len(waypoints) > 2

        # Check start and end of trajectory
        first_wp = waypoints[0]
        last_wp = waypoints[-1]
        p_first = arm_a_kinematics.forward_kinematics(first_wp.joint_angles, frame="local")
        p_last = arm_a_kinematics.forward_kinematics(last_wp.joint_angles, frame="local")

        assert pytest.approx(p_first.x, abs=1.0) == start_pose.x
        assert pytest.approx(p_last.x, abs=1.5) == target_pose.x
        assert pytest.approx(p_last.y, abs=1.5) == target_pose.y
        assert pytest.approx(p_last.z, abs=1.5) == target_pose.z

    def test_circular_interpolation(self, arm_a_kinematics):
        q_start = [0.0, -30.0, 45.0, 0.0, 15.0, 0.0]
        p1 = arm_a_kinematics.forward_kinematics(q_start, frame="local")
        # 3 points forming a circular arc in the XY plane
        p2 = CartesianPose(p1.x + 20.0, p1.y + 20.0, p1.z, p1.roll, p1.pitch, p1.yaw)
        p3 = CartesianPose(p1.x + 40.0, p1.y, p1.z, p1.roll, p1.pitch, p1.yaw)

        waypoints = interpolate_circular(
            arm_a_kinematics,
            start_joints=q_start,
            via_pose=p2,
            end_pose=p3,
            speed_mm_s=40.0,
            dt_s=0.05,
            frame="local"
        )
        assert len(waypoints) >= 3
        # End waypoint should reach p3
        last_p = arm_a_kinematics.forward_kinematics(waypoints[-1].joint_angles, frame="local")
        assert pytest.approx(last_p.x, abs=2.0) == p3.x
        assert pytest.approx(last_p.y, abs=2.0) == p3.y
        assert pytest.approx(last_p.z, abs=2.0) == p3.z

    def test_compute_circular_via_point_offset(self):
        p1 = CartesianPose(x=100.0, y=0.0, z=200.0)
        p2 = CartesianPose(x=200.0, y=0.0, z=200.0)

        # Sagitta = 25 mm perpendicularly from center (midpoint is at (150, 0, 200))
        via = compute_circular_via_point(p1, p2, sagitta_mm=25.0)

        # Midpoint X=150, Z=200. Perpendicular along Y axis in XY plane
        assert pytest.approx(via.x, abs=1e-2) == 150.0
        assert pytest.approx(via.z, abs=1e-2) == 200.0
        assert pytest.approx(abs(via.y), abs=1e-2) == 25.0

    def test_parallel_ik_multi_seed_and_local_continuity(self, arm_a_kinematics):
        # 1. Pose reachable via parallel seed search
        target_q = [35.0, -25.0, 50.0, 10.0, -20.0, 5.0]
        target_pose = arm_a_kinematics.forward_kinematics(target_q, frame="local")
        ok, sol, err = arm_a_kinematics.inverse_kinematics(target_pose, seed_joints=[0.0] * 6, frame="local")
        assert ok is True
        assert err < 0.5

        # 2. Local jog keeps joint configuration close to current joints (no branch flip)
        ok_jog, jog_q, jog_err = cartesian_jog(
            arm_a_kinematics,
            current_joints=target_q,
            axis="+X",
            step_size_mm=10.0,
            frame="local",
        )
        assert ok_jog is True
        assert jog_err < 0.5
        max_joint_jump = max(abs(a - b) for a, b in zip(jog_q, target_q))
        assert max_joint_jump < 20.0


class TestDeltaAndHybridKinematics:
    def test_delta_ik_fk_roundtrip_and_jacobian(self):
        from app.core.kinematics import DeltaKinematicParams, DeltaKinematics

        dp = DeltaKinematicParams()
        assert (dp.Rb, dp.Rp, dp.rf, dp.re) == (130.0, 65.0, 230.0, 230.0)
        delta = DeltaKinematics(dp)
        for pt in ([0.0, 0.0, -340.0], [25.0, -15.0, -330.0], [-20.0, 30.0, -360.0]):
            th = delta.inverse_kinematics(pt)
            assert th is not None
            p_rec = delta.forward_kinematics(th)
            assert p_rec is not None
            assert np.allclose(p_rec, pt, atol=1e-3)
            kappa = delta.condition_number(th)
            assert math.isfinite(kappa) and 1.0 <= kappa < 20.0

    def test_delta_out_of_workspace_rejected(self):
        from app.core.kinematics import DeltaKinematicParams, DeltaKinematics

        delta = DeltaKinematics(DeltaKinematicParams())
        assert delta.inverse_kinematics([500.0, 0.0, -200.0]) is None

    def test_solve_position_fixed_wrist_locks_j5_j6(self, arm_a_kinematics):
        seed_q = [15.0, -25.0, 50.0, 5.0, -10.0, 12.0]
        base_pose = arm_a_kinematics.forward_kinematics(seed_q, frame="local")
        target_xyz = [base_pose.x + 15.0, base_pose.y - 10.0, base_pose.z + 10.0]

        desired_j5 = 24.5
        desired_j6 = -42.0
        ok, sol_q, err_mm = arm_a_kinematics.solve_position_fixed_wrist(
            target_xyz,
            fixed_j5_deg=desired_j5,
            fixed_j6_deg=desired_j6,
            seed_joints=seed_q,
            frame="local",
        )
        assert ok is True
        assert err_mm < 0.5
        assert sol_q[4] == pytest.approx(desired_j5, abs=1e-6)
        assert sol_q[5] == pytest.approx(desired_j6, abs=1e-6)

        reached = arm_a_kinematics.forward_kinematics(sol_q, frame="local")
        assert reached.x == pytest.approx(target_xyz[0], abs=0.5)
        assert reached.y == pytest.approx(target_xyz[1], abs=0.5)
        assert reached.z == pytest.approx(target_xyz[2], abs=0.5)

