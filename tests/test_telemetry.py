"""Unit tests for Telemetry, Health Diagnostics, and SQLite Monitoring Database."""

import os
import tempfile
import time
import pytest

from app.core.telemetry import (
    MotorHealthStatus,
    SystemHealthStatus,
    MotorTelemetrySample,
    evaluate_motor_health,
    evaluate_system_health,
    TelemetryDatabase,
    TelemetryManager,
    CycleOverlayData,
)


@pytest.fixture
def temp_db_path(tmp_path):
    return str(tmp_path / "telemetry_test.db")


class TestHealthEvaluator:
    def test_perfect_health(self):
        sample = MotorTelemetrySample(
            arm="arm_a",
            joint_id=1,
            target_deg=45.0,
            actual_deg=45.05,
            current_ma=500.0,
            voltage_v=24.0,
            temperature_c=35.0,
            lost_steps=0,
        )
        status = evaluate_motor_health(sample)
        assert status == MotorHealthStatus.PERFECT

    def test_good_health_moderate_temp(self):
        sample = MotorTelemetrySample(
            arm="arm_a",
            joint_id=2,
            target_deg=0.0,
            actual_deg=0.4,
            current_ma=1200.0,
            voltage_v=24.0,
            temperature_c=58.0,
            lost_steps=2,
        )
        status = evaluate_motor_health(sample)
        assert status == MotorHealthStatus.GOOD

    def test_poor_health_high_lost_steps(self):
        sample = MotorTelemetrySample(
            arm="arm_b",
            joint_id=3,
            target_deg=0.0,
            actual_deg=1.2,
            current_ma=1800.0,
            voltage_v=24.0,
            temperature_c=72.0,
            lost_steps=8,
        )
        status = evaluate_motor_health(sample)
        assert status == MotorHealthStatus.POOR

    def test_faulty_health_overtemp(self):
        sample = MotorTelemetrySample(
            arm="arm_b",
            joint_id=1,
            target_deg=10.0,
            actual_deg=10.0,
            current_ma=2500.0,
            voltage_v=24.0,
            temperature_c=85.0,  # Critical overtemp > 80C
            lost_steps=15,
        )
        status = evaluate_motor_health(sample)
        assert status == MotorHealthStatus.FAULTY

    def test_system_health_roll_up(self):
        statuses = [MotorHealthStatus.PERFECT] * 11 + [MotorHealthStatus.POOR]
        sys_status, reason = evaluate_system_health(statuses)
        assert sys_status == SystemHealthStatus.WARNING

        statuses_critical = [MotorHealthStatus.PERFECT] * 11 + [MotorHealthStatus.FAULTY]
        sys_status_crit, reason = evaluate_system_health(statuses_critical)
        assert sys_status_crit == SystemHealthStatus.CRITICAL


class TestTelemetryDatabase:
    def test_database_init_and_insert(self, temp_db_path):
        db = TelemetryDatabase(db_path=temp_db_path)
        sample = MotorTelemetrySample(
            arm="arm_a",
            joint_id=1,
            target_deg=10.0,
            actual_deg=10.1,
            current_ma=800.0,
            voltage_v=24.0,
            temperature_c=42.0,
            lost_steps=0,
        )
        db.insert_raw_sample(sample)

        recent = db.get_recent_samples(arm="arm_a", joint_id=1, limit=10)
        assert len(recent) == 1
        s = recent[0]
        assert s.arm == "arm_a"
        assert s.joint_id == 1
        assert s.estimated_torque_nm > 0.0
        assert pytest.approx(s.estimated_torque_nm, abs=0.05) == 0.36

    def test_cycle_tracking_and_overlay(self, temp_db_path):
        db = TelemetryDatabase(db_path=temp_db_path)
        program_name = "test_palletizing"

        # Create cycle 1
        c1 = db.start_cycle(program_name)
        assert c1.startswith("cycle_")
        for pct in [0.0, 50.0, 100.0]:
            db.insert_cycle_sample(
                cycle_id=c1,
                arm="arm_a",
                joint_id=1,
                progress_pct=pct,
                current_ma=500.0 + pct,
                temperature_c=40.0,
                error_deg=0.1,
            )
        db.end_cycle(cycle_id=c1, status="COMPLETED")

        # Create cycle 2
        c2 = db.start_cycle(program_name)
        for pct in [0.0, 50.0, 100.0]:
            db.insert_cycle_sample(
                cycle_id=c2,
                arm="arm_a",
                joint_id=1,
                progress_pct=pct,
                current_ma=600.0 + pct,
                temperature_c=42.0,
                error_deg=0.2,
            )
        db.end_cycle(cycle_id=c2, status="COMPLETED")

        # Query 3-cycle overlay
        overlay = db.get_cycle_overlay(program_name=program_name, arm="arm_a", joint_id=1, max_cycles=3)
        assert isinstance(overlay, list)
        assert len(overlay) == 2
        assert overlay[0].cycle_id == c2  # Most recent first
        assert len(overlay[0].samples) == 3


class TestTelemetryManager:
    def test_telemetry_manager_flow(self, temp_db_path):
        mgr = TelemetryManager(db_path=temp_db_path)
        
        # Ingest samples for 12 motors
        for arm in ["arm_a", "arm_b"]:
            for j in range(1, 7):
                mgr.record_telemetry(
                    arm=arm,
                    joint_id=j,
                    target_deg=float(j * 10),
                    actual_deg=float(j * 10) + 0.05,
                    current_ma=400.0,
                    voltage_v=24.0,
                    temperature_c=36.0,
                    lost_steps=0,
                )

        # Check live retrieval
        latest = mgr.get_latest_sample("arm_a", 1)
        assert latest is not None
        assert latest.temperature_c == 36.0

        # Check overall system health
        sys_health, details = mgr.get_overall_health()
        assert sys_health == SystemHealthStatus.OPTIMAL

        # Flush to DB
        mgr.flush()
        db_samples = mgr.db.get_recent_samples("arm_a", 1, limit=5)
        assert len(db_samples) >= 1
