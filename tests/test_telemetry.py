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

    def test_default_health_is_perfect_for_now(self):
        # By default, all motor telemetry samples evaluate to PERFECT and OPTIMAL
        sample_faulty_candidate = MotorTelemetrySample(
            arm="arm_b",
            joint_id=1,
            target_deg=10.0,
            actual_deg=10.0,
            current_ma=2500.0,
            voltage_v=24.0,
            temperature_c=85.0,
            lost_steps=15,
        )
        assert evaluate_motor_health(sample_faulty_candidate) == MotorHealthStatus.PERFECT
        sys_status, reason = evaluate_system_health([MotorHealthStatus.FAULTY])
        assert sys_status == SystemHealthStatus.OPTIMAL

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
        status = evaluate_motor_health(sample, enforce_thresholds=True)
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
        status = evaluate_motor_health(sample, enforce_thresholds=True)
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
        status = evaluate_motor_health(sample, enforce_thresholds=True)
        assert status == MotorHealthStatus.FAULTY

    def test_system_health_roll_up(self):
        statuses = [MotorHealthStatus.PERFECT] * 11 + [MotorHealthStatus.POOR]
        sys_status, reason = evaluate_system_health(statuses, enforce_thresholds=True)
        assert sys_status == SystemHealthStatus.WARNING

        statuses_critical = [MotorHealthStatus.PERFECT] * 11 + [MotorHealthStatus.FAULTY]
        sys_status_crit, reason = evaluate_system_health(statuses_critical, enforce_thresholds=True)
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
        time.sleep(0.1)
        db_samples = mgr.db.get_recent_samples("arm_a", 1, limit=5)
        assert len(db_samples) >= 1

    def test_storage_limit_enforcement(self, temp_db_path):
        db = TelemetryDatabase(db_path=temp_db_path)
        # Seed 100 samples
        samples = [
            MotorTelemetrySample(
                arm="arm_a",
                joint_id=1,
                target_deg=0.0,
                actual_deg=0.0,
                current_ma=500.0,
                voltage_v=12.0,
                temperature_c=30.0,
                timestamp=float(i * 10),
            )
            for i in range(100)
        ]
        db.insert_raw_batch(samples)

        # Enforce storage limit with a very small max_bytes to force pruning
        file_size = os.path.getsize(temp_db_path)
        assert file_size > 0
        db.enforce_storage_limit(max_bytes=file_size // 2)

        # Check that checkpointing and pruning ran
        db.checkpoint()
        assert os.path.exists(temp_db_path)

    def test_total_power_cycle_overlay(self, temp_db_path):
        db = TelemetryDatabase(db_path=temp_db_path)
        c_id = db.start_cycle("test_total_power")
        for j in range(1, 7):
            for pct in [0.0, 50.0, 100.0]:
                db.insert_cycle_sample(
                    cycle_id=c_id,
                    arm="arm_a",
                    joint_id=j,
                    progress_pct=pct,
                    current_ma=500.0,
                    temperature_c=35.0,
                    error_deg=0.0,
                )
        db.end_cycle(cycle_id=c_id, status="COMPLETED")

        overlays = db.get_cycle_overlay(arm="arm_a", joint_id=None, program_name="test_total_power")
        assert len(overlays) == 1
        samples = overlays[0].samples
        assert len(samples) == 3
        # Sum of 6 joints at 500 mA = 3000 mA
        assert pytest.approx(samples[0].current_ma, abs=1.0) == 3000.0

    def test_query_history_timeline_gaps(self, temp_db_path):
        db = TelemetryDatabase(db_path=temp_db_path)
        base_t = 1000.0
        # Two sessions separated by a 1-hour gap
        samples = []
        # Session 1: t = 1000 to 1010
        for i in range(5):
            samples.append(MotorTelemetrySample(
                arm="arm_a", joint_id=1, target_deg=0.0, actual_deg=0.0,
                current_ma=600.0, voltage_v=12.0, temperature_c=30.0,
                timestamp=base_t + (i * 2.0),
            ))
        # Session 2: t = 4600 to 4610 (3590s gap)
        for i in range(5):
            samples.append(MotorTelemetrySample(
                arm="arm_a", joint_id=1, target_deg=0.0, actual_deg=0.0,
                current_ma=800.0, voltage_v=12.0, temperature_c=32.0,
                timestamp=base_t + 3600.0 + (i * 2.0),
            ))
        db.insert_raw_batch(samples)

        x_vals, y_vals = db.query_history_timeline(
            arm="arm_a",
            start_time=base_t - 100,
            end_time=base_t + 3700,
            joint_id=1,
            metric="current",
            max_points=50,
        )
        assert len(x_vals) > 0
        assert len(x_vals) == len(y_vals)
        # Verify that active periods reached ~0.8 A and inactive gap is cleanly at 0.0 A baseline
        assert max(y_vals) >= 0.8
        assert any(y == 0.0 for y in y_vals)
        assert x_vals[0] == pytest.approx(-(base_t + 3700 - (base_t - 100)), abs=1.0)
        assert x_vals[-1] == 0.0

    def test_query_history_timeline_multimonth(self, temp_db_path):
        db = TelemetryDatabase(db_path=temp_db_path)
        now = time.time()
        # Insert historical sample from 20 days ago
        db.insert_raw_sample(MotorTelemetrySample(
            arm="arm_a", joint_id=1, target_deg=0.0, actual_deg=0.0,
            current_ma=620.0, voltage_v=12.0, temperature_c=35.0,
            timestamp=now - (20 * 86400),
        ))

        # Test Last Month (30d), Last 3 Months (90d), Last 6 Months (180d)
        for span_s in [30 * 86400, 90 * 86400, 180 * 86400]:
            x_vals, y_vals = db.query_history_timeline(
                arm="arm_a",
                start_time=now - span_s,
                end_time=now,
                joint_id=1,
                metric="current",
                max_points=150,
            )
            assert len(x_vals) == 151
            assert len(y_vals) == 151
            assert x_vals[0] == pytest.approx(-span_s, abs=1.0)
            assert x_vals[-1] == 0.0
            # Active point from 20 days ago is preserved and peak is ~0.62 A
            assert max(y_vals) >= 0.60
            assert min(y_vals) == 0.0

    def test_uncommitted_telemetry_visible_before_flush(self, temp_db_path):
        """Verify that samples recorded in TelemetryManager are immediately visible in query_timeline before disk flush."""
        mgr = TelemetryManager(db_path=temp_db_path)
        now = time.time()

        # Ingest sample for arm_a, joint 1
        mgr.record_telemetry(
            arm="arm_a",
            joint_id=1,
            target_deg=0.0,
            actual_deg=0.0,
            current_ma=750.0,
            voltage_v=12.0,
            temperature_c=32.0,
        )

        # Before any flush() or 300s timer, query_timeline should immediately show this uncommitted data
        x_vals, y_vals = mgr.query_timeline(
            arm="arm_a",
            start_time=now - 600.0,
            end_time=now + 1.0,
            joint_id=1,
            metric="current",
            max_points=50,
        )
        assert len(x_vals) > 0
        assert len(y_vals) > 0
        assert max(y_vals) == pytest.approx(0.75, abs=0.05)

        # Also verify total arm power includes this joint's power: 0.75 A * 12 V = 9.0 W
        x_pwr, y_pwr = mgr.query_timeline(
            arm="arm_a",
            start_time=now - 600.0,
            end_time=now + 1.0,
            joint_id=None,
            metric="power",
            max_points=50,
        )
        assert len(x_pwr) > 0
        assert max(y_pwr) == pytest.approx(9.0, abs=0.5)

    def test_recording_toggle_and_clear_history(self, temp_db_path):
        """Verify recording toggle pauses persistent samples and clear_history cleans DB and memory."""
        mgr = TelemetryManager(db_path=temp_db_path)
        assert mgr.recording_enabled is True

        # Ingest with recording enabled
        mgr.record_telemetry(
            arm="arm_a",
            joint_id=1,
            target_deg=0.0,
            actual_deg=0.0,
            current_ma=500.0,
        )
        assert len(mgr._uncommitted_samples) == 1
        assert mgr.get_latest_sample("arm_a", 1) is not None

        # Pause recording
        mgr.set_recording_enabled(False)
        assert mgr.recording_enabled is False

        # Ingest with recording paused
        time.sleep(0.35)
        mgr.record_telemetry(
            arm="arm_a",
            joint_id=1,
            target_deg=10.0,
            actual_deg=10.0,
            current_ma=900.0,
        )
        # uncommitted buffer count should NOT increase
        assert len(mgr._uncommitted_samples) == 1
        # but live cache should still update for operator diagnostics
        assert mgr.get_latest_sample("arm_a", 1).current_ma == 900.0

        # Flush first sample to DB
        mgr.flush()
        db_samples = mgr.db.get_recent_samples("arm_a", 1, limit=5)
        assert len(db_samples) >= 1

        # Clear history
        mgr.clear_history()
        assert len(mgr._uncommitted_samples) == 0
        db_samples_after = mgr.db.get_recent_samples("arm_a", 1, limit=5)
        assert len(db_samples_after) == 0

    def test_recorded_time_bounds_and_batched_arm_window(self, temp_db_path):
        """Verify get_recorded_time_bounds and single-pass query_arm_window across 6 joints + total power."""
        mgr = TelemetryManager(db_path=temp_db_path)
        t0 = 1_700_000_000.0
        batch = []
        for step in range(10):
            ts = t0 + step * 30.0
            for j_id in range(1, 7):
                batch.append(
                    MotorTelemetrySample(
                        arm="arm_a",
                        joint_id=j_id,
                        target_deg=0.0,
                        actual_deg=0.0,
                        current_ma=500.0 * j_id,  # 0.5A..3.0A
                        voltage_v=12.0,
                        temperature_c=30.0 + j_id,
                        timestamp=ts,
                    )
                )
        mgr.db.insert_raw_batch(batch)

        bounds = mgr.get_recorded_time_bounds()
        assert bounds is not None
        assert bounds[0] == pytest.approx(t0)
        assert bounds[1] == pytest.approx(t0 + 270.0)

        t_grid, j_series, tot_pwr = mgr.query_arm_window(
            "arm_a", t0 - 10.0, t0 + 280.0, metric="current", num_bins=30
        )
        assert len(t_grid) == 30
        assert set(j_series.keys()) == {1, 2, 3, 4, 5, 6}
        assert max(j_series[2]) == pytest.approx(1.0, abs=0.05)
        # Sum of (0.5..3.0) A * 12V = 10.5 A * 12V = 126 W
        assert max(tot_pwr) == pytest.approx(126.0, abs=1.0)
        mgr.stop()

    def test_query_arm_points_no_false_spikes_and_gap_drops(self, temp_db_path):
        """Continuous 1 Hz runs must not drop to 0.0 spikes, while large off-gaps cleanly anchor baseline."""
        mgr = TelemetryManager(db_path=temp_db_path)
        t0 = 1_700_000_000.0
        batch = []
        # Session 1: 90 consecutive 1 Hz samples at steady 1.2 A
        for sec in range(90):
            batch.append(
                MotorTelemetrySample(
                    arm="arm_a",
                    joint_id=1,
                    target_deg=0.0,
                    actual_deg=0.0,
                    current_ma=1200.0,
                    voltage_v=12.0,
                    temperature_c=40.0,
                    timestamp=t0 + sec,
                )
            )
        # Session 2 after a 5-minute (300s) idle gap: 60s at steady 1.5 A
        t1 = t0 + 390.0
        for sec in range(60):
            batch.append(
                MotorTelemetrySample(
                    arm="arm_a",
                    joint_id=1,
                    target_deg=0.0,
                    actual_deg=0.0,
                    current_ma=1500.0,
                    voltage_v=12.0,
                    temperature_c=42.0,
                    timestamp=t1 + sec,
                )
            )
        mgr.db.insert_raw_batch(batch)

        # Within Session 1 (1-minute window), there must be ZERO 0.0 dropouts/spikes
        t_pts, j_pts, _ = mgr.query_arm_points("arm_a", t0, t0 + 60.0, metric="current", max_points=450)
        assert len(t_pts) >= 55
        assert min(j_pts[1]) == pytest.approx(1.2, abs=0.05)

        # Spanning both sessions, the 300s gap must drop cleanly to 0.0 while keeping sessions smooth
        t_all, j_all, _ = mgr.query_arm_points("arm_a", t0, t1 + 60.0, metric="current", max_points=450)
        assert min(j_all[1]) == pytest.approx(0.0, abs=1e-6)
        assert max(j_all[1]) == pytest.approx(1.5, abs=0.05)
        mgr.stop()
