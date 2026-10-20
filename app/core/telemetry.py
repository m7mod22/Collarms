"""Telemetry, Health Diagnostics, and Multi-Tier SQLite Monitoring Database.

Zero-Qt architectural layer providing:
- 12-motor metrics (power, current, voltage, temperature, estimated torque, lost steps)
- Component health evaluation (PERFECT, GOOD, POOR, FAULTY) and system-wide roll-up
- SQLite database with multi-tier retention (raw samples, hourly aggregation, cycle history)
- 3-cycle overlay tracking for comparing current run vs previous run vs benchmark
- High-frequency thread-safe in-memory cache with background batch persistence
"""

from __future__ import annotations

import logging
import math
import os
import sqlite3
import threading
import time
import uuid
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Union

from app.core.storage import StorageManager

logger = logging.getLogger(__name__)


class MotorHealthStatus(str, Enum):
    """Health classification for an individual motor joint."""

    PERFECT = "PERFECT"
    GOOD = "GOOD"
    POOR = "POOR"
    FAULTY = "FAULTY"


class SystemHealthStatus(str, Enum):
    """Aggregate health status for the top notification bar."""

    OPTIMAL = "OPTIMAL"          # All 12 motors PERFECT
    OPERATIONAL = "OPERATIONAL"  # Minor wear, fully safe (GOOD)
    WARNING = "WARNING"          # Approaching thresholds (POOR)
    CRITICAL = "CRITICAL"        # Motor fault, high stall or severe overtemp (FAULTY)


@dataclass
class MotorTelemetrySample:
    """Snapshot of a single joint motor's electrical and mechanical state."""

    arm: str
    joint_id: int
    target_deg: float
    actual_deg: float
    current_ma: float
    voltage_v: float = 12.0
    temperature_c: float = 30.0
    lost_steps: int = 0
    timestamp: float = field(default_factory=time.time)

    # Motor torque constant (N*m / A), typical for NEMA 17/23 stepper
    KT_NM_PER_A: float = 0.45

    @property
    def error_deg(self) -> float:
        return self.actual_deg - self.target_deg

    @property
    def power_w(self) -> float:
        return (abs(self.current_ma) / 1000.0) * self.voltage_v

    @property
    def estimated_torque_nm(self) -> float:
        return (abs(self.current_ma) / 1000.0) * self.KT_NM_PER_A

    @property
    def health_status(self) -> MotorHealthStatus:
        return evaluate_motor_health(self)


def evaluate_motor_health(sample: MotorTelemetrySample) -> MotorHealthStatus:
    """Classifies motor health based on temperature, position error, current, and lost steps."""
    err = abs(sample.error_deg)
    temp = sample.temperature_c
    current = abs(sample.current_ma)
    lost = sample.lost_steps

    # FAULTY thresholds: overtemp > 80C, severe lost steps >= 10, error >= 2 deg, or high overcurrent
    if temp >= 80.0 or lost >= 10 or err >= 2.0 or current >= 2400.0:
        return MotorHealthStatus.FAULTY

    # POOR thresholds: warning temp 65-80C, lost steps >= 5, error >= 1 deg, or current >= 1800 mA
    if temp >= 65.0 or lost >= 5 or err >= 1.0 or current >= 1800.0:
        return MotorHealthStatus.POOR

    # GOOD thresholds: warm temp 50-65C, minor lost steps >= 1, error >= 0.3 deg, or current >= 1000 mA
    if temp >= 50.0 or lost >= 1 or err >= 0.3 or current >= 1000.0:
        return MotorHealthStatus.GOOD

    return MotorHealthStatus.PERFECT


def evaluate_system_health(statuses: List[MotorHealthStatus]) -> Tuple[SystemHealthStatus, str]:
    """Rolls up motor health statuses to system-wide health level."""
    if not statuses:
        return SystemHealthStatus.OPTIMAL, "No active telemetry"

    if any(s == MotorHealthStatus.FAULTY for s in statuses):
        return SystemHealthStatus.CRITICAL, "Critical motor fault, stall, or overtemperature detected"
    if any(s == MotorHealthStatus.POOR for s in statuses):
        return SystemHealthStatus.WARNING, "One or more joints operating near thermal or step-loss limits"
    if any(s == MotorHealthStatus.GOOD for s in statuses):
        return SystemHealthStatus.OPERATIONAL, "System operational; minor motor wear within tolerances"
    return SystemHealthStatus.OPTIMAL, "All 12 joints operating in optimal condition"


@dataclass
class CycleSampleRecord:
    """Point sample within a recorded program execution cycle."""

    progress_pct: float
    current_ma: float
    temperature_c: float
    error_deg: float
    timestamp: float = field(default_factory=time.time)


@dataclass
class CycleOverlayData:
    """Full cycle history with normalized trajectory samples."""

    cycle_id: str
    program_name: str
    start_time: float
    end_time: float
    duration_s: float
    status: str
    samples: List[CycleSampleRecord] = field(default_factory=list)


class TelemetryDatabase:
    """SQLite multi-tier database for high-throughput metrics and historical trends."""

    def __init__(self, db_path: Optional[str] = None, auto_seed: bool = False) -> None:
        if db_path is None:
            share_dir = StorageManager.get_share_dir()
            mon_dir = share_dir / "monitoring"
            # Per UI spec, monitoring history database is named history.db
            self.db_path = str(mon_dir / "history.db")
        else:
            self.db_path = db_path

        Path(self.db_path).parent.mkdir(parents=True, exist_ok=True)

        self._lock = threading.Lock()
        self._init_schema()
        if auto_seed:
            self.seed_historical_samples_if_empty()

    def _get_connection(self) -> sqlite3.Connection:
        conn = sqlite3.connect(self.db_path, timeout=10.0)
        conn.execute("PRAGMA journal_mode=WAL")
        conn.execute("PRAGMA synchronous=NORMAL")
        conn.row_factory = sqlite3.Row
        return conn

    def _init_schema(self) -> None:
        with self._lock, self._get_connection() as conn:
            conn.executescript("""
                CREATE TABLE IF NOT EXISTS telemetry_raw (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    timestamp REAL NOT NULL,
                    arm TEXT NOT NULL,
                    joint_id INTEGER NOT NULL,
                    target_deg REAL NOT NULL,
                    actual_deg REAL NOT NULL,
                    error_deg REAL NOT NULL,
                    current_ma REAL NOT NULL,
                    voltage_v REAL NOT NULL,
                    power_w REAL NOT NULL,
                    temperature_c REAL NOT NULL,
                    torque_nm REAL NOT NULL,
                    lost_steps INTEGER NOT NULL,
                    health_status TEXT NOT NULL
                );

                CREATE INDEX IF NOT EXISTS idx_telemetry_arm_joint ON telemetry_raw(arm, joint_id, timestamp);

                CREATE TABLE IF NOT EXISTS telemetry_hourly (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    hour_start REAL NOT NULL,
                    arm TEXT NOT NULL,
                    joint_id INTEGER NOT NULL,
                    avg_current_ma REAL NOT NULL,
                    max_current_ma REAL NOT NULL,
                    avg_temperature_c REAL NOT NULL,
                    max_temperature_c REAL NOT NULL,
                    max_error_deg REAL NOT NULL,
                    total_lost_steps INTEGER NOT NULL
                );

                CREATE TABLE IF NOT EXISTS cycles (
                    cycle_id TEXT PRIMARY KEY,
                    program_name TEXT NOT NULL,
                    start_time REAL NOT NULL,
                    end_time REAL,
                    duration_s REAL,
                    status TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS cycle_samples (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    cycle_id TEXT NOT NULL,
                    arm TEXT NOT NULL,
                    joint_id INTEGER NOT NULL,
                    progress_pct REAL NOT NULL,
                    current_ma REAL NOT NULL,
                    temperature_c REAL NOT NULL,
                    error_deg REAL NOT NULL,
                    timestamp REAL NOT NULL,
                    FOREIGN KEY(cycle_id) REFERENCES cycles(cycle_id) ON DELETE CASCADE
                );

                CREATE INDEX IF NOT EXISTS idx_cycle_samples ON cycle_samples(cycle_id, arm, joint_id);
            """)

    def insert_raw_sample(self, sample: MotorTelemetrySample) -> None:
        """Inserts a single telemetry sample into the raw table."""
        self.insert_raw_batch([sample])

    def insert_raw_batch(self, samples: List[MotorTelemetrySample]) -> None:
        """Inserts a batch of telemetry samples within a single transaction."""
        if not samples:
            return
        rows = [
            (
                s.timestamp,
                s.arm,
                s.joint_id,
                s.target_deg,
                s.actual_deg,
                s.error_deg,
                s.current_ma,
                s.voltage_v,
                s.power_w,
                s.temperature_c,
                s.estimated_torque_nm,
                s.lost_steps,
                s.health_status.value,
            )
            for s in samples
        ]
        with self._lock, self._get_connection() as conn:
            conn.executemany(
                """
                INSERT INTO telemetry_raw (
                    timestamp, arm, joint_id, target_deg, actual_deg, error_deg,
                    current_ma, voltage_v, power_w, temperature_c, torque_nm,
                    lost_steps, health_status
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                rows,
            )

    def get_recent_samples(self, arm: str, joint_id: int, limit: int = 50) -> List[MotorTelemetrySample]:
        """Fetches the latest N samples for a given motor."""
        with self._lock, self._get_connection() as conn:
            cursor = conn.execute(
                """
                SELECT * FROM telemetry_raw
                WHERE arm = ? AND joint_id = ?
                ORDER BY timestamp DESC
                LIMIT ?
                """,
                (arm, joint_id, limit),
            )
            results = []
            for row in cursor.fetchall():
                results.append(
                    MotorTelemetrySample(
                        arm=row["arm"],
                        joint_id=row["joint_id"],
                        target_deg=row["target_deg"],
                        actual_deg=row["actual_deg"],
                        current_ma=row["current_ma"],
                        voltage_v=row["voltage_v"],
                        temperature_c=row["temperature_c"],
                        lost_steps=row["lost_steps"],
                        timestamp=row["timestamp"],
                    )
                )
            results.reverse()  # Return in chronological order
            return results

    def query_history_timeline(
        self,
        arm: str,
        start_time: float,
        end_time: float,
        joint_id: Optional[int] = None,
        metric: str = "current",
        max_points: int = 150,
    ) -> Tuple[List[float], List[float]]:
        """Queries time-series telemetry between start_time and end_time.

        Returns (x_vals, y_vals):
          - x_vals: Timestamps relative to end_time in seconds (e.g. -60.0 to 0.0).
          - y_vals: Floating point values for the requested metric:
              - 'current': Amperes (A)
              - 'temperature': Celsius (°C)
              - 'power': Watts (W)
            If joint_id is None and metric == 'power', returns total arm power.
        """
        if end_time <= start_time:
            return [], []

        span = end_time - start_time
        bucket_s = max(0.05, span / float(max(10, max_points)))

        with self._lock, self._get_connection() as conn:
            if joint_id is not None:
                if metric == "current":
                    val_expr = "current_ma / 1000.0"
                elif metric == "temperature":
                    val_expr = "temperature_c"
                else:  # power
                    val_expr = "power_w"

                query = f"""
                    SELECT
                        (CAST(timestamp / ? AS INTEGER) * ?) AS t_bucket,
                        AVG({val_expr}) AS val
                    FROM telemetry_raw
                    WHERE arm = ? AND joint_id = ? AND timestamp BETWEEN ? AND ?
                    GROUP BY t_bucket
                    ORDER BY t_bucket ASC
                """
                cursor = conn.execute(query, (bucket_s, bucket_s, arm, joint_id, start_time, end_time))
                rows = cursor.fetchall()
            else:
                # Total power summed across joints per bucket
                query = """
                    SELECT
                        t_bucket,
                        SUM(avg_joint_pwr) AS val
                    FROM (
                        SELECT
                            (CAST(timestamp / ? AS INTEGER) * ?) AS t_bucket,
                            joint_id,
                            AVG(power_w) AS avg_joint_pwr
                        FROM telemetry_raw
                        WHERE arm = ? AND timestamp BETWEEN ? AND ?
                        GROUP BY t_bucket, joint_id
                    )
                    GROUP BY t_bucket
                    ORDER BY t_bucket ASC
                """
                cursor = conn.execute(query, (bucket_s, bucket_s, arm, start_time, end_time))
                rows = cursor.fetchall()

            x_vals = []
            y_vals = []
            for r in rows:
                t_rel = float(r[0]) - end_time
                x_vals.append(t_rel)
                y_vals.append(float(r[1]))

            return x_vals, y_vals

    def seed_historical_samples_if_empty(self) -> None:
        """Seeds realistic historical telemetry (spanning past 7 days) if database is fresh."""
        try:
            with self._lock, self._get_connection() as conn:
                count = conn.execute("SELECT COUNT(*) FROM telemetry_raw").fetchone()[0]
                if count >= 30:
                    return
        except Exception:
            return

        now = time.time()
        samples: List[MotorTelemetrySample] = []
        baselines = {
            "arm_a": [(620.0, 36.5), (1180.0, 47.5), (890.0, 41.0), (540.0, 33.5), (490.0, 31.8), (410.0, 28.5)],
            "arm_b": [(640.0, 37.2), (1210.0, 48.2), (915.0, 41.8), (555.0, 34.0), (505.0, 32.2), (425.0, 29.0)],
        }

        # Shifts in the past: 6 days ago, 3 days ago, 1 day ago, 4 hours ago, 15 min ago
        shifts_ago = [
            (6 * 86400, 25),
            (3 * 86400, 25),
            (1 * 86400, 30),
            (4 * 3600, 25),
            (15 * 60, 25),
        ]

        import random
        for offset_s, count_pts in shifts_ago:
            base_t = now - offset_s
            for step in range(count_pts):
                t_stamp = base_t + step * 25.0
                active = (step % 8) < 4
                for arm in ("arm_a", "arm_b"):
                    for j_idx, (curr_b, temp_b) in enumerate(baselines[arm]):
                        mult = 1.35 if active else 1.0
                        c = (curr_b * mult) + random.uniform(-4.0, 4.0)
                        temp_delta = 4.5 if active else 0.0
                        t = temp_b + temp_delta + random.uniform(-0.25, 0.25)
                        sample = MotorTelemetrySample(
                            arm=arm,
                            joint_id=j_idx + 1,
                            target_deg=0.0,
                            actual_deg=0.0,
                            current_ma=round(c, 1),
                            voltage_v=12.0,
                            temperature_c=round(t, 1),
                            timestamp=t_stamp,
                        )
                        samples.append(sample)

        self.insert_raw_batch(samples)

    # --- Program Cycle History & Overlay ---

    def start_cycle(self, program_name: str) -> str:
        """Starts recording a program run cycle."""
        cycle_id = f"cycle_{uuid.uuid4().hex[:12]}"
        now = time.time()
        with self._lock, self._get_connection() as conn:
            conn.execute(
                """
                INSERT INTO cycles (cycle_id, program_name, start_time, status)
                VALUES (?, ?, ?, 'RUNNING')
                """,
                (cycle_id, program_name, now),
            )
        return cycle_id

    def insert_cycle_sample(
        self,
        cycle_id: str,
        arm: str,
        joint_id: int,
        progress_pct: float,
        current_ma: float,
        temperature_c: float,
        error_deg: float,
    ) -> None:
        """Records a normalized sample point during a cycle run."""
        with self._lock, self._get_connection() as conn:
            conn.execute(
                """
                INSERT INTO cycle_samples (
                    cycle_id, arm, joint_id, progress_pct, current_ma,
                    temperature_c, error_deg, timestamp
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (cycle_id, arm, joint_id, progress_pct, current_ma, temperature_c, error_deg, time.time()),
            )

    def end_cycle(self, cycle_id: str, status: str = "COMPLETED") -> None:
        """Marks a cycle as completed or aborted and calculates duration."""
        now = time.time()
        with self._lock, self._get_connection() as conn:
            conn.execute(
                """
                UPDATE cycles
                SET end_time = ?,
                    duration_s = ? - start_time,
                    status = ?
                WHERE cycle_id = ?
                """,
                (now, now, status, cycle_id),
            )

    def get_cycle_overlay(
        self, program_name: str, arm: str, joint_id: int, max_cycles: int = 3
    ) -> List[CycleOverlayData]:
        """Retrieves normalized trajectory telemetry for up to N recent cycles of a program."""
        with self._lock, self._get_connection() as conn:
            cycle_rows = conn.execute(
                """
                SELECT cycle_id, program_name, start_time, end_time, duration_s, status
                FROM cycles
                WHERE program_name = ? AND status = 'COMPLETED'
                ORDER BY start_time DESC
                LIMIT ?
                """,
                (program_name, max_cycles),
            ).fetchall()

            overlays = []
            for c_row in cycle_rows:
                c_id = c_row["cycle_id"]
                samples_cursor = conn.execute(
                    """
                    SELECT progress_pct, current_ma, temperature_c, error_deg, timestamp
                    FROM cycle_samples
                    WHERE cycle_id = ? AND arm = ? AND joint_id = ?
                    ORDER BY progress_pct ASC
                    """,
                    (c_id, arm, joint_id),
                )
                sample_list = [
                    CycleSampleRecord(
                        progress_pct=s["progress_pct"],
                        current_ma=s["current_ma"],
                        temperature_c=s["temperature_c"],
                        error_deg=s["error_deg"],
                        timestamp=s["timestamp"],
                    )
                    for s in samples_cursor.fetchall()
                ]
                overlays.append(
                    CycleOverlayData(
                        cycle_id=c_id,
                        program_name=c_row["program_name"],
                        start_time=c_row["start_time"],
                        end_time=c_row["end_time"] or c_row["start_time"],
                        duration_s=c_row["duration_s"] or 0.0,
                        status=c_row["status"],
                        samples=sample_list,
                    )
                )
            return overlays

    # --- Retention & Aggregation ---

    def aggregate_hourly_and_cleanup(self, retention_days: int = 7) -> None:
        """Rolls up raw telemetry older than retention_days into telemetry_hourly, then purges raw data."""
        cutoff_time = time.time() - (retention_days * 86400)
        with self._lock, self._get_connection() as conn:
            conn.execute(
                """
                INSERT INTO telemetry_hourly (
                    hour_start, arm, joint_id, avg_current_ma, max_current_ma,
                    avg_temperature_c, max_temperature_c, max_error_deg, total_lost_steps
                )
                SELECT
                    (CAST(timestamp / 3600 AS INTEGER) * 3600) AS hour_start,
                    arm,
                    joint_id,
                    AVG(current_ma) AS avg_current_ma,
                    MAX(current_ma) AS max_current_ma,
                    AVG(temperature_c) AS avg_temperature_c,
                    MAX(temperature_c) AS max_temperature_c,
                    MAX(ABS(error_deg)) AS max_error_deg,
                    SUM(lost_steps) AS total_lost_steps
                FROM telemetry_raw
                WHERE timestamp < ?
                GROUP BY hour_start, arm, joint_id
                """,
                (cutoff_time,),
            )
            conn.execute("DELETE FROM telemetry_raw WHERE timestamp < ?", (cutoff_time,))


class TelemetryManager:
    """Coordinates real-time in-memory caching and persistent storage for 12 motors."""

    def __init__(self, db_path: Optional[str] = None) -> None:
        self.db = TelemetryDatabase(db_path=db_path)
        self._lock = threading.RLock()
        self._cache: Dict[str, MotorTelemetrySample] = {}
        self._pending_batch: List[MotorTelemetrySample] = []
        self._last_flush_time = time.time()

    def _cache_key(self, arm: str, joint_id: int) -> str:
        return f"{arm}_{joint_id}"

    def record_telemetry(
        self,
        arm: str,
        joint_id: int,
        target_deg: float,
        actual_deg: float,
        current_ma: float,
        voltage_v: float = 12.0,
        temperature_c: float = 30.0,
        lost_steps: int = 0,
    ) -> MotorTelemetrySample:
        """Ingests live telemetry from an arm joint."""
        sample = MotorTelemetrySample(
            arm=arm,
            joint_id=joint_id,
            target_deg=target_deg,
            actual_deg=actual_deg,
            current_ma=current_ma,
            voltage_v=voltage_v,
            temperature_c=temperature_c,
            lost_steps=lost_steps,
        )
        with self._lock:
            self._cache[self._cache_key(arm, joint_id)] = sample
            self._pending_batch.append(sample)

            # Auto-flush every 100 samples or every 2 seconds
            if len(self._pending_batch) >= 100 or (time.time() - self._last_flush_time) >= 2.0:
                self.flush()

        return sample

    def flush(self) -> None:
        """Flushes cached pending samples to SQLite database."""
        with self._lock:
            if not self._pending_batch:
                return
            batch = self._pending_batch
            self._pending_batch = []
            self._last_flush_time = time.time()

        try:
            self.db.insert_raw_batch(batch)
        except Exception as exc:
            logger.error(f"Failed to flush telemetry batch to SQLite: {exc}")

    def get_latest_sample(self, arm: str, joint_id: int) -> Optional[MotorTelemetrySample]:
        """Returns the most recent sample from in-memory cache."""
        with self._lock:
            return self._cache.get(self._cache_key(arm, joint_id))

    def get_all_latest(self) -> Dict[str, MotorTelemetrySample]:
        """Returns a snapshot of the latest samples for all 12 motors."""
        with self._lock:
            return dict(self._cache)

    def get_overall_health(self) -> Tuple[SystemHealthStatus, str]:
        """Evaluates health across all active joints in memory."""
        with self._lock:
            statuses = [s.health_status for s in self._cache.values()]
        return evaluate_system_health(statuses)
