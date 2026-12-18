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
import queue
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


class MotorConditionTrend(str, Enum):
    """Temporal condition trend comparing early baseline vs. recent window averages."""

    HEALTHIER = "HEALTHIER"
    STABLE = "STABLE"
    DEGRADING = "DEGRADING"
    EXTREMELY_DEGRADING = "EXTREMELY DEGRADING"


class SystemHealthStatus(str, Enum):
    """Aggregate health status for the top notification bar."""

    OPTIMAL = "OPTIMAL"          # All 12 motors PERFECT
    OPERATIONAL = "OPERATIONAL"  # Minor wear, fully safe (GOOD)
    WARNING = "WARNING"          # Approaching thresholds (POOR)
    CRITICAL = "CRITICAL"        # Motor fault, high stall or severe overtemp (FAULTY)


@dataclass(frozen=True)
class MotorDatasheetProfile:
    """Rated datasheet parameters for one motor joint."""

    joint_id: int
    model: str
    nominal_current_ma: float
    max_current_ma: float
    nominal_temp_c: float
    warn_temp_c: float
    fault_temp_c: float
    warn_lost_steps_per_hr: float = 10.0
    fault_lost_steps_per_hr: float = 40.0


DEFAULT_MOTOR_DATASHEETS: Dict[int, MotorDatasheetProfile] = {
    1: MotorDatasheetProfile(1, "NEMA 17 (5 kg.cm)", 1600.0, 2600.0, 55.0, 65.0, 80.0, 10.0, 40.0),
    2: MotorDatasheetProfile(2, "NEMA 23 (15 kg.cm)", 3500.0, 4500.0, 60.0, 70.0, 85.0, 10.0, 40.0),
    3: MotorDatasheetProfile(3, "NEMA 17 (5 kg.cm)", 1600.0, 2600.0, 55.0, 65.0, 80.0, 10.0, 40.0),
    4: MotorDatasheetProfile(4, "NEMA 17 (5 kg.cm)", 1600.0, 2600.0, 55.0, 65.0, 80.0, 10.0, 40.0),
    5: MotorDatasheetProfile(5, "NEMA 17 (3 kg.cm)", 1200.0, 2000.0, 52.0, 62.0, 78.0, 10.0, 40.0),
    6: MotorDatasheetProfile(6, "NEMA 17 (3 kg.cm)", 1200.0, 2000.0, 52.0, 62.0, 78.0, 10.0, 40.0),
}

DIAGNOSIS_PERIOD_SPECS: Dict[str, Tuple[str, float, float]] = {
    "1d": ("1 Day", 86400.0, 3600.0),          # Compare first hour vs last hour
    "1w": ("1 Week", 7 * 86400.0, 86400.0),     # Compare first day vs last day
    "1m": ("1 Month", 30 * 86400.0, 86400.0),   # Compare first day vs last day
    "3m": ("3 Months", 90 * 86400.0, 86400.0),  # Compare first day vs last day
    "6m": ("6 Months", 180 * 86400.0, 86400.0), # Compare first day vs last day
}


@dataclass
class JointDiagnosisReport:
    """Compiled datasheet + trend health assessment for one joint motor."""

    arm: str
    joint_id: int
    motor_model: str
    period_key: str
    health_state: MotorHealthStatus
    condition_trend: MotorConditionTrend
    why: str
    baseline_temp_c: float
    recent_temp_c: float
    baseline_current_ma: float
    recent_current_ma: float
    baseline_lost_steps_hr: float
    recent_lost_steps_hr: float
    sample_count: int
    compiled_at: float


@dataclass
class SystemDiagnosisReport:
    """Compiled diagnosis summary across all 12 joints."""

    period_key: str
    compiled_at: float
    arm_a_status: SystemHealthStatus
    arm_a_reason: str
    arm_b_status: SystemHealthStatus
    arm_b_reason: str
    overall_status: SystemHealthStatus
    overall_reason: str
    joints: Dict[Tuple[str, int], JointDiagnosisReport] = field(default_factory=dict)


def load_motor_datasheets(storage: Optional[StorageManager] = None) -> Dict[int, MotorDatasheetProfile]:
    """Load editable motor datasheet specifications per joint (1..6) from arms.yaml."""
    profiles = dict(DEFAULT_MOTOR_DATASHEETS)
    try:
        cfg = (storage or StorageManager()).load_config()
        ds_cfg = cfg.get("monitoring", {}).get("motor_datasheets", {}) if isinstance(cfg, dict) else {}
        if isinstance(ds_cfg, dict):
            for j_id in range(1, 7):
                raw = ds_cfg.get(f"joint_{j_id}")
                if not isinstance(raw, dict):
                    continue
                base = profiles[j_id]
                profiles[j_id] = MotorDatasheetProfile(
                    joint_id=j_id,
                    model=str(raw.get("model", base.model)),
                    nominal_current_ma=float(raw.get("nominal_current_ma", base.nominal_current_ma)),
                    max_current_ma=float(raw.get("max_current_ma", base.max_current_ma)),
                    nominal_temp_c=float(raw.get("nominal_temp_c", base.nominal_temp_c)),
                    warn_temp_c=float(raw.get("warn_temp_c", base.warn_temp_c)),
                    fault_temp_c=float(raw.get("fault_temp_c", base.fault_temp_c)),
                    warn_lost_steps_per_hr=float(raw.get("warn_lost_steps_per_hr", base.warn_lost_steps_per_hr)),
                    fault_lost_steps_per_hr=float(raw.get("fault_lost_steps_per_hr", base.fault_lost_steps_per_hr)),
                )
    except Exception as exc:
        logger.debug(f"Using default motor datasheets: {exc}")
    return profiles


def _metric_sql_expr(metric: str) -> str:
    if metric == "current":
        return "AVG(current_ma / 1000.0)"
    if metric == "temperature":
        return "AVG(temperature_c)"
    if metric == "lost_steps":
        return "SUM(lost_steps)"
    return "AVG(power_w)"


def _sample_metric_val(sample: MotorTelemetrySample, metric: str) -> float:
    if metric == "current":
        return sample.current_ma / 1000.0
    if metric == "temperature":
        return sample.temperature_c
    if metric == "lost_steps":
        return float(sample.lost_steps)
    return sample.power_w


def _aggregate_metric_vals(vals: List[float], metric: str) -> float:
    if not vals:
        return 0.0
    if metric == "lost_steps":
        return float(sum(vals))
    return float(sum(vals)) / len(vals)


@dataclass
class MotorTelemetrySample:
    """Snapshot of a single joint motor's electrical and mechanical state."""

    arm: str
    joint_id: int
    target_deg: float
    actual_deg: float
    current_ma: float
    voltage_v: float = 24.0
    temperature_c: float = 30.0
    lost_steps: int = 0
    timestamp: float = field(default_factory=time.time)
    is_real: bool = False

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
        return evaluate_motor_health(self, enforce_thresholds=True)


def evaluate_motor_health(
    sample: MotorTelemetrySample,
    enforce_thresholds: bool = True,
    datasheet: Optional[MotorDatasheetProfile] = None,
) -> MotorHealthStatus:
    """Classifies motor health against motor-model datasheet limits."""
    if not enforce_thresholds:
        return MotorHealthStatus.PERFECT

    ds = datasheet or DEFAULT_MOTOR_DATASHEETS.get(sample.joint_id, DEFAULT_MOTOR_DATASHEETS[1])
    err = abs(sample.error_deg)
    temp = sample.temperature_c
    current = abs(sample.current_ma)
    lost = sample.lost_steps

    if (
        temp >= ds.fault_temp_c
        or lost >= ds.fault_lost_steps_per_hr
        or err >= 3.0
        or current >= ds.max_current_ma
    ):
        return MotorHealthStatus.FAULTY

    if (
        temp >= ds.warn_temp_c
        or lost >= ds.warn_lost_steps_per_hr
        or err >= 1.5
        or current >= (ds.nominal_current_ma + 0.55 * max(1.0, ds.max_current_ma - ds.nominal_current_ma))
    ):
        return MotorHealthStatus.POOR

    if (
        temp >= ds.nominal_temp_c
        or lost >= 2.0
        or err >= 0.5
        or current >= ds.nominal_current_ma
    ):
        return MotorHealthStatus.GOOD

    return MotorHealthStatus.PERFECT


def evaluate_system_health(
    statuses: List[MotorHealthStatus],
    enforce_thresholds: bool = True,
) -> Tuple[SystemHealthStatus, str]:
    """Rolls up motor health statuses to system-wide health level."""
    if not enforce_thresholds:
        return SystemHealthStatus.OPTIMAL, "All 12 joints operating in optimal condition"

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
                    health_status TEXT NOT NULL,
                    is_real INTEGER NOT NULL DEFAULT 0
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
                    total_lost_steps INTEGER NOT NULL,
                    is_real INTEGER NOT NULL DEFAULT 0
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

                CREATE TABLE IF NOT EXISTS health_compilations (
                    arm TEXT NOT NULL,
                    joint_id INTEGER NOT NULL,
                    period_key TEXT NOT NULL,
                    motor_model TEXT NOT NULL,
                    health_state TEXT NOT NULL,
                    condition_trend TEXT NOT NULL,
                    why TEXT NOT NULL,
                    baseline_temp_c REAL NOT NULL,
                    recent_temp_c REAL NOT NULL,
                    baseline_current_ma REAL NOT NULL,
                    recent_current_ma REAL NOT NULL,
                    baseline_lost_steps_hr REAL NOT NULL,
                    recent_lost_steps_hr REAL NOT NULL,
                    sample_count INTEGER NOT NULL,
                    compiled_at REAL NOT NULL,
                    PRIMARY KEY (arm, joint_id)
                );
            """)
            for tbl in ("telemetry_raw", "telemetry_hourly"):
                cols = {r[1] for r in conn.execute(f"PRAGMA table_info({tbl})").fetchall()}
                if "is_real" not in cols:
                    conn.execute(f"ALTER TABLE {tbl} ADD COLUMN is_real INTEGER NOT NULL DEFAULT 0")
            conn.execute(
                "CREATE INDEX IF NOT EXISTS idx_telemetry_real_arm_joint ON telemetry_raw(is_real, arm, joint_id, timestamp)"
            )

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
                1 if s.is_real else 0,
            )
            for s in samples
        ]
        with self._lock, self._get_connection() as conn:
            conn.executemany(
                """
                INSERT INTO telemetry_raw (
                    timestamp, arm, joint_id, target_deg, actual_deg, error_deg,
                    current_ma, voltage_v, power_w, temperature_c, torque_nm,
                    lost_steps, health_status, is_real
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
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
                        is_real=bool(row["is_real"]) if "is_real" in row.keys() else False,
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
        """Queries time-series telemetry between start_time and end_time on a fixed synchronized grid.

        Returns (x_vals, y_vals):
          - x_vals: Timestamps relative to end_time in seconds (e.g. -3600.0 to 0.0),
                    aligned on a fixed grid of max_points.
          - y_vals: Floating point values for the requested metric:
              - 'current': Amperes (A), baseline 0.0 A when inactive.
              - 'temperature': Celsius (°C), baseline 25.0 °C when inactive.
              - 'power': Watts (W), baseline 0.0 W when inactive.
            If joint_id is None and metric == 'power', returns total arm power.
        """
        if end_time <= start_time:
            return [], []

        span = end_time - start_time
        num_points = max(10, max_points)
        bucket_s = span / float(num_points)

        default_val = 25.0 if metric == "temperature" else 0.0

        with self._lock, self._get_connection() as conn:
            # Check if any records exist at all in database for this arm
            has_records = conn.execute(
                "SELECT 1 FROM telemetry_raw WHERE arm = ? LIMIT 1",
                (arm,),
            ).fetchone()
            if not has_records:
                return [], []

            if joint_id is not None:
                val_expr = _metric_sql_expr(metric)

                query = f"""
                    SELECT
                        (CAST((timestamp - ?) / ? AS INTEGER)) AS b_idx,
                        {val_expr} AS val
                    FROM telemetry_raw
                    WHERE arm = ? AND joint_id = ? AND timestamp BETWEEN ? AND ?
                    GROUP BY b_idx
                    ORDER BY b_idx ASC
                """
                cursor = conn.execute(
                    query,
                    (start_time, bucket_s, arm, joint_id, start_time, end_time),
                )
                bucket_map = {
                    min(num_points - 1, max(0, int(row[0]))): float(row[1])
                    for row in cursor.fetchall()
                }
            else:
                # Total power summed across joints per bucket
                query = f"""
                    SELECT
                        b_idx,
                        SUM(avg_joint_pwr) AS val
                    FROM (
                        SELECT
                            (CAST((timestamp - ?) / ? AS INTEGER)) AS b_idx,
                            joint_id,
                            AVG(power_w) AS avg_joint_pwr
                        FROM telemetry_raw
                        WHERE arm = ? AND timestamp BETWEEN ? AND ?
                        GROUP BY b_idx, joint_id
                    )
                    GROUP BY b_idx
                    ORDER BY b_idx ASC
                """
                cursor = conn.execute(
                    query,
                    (start_time, bucket_s, arm, start_time, end_time),
                )
                bucket_map = {
                    min(num_points - 1, max(0, int(row[0]))): float(row[1])
                    for row in cursor.fetchall()
                }

            x_vals = [(i * bucket_s) - span for i in range(num_points)]
            y_vals = [bucket_map.get(i, default_val) for i in range(num_points)]
            x_vals.append(0.0)
            y_vals.append(y_vals[-1])

            return x_vals, y_vals

    def get_recorded_time_bounds(self, only_real: bool = False) -> Optional[Tuple[float, float]]:
        """Return (min_timestamp, max_timestamp) stored in telemetry_raw, or None if empty."""
        query = (
            "SELECT MIN(timestamp), MAX(timestamp) FROM telemetry_raw WHERE is_real = 1"
            if only_real
            else "SELECT MIN(timestamp), MAX(timestamp) FROM telemetry_raw"
        )
        with self._lock, self._get_connection() as conn:
            row = conn.execute(query).fetchone()
        if not row or row[0] is None or row[1] is None:
            return None
        return float(row[0]), float(row[1])

    def query_arm_series_window(
        self,
        arm: str,
        start_time: float,
        end_time: float,
        metric: str = "current",
        num_bins: int = 600,
    ) -> Tuple[List[float], Dict[int, List[float]], List[float]]:
        """Fetch all 6 joints and total arm power across [start_time, end_time] in one SQLite pass.

        Returns:
            (timestamps, joint_series_dict_1_to_6, total_power_w_series)
        """
        if end_time <= start_time:
            return [], {j: [] for j in range(1, 7)}, []

        bins = max(10, int(num_bins))
        span = float(end_time - start_time)
        bucket_s = span / float(bins)
        default_val = 25.0 if metric == "temperature" else 0.0

        t_grid = [start_time + (i + 0.5) * bucket_s for i in range(bins)]
        joint_series: Dict[int, List[float]] = {j: [default_val] * bins for j in range(1, 7)}
        total_power: List[float] = [0.0] * bins

        with self._lock, self._get_connection() as conn:
            cursor = conn.execute(
                """
                SELECT
                    CAST((timestamp - ?) / ? AS INTEGER) AS b_idx,
                    joint_id,
                    AVG(current_ma / 1000.0) AS avg_curr_a,
                    AVG(temperature_c) AS avg_temp_c,
                    AVG(power_w) AS avg_pwr_w,
                    SUM(lost_steps) AS sum_lost_steps
                FROM telemetry_raw
                WHERE arm = ? AND timestamp BETWEEN ? AND ?
                GROUP BY b_idx, joint_id
                ORDER BY b_idx ASC
                """,
                (start_time, bucket_s, arm, start_time, end_time),
            )
            for row in cursor.fetchall():
                b_idx = min(bins - 1, max(0, int(row[0])))
                j_id = int(row[1])
                if 1 <= j_id <= 6:
                    if metric == "current":
                        joint_series[j_id][b_idx] = float(row[2])
                    elif metric == "temperature":
                        joint_series[j_id][b_idx] = float(row[3])
                    elif metric == "lost_steps":
                        joint_series[j_id][b_idx] = float(row[5])
                    else:
                        joint_series[j_id][b_idx] = float(row[4])
                    total_power[b_idx] += float(row[4])

        return t_grid, joint_series, total_power

    def _query_populated_arm_buckets(
        self,
        arm: str,
        start_time: float,
        end_time: float,
        metric: str,
        bucket_s: float,
        actual_bins: int,
    ) -> Dict[int, Tuple[Dict[int, float], float]]:
        populated: Dict[int, Tuple[Dict[int, float], float]] = {}
        with self._lock, self._get_connection() as conn:
            cursor = conn.execute(
                """
                SELECT
                    CAST((timestamp - ?) / ? AS INTEGER) AS b_idx,
                    joint_id,
                    AVG(current_ma / 1000.0) AS avg_curr_a,
                    AVG(temperature_c) AS avg_temp_c,
                    AVG(power_w) AS avg_pwr_w,
                    SUM(lost_steps) AS sum_lost_steps
                FROM telemetry_raw
                WHERE arm = ? AND timestamp BETWEEN ? AND ?
                GROUP BY b_idx, joint_id
                ORDER BY b_idx ASC
                """,
                (start_time, bucket_s, arm, start_time, end_time),
            )
            for row in cursor.fetchall():
                b_idx = min(actual_bins - 1, max(0, int(row[0])))
                j_id = int(row[1])
                if 1 <= j_id <= 6:
                    j_map, tot_p = populated.setdefault(b_idx, ({}, 0.0))
                    if metric == "current":
                        j_map[j_id] = float(row[2])
                    elif metric == "temperature":
                        j_map[j_id] = float(row[3])
                    elif metric == "lost_steps":
                        j_map[j_id] = float(row[5])
                    else:
                        j_map[j_id] = float(row[4])
                    populated[b_idx] = (j_map, tot_p + float(row[4]))
        return populated

    def query_arm_points(
        self,
        arm: str,
        start_time: float,
        end_time: float,
        metric: str = "current",
        max_points: int = 450,
    ) -> Tuple[List[float], Dict[int, List[float]], List[float]]:
        """Query recorded points across [start_time, end_time] without empty-bin zero spikes."""
        if end_time <= start_time:
            return [], {j: [] for j in range(1, 7)}, []

        span = float(end_time - start_time)
        bins = max(10, int(max_points))
        bucket_s = max(1.0, span / float(bins))
        actual_bins = max(1, int(math.ceil(span / bucket_s)))
        default_val = 25.0 if metric == "temperature" else 0.0

        populated = self._query_populated_arm_buckets(
            arm=arm,
            start_time=start_time,
            end_time=end_time,
            metric=metric,
            bucket_s=bucket_s,
            actual_bins=actual_bins,
        )
        return self._assemble_gap_aware_series(
            populated=populated,
            start_time=start_time,
            end_time=end_time,
            bucket_s=bucket_s,
            default_val=default_val,
        )

    @staticmethod
    def _assemble_gap_aware_series(
        populated: Dict[int, Tuple[Dict[int, float], float]],
        start_time: float,
        end_time: float,
        bucket_s: float,
        default_val: float,
    ) -> Tuple[List[float], Dict[int, List[float]], List[float]]:
        """Build time series inserting baseline anchors only across genuine inactivity gaps."""
        if not populated:
            return [start_time, end_time], {j: [default_val, default_val] for j in range(1, 7)}, [0.0, 0.0]

        t_out: List[float] = []
        j_out: Dict[int, List[float]] = {j: [] for j in range(1, 7)}
        tot_out: List[float] = []

        gap_thresh = max(45.0, bucket_s * 3.0)
        sorted_bins = sorted(populated.keys())

        def _append_baseline(t_val: float) -> None:
            t_out.append(t_val)
            for j in range(1, 7):
                j_out[j].append(default_val)
            tot_out.append(0.0)

        first_t = min(end_time, start_time + (sorted_bins[0] + 0.5) * bucket_s)
        if first_t - start_time > gap_thresh:
            _append_baseline(start_time)
            _append_baseline(max(start_time, first_t - min(bucket_s * 0.5, (first_t - start_time) * 0.25)))

        prev_t: Optional[float] = None
        last_vals: Dict[int, float] = {j: default_val for j in range(1, 7)}
        for b_idx in sorted_bins:
            t_b = min(end_time, start_time + (b_idx + 0.5) * bucket_s)
            if prev_t is not None and (t_b - prev_t) > gap_thresh:
                edge = min(bucket_s * 0.5, (t_b - prev_t) * 0.25)
                _append_baseline(prev_t + edge)
                _append_baseline(t_b - edge)

            j_map, tot_p = populated[b_idx]
            t_out.append(t_b)
            for j in range(1, 7):
                if j in j_map:
                    last_vals[j] = j_map[j]
                j_out[j].append(last_vals[j])
            tot_out.append(tot_p)
            prev_t = t_b

        if prev_t is not None and (end_time - prev_t) > gap_thresh:
            edge = min(bucket_s * 0.5, (end_time - prev_t) * 0.25)
            _append_baseline(prev_t + edge)
            _append_baseline(end_time)

        return t_out, j_out, tot_out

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
                            voltage_v=24.0,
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
        self,
        arm: str,
        program_name: Optional[str] = None,
        joint_id: Optional[int] = None,
        max_cycles: int = 3,
    ) -> List[CycleOverlayData]:
        """Retrieves normalized trajectory telemetry for up to N recent cycles of a program."""
        with self._lock, self._get_connection() as conn:
            if program_name:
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
            else:
                cycle_rows = conn.execute(
                    """
                    SELECT cycle_id, program_name, start_time, end_time, duration_s, status
                    FROM cycles
                    WHERE status = 'COMPLETED'
                    ORDER BY start_time DESC
                    LIMIT ?
                    """,
                    (max_cycles,),
                ).fetchall()

            overlays = []
            for c_row in cycle_rows:
                c_id = c_row["cycle_id"]
                if joint_id is not None:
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
                else:
                    # Total arm current/power aggregated across all joints for this cycle
                    samples_cursor = conn.execute(
                        """
                        SELECT
                            progress_pct,
                            SUM(current_ma) as current_ma,
                            AVG(temperature_c) as temperature_c,
                            MAX(ABS(error_deg)) as error_deg,
                            AVG(timestamp) as timestamp
                        FROM cycle_samples
                        WHERE cycle_id = ? AND arm = ?
                        GROUP BY progress_pct
                        ORDER BY progress_pct ASC
                        """,
                        (c_id, arm),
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

    # --- Retention & Storage Cap (configurable up to 1.5 GB) ---

    def enforce_storage_limit(self, max_bytes: int = 1_500_000_000, retention_days: int = 180) -> None:
        """Enforces retention_days cutoff and storage cap <= max_bytes (default: 1.5 GB)."""
        db_file = Path(self.db_path)
        if not db_file.exists():
            return

        wal_file = Path(f"{self.db_path}-wal")
        shm_file = Path(f"{self.db_path}-shm")

        def _total_size_bytes() -> int:
            total = db_file.stat().st_size if db_file.exists() else 0
            if wal_file.exists():
                total += wal_file.stat().st_size
            if shm_file.exists():
                total += shm_file.stat().st_size
            return total

        try:
            # 1. Prune records older than retention_days (default: 180 days = 6 months)
            cutoff_time = time.time() - (retention_days * 86400)
            with self._lock, self._get_connection() as conn:
                conn.execute("DELETE FROM telemetry_raw WHERE timestamp < ?", (cutoff_time,))
                conn.commit()

            # 2. Check total disk size against max_bytes (1.5 GB)
            current_size = _total_size_bytes()
            if current_size <= max_bytes:
                return

            target_size = int(max_bytes * 0.90)  # Prune to 90% threshold
            with self._lock, self._get_connection() as conn:
                conn.execute("PRAGMA wal_checkpoint(TRUNCATE)")

                # Prune in batches of 50,000 rows until under target size
                while _total_size_bytes() > target_size:
                    row = conn.execute(
                        "SELECT timestamp FROM telemetry_raw ORDER BY timestamp ASC LIMIT 1 OFFSET 50000"
                    ).fetchone()
                    if not row:
                        total_count = conn.execute("SELECT COUNT(*) FROM telemetry_raw").fetchone()[0]
                        if total_count <= 1000:
                            break
                        row = conn.execute(
                            f"SELECT timestamp FROM telemetry_raw ORDER BY timestamp ASC LIMIT 1 OFFSET {total_count // 2}"
                        ).fetchone()
                        if row:
                            conn.execute("DELETE FROM telemetry_raw WHERE timestamp <= ?", (row[0],))
                            conn.commit()
                        break

                    cutoff = row[0]
                    conn.execute("DELETE FROM telemetry_raw WHERE timestamp <= ?", (cutoff,))
                    conn.commit()
                    conn.execute("PRAGMA wal_checkpoint(TRUNCATE)")

                conn.execute("VACUUM")
        except Exception as exc:
            logger.error(f"Failed to enforce storage limit: {exc}")

    def checkpoint(self) -> None:
        """Checkpoints SQLite WAL journal to guarantee disk persistence."""
        try:
            with self._lock, self._get_connection() as conn:
                conn.execute("PRAGMA wal_checkpoint(TRUNCATE)")
        except Exception as exc:
            logger.warning(f"SQLite WAL checkpoint failed: {exc}")

    def clear_all_history(self) -> None:
        """Permanently deletes all historical telemetry and cycle samples from the database."""
        try:
            with self._lock, self._get_connection() as conn:
                conn.execute("DELETE FROM telemetry_raw")
                conn.execute("DELETE FROM telemetry_hourly")
                conn.execute("DELETE FROM cycle_samples")
                conn.execute("DELETE FROM cycles")
                conn.commit()
                conn.execute("PRAGMA wal_checkpoint(TRUNCATE)")
                conn.execute("VACUUM")
        except Exception as exc:
            logger.error(f"Failed to clear database history: {exc}")

    def aggregate_hourly_and_cleanup(self, retention_days: int = 7) -> None:
        """Rolls up raw telemetry older than retention_days into telemetry_hourly, then purges raw data."""
        cutoff_time = time.time() - (retention_days * 86400)
        with self._lock, self._get_connection() as conn:
            conn.execute(
                """
                INSERT INTO telemetry_hourly (
                    hour_start, arm, joint_id, avg_current_ma, max_current_ma,
                    avg_temperature_c, max_temperature_c, max_error_deg, total_lost_steps, is_real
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
                    SUM(lost_steps) AS total_lost_steps,
                    is_real
                FROM telemetry_raw
                WHERE timestamp < ?
                GROUP BY hour_start, arm, joint_id, is_real
                """,
                (cutoff_time,),
            )
            conn.execute("DELETE FROM telemetry_raw WHERE timestamp < ?", (cutoff_time,))
            conn.commit()
            conn.execute("PRAGMA wal_checkpoint(TRUNCATE)")

    def get_joint_time_bounds(
        self, arm: str, joint_id: int, min_timestamp: float = 0.0, only_real: bool = True
    ) -> Optional[Tuple[float, float, int]]:
        """Return (min_ts, max_ts, row_count) for a joint across raw and hourly tables."""
        real_clause = " AND is_real = 1" if only_real else ""
        with self._lock, self._get_connection() as conn:
            raw_row = conn.execute(
                f"""
                SELECT MIN(timestamp), MAX(timestamp), COUNT(*)
                FROM telemetry_raw
                WHERE arm = ? AND joint_id = ? AND timestamp >= ?{real_clause}
                """,
                (arm, joint_id, min_timestamp),
            ).fetchone()
            hr_row = conn.execute(
                f"""
                SELECT MIN(hour_start), MAX(hour_start), COUNT(*)
                FROM telemetry_hourly
                WHERE arm = ? AND joint_id = ? AND hour_start >= ?{real_clause}
                """,
                (arm, joint_id, min_timestamp),
            ).fetchone()

        mins: List[float] = []
        maxs: List[float] = []
        total_cnt = 0
        if raw_row and raw_row[2] and raw_row[2] > 0:
            mins.append(float(raw_row[0]))
            maxs.append(float(raw_row[1]))
            total_cnt += int(raw_row[2])
        if hr_row and hr_row[2] and hr_row[2] > 0:
            mins.append(float(hr_row[0]))
            maxs.append(float(hr_row[1]) + 3600.0)
            total_cnt += int(hr_row[2])
        if total_cnt == 0:
            return None
        return min(mins), max(maxs), total_cnt

    def query_slice_stats(
        self,
        arm: str,
        joint_id: int,
        start_time: float,
        end_time: float,
        only_real: bool = True,
    ) -> Optional[Dict[str, float]]:
        """Return average temp, average abs current, max error, and lost-steps/hr over [start_time, end_time]."""
        if end_time < start_time:
            return None
        real_clause = " AND is_real = 1" if only_real else ""
        with self._lock, self._get_connection() as conn:
            row = conn.execute(
                f"""
                SELECT
                    COUNT(*) AS cnt,
                    AVG(temperature_c) AS avg_temp,
                    AVG(ABS(current_ma)) AS avg_curr,
                    MAX(ABS(error_deg)) AS max_err,
                    SUM(lost_steps) AS sum_lost,
                    MIN(timestamp) AS t_min,
                    MAX(timestamp) AS t_max
                FROM telemetry_raw
                WHERE arm = ? AND joint_id = ? AND timestamp BETWEEN ? AND ?{real_clause}
                """,
                (arm, joint_id, start_time, end_time),
            ).fetchone()

            if row and row["cnt"] and int(row["cnt"]) > 0:
                span_hr = max(1.0, (float(row["t_max"]) - float(row["t_min"])) / 3600.0)
                return {
                    "count": float(row["cnt"]),
                    "avg_temp_c": float(row["avg_temp"]),
                    "avg_current_ma": float(row["avg_curr"]),
                    "max_error_deg": float(row["max_err"]),
                    "lost_steps_hr": float(row["sum_lost"] or 0.0) / span_hr,
                }

            # Fallback to hourly rollups for older 1m/3m/6m windows
            hr_row = conn.execute(
                f"""
                SELECT
                    COUNT(*) AS cnt,
                    AVG(avg_temperature_c) AS avg_temp,
                    AVG(avg_current_ma) AS avg_curr,
                    MAX(max_error_deg) AS max_err,
                    SUM(total_lost_steps) AS sum_lost
                FROM telemetry_hourly
                WHERE arm = ? AND joint_id = ? AND hour_start BETWEEN ? AND ?{real_clause}
                """,
                (arm, joint_id, start_time - 3600.0, end_time),
            ).fetchone()
            if hr_row and hr_row["cnt"] and int(hr_row["cnt"]) > 0:
                span_hr = max(1.0, float(hr_row["cnt"]))
                return {
                    "count": float(hr_row["cnt"]),
                    "avg_temp_c": float(hr_row["avg_temp"]),
                    "avg_current_ma": float(hr_row["avg_curr"]),
                    "max_error_deg": float(hr_row["max_err"]),
                    "lost_steps_hr": float(hr_row["sum_lost"] or 0.0) / span_hr,
                }
        return None

    def save_compiled_diagnosis(self, reports: List[JointDiagnosisReport]) -> None:
        """Persist compiled health diagnosis snapshots across all joints."""
        if not reports:
            return
        rows = [
            (
                r.arm,
                r.joint_id,
                r.period_key,
                r.motor_model,
                r.health_state.value,
                r.condition_trend.value,
                r.why,
                r.baseline_temp_c,
                r.recent_temp_c,
                r.baseline_current_ma,
                r.recent_current_ma,
                r.baseline_lost_steps_hr,
                r.recent_lost_steps_hr,
                r.sample_count,
                r.compiled_at,
            )
            for r in reports
        ]
        with self._lock, self._get_connection() as conn:
            conn.executemany(
                """
                INSERT OR REPLACE INTO health_compilations (
                    arm, joint_id, period_key, motor_model, health_state,
                    condition_trend, why, baseline_temp_c, recent_temp_c,
                    baseline_current_ma, recent_current_ma,
                    baseline_lost_steps_hr, recent_lost_steps_hr,
                    sample_count, compiled_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                rows,
            )

    def load_compiled_diagnosis(self) -> List[JointDiagnosisReport]:
        """Load the most recently compiled joint diagnosis reports."""
        with self._lock, self._get_connection() as conn:
            rows = conn.execute(
                """
                SELECT * FROM health_compilations
                ORDER BY arm ASC, joint_id ASC
                """
            ).fetchall()
        reports: List[JointDiagnosisReport] = []
        for row in rows:
            reports.append(
                JointDiagnosisReport(
                    arm=row["arm"],
                    joint_id=int(row["joint_id"]),
                    motor_model=row["motor_model"],
                    period_key=row["period_key"],
                    health_state=MotorHealthStatus(row["health_state"]),
                    condition_trend=MotorConditionTrend(row["condition_trend"]),
                    why=row["why"],
                    baseline_temp_c=float(row["baseline_temp_c"]),
                    recent_temp_c=float(row["recent_temp_c"]),
                    baseline_current_ma=float(row["baseline_current_ma"]),
                    recent_current_ma=float(row["recent_current_ma"]),
                    baseline_lost_steps_hr=float(row["baseline_lost_steps_hr"]),
                    recent_lost_steps_hr=float(row["recent_lost_steps_hr"]),
                    sample_count=int(row["sample_count"]),
                    compiled_at=float(row["compiled_at"]),
                )
            )
        return reports


class TelemetryManager:
    """Coordinates real-time in-memory caching and persistent storage for 12 motors.

    Persistence is completely offloaded to a background worker thread to ensure
    zero SQLite disk I/O, zero database locks, and zero pauses on the GUI thread.
    Parameters (sampling_rate_hz, flush_interval_seconds, retention_days, max_storage_mb)
    are dynamically loaded from ~/.config/robotarm/arms.yaml under monitoring.history_recording.
    """

    def __init__(self, db_path: Optional[str] = None) -> None:
        self.db = TelemetryDatabase(db_path=db_path)
        self._lock = threading.RLock()
        self._cache: Dict[str, MotorTelemetrySample] = {}

        # Default parameters from arms.yaml
        self.sampling_rate_hz: float = 3.0
        self.flush_interval_seconds: float = 300.0
        self.retention_days: int = 180
        self.max_storage_mb: int = 1500
        self.max_storage_bytes: int = 1500 * 1024 * 1024
        self._min_sample_interval: float = 1.0 / 3.0
        self._last_sample_time: Dict[str, float] = {}

        self._load_config_parameters()

        self._uncommitted_samples: List[MotorTelemetrySample] = []
        self._last_cumulative_lost: Dict[str, int] = {}
        self._pending_lost_steps: Dict[str, int] = {}
        self._latest_diagnosis: Optional[SystemDiagnosisReport] = None
        self._recording_enabled: bool = True
        self._last_flush_time = time.time()
        self._running = True
        self._flush_event = threading.Event()

        # Dedicated background worker thread for non-blocking disk persistence
        self._writer_thread = threading.Thread(
            target=self._db_writer_loop,
            name="TelemetryDBWriter",
            daemon=True,
        )
        self._writer_thread.start()

        # Auto-flush on process exit
        import atexit
        atexit.register(self.flush)

    @property
    def recording_enabled(self) -> bool:
        with self._lock:
            return self._recording_enabled

    def set_recording_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._recording_enabled = enabled
            logger.info("Telemetry persistent recording %s", "enabled" if enabled else "paused")

    def clear_history(self) -> None:
        """Clears all uncommitted telemetry and clears the persistent database."""
        with self._lock:
            self._uncommitted_samples.clear()
            self._last_cumulative_lost.clear()
            self._pending_lost_steps.clear()
            self._latest_diagnosis = None
        self.db.clear_all_history()

    @property
    def _pending_batch(self) -> List[MotorTelemetrySample]:
        with self._lock:
            return list(self._uncommitted_samples)

    def _load_config_parameters(self) -> None:
        try:
            from app.core.storage import StorageManager
            cfg = StorageManager.load_config()
            mon_cfg = cfg.get("monitoring", {})
            rec_cfg = mon_cfg.get("history_recording", {})
            self.sampling_rate_hz = float(rec_cfg.get("sampling_rate_hz", 3.0))
            self.flush_interval_seconds = float(rec_cfg.get("flush_interval_seconds", 300.0))
            self.retention_days = int(rec_cfg.get("retention_days", 180))
            self.max_storage_mb = int(rec_cfg.get("max_storage_mb", 1500))
        except Exception as exc:
            logger.debug(f"Could not load history recording config from arms.yaml, using defaults: {exc}")

        self.max_storage_bytes = self.max_storage_mb * 1024 * 1024
        self._min_sample_interval = 1.0 / max(0.1, self.sampling_rate_hz)

    def _cache_key(self, arm: str, joint_id: int) -> str:
        return f"{arm}_{joint_id}"

    def ingest_lost_steps(self, arm: str, cumulative_lost_steps: List[int]) -> List[int]:
        """Track cumulative lost microsteps from firmware LOSS packets and queue interval deltas."""
        deltas: List[int] = [0] * 6
        with self._lock:
            for idx in range(min(6, len(cumulative_lost_steps))):
                joint_id = idx + 1
                key = self._cache_key(arm, joint_id)
                cur_val = max(0, int(cumulative_lost_steps[idx]))
                prev_val = self._last_cumulative_lost.get(key)
                if prev_val is None:
                    delta = cur_val
                elif cur_val >= prev_val:
                    delta = cur_val - prev_val
                else:
                    # Board reset counter to 0
                    delta = cur_val
                self._last_cumulative_lost[key] = cur_val
                if delta > 0:
                    self._pending_lost_steps[key] = self._pending_lost_steps.get(key, 0) + delta
                deltas[idx] = delta
        return deltas

    def reset_live_state(self) -> None:
        """Reset transient live counters when switching between simulation and real hardware."""
        with self._lock:
            self._last_cumulative_lost.clear()
            self._pending_lost_steps.clear()
            self._cache.clear()

    def record_telemetry(
        self,
        arm: str,
        joint_id: int,
        target_deg: float,
        actual_deg: float,
        current_ma: float,
        voltage_v: float = 24.0,
        temperature_c: float = 30.0,
        lost_steps: int = 0,
        is_real: bool = False,
    ) -> MotorTelemetrySample:
        """Ingests live telemetry from an arm joint (100% non-blocking)."""
        key = self._cache_key(arm, joint_id)
        now = time.time()

        with self._lock:
            pending_lost = self._pending_lost_steps.pop(key, 0)
            total_lost = max(0, int(lost_steps) + pending_lost)
            sample = MotorTelemetrySample(
                arm=arm,
                joint_id=joint_id,
                target_deg=target_deg,
                actual_deg=actual_deg,
                current_ma=current_ma,
                voltage_v=voltage_v,
                temperature_c=temperature_c,
                lost_steps=total_lost,
                timestamp=now,
                is_real=bool(is_real),
            )
            # 1. Update in-memory cache immediately for live number cards & health
            self._cache[key] = sample

            # 2. Rate-limit persistent recording to configured sampling_rate_hz (default: 3 Hz)
            if self._recording_enabled and (now - self._last_sample_time.get(key, 0.0)) >= self._min_sample_interval:
                self._last_sample_time[key] = now
                self._uncommitted_samples.append(sample)

        return sample

    def _db_writer_loop(self) -> None:
        """Background thread writing batched samples to SQLite every flush_interval_seconds."""
        while self._running:
            # Wait until flush interval expires or flush event is triggered
            triggered = self._flush_event.wait(timeout=min(1.0, self.flush_interval_seconds))
            if not self._running:
                break

            now = time.time()
            should_flush = triggered or ((now - self._last_flush_time) >= self.flush_interval_seconds)
            if should_flush:
                if triggered:
                    self._flush_event.clear()
                self._last_flush_time = now

                batch_to_write: List[MotorTelemetrySample] = []
                with self._lock:
                    if self._uncommitted_samples:
                        batch_to_write = list(self._uncommitted_samples)
                        self._uncommitted_samples.clear()

                if batch_to_write:
                    try:
                        self.db.insert_raw_batch(batch_to_write)
                        self.db.enforce_storage_limit(self.max_storage_bytes, self.retention_days)
                    except Exception as exc:
                        logger.error(f"Error writing telemetry batch in background: {exc}")

    def flush(self) -> None:
        """Flushes uncommitted samples to database immediately."""
        batch_to_write: List[MotorTelemetrySample] = []
        with self._lock:
            if self._uncommitted_samples:
                batch_to_write = list(self._uncommitted_samples)
                self._uncommitted_samples.clear()

        if batch_to_write:
            try:
                self.db.insert_raw_batch(batch_to_write)
            except Exception as exc:
                logger.error(f"Error flushing telemetry: {exc}")

        self._flush_event.set()

    def stop(self) -> None:
        """Flushes pending samples and stops the background database writer thread."""
        self._running = False
        self.flush()
        if hasattr(self, "_writer_thread") and self._writer_thread.is_alive():
            self._writer_thread.join(timeout=1.0)

    def query_timeline(
        self,
        arm: str,
        start_time: float,
        end_time: float,
        joint_id: Optional[int] = None,
        metric: str = "current",
        max_points: int = 150,
    ) -> Tuple[List[float], List[float]]:
        """Queries historical timeline from SQLite and merges uncommitted in-memory samples."""
        x_vals, y_vals = self.db.query_history_timeline(
            arm=arm,
            start_time=start_time,
            end_time=end_time,
            joint_id=joint_id,
            metric=metric,
            max_points=max_points,
        )

        span = end_time - start_time
        num_points = max(10, max_points)
        bucket_s = span / float(num_points)
        default_val = 25.0 if metric == "temperature" else 0.0

        if not x_vals:
            # If DB had no records in range, generate standard grid
            if end_time <= start_time:
                return [], []
            x_vals = [(i * bucket_s) - span for i in range(num_points)]
            y_vals = [default_val] * num_points
            x_vals.append(0.0)
            y_vals.append(default_val)
        else:
            num_points = len(x_vals) - 1
            bucket_s = span / float(max(1, num_points))

        # Merge uncommitted in-memory samples from _uncommitted_samples (without disk I/O)
        with self._lock:
            if self._uncommitted_samples:
                if joint_id is not None:
                    pending_buckets: Dict[int, List[float]] = {}
                    for s in self._uncommitted_samples:
                        if s.arm == arm and s.joint_id == joint_id and (start_time <= s.timestamp <= end_time):
                            b_idx = min(num_points - 1, max(0, int((s.timestamp - start_time) / bucket_s)))
                            pending_buckets.setdefault(b_idx, []).append(_sample_metric_val(s, metric))

                    for b_idx, vals in pending_buckets.items():
                        y_vals[b_idx] = _aggregate_metric_vals(vals, metric)
                    if (num_points - 1) in pending_buckets:
                        y_vals[-1] = y_vals[num_points - 1]
                else:
                    # Total power: sum across all joints per bucket
                    pwr_buckets: Dict[int, Dict[int, List[float]]] = {}
                    for s in self._uncommitted_samples:
                        if s.arm == arm and (start_time <= s.timestamp <= end_time):
                            b_idx = min(num_points - 1, max(0, int((s.timestamp - start_time) / bucket_s)))
                            pwr_buckets.setdefault(b_idx, {}).setdefault(s.joint_id, []).append(s.power_w)

                    for b_idx, joint_map in pwr_buckets.items():
                        bucket_total_pwr = sum(sum(vals) / len(vals) for vals in joint_map.values())
                        y_vals[b_idx] = bucket_total_pwr
                    if (num_points - 1) in pwr_buckets:
                        y_vals[-1] = y_vals[num_points - 1]

        return x_vals, y_vals

    def get_recorded_time_bounds(self, only_real: bool = False) -> Optional[Tuple[float, float]]:
        """Return earliest and latest timestamps across SQLite and uncommitted cache."""
        bounds = self.db.get_recorded_time_bounds(only_real=only_real)
        with self._lock:
            uncommitted = [s for s in self._uncommitted_samples if (not only_real or s.is_real)]
            if uncommitted:
                u_min = min(s.timestamp for s in uncommitted)
                u_max = max(s.timestamp for s in uncommitted)
                if bounds is None:
                    return u_min, u_max
                return min(bounds[0], u_min), max(bounds[1], u_max)
        return bounds

    def query_arm_window(
        self,
        arm: str,
        start_time: float,
        end_time: float,
        metric: str = "current",
        num_bins: int = 600,
    ) -> Tuple[List[float], Dict[int, List[float]], List[float]]:
        """Query all 6 joints + total arm power across [start_time, end_time] and merge uncommitted samples."""
        t_grid, joint_series, total_power = self.db.query_arm_series_window(
            arm=arm,
            start_time=start_time,
            end_time=end_time,
            metric=metric,
            num_bins=num_bins,
        )
        if not t_grid:
            return t_grid, joint_series, total_power

        bins = len(t_grid)
        span = float(end_time - start_time)
        bucket_s = span / float(bins)

        with self._lock:
            if self._uncommitted_samples:
                joint_buckets: Dict[int, Dict[int, List[Tuple[float, float]]]] = {}
                for s in self._uncommitted_samples:
                    if s.arm == arm and (start_time <= s.timestamp <= end_time):
                        b_idx = min(bins - 1, max(0, int((s.timestamp - start_time) / bucket_s)))
                        m_val = _sample_metric_val(s, metric)
                        joint_buckets.setdefault(b_idx, {}).setdefault(s.joint_id, []).append(
                            (m_val, s.power_w)
                        )

                for b_idx, j_map in joint_buckets.items():
                    total_pwr_bin = 0.0
                    for j_id, pairs in j_map.items():
                        if 1 <= j_id <= 6:
                            joint_series[j_id][b_idx] = _aggregate_metric_vals([p[0] for p in pairs], metric)
                            total_pwr_bin += sum(p[1] for p in pairs) / len(pairs)
                    total_power[b_idx] = total_pwr_bin

        return t_grid, joint_series, total_power

    def query_arm_points(
        self,
        arm: str,
        start_time: float,
        end_time: float,
        metric: str = "current",
        max_points: int = 450,
    ) -> Tuple[List[float], Dict[int, List[float]], List[float]]:
        """Query gap-aware recorded points across [start_time, end_time] + uncommitted samples."""
        if end_time <= start_time:
            return [], {j: [] for j in range(1, 7)}, []

        span = float(end_time - start_time)
        bins = max(10, int(max_points))
        bucket_s = max(1.0, span / float(bins))
        actual_bins = max(1, int(math.ceil(span / bucket_s)))
        default_val = 25.0 if metric == "temperature" else 0.0

        populated = self.db._query_populated_arm_buckets(
            arm=arm,
            start_time=start_time,
            end_time=end_time,
            metric=metric,
            bucket_s=bucket_s,
            actual_bins=actual_bins,
        )

        with self._lock:
            if self._uncommitted_samples:
                u_buckets: Dict[int, Dict[int, List[Tuple[float, float]]]] = {}
                for s in self._uncommitted_samples:
                    if s.arm == arm and (start_time <= s.timestamp <= end_time):
                        b_idx = min(actual_bins - 1, max(0, int((s.timestamp - start_time) / bucket_s)))
                        m_val = _sample_metric_val(s, metric)
                        u_buckets.setdefault(b_idx, {}).setdefault(s.joint_id, []).append(
                            (m_val, s.power_w)
                        )

                for b_idx, j_map in u_buckets.items():
                    existing_j, _ = populated.get(b_idx, ({}, 0.0))
                    merged_j = dict(existing_j)
                    for j_id, pairs in j_map.items():
                        if 1 <= j_id <= 6:
                            merged_j[j_id] = _aggregate_metric_vals([p[0] for p in pairs], metric)
                    # Recompute total power cleanly across joints in this bucket
                    if metric == "power":
                        tot_p = sum(merged_j.values())
                    else:
                        tot_p = populated.get(b_idx, ({}, 0.0))[1]
                        if tot_p == 0.0:
                            tot_p = sum(sum(p[1] for p in pairs) / len(pairs) for pairs in j_map.values())
                    populated[b_idx] = (merged_j, tot_p)

        return self.db._assemble_gap_aware_series(
            populated=populated,
            start_time=start_time,
            end_time=end_time,
            bucket_s=bucket_s,
            default_val=default_val,
        )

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
        return evaluate_system_health(statuses, enforce_thresholds=True)

    @staticmethod
    def _build_joint_diagnosis(
        arm: str,
        joint_id: int,
        period_key: str,
        ds: MotorDatasheetProfile,
        baseline: Optional[Dict[str, float]],
        recent: Optional[Dict[str, float]],
        total_samples: int,
        compiled_at: float,
    ) -> JointDiagnosisReport:
        """Compute datasheet health state, baseline-vs-recent trend, and human-readable why."""
        if not recent:
            return JointDiagnosisReport(
                arm=arm,
                joint_id=joint_id,
                motor_model=ds.model,
                period_key=period_key,
                health_state=MotorHealthStatus.PERFECT,
                condition_trend=MotorConditionTrend.STABLE,
                why=f"No real-operation telemetry recorded yet (simulation data ignored); calibrated to {ds.model} datasheet limits.",
                baseline_temp_c=0.0,
                recent_temp_c=0.0,
                baseline_current_ma=0.0,
                recent_current_ma=0.0,
                baseline_lost_steps_hr=0.0,
                recent_lost_steps_hr=0.0,
                sample_count=0,
                compiled_at=compiled_at,
            )

        base = baseline or recent
        r_temp = float(recent["avg_temp_c"])
        b_temp = float(base["avg_temp_c"])
        r_curr = float(recent["avg_current_ma"])
        b_curr = float(base["avg_current_ma"])
        r_lost = float(recent["lost_steps_hr"])
        b_lost = float(base["lost_steps_hr"])
        r_err = float(recent.get("max_error_deg", 0.0))

        # 1. Datasheet health state from recent window metrics
        probe = MotorTelemetrySample(
            arm=arm,
            joint_id=joint_id,
            target_deg=0.0,
            actual_deg=r_err,
            current_ma=r_curr,
            temperature_c=r_temp,
            lost_steps=int(round(r_lost)),
            timestamp=compiled_at,
        )
        health_state = evaluate_motor_health(probe, enforce_thresholds=True, datasheet=ds)

        # 2. Temporal condition trend (early slice avg vs recent slice avg)
        d_temp = r_temp - b_temp
        d_curr_pct = ((r_curr - b_curr) / max(1.0, ds.nominal_current_ma)) * 100.0
        d_lost = r_lost - b_lost

        if baseline is None or total_samples < 2:
            trend = MotorConditionTrend.STABLE
        elif (
            d_temp >= 12.0
            or d_curr_pct >= 25.0
            or d_lost >= 15.0
            or r_temp >= ds.fault_temp_c
            or r_curr >= ds.max_current_ma
            or r_lost >= ds.fault_lost_steps_per_hr
        ):
            trend = MotorConditionTrend.EXTREMELY_DEGRADING
        elif (
            d_temp >= 4.0
            or d_curr_pct >= 10.0
            or d_lost >= 3.0
            or (health_state in (MotorHealthStatus.POOR, MotorHealthStatus.FAULTY) and (d_temp > 0 or d_curr_pct > 0 or d_lost > 0))
        ):
            trend = MotorConditionTrend.DEGRADING
        elif (d_temp <= -3.0 or d_curr_pct <= -8.0 or d_lost <= -2.0) and (
            d_temp < 2.0 and d_curr_pct < 5.0 and d_lost < 1.0
        ):
            trend = MotorConditionTrend.HEALTHIER
        else:
            trend = MotorConditionTrend.STABLE

        if trend == MotorConditionTrend.EXTREMELY_DEGRADING and health_state in (
            MotorHealthStatus.PERFECT,
            MotorHealthStatus.GOOD,
        ):
            health_state = MotorHealthStatus.POOR

        # 3. Concise plain-English explanation combining datasheet & trend deltas
        reasons: List[str] = []
        if r_temp >= ds.fault_temp_c:
            reasons.append(f"Temp critical {r_temp:.1f}°C >= {ds.fault_temp_c:.0f}°C datasheet max")
        elif r_temp >= ds.warn_temp_c:
            reasons.append(f"Temp elevated {r_temp:.1f}°C (warn {ds.warn_temp_c:.0f}°C)")
        if abs(d_temp) >= 2.5:
            verb = "rose" if d_temp > 0 else "cooled"
            reasons.append(f"Temp {verb} {d_temp:+.1f}°C ({b_temp:.1f}->{r_temp:.1f}°C)")

        if r_curr >= ds.max_current_ma:
            reasons.append(f"Current at datasheet max {r_curr:.0f} mA")
        elif abs(d_curr_pct) >= 8.0:
            verb = "up" if d_curr_pct > 0 else "down"
            reasons.append(f"Current {verb} {d_curr_pct:+.0f}% ({b_curr:.0f}->{r_curr:.0f} mA)")

        if r_lost >= ds.fault_lost_steps_per_hr:
            reasons.append(f"Severe step loss {r_lost:.1f}/hr >= {ds.fault_lost_steps_per_hr:.0f}/hr limit")
        elif abs(d_lost) >= 2.0 or r_lost >= 2.0:
            reasons.append(f"Lost steps {b_lost:.1f}->{r_lost:.1f}/hr ({d_lost:+.1f}/hr)")

        if not reasons:
            why = (
                f"Operating within {ds.model} datasheet limits "
                f"({r_temp:.1f}°C, {r_curr:.0f} mA, {r_lost:.1f} lost steps/hr); minimal drift"
            )
        else:
            why = "; ".join(reasons)

        return JointDiagnosisReport(
            arm=arm,
            joint_id=joint_id,
            motor_model=ds.model,
            period_key=period_key,
            health_state=health_state,
            condition_trend=trend,
            why=why,
            baseline_temp_c=b_temp,
            recent_temp_c=r_temp,
            baseline_current_ma=b_curr,
            recent_current_ma=r_curr,
            baseline_lost_steps_hr=b_lost,
            recent_lost_steps_hr=r_lost,
            sample_count=total_samples,
            compiled_at=compiled_at,
        )

    @staticmethod
    def _assemble_system_report(
        period_key: str,
        compiled_at: float,
        reports: List[JointDiagnosisReport],
    ) -> SystemDiagnosisReport:
        joints_map = {(r.arm, r.joint_id): r for r in reports}
        statuses_a = [joints_map[("arm_a", j)].health_state for j in range(1, 7) if ("arm_a", j) in joints_map]
        statuses_b = [joints_map[("arm_b", j)].health_state for j in range(1, 7) if ("arm_b", j) in joints_map]
        real_a_cnt = sum(joints_map[("arm_a", j)].sample_count for j in range(1, 7) if ("arm_a", j) in joints_map)
        real_b_cnt = sum(joints_map[("arm_b", j)].sample_count for j in range(1, 7) if ("arm_b", j) in joints_map)
        arm_a_status, arm_a_reason = evaluate_system_health(statuses_a, enforce_thresholds=True)
        arm_b_status, arm_b_reason = evaluate_system_health(statuses_b, enforce_thresholds=True)
        overall_status, overall_reason = evaluate_system_health(
            statuses_a + statuses_b, enforce_thresholds=True
        )
        if real_a_cnt == 0:
            arm_a_reason = "No real-operation telemetry recorded yet (simulation data ignored)"
        if real_b_cnt == 0:
            arm_b_reason = "No real-operation telemetry recorded yet (simulation data ignored)"
        if (real_a_cnt + real_b_cnt) == 0:
            overall_reason = "No real-operation telemetry recorded yet (simulation data ignored); all 12 joints calibrated to datasheet limits"
        return SystemDiagnosisReport(
            period_key=period_key,
            compiled_at=compiled_at,
            arm_a_status=arm_a_status,
            arm_a_reason=arm_a_reason,
            arm_b_status=arm_b_status,
            arm_b_reason=arm_b_reason,
            overall_status=overall_status,
            overall_reason=overall_reason,
            joints=joints_map,
        )

    def compile_health_diagnosis(
        self,
        period_key: str = "1d",
        reference_ts: Optional[float] = None,
    ) -> SystemDiagnosisReport:
        """Compile all 12 joints against datasheet limits and baseline-vs-recent history."""
        if period_key not in DIAGNOSIS_PERIOD_SPECS:
            period_key = "1d"
        _, lookback_s, slice_s = DIAGNOSIS_PERIOD_SPECS[period_key]

        # Ensure latest in-memory samples are flushed to SQLite before compiling
        self.flush()

        compiled_at = float(reference_ts if reference_ts is not None else time.time())
        bounds = self.get_recorded_time_bounds(only_real=True)
        end_ts = compiled_at if reference_ts is not None else max(compiled_at, bounds[1]) if bounds else compiled_at
        lookback_start = end_ts - lookback_s
        datasheets = load_motor_datasheets()

        reports: List[JointDiagnosisReport] = []
        for arm in ("arm_a", "arm_b"):
            for joint_id in range(1, 7):
                ds = datasheets.get(joint_id, DEFAULT_MOTOR_DATASHEETS[1])
                j_bounds = self.db.get_joint_time_bounds(
                    arm, joint_id, min_timestamp=lookback_start, only_real=True
                )
                baseline_stats: Optional[Dict[str, float]] = None
                recent_stats: Optional[Dict[str, float]] = None
                sample_count = 0

                if j_bounds is not None:
                    j_min, j_max, sample_count = j_bounds
                    span = max(0.0, j_max - j_min)
                    if span >= (slice_s * 1.5):
                        baseline_stats = self.db.query_slice_stats(
                            arm, joint_id, j_min, j_min + slice_s, only_real=True
                        )
                        recent_stats = self.db.query_slice_stats(
                            arm, joint_id, max(j_min, j_max - slice_s), j_max, only_real=True
                        )
                    elif span >= 20.0 and sample_count >= 2:
                        mid = j_min + span * 0.5
                        baseline_stats = self.db.query_slice_stats(
                            arm, joint_id, j_min, mid, only_real=True
                        )
                        recent_stats = self.db.query_slice_stats(
                            arm, joint_id, mid, j_max, only_real=True
                        )
                    else:
                        recent_stats = self.db.query_slice_stats(
                            arm, joint_id, j_min, j_max, only_real=True
                        )
                else:
                    cached = self.get_latest_sample(arm, joint_id)
                    if cached is not None and cached.is_real:
                        recent_stats = {
                            "count": 1.0,
                            "avg_temp_c": cached.temperature_c,
                            "avg_current_ma": abs(cached.current_ma),
                            "max_error_deg": abs(cached.error_deg),
                            "lost_steps_hr": float(cached.lost_steps),
                        }
                        sample_count = 1

                reports.append(
                    self._build_joint_diagnosis(
                        arm=arm,
                        joint_id=joint_id,
                        period_key=period_key,
                        ds=ds,
                        baseline=baseline_stats,
                        recent=recent_stats,
                        total_samples=sample_count,
                        compiled_at=compiled_at,
                    )
                )

        self.db.save_compiled_diagnosis(reports)
        sys_report = self._assemble_system_report(period_key, compiled_at, reports)
        with self._lock:
            self._latest_diagnosis = sys_report
        return sys_report

    def get_latest_compiled_diagnosis(self) -> Optional[SystemDiagnosisReport]:
        """Return latest in-memory or SQLite-persisted diagnosis report, if available."""
        with self._lock:
            if self._latest_diagnosis is not None:
                return self._latest_diagnosis
        persisted = self.db.load_compiled_diagnosis()
        if not persisted:
            return None
        period_key = persisted[0].period_key
        compiled_at = max(r.compiled_at for r in persisted)
        report = self._assemble_system_report(period_key, compiled_at, persisted)
        with self._lock:
            self._latest_diagnosis = report
        return report


def load_monitoring_limits(storage: Optional[StorageManager] = None) -> Dict[str, object]:
    """Load monitoring voltage and graph axis limits from arms.yaml with safe defaults."""
    mgr = storage or StorageManager()
    try:
        cfg = mgr.load_config()
    except Exception:
        cfg = {}

    mon_cfg = cfg.get("monitoring", {}) if isinstance(cfg, dict) else {}
    voltage_v = float(mon_cfg.get("voltage_v", 24.0))
    gl = mon_cfg.get("graph_limits", {})

    curr_cfg = gl.get("current", {})
    min_curr_a = float(curr_cfg.get("min_ma", 0.0)) / 1000.0
    max_curr_a = float(curr_cfg.get("max_ma", 3000.0)) / 1000.0
    max_j2_curr_a = float(curr_cfg.get("j2_max_ma", 4500.0)) / 1000.0

    temp_cfg = gl.get("temperature", {})
    y_lim_temp = (float(temp_cfg.get("min_c", 15.0)), float(temp_cfg.get("max_c", 85.0)))

    pwr_cfg = gl.get("power", {})
    auto_pwr = pwr_cfg.get("auto_from_current", True)
    max_motor_w = (
        max_curr_a * voltage_v
        if auto_pwr
        else float(pwr_cfg.get("max_motor_w", 72.0))
    )
    max_j2_motor_w = (
        max_j2_curr_a * voltage_v
        if auto_pwr
        else float(pwr_cfg.get("j2_max_motor_w", 108.0))
    )
    min_w = float(pwr_cfg.get("min_w", 0.0))
    y_lim_power_motor = (min_w, max_motor_w)
    y_lim_power_j2 = (min_w, max_j2_motor_w)
    y_lim_power_total = (min_w, float(pwr_cfg.get("max_total_w", 240.0)))

    ls_cfg = gl.get("lost_steps", {})
    y_lim_lost_steps = (
        float(ls_cfg.get("min_steps", 0.0)),
        float(ls_cfg.get("max_steps", 50.0)),
    )

    return {
        "voltage_v": voltage_v,
        "y_lim_current": (min_curr_a, max_curr_a),
        "y_lim_current_j2": (min_curr_a, max_j2_curr_a),
        "y_lim_temp": y_lim_temp,
        "y_lim_power_motor": y_lim_power_motor,
        "y_lim_power_j2": y_lim_power_j2,
        "y_lim_power_total": y_lim_power_total,
        "y_lim_lost_steps": y_lim_lost_steps,
    }
