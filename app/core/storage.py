"""Storage management layer for Dual Robotic Arm Control System.

Architectural Rules:
- This is the ONLY file allowed to know filesystem paths.
- Uses platformdirs to resolve Linux standard XDG paths:
    Settings: ~/.config/robotarm/arms.yaml
    Points:   ~/.local/share/robotarm/points/*.json
    Programs: ~/.local/share/robotarm/programs/*.json
    Logs:     ~/.local/share/robotarm/logs/*.log
- ZERO Qt / PySide6 imports. Pure backend logic.
- "Points/programs/settings in, objects out."
"""

from __future__ import annotations

import datetime
import json
import os
import re
import shutil
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml

try:
    import platformdirs

    def _default_config_dir() -> Path:
        return Path(platformdirs.user_config_dir("robotarm", appauthor=False))

    def _default_data_dir() -> Path:
        return Path(platformdirs.user_data_dir("robotarm", appauthor=False))

except ImportError:
    # Fallback to standard XDG base directory specification on Linux
    def _default_config_dir() -> Path:
        xdg_config = os.environ.get("XDG_CONFIG_HOME")
        base = Path(xdg_config) if xdg_config else Path.home() / ".config"
        return base / "robotarm"

    def _default_data_dir() -> Path:
        xdg_data = os.environ.get("XDG_DATA_HOME")
        base = Path(xdg_data) if xdg_data else Path.home() / ".local" / "share"
        return base / "robotarm"


class StorageError(Exception):
    """Base exception for storage and filesystem operations."""


# ------------------------------------------------------------------------------
# Data Records (Objects In / Objects Out)
# ------------------------------------------------------------------------------

@dataclass
class PointRecord:
    """Represents a taught point stored in joint space (with Cartesian reference)."""

    name: str
    arm: str  # "arm_a" or "arm_b"
    joint_angles_deg: List[float]
    cartesian_xyz_mm: List[float]  # [X, Y, Z] relative to cell origin
    cartesian_rpy_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    created_at: str = ""
    notes: str = ""
    paired_point_name: Optional[str] = None  # For handoff points between arms

    def __post_init__(self) -> None:
        if not self.created_at:
            self.created_at = datetime.datetime.now(datetime.timezone.utc).isoformat()

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> PointRecord:
        return cls(
            name=data["name"],
            arm=data.get("arm", "arm_a"),
            joint_angles_deg=list(data.get("joint_angles_deg", [])),
            cartesian_xyz_mm=list(data.get("cartesian_xyz_mm", [0.0, 0.0, 0.0])),
            cartesian_rpy_deg=list(data.get("cartesian_rpy_deg", [0.0, 0.0, 0.0])),
            created_at=data.get("created_at", ""),
            notes=data.get("notes", ""),
            paired_point_name=data.get("paired_point_name"),
        )


@dataclass
class ProgramRecord:
    """Represents a two-lane motion program (Arm A and Arm B lanes)."""

    name: str
    description: str = ""
    lanes: Dict[str, List[Dict[str, Any]]] = field(
        default_factory=lambda: {"arm_a": [], "arm_b": []}
    )
    created_at: str = ""
    updated_at: str = ""

    def __post_init__(self) -> None:
        now = datetime.datetime.now(datetime.timezone.utc).isoformat()
        if not self.created_at:
            self.created_at = now
        if not self.updated_at:
            self.updated_at = now

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> ProgramRecord:
        return cls(
            name=data["name"],
            description=data.get("description", ""),
            lanes=data.get("lanes", {"arm_a": [], "arm_b": []}),
            created_at=data.get("created_at", ""),
            updated_at=data.get("updated_at", ""),
        )


@dataclass
class TeleopOperationRecord:
    """Completed Delta-Pen teleoperation session entry."""

    operation_number: int
    started_at: str  # Local timestamp string "YYYY-MM-DD HH:MM:SS"
    ended_at: str    # Local timestamp string "YYYY-MM-DD HH:MM:SS"
    duration_seconds: float

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> TeleopOperationRecord:
        return cls(
            operation_number=int(data.get("operation_number", 1)),
            started_at=str(data.get("started_at", "")),
            ended_at=str(data.get("ended_at", "")),
            duration_seconds=max(0.0, float(data.get("duration_seconds", 0.0))),
        )


# ------------------------------------------------------------------------------
# Storage Manager Implementation
# ------------------------------------------------------------------------------

def _sanitize_filename(name: str) -> str:
    """Convert arbitrary names into safe filenames."""
    cleaned = re.sub(r"[^\w\s-]", "", name).strip().lower()
    cleaned = re.sub(r"[-\s]+", "_", cleaned)
    return cleaned or "unnamed"


class StorageManager:
    """Manages application persistent storage across standard Linux paths."""

    @staticmethod
    def get_share_dir() -> Path:
        return _default_data_dir()

    @staticmethod
    def get_config_dir() -> Path:
        return _default_config_dir()

    def __init__(
        self,
        config_dir: Optional[Path] = None,
        data_dir: Optional[Path] = None,
        template_config_path: Optional[Path] = None,
    ) -> None:
        self._config_dir = Path(config_dir) if config_dir else _default_config_dir()
        self._data_dir = Path(data_dir) if data_dir else _default_data_dir()

        self._points_dir = self._data_dir / "points"
        self._programs_dir = self._data_dir / "programs"
        self._logs_dir = self._data_dir / "logs"
        self._teleop_ops_file = self._data_dir / "teleop_operations.json"
        self._config_file = self._config_dir / "arms.yaml"

        if template_config_path:
            self._template_config = Path(template_config_path)
        else:
            # Default template bundled in project under app/config/arms.yaml.template
            repo_template = (
                Path(__file__).resolve().parent.parent / "config" / "arms.yaml.template"
            )
            self._template_config = repo_template

        self.ensure_directories()
        self.ensure_config_exists()

    # --- Directory Management ---

    @property
    def config_dir(self) -> Path:
        return self._config_dir

    @property
    def data_dir(self) -> Path:
        return self._data_dir

    @property
    def points_dir(self) -> Path:
        return self._points_dir

    @property
    def programs_dir(self) -> Path:
        return self._programs_dir

    @property
    def logs_dir(self) -> Path:
        return self._logs_dir

    @property
    def config_file(self) -> Path:
        return self._config_file

    def ensure_directories(self) -> None:
        """Create standard directories if they do not exist."""
        try:
            self._config_dir.mkdir(parents=True, exist_ok=True)
            self._points_dir.mkdir(parents=True, exist_ok=True)
            self._programs_dir.mkdir(parents=True, exist_ok=True)
            self._logs_dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise StorageError(f"Failed to create storage directories: {exc}") from exc

    def ensure_config_exists(self) -> Path:
        """Seed ~/.config/robotarm/arms.yaml from arms.yaml.template on first run."""
        if not self._config_file.exists():
            if self._template_config.exists():
                try:
                    shutil.copyfile(self._template_config, self._config_file)
                except OSError as exc:
                    raise StorageError(
                        f"Failed to copy template config to {self._config_file}: {exc}"
                    ) from exc
            else:
                raise StorageError(
                    f"Template config not found at {self._template_config}"
                )
        return self._config_file

    # --- Atomic File Writes ---

    @staticmethod
    def _atomic_write_text(target_path: Path, content: str) -> None:
        """Write content atomically to avoid corruption on crash."""
        target_path.parent.mkdir(parents=True, exist_ok=True)
        temp_dir = target_path.parent
        with tempfile.NamedTemporaryFile(
            mode="w", dir=temp_dir, delete=False, encoding="utf-8"
        ) as tmp:
            tmp.write(content)
            tmp_path = Path(tmp.name)
        tmp_path.replace(target_path)

    # --- Configuration (arms.yaml) ---

    def load_config(self) -> Dict[str, Any]:
        """Load and parse the active arms.yaml configuration."""
        self.ensure_config_exists()
        try:
            with open(self._config_file, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
                return data if isinstance(data, dict) else {}
        except Exception as exc:
            raise StorageError(f"Failed to parse config {self._config_file}: {exc}") from exc

    def save_config(self, config_dict: Dict[str, Any]) -> None:
        """Save configuration dictionary atomically to arms.yaml."""
        try:
            yaml_str = yaml.dump(config_dict, sort_keys=False, indent=2)
            self._atomic_write_text(self._config_file, yaml_str)
        except Exception as exc:
            raise StorageError(f"Failed to write config {self._config_file}: {exc}") from exc

    # --- Taught Points (~/.local/share/robotarm/points/*.json) ---

    def point_path(self, name: str) -> Path:
        filename = f"{_sanitize_filename(name)}.json"
        return self._points_dir / filename

    def save_point(self, point: PointRecord) -> Path:
        """Persist a taught point record to JSON."""
        target = self.point_path(point.name)
        try:
            content = json.dumps(point.to_dict(), indent=2)
            self._atomic_write_text(target, content)
            return target
        except Exception as exc:
            raise StorageError(f"Failed to save point '{point.name}': {exc}") from exc

    def load_point(self, name: str) -> PointRecord:
        """Load a specific point record by name."""
        target = self.point_path(name)
        if not target.exists():
            raise StorageError(f"Point '{name}' not found at {target}")
        try:
            with open(target, "r", encoding="utf-8") as f:
                data = json.load(f)
                return PointRecord.from_dict(data)
        except Exception as exc:
            raise StorageError(f"Failed to read point file {target}: {exc}") from exc

    def list_points(self, arm: Optional[str] = None) -> List[PointRecord]:
        """List all saved points, optionally filtered by arm ('arm_a' or 'arm_b')."""
        points: List[PointRecord] = []
        for file in sorted(self._points_dir.glob("*.json")):
            try:
                with open(file, "r", encoding="utf-8") as f:
                    data = json.load(f)
                    record = PointRecord.from_dict(data)
                    if arm is None or record.arm == arm:
                        points.append(record)
            except Exception:
                # Skip corrupt point files rather than breaking the entire list
                continue
        return points

    def delete_point(self, name: str) -> bool:
        """Delete a saved point record."""
        target = self.point_path(name)
        if target.exists():
            target.unlink()
            return True
        return False

    # --- Programs (~/.local/share/robotarm/programs/*.json) ---

    def program_path(self, name: str) -> Path:
        filename = f"{_sanitize_filename(name)}.json"
        return self._programs_dir / filename

    def save_program(self, program: ProgramRecord) -> Path:
        """Persist a motion program to JSON."""
        program.updated_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
        target = self.program_path(program.name)
        try:
            content = json.dumps(program.to_dict(), indent=2)
            self._atomic_write_text(target, content)
            return target
        except Exception as exc:
            raise StorageError(f"Failed to save program '{program.name}': {exc}") from exc

    def load_program(self, name: str) -> ProgramRecord:
        """Load a specific motion program by name."""
        target = self.program_path(name)
        if not target.exists():
            raise StorageError(f"Program '{name}' not found at {target}")
        try:
            with open(target, "r", encoding="utf-8") as f:
                data = json.load(f)
                return ProgramRecord.from_dict(data)
        except Exception as exc:
            raise StorageError(f"Failed to read program file {target}: {exc}") from exc

    def list_programs(self) -> List[ProgramRecord]:
        """List all saved motion programs."""
        programs: List[ProgramRecord] = []
        for file in sorted(self._programs_dir.glob("*.json")):
            try:
                with open(file, "r", encoding="utf-8") as f:
                    data = json.load(f)
                    programs.append(ProgramRecord.from_dict(data))
            except Exception:
                continue
        return programs

    def delete_program(self, name: str) -> bool:
        """Delete a saved motion program."""
        target = self.program_path(name)
        if target.exists():
            target.unlink()
            return True
        return False

    # --- Logs (~/.local/share/robotarm/logs/*.log) ---

    def create_log_file(self, prefix: str = "session") -> Path:
        """Generate a new timestamped log file path."""
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"{prefix}_{timestamp}.log"
        log_path = self._logs_dir / filename
        log_path.touch()
        return log_path

    def load_teleop_config(self) -> Dict[str, Any]:
        """Load the `teleop` configuration block merged with safe defaults."""
        defaults: Dict[str, Any] = {
            "speed_modifier_pct": 60.0,
            "max_condition_number": 50.0,
            "delta_params": {
                "Rb": 60.0,
                "Rp": 30.0,
                "rf": 150.0,
                "re": 250.0,
                "phi_deg": [-90.0, 30.0, 150.0],
                "theta_limits_deg": [-30.0, 75.0],
                "home_d": [0.0, 0.0, -200.0],
            },
        }
        for arm in ("arm_a", "arm_b"):
            defaults[arm] = {
                "enabled": True,
                "gripper_close_target_pct": 15,
                "scale_min": 0.25,
                "scale_max": 2.50,
                "scale_invert": False,
                "r_map": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                "encoders": [
                    {"adc_zero": 512.0, "deg_per_adc": 0.26393, "sign": 1}
                    for _ in range(5)
                ],
            }

        try:
            cfg = self.load_config()
            raw = cfg.get("teleop", {}) if isinstance(cfg, dict) else {}
            if not isinstance(raw, dict):
                return defaults
            for k, v in raw.items():
                if isinstance(v, dict) and isinstance(defaults.get(k), dict):
                    merged = dict(defaults[k])
                    merged.update(v)
                    defaults[k] = merged
                else:
                    defaults[k] = v
        except Exception:
            pass
        return defaults

    def save_teleop_config(self, teleop_dict: Dict[str, Any]) -> None:
        """Persist the `teleop` configuration block into arms.yaml atomically."""
        cfg = self.load_config()
        if not isinstance(cfg, dict):
            cfg = {}
        cfg["teleop"] = teleop_dict
        self.save_config(cfg)

    def load_options(self) -> Dict[str, Any]:
        """Load persisted Options tab & hardware mode settings with defaults."""
        defaults: Dict[str, Any] = {
            "hardware_mode": "real",
            "camera_port": "/dev/video0",
            "show_ros2_twin": True,
            "terminal_mode": "four",
            "teach_layout": "auto",
            "predictive_guard": True,
            "expert_mode": False,
            "expert_live_drag": False,
            "expert_skip_danger_confirm": False,
            "expert_suppress_warnings": False,
        }
        try:
            cfg = self.load_config()
            raw = cfg.get("options", {}) if isinstance(cfg, dict) else {}
            if isinstance(raw, dict):
                for key in defaults:
                    if key in raw:
                        defaults[key] = raw[key]
        except Exception:
            pass
        mode = str(defaults.get("hardware_mode", "real")).strip().lower()
        defaults["hardware_mode"] = "sim" if mode in ("sim", "simulation", "fake") else "real"
        defaults["camera_port"] = str(defaults.get("camera_port") or "/dev/video0").strip()
        return defaults

    def save_options(self, options_dict: Dict[str, Any]) -> None:
        """Persist Options tab preferences into arms.yaml atomically."""
        cfg = self.load_config()
        if not isinstance(cfg, dict):
            cfg = {}
        merged = self.load_options()
        merged.update(options_dict)
        mode = str(merged.get("hardware_mode", "real")).strip().lower()
        merged["hardware_mode"] = "sim" if mode in ("sim", "simulation", "fake") else "real"
        merged["camera_port"] = str(merged.get("camera_port") or "/dev/video0").strip()
        cfg["options"] = merged
        self.save_config(cfg)

    def load_serial_ports(self) -> Dict[str, str]:
        """Return configured serial device paths for Arm A and Arm B."""
        cfg = self.load_config()
        serial_cfg = cfg.get("serial", {}) if isinstance(cfg, dict) else {}
        arm_a_cfg = serial_cfg.get("arm_a", {}) if isinstance(serial_cfg.get("arm_a"), dict) else {}
        arm_b_cfg = serial_cfg.get("arm_b", {}) if isinstance(serial_cfg.get("arm_b"), dict) else {}
        return {
            "arm_a": str(arm_a_cfg.get("port") or "/dev/ttyACM0").strip(),
            "arm_b": str(arm_b_cfg.get("port") or "/dev/ttyACM1").strip(),
        }

    def save_serial_ports(
        self,
        arm_a_port: Optional[str] = None,
        arm_b_port: Optional[str] = None,
    ) -> None:
        """Persist Arm A and Arm B serial device paths inside `serial` in arms.yaml."""
        cfg = self.load_config()
        if not isinstance(cfg, dict):
            cfg = {}
        serial_cfg = cfg.setdefault("serial", {})
        if not isinstance(serial_cfg, dict):
            serial_cfg = {}
            cfg["serial"] = serial_cfg
        for arm_key, default_port, port_val in (
            ("arm_a", "/dev/ttyACM0", arm_a_port),
            ("arm_b", "/dev/ttyACM1", arm_b_port),
        ):
            if port_val is None:
                continue
            arm_block = serial_cfg.get(arm_key)
            if not isinstance(arm_block, dict):
                arm_block = {"baudrate": 250000, "timeout_s": 0.1}
                serial_cfg[arm_key] = arm_block
            cleaned = str(port_val).strip()
            if cleaned:
                arm_block["port"] = cleaned
        self.save_config(cfg)

    def load_teleop_operations(self) -> List[TeleopOperationRecord]:
        """Load recorded Delta-Pen teleoperation sessions."""
        if not self._teleop_ops_file.exists():
            return []
        try:
            with open(self._teleop_ops_file, "r", encoding="utf-8") as f:
                raw = json.load(f)
            if not isinstance(raw, list):
                return []
            return [TeleopOperationRecord.from_dict(item) for item in raw if isinstance(item, dict)]
        except Exception:
            return []

    def append_teleop_operation(self, record: TeleopOperationRecord) -> List[TeleopOperationRecord]:
        """Append a completed operation record and persist atomically."""
        records = self.load_teleop_operations()
        records.append(record)
        payload = json.dumps([r.to_dict() for r in records], indent=2)
        self._atomic_write_text(self._teleop_ops_file, payload)
        return records

    def clear_teleop_operations(self) -> None:
        """Delete all saved teleoperation history records."""
        if self._teleop_ops_file.exists():
            self._teleop_ops_file.unlink()


# ------------------------------------------------------------------------------
# Global Default Storage Accessors
# ------------------------------------------------------------------------------

_GLOBAL_STORAGE: Optional[StorageManager] = None


def get_storage() -> StorageManager:
    """Access the singleton StorageManager instance."""
    global _GLOBAL_STORAGE
    if _GLOBAL_STORAGE is None:
        _GLOBAL_STORAGE = StorageManager()
    return _GLOBAL_STORAGE


def reset_storage_instance(instance: Optional[StorageManager] = None) -> None:
    """Override or reset the global StorageManager instance (useful for unit tests)."""
    global _GLOBAL_STORAGE
    _GLOBAL_STORAGE = instance


def load_config() -> Dict[str, Any]:
    return get_storage().load_config()


def save_config(config_dict: Dict[str, Any]) -> None:
    get_storage().save_config(config_dict)


def load_teleop_config() -> Dict[str, Any]:
    return get_storage().load_teleop_config()


def save_teleop_config(teleop_dict: Dict[str, Any]) -> None:
    get_storage().save_teleop_config(teleop_dict)


def load_options() -> Dict[str, Any]:
    return get_storage().load_options()


def save_options(options_dict: Dict[str, Any]) -> None:
    get_storage().save_options(options_dict)


def load_serial_ports() -> Dict[str, str]:
    return get_storage().load_serial_ports()


def save_serial_ports(
    arm_a_port: Optional[str] = None,
    arm_b_port: Optional[str] = None,
) -> None:
    get_storage().save_serial_ports(arm_a_port=arm_a_port, arm_b_port=arm_b_port)


def list_available_serial_ports(extra_ports: Optional[List[str]] = None) -> List[str]:
    """Enumerate likely robot serial ports (USB/ACM first) plus fallbacks and extra entries."""
    detected: List[str] = []
    try:
        import serial.tools.list_ports

        for p in sorted(serial.tools.list_ports.comports(), key=lambda item: item.device):
            dev = str(p.device)
            if p.vid is not None or "ACM" in dev or "USB" in dev or "AMA" in dev:
                detected.append(dev)
    except Exception:
        pass

    # Also check /dev/ttyACM* / /dev/ttyUSB* / /tmp/ttyACM* symlinks if present on Linux
    dev_dir = Path("/dev")
    if dev_dir.is_dir():
        for pattern in ("ttyACM*", "ttyUSB*"):
            for entry in sorted(dev_dir.glob(pattern)):
                detected.append(str(entry))

    candidates = detected + list(extra_ports or []) + [
        "/dev/ttyACM0",
        "/dev/ttyACM1",
        "/dev/ttyUSB0",
        "/dev/ttyUSB1",
    ]
    seen: set[str] = set()
    ordered: List[str] = []
    for port in candidates:
        p_str = str(port or "").strip()
        if p_str and p_str not in seen:
            seen.add(p_str)
            ordered.append(p_str)
    return ordered


def list_available_camera_ports(extra_ports: Optional[List[str]] = None) -> List[str]:
    """Enumerate available V4L2 camera device paths (/dev/video*) plus defaults."""
    detected: List[str] = []
    dev_dir = Path("/dev")
    if dev_dir.is_dir():
        def _video_sort_key(path: Path) -> tuple[int, str]:
            m = re.search(r"(\d+)$", path.name)
            return (int(m.group(1)) if m else 9999, path.name)

        for entry in sorted(dev_dir.glob("video*"), key=_video_sort_key):
            detected.append(str(entry))

    candidates = detected + list(extra_ports or []) + ["/dev/video0", "/dev/video1"]
    seen: set[str] = set()
    ordered: List[str] = []
    for port in candidates:
        p_str = str(port or "").strip()
        if p_str and p_str not in seen:
            seen.add(p_str)
            ordered.append(p_str)
    return ordered


def load_teleop_operations() -> List[TeleopOperationRecord]:
    return get_storage().load_teleop_operations()


def append_teleop_operation(record: TeleopOperationRecord) -> List[TeleopOperationRecord]:
    return get_storage().append_teleop_operation(record)


def clear_teleop_operations() -> None:
    get_storage().clear_teleop_operations()


def save_point(point: PointRecord) -> Path:
    return get_storage().save_point(point)


def load_point(name: str) -> PointRecord:
    return get_storage().load_point(name)


def list_points(arm: Optional[str] = None) -> List[PointRecord]:
    return get_storage().list_points(arm=arm)


def delete_point(name: str) -> bool:
    return get_storage().delete_point(name)


def save_program(program: ProgramRecord) -> Path:
    return get_storage().save_program(program)


def load_program(name: str) -> ProgramRecord:
    return get_storage().load_program(name)


def list_programs() -> List[ProgramRecord]:
    return get_storage().list_programs()


def delete_program(name: str) -> bool:
    return get_storage().delete_program(name)
