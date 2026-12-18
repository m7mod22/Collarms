"""ASCII serial communication protocol 2.1 encoder and decoder (Collarms_Firmware_V1).

Architectural Rules:
- ZERO Qt / PySide6 imports. Pure backend logic.
- Maps typed dataclasses <-> CRC-8 framed serial command strings (`#<seq> <BODY>*<CRC8>\\n`).
- Unifies Protocol 2.1 (`READY`, `CFG`, `CFG_SYS`, `CFG_DONE`, `MOVE`, `JOG`, `STOP`, `HOME`,
  `GRIPPER`, `STEP_RAW`, `RELEASE`, `ENGAGE`, `GET_POS`, `GET_STATUS`, `CLEAR_FAULT`, `SET_SPEED`,
  `DONE`, `OK`, `ERR`, `EVT`, `CAL`) with PCB v2 telemetry (`POS`, `ENV`, `CTRL`, `STATUS`).
"""

from __future__ import annotations

import math
import re
import threading
from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import Dict, List, Mapping, Optional, Union

PROTOCOL_VERSION = 2
HOST_LINE_MAX = 96     # max bytes for outgoing host commands (excluding newline)
LINE_MAX = 128         # max bytes for incoming/wire lines (covers worst-case 12-angle POS)
JOINT_COUNT = 6
ALL_JOINTS_MASK = (1 << JOINT_COUNT) - 1  # 63
SEQ_MAX = 65535


# ------------------------------------------------------------------------------
# Enums: States, Fault Codes, Error Codes
# ------------------------------------------------------------------------------

class ArmState(str, Enum):
    """Operational states reported by the Arduino Mega."""
    BOOT = "BOOT"
    IDLE = "IDLE"
    MOVING = "MOVING"
    SETTLING = "SETTLING"
    JOGGING = "JOGGING"
    HOMING = "HOMING"
    FAULT = "FAULT"
    STOPPED = "STOPPED"
    UNKNOWN = "UNKNOWN"

    @classmethod
    def from_string(cls, val: str) -> ArmState:
        normalized = val.strip().upper()
        for member in cls:
            if member.value == normalized:
                return member
        return cls.UNKNOWN


class FaultCode(IntEnum):
    """Unified fault codes reported in STATUS lines (0..11)."""
    NONE = 0
    HEARTBEAT_TIMEOUT = 1
    LIMIT_EXCEEDED = 2
    LOST_STEPS = 3
    EMERGENCY_STOP = 4
    INVALID_COMMAND = 5     # reserved: invalid commands return ERR, never a fault
    COMMUNICATION_ERROR = 6
    CALIBRATION_ERROR = 7
    DRIVER_FAULT = 8
    OVERTEMP = 9
    OVERCURRENT = 10
    ENCODER_FAULT = 11
    UNKNOWN = 99

    @classmethod
    def from_int(cls, val: int) -> FaultCode:
        try:
            return cls(val)
        except ValueError:
            return cls.UNKNOWN


class ErrorCode(IntEnum):
    """Codes used in ERR lines (a separate namespace from fault codes)."""
    SYNTAX = 10
    BAD_VALUE = 11
    UNKNOWN_CMD = 12
    LINE_TOO_LONG = 13
    BAD_CRC = 20
    NOT_CONFIGURED = 21
    NOT_VALID = 22
    OUT_OF_RANGE = 23
    BUSY = 24
    FAULTED = 25
    JOINT_RELEASED = 26
    ENCODER_FAIL = 27
    CAL_LIMIT = 28


# ------------------------------------------------------------------------------
# CRC-8 (poly 0x07, init 0x00, no reflection, no final xor) and sequence numbers
# ------------------------------------------------------------------------------

def crc8(data: bytes) -> int:
    """CRC-8 used on every protocol line. crc8(b'123456789') == 0xF4."""
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def add_crc(body: str) -> str:
    """Append `*XX` (two uppercase hex digits) to a line body."""
    return f"{body}*{crc8(body.encode('ascii')):02X}"


_CRC_TAIL_RE = re.compile(r"^[0-9A-Fa-f]{2}$")


def _strip_crc(line: str, require_crc: bool) -> Optional[str]:
    """Return the body of a line if its CRC is acceptable, otherwise None."""
    idx = line.rfind("*")
    if idx < 0:
        return None if require_crc else line
    body, tail = line[:idx], line[idx + 1:]
    if not _CRC_TAIL_RE.match(tail):
        return None
    if crc8(body.encode("ascii", errors="replace")) != int(tail, 16):
        return None
    return body


def verify_crc(line: str) -> bool:
    """True if the line ends in a correct `*XX` CRC."""
    return _strip_crc(line.strip(), require_crc=True) is not None


class SeqCounter:
    """Thread-safe command sequence counter: 1..65535, wraps to 1, never 0."""

    def __init__(self, start: int = 0) -> None:
        self._value = start % SEQ_MAX
        self._lock = threading.Lock()

    def next(self) -> int:
        with self._lock:
            self._value = self._value % SEQ_MAX + 1
            return self._value


_DEFAULT_SEQ = SeqCounter()


# ------------------------------------------------------------------------------
# Validation and number formatting helpers
# ------------------------------------------------------------------------------

def _finite(name: str, value: float) -> float:
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    return v


def _joint(name: str, joint_id: int, allow_zero: bool = False) -> int:
    j = int(joint_id)
    low = 0 if allow_zero else 1
    if not low <= j <= JOINT_COUNT:
        raise ValueError(f"{name} must be {low}..{JOINT_COUNT}, got {joint_id!r}")
    return j


def _num(value: float, decimals: int = 2) -> str:
    """Format a finite number for the wire (plain decimal, never '-0.00')."""
    v = _finite("value", value)
    text = f"{v:.{decimals}f}"
    if float(text) == 0.0:
        text = text.lstrip("-")
    return text


# ------------------------------------------------------------------------------
# Outgoing Host Commands (Laptop -> Arduino)
# ------------------------------------------------------------------------------

@dataclass(frozen=True)
class PingCommand:
    """Heartbeat. `seq` is the line sequence number and is echoed in PONG."""
    seq: int = 1

    def __post_init__(self) -> None:
        if not 1 <= int(self.seq) <= SEQ_MAX:
            raise ValueError(f"PING seq must be 1..{SEQ_MAX}, got {self.seq!r}")

    def body(self) -> str:
        return "PING"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class MoveJointsCommand:
    """Coordinated move of all 6 joints (degrees) at `speed_deg_s` (leading joint)."""
    joint_angles_deg: List[float] = field(default_factory=list)
    speed_deg_s: float = 30.0
    seq: Optional[int] = None
    quiet: bool = False
    targets_dict: Optional[Dict[int, float]] = None
    speed_pct: Optional[float] = None

    def resolved_angles(self, base_angles: Optional[List[float]] = None) -> List[float]:
        """Resolve 6 target joint angles from full list and/or partial targets_dict."""
        if len(self.joint_angles_deg) == JOINT_COUNT:
            angles = [float(a) for a in self.joint_angles_deg]
        elif base_angles is not None and len(base_angles) >= JOINT_COUNT:
            angles = [float(a) for a in base_angles[:JOINT_COUNT]]
        else:
            angles = [0.0] * JOINT_COUNT
        if self.targets_dict:
            for j_id, ang in self.targets_dict.items():
                j = _joint("MOVE joint", j_id)
                angles[j - 1] = float(ang)
        return angles

    def resolved_speed_deg_s(self, default_max_deg_s: float = 90.0) -> float:
        if self.speed_deg_s and float(self.speed_deg_s) > 0.0:
            return float(self.speed_deg_s)
        if self.speed_pct is not None and float(self.speed_pct) > 0.0:
            return max(1.0, (float(self.speed_pct) / 100.0) * default_max_deg_s)
        return 30.0

    def __post_init__(self) -> None:
        if self.joint_angles_deg and len(self.joint_angles_deg) != JOINT_COUNT:
            raise ValueError(
                f"MOVE needs exactly {JOINT_COUNT} joint angles, got {len(self.joint_angles_deg)}"
            )
        if not self.joint_angles_deg and not self.targets_dict:
            raise ValueError("MOVE requires joint_angles_deg or targets_dict")
        for i, angle in enumerate(self.joint_angles_deg, start=1):
            _finite(f"joint {i} angle", angle)
        if self.targets_dict:
            for j_id, angle in self.targets_dict.items():
                _joint("MOVE joint", j_id)
                _finite(f"joint {j_id} angle", angle)
        if _finite("speed", self.resolved_speed_deg_s()) <= 0.0:
            raise ValueError(f"MOVE speed must be > 0, got {self.speed_deg_s!r}")

    def body(self) -> str:
        angles = " ".join(_num(a) for a in self.resolved_angles())
        return f"MOVE {angles} {_num(self.resolved_speed_deg_s())}"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class JogCommand:
    """Velocity jog on one joint. Must be refreshed about every 100 ms (expires after 250 ms)."""
    joint_id: int
    velocity_deg_s: float
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        _joint("JOG joint", self.joint_id)
        _finite("JOG velocity", self.velocity_deg_s)

    def body(self) -> str:
        return f"JOG {int(self.joint_id)} {_num(self.velocity_deg_s)}"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class StopCommand:
    """Controlled deceleration to a stop, holding position."""
    seq: Optional[int] = None

    def body(self) -> str:
        return "STOP"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class HomeCommand:
    """Move one joint (or all if joint_id is None or 0) to 0 degrees."""
    joint_id: Optional[int] = None
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        if self.joint_id is not None:
            _joint("HOME joint", self.joint_id, allow_zero=True)

    def body(self) -> str:
        if self.joint_id is not None and int(self.joint_id) > 0:
            return f"HOME {int(self.joint_id)}"
        return "HOME"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class GripperCommand:
    """Gripper position, 0 = closed .. 100 = open (clamped)."""
    position: int
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        _finite("gripper position", self.position)

    def body(self) -> str:
        return f"GRIPPER {max(0, min(100, int(self.position)))}"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class GetPosCommand:
    """Ask for one POS line now."""
    seq: Optional[int] = None

    def body(self) -> str:
        return "GET_POS"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class GetStatusCommand:
    """Ask for one STATUS line now."""
    seq: Optional[int] = None

    def body(self) -> str:
        return "GET_STATUS"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class ClearFaultCommand:
    """Leave FAULT after a deliberate operator decision."""
    seq: Optional[int] = None

    def body(self) -> str:
        return "CLEAR_FAULT"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class SetSpeedCommand:
    """Scale all velocity limits (0.01 to 1.0), also during a motion."""
    scale: float
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        _finite("speed scale", self.scale)

    def body(self) -> str:
        return f"SET_SPEED {max(0.01, min(1.0, float(self.scale))):.2f}"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class ConfigJointCommand:
    """Optional runtime per-joint calibration override (11 arguments on the wire)."""
    joint_id: int
    steps_per_deg: float
    min_deg: float
    max_deg: float
    vmax_deg_s: float
    amax_deg_s2: float
    enc_offset_deg: float
    enc_dir: int
    dir_inv: int
    deadband_deg: float
    kp: float
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        j = _joint("CFG joint", self.joint_id)
        if _finite("steps_per_deg", self.steps_per_deg) <= 0.0:
            raise ValueError(f"joint {j}: steps_per_deg must be > 0")
        lo = _finite("min_deg", self.min_deg)
        hi = _finite("max_deg", self.max_deg)
        if hi <= lo:
            raise ValueError(f"joint {j}: max_deg must be greater than min_deg")
        if hi - lo > 720.0:
            raise ValueError(
                f"joint {j}: travel {hi - lo:g} deg exceeds 720 deg multi-turn cap"
            )
        if _finite("vmax_deg_s", self.vmax_deg_s) <= 0.0:
            raise ValueError(f"joint {j}: vmax_deg_s must be > 0")
        if _finite("amax_deg_s2", self.amax_deg_s2) <= 0.0:
            raise ValueError(f"joint {j}: amax_deg_s2 must be > 0")
        _finite("enc_offset_deg", self.enc_offset_deg)
        if int(self.enc_dir) not in (1, -1):
            raise ValueError(f"joint {j}: enc_dir must be 1 or -1")
        if int(self.dir_inv) not in (0, 1):
            raise ValueError(f"joint {j}: dir_inv must be 0 or 1")
        if _finite("deadband_deg", self.deadband_deg) < 0.0:
            raise ValueError(f"joint {j}: deadband_deg must be >= 0")
        if not 0.0 <= _finite("kp", self.kp) <= 1.0:
            raise ValueError(f"joint {j}: kp must be between 0 and 1")

    def body(self) -> str:
        return (
            f"CFG {int(self.joint_id)} {_num(self.steps_per_deg, 4)} {_num(self.min_deg)} "
            f"{_num(self.max_deg)} {_num(self.vmax_deg_s)} {_num(self.amax_deg_s2)} "
            f"{_num(self.enc_offset_deg)} {int(self.enc_dir)} {int(self.dir_inv)} "
            f"{_num(self.deadband_deg)} {_num(self.kp)}"
        )

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class ConfigSysCommand:
    """System configuration (heartbeat timeout 100..1000 ms, optional STM32 OCP threshold mA)."""
    hb_timeout_ms: int
    ocp_ma: Optional[int] = None
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        if not 100 <= int(self.hb_timeout_ms) <= 1000:
            raise ValueError(f"hb_timeout_ms must be 100..1000, got {self.hb_timeout_ms!r}")
        if self.ocp_ma is not None and not 200 <= int(self.ocp_ma) <= 10000:
            raise ValueError(f"ocp_ma must be 200..10000, got {self.ocp_ma!r}")

    def body(self) -> str:
        if self.ocp_ma is not None:
            return f"CFG_SYS {int(self.hb_timeout_ms)} {int(self.ocp_ma)}"
        return f"CFG_SYS {int(self.hb_timeout_ms)}"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class ConfigDoneCommand:
    """Ask the Mega to validate configuration and synchronise positions from encoders."""
    seq: Optional[int] = None

    def body(self) -> str:
        return "CFG_DONE"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class StepRawCommand:
    """Calibration only: move one joint by raw microsteps (|steps| <= 4000)."""
    joint_id: int
    steps: int
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        _joint("STEP_RAW joint", self.joint_id)
        if int(self.steps) == 0 or abs(int(self.steps)) > 4000:
            raise ValueError(f"STEP_RAW steps must be 1..4000 in magnitude, got {self.steps!r}")

    def body(self) -> str:
        return f"STEP_RAW {int(self.joint_id)} {int(self.steps)}"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class ReleaseCommand:
    """Disable driver(s) (0 = all; on PCB v2 J1/3/4/5/6 share D34, J2 uses D39)."""
    joint_id: int = 0
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        _joint("RELEASE joint", self.joint_id, allow_zero=True)

    def body(self) -> str:
        return f"RELEASE {int(self.joint_id)}"

    def encode(self) -> str:
        return encode_command(self)


@dataclass(frozen=True)
class EngageCommand:
    """Re-enable driver(s) after syncing step counter(s) from encoder(s) (0 = all)."""
    joint_id: int = 0
    seq: Optional[int] = None

    def __post_init__(self) -> None:
        _joint("ENGAGE joint", self.joint_id, allow_zero=True)

    def body(self) -> str:
        return f"ENGAGE {int(self.joint_id)}"

    def encode(self) -> str:
        return encode_command(self)


CommandType = Union[
    PingCommand,
    MoveJointsCommand,
    JogCommand,
    StopCommand,
    HomeCommand,
    GripperCommand,
    GetPosCommand,
    GetStatusCommand,
    ClearFaultCommand,
    SetSpeedCommand,
    ConfigJointCommand,
    ConfigSysCommand,
    ConfigDoneCommand,
    StepRawCommand,
    ReleaseCommand,
    EngageCommand,
]


def describe_command(cmd: CommandType) -> str:
    """Human readable command text without sequence number or CRC."""
    return cmd.body()


def encode_command(cmd: CommandType, seq: Optional[int] = None) -> str:
    """Encode a command into its wire line: `#<seq> <body>*<CRC>\\n`."""
    if isinstance(cmd, PingCommand):
        if seq is not None and int(seq) != int(cmd.seq):
            raise ValueError("PING seq does not match the given line seq")
        line_seq = int(cmd.seq)
    elif seq is not None:
        line_seq = int(seq)
    elif getattr(cmd, "seq", None) is not None:
        line_seq = ((int(getattr(cmd, "seq")) - 1) % SEQ_MAX) + 1
    else:
        line_seq = _DEFAULT_SEQ.next()

    if not 1 <= line_seq <= SEQ_MAX:
        raise ValueError(f"seq must be 1..{SEQ_MAX}, got {line_seq}")

    line = add_crc(f"#{line_seq} {cmd.body()}")
    if len(line) > HOST_LINE_MAX:
        raise ValueError(f"encoded line is {len(line)} bytes, limit is {HOST_LINE_MAX}: {line}")
    return line + "\n"


def build_config_sequence(
    arm_cfg: Mapping,
    hb_timeout_ms: int = 150,
    default_amax_deg_s2: float = 100.0,
    ocp_ma: Optional[int] = None,
) -> List[CommandType]:
    """Build optional CFG x6, CFG_SYS, CFG_DONE calibration sequence from one arm entry of arms.yaml."""
    joints = sorted(arm_cfg["joints"], key=lambda j: int(j["id"]))
    ids = [int(j["id"]) for j in joints]
    if ids != list(range(1, JOINT_COUNT + 1)):
        raise ValueError(f"expected joint ids 1..{JOINT_COUNT}, got {ids}")

    commands: List[CommandType] = []
    for j in joints:
        enc = j.get("encoder", {})
        corr = j.get("correction", {})
        commands.append(
            ConfigJointCommand(
                joint_id=int(j["id"]),
                steps_per_deg=float(j["steps_per_deg"]),
                min_deg=float(j["min_deg"]),
                max_deg=float(j["max_deg"]),
                vmax_deg_s=float(j["max_speed_deg_s"]),
                amax_deg_s2=float(j.get("max_accel_deg_s2", default_amax_deg_s2)),
                enc_offset_deg=float(enc.get("zero_offset_deg", 0.0)),
                enc_dir=int(enc.get("direction", 1)),
                dir_inv=1 if j.get("dir_invert", False) else 0,
                deadband_deg=float(corr.get("deadband_deg", 0.5)),
                kp=float(corr.get("kp", 0.5)),
            )
        )
    commands.append(ConfigSysCommand(hb_timeout_ms=int(hb_timeout_ms), ocp_ma=ocp_ma))
    commands.append(ConfigDoneCommand())
    return commands


# ------------------------------------------------------------------------------
# Incoming Telemetry & Responses (Arduino -> Laptop)
# ------------------------------------------------------------------------------

@dataclass(frozen=True)
class ReadyResponse:
    """The Mega finished booting (sent once per second until CFG_DONE / synced IDLE)."""
    arm: str
    fw_version: str
    proto_version: int
    joints: int


@dataclass(frozen=True)
class PongResponse:
    """Acknowledgment of a heartbeat PING."""
    seq: int


@dataclass(frozen=True)
class PositionResponse:
    """Planned angles (stepper counter) and measured encoder angles; unavailable entries may be None."""
    stepper_angles_deg: List[float]
    encoder_angles_deg: List[Optional[float]] = field(default_factory=list)


@dataclass(frozen=True)
class EnvironmentResponse:
    """Motor NTC temperatures (deg C) and STM32 shunt currents (mA); unavailable entries are None."""
    temperatures_c: List[Optional[float]]
    currents_ma: List[Optional[float]]


@dataclass(frozen=True)
class LostStepsResponse:
    """Cumulative per-joint lost/corrected step counters since Mega boot."""
    lost_steps: List[int]


@dataclass(frozen=True)
class DeltaControllerResponse:
    """Delta-Pen teleop telemetry (6 raw 10-bit ADCs: Delta1..3, Pitch, Roll, Scale + 3 buttons)."""
    raw_adc: List[int]
    clutch_pressed: bool = False
    gripper_pressed: bool = False
    op_pressed: bool = False


@dataclass(frozen=True)
class StatusResponse:
    """Controller state, fault code, and the valid / released joint bit masks (bit 0 = joint 1)."""
    state: ArmState
    fault_code: FaultCode
    message: str = ""
    valid_mask: int = ALL_JOINTS_MASK
    released_mask: int = 0

    @property
    def all_valid(self) -> bool:
        return self.valid_mask == ALL_JOINTS_MASK

    @property
    def released_joints(self) -> List[int]:
        return [i + 1 for i in range(JOINT_COUNT) if self.released_mask & (1 << i)]


@dataclass(frozen=True)
class AckResponse:
    """Command accepted (OK). Does not mean the motion has finished."""
    command: str = ""
    message: str = ""
    seq: int = 0


@dataclass(frozen=True)
class ErrorResponse:
    """The Mega rejected a command (ERR). Never used for lines that failed to parse locally."""
    error_code: int
    message: str
    seq: int = 0
    name: str = ""


@dataclass(frozen=True)
class DoneResponse:
    """The MOVE or HOME with this seq finished."""
    seq: int


# Compatibility alias for modules/tests still naming DoneResponse as AchievedResponse
AchievedResponse = DoneResponse


@dataclass(frozen=True)
class EventResponse:
    """Asynchronous event, for example `EVT LIMIT 2`."""
    name: str
    args: tuple = ()


@dataclass(frozen=True)
class CalResponse:
    """Result of STEP_RAW: raw encoder angles (0..360 degrees) before and after, or None."""
    joint_id: int
    steps: int
    enc_before_deg: Optional[float]
    enc_after_deg: Optional[float]


@dataclass(frozen=True)
class ParseError:
    """A received line that is damaged, malformed or unknown. Not a message from the Mega."""
    line: str
    reason: str


ResponseType = Union[
    ReadyResponse,
    PongResponse,
    PositionResponse,
    EnvironmentResponse,
    LostStepsResponse,
    DeltaControllerResponse,
    StatusResponse,
    AckResponse,
    ErrorResponse,
    DoneResponse,
    EventResponse,
    CalResponse,
]


# ------------------------------------------------------------------------------
# Decoder Function
# ------------------------------------------------------------------------------

_INT_RE = re.compile(r"^-?\d+$")
_FLOAT_RE = re.compile(r"^-?\d+(\.\d+)?$")


def _to_int(token: str) -> int:
    if not _INT_RE.match(token):
        raise ValueError(f"not an integer: {token!r}")
    return int(token)


def _to_float(token: str) -> float:
    if not _FLOAT_RE.match(token):
        raise ValueError(f"not a plain decimal number: {token!r}")
    return float(token)


def _to_float_or_none(token: str) -> Optional[float]:
    return None if token.lower() == "x" else _to_float(token)


def _need(tokens: List[str], count: int, minimum: bool = False) -> None:
    ok = len(tokens) >= count if minimum else len(tokens) == count
    if not ok:
        raise ValueError(f"{tokens[0]} expects {'at least ' if minimum else ''}{count - 1} arguments")


def _to_mask(token: str) -> int:
    value = _to_int(token)
    if not 0 <= value <= ALL_JOINTS_MASK:
        raise ValueError(f"mask out of range: {value}")
    return value


def _to_adc(token: str) -> int:
    value = _to_int(token)
    if not 0 <= value <= 1023:
        raise ValueError(f"adc out of range 0..1023: {value}")
    return value


def _to_bit(token: str) -> bool:
    value = _to_int(token)
    if value not in (0, 1):
        raise ValueError(f"button bit must be 0 or 1: {value}")
    return value == 1


def decode_line(line: str, require_crc: bool = True) -> Optional[Union[ResponseType, ParseError]]:
    """Parse one received line.

    Returns None for an empty line, a typed response for a good line, and a `ParseError` for
    everything else (bad or missing CRC, wrong argument count, non-numeric or non-finite
    values, unknown verb).
    """
    raw = line.strip()
    if not raw:
        return None
    if len(raw) > LINE_MAX:
        return ParseError(raw, "line too long")

    body = _strip_crc(raw, require_crc)
    if body is None:
        return ParseError(raw, "missing or bad CRC")

    tokens = body.split()
    if not tokens:
        return ParseError(raw, "empty body")
    verb = tokens[0].upper()

    try:
        if verb == "READY":
            _need(tokens, 5)
            return ReadyResponse(
                arm=tokens[1], fw_version=tokens[2],
                proto_version=_to_int(tokens[3]), joints=_to_int(tokens[4]),
            )

        if verb == "PONG":
            _need(tokens, 2)
            return PongResponse(seq=_to_int(tokens[1]))

        if verb == "POS":
            _need(tokens, 13)
            stepper = [_to_float(t) for t in tokens[1:7]]
            encoder = [_to_float_or_none(t) for t in tokens[7:13]]
            return PositionResponse(stepper_angles_deg=stepper, encoder_angles_deg=encoder)

        if verb == "ENV":
            _need(tokens, 13)
            temps = [_to_float_or_none(t) for t in tokens[1:7]]
            currs = [_to_float_or_none(t) for t in tokens[7:13]]
            return EnvironmentResponse(temperatures_c=temps, currents_ma=currs)

        if verb == "LOSS":
            _need(tokens, 7)
            counts = [_to_int(t) for t in tokens[1:7]]
            if any(v < 0 for v in counts):
                raise ValueError("LOSS count out of range (< 0)")
            return LostStepsResponse(lost_steps=counts)

        if verb == "CTRL":
            _need(tokens, 10)
            raw_adc = [_to_adc(t) for t in tokens[1:7]]
            return DeltaControllerResponse(
                raw_adc=raw_adc,
                clutch_pressed=_to_bit(tokens[7]),
                gripper_pressed=_to_bit(tokens[8]),
                op_pressed=_to_bit(tokens[9]),
            )

        if verb == "STATUS":
            _need(tokens, 5, minimum=True)
            return StatusResponse(
                state=ArmState.from_string(tokens[1]),
                fault_code=FaultCode.from_int(_to_int(tokens[2])),
                valid_mask=_to_mask(tokens[3]),
                released_mask=_to_mask(tokens[4]),
                message=" ".join(tokens[5:]),
            )

        if verb == "OK":
            _need(tokens, 3, minimum=True)
            return AckResponse(
                seq=_to_int(tokens[1]), command=tokens[2], message=" ".join(tokens[3:]),
            )

        if verb == "ERR":
            _need(tokens, 4, minimum=True)
            return ErrorResponse(
                seq=_to_int(tokens[1]), error_code=_to_int(tokens[2]),
                name=tokens[3], message=" ".join(tokens[4:]),
            )

        if verb == "DONE":
            _need(tokens, 2)
            return DoneResponse(seq=_to_int(tokens[1]))

        if verb == "EVT":
            _need(tokens, 2, minimum=True)
            return EventResponse(name=tokens[1].upper(), args=tuple(tokens[2:]))

        if verb == "CAL":
            _need(tokens, 5)
            return CalResponse(
                joint_id=_to_int(tokens[1]), steps=_to_int(tokens[2]),
                enc_before_deg=_to_float_or_none(tokens[3]),
                enc_after_deg=_to_float_or_none(tokens[4]),
            )
    except ValueError as exc:
        return ParseError(raw, str(exc))

    return ParseError(raw, f"unknown verb {verb}")
