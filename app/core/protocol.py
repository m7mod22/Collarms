"""ASCII serial communication protocol encoder and decoder.

Architectural Rules:
- ZERO Qt / PySide6 imports. Pure backend logic.
- Maps typed dataclasses <-> serial command strings.
- Implements deterministic, robust parsing for all host commands and Arduino telemetry.
- Supports Protocol v2.0 sequence-numbered commands (MOVE, MOVE_Q, ACK, ACHIEVED, FAULT, ENV, CONFIG).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import Dict, List, Optional, Union


# ------------------------------------------------------------------------------
# Enums: States & Fault Codes
# ------------------------------------------------------------------------------

class ArmState(str, Enum):
    """Operational states reported by the Arduino Mega."""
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
    """Hardware and safety fault codes defined in the firmware."""
    NONE = 0
    HEARTBEAT_TIMEOUT = 1
    LIMIT_EXCEEDED = 2
    LOST_STEPS = 3
    EMERGENCY_STOP = 4
    INVALID_COMMAND = 5
    COMMUNICATION_ERROR = 6
    CALIBRATION_ERROR = 7
    DRIVER_FAULT = 8
    OVERTEMP = 9
    OVERCURRENT = 10
    UNKNOWN = 99

    @classmethod
    def from_int(cls, val: int) -> FaultCode:
        try:
            return cls(val)
        except ValueError:
            return cls.UNKNOWN


# ------------------------------------------------------------------------------
# Outgoing Host Commands (Laptop -> Arduino)
# ------------------------------------------------------------------------------

@dataclass(frozen=True)
class PingCommand:
    """Heartbeat packet sent periodically by the control loop."""
    seq: int = 0

    def encode(self) -> str:
        return f"PING {self.seq}\n"


@dataclass(frozen=True)
class MoveJointsCommand:
    """Command to drive joints to target angles with optional sequence ID and synchronization."""
    joint_angles_deg: List[float] = field(default_factory=list)
    speed_deg_s: float = 30.0
    seq: Optional[int] = None
    quiet: bool = False
    targets_dict: Optional[Dict[int, float]] = None
    speed_pct: Optional[float] = None

    def encode(self) -> str:
        verb = "MOVE_Q" if self.quiet else "MOVE"
        if self.seq is not None:
            if self.targets_dict:
                parts = [f"J{j}={val:.2f}" for j, val in sorted(self.targets_dict.items())]
                spd = f"V={self.speed_pct:.0f}" if self.speed_pct is not None else f"V={self.speed_deg_s:.0f}"
                return f"{verb} {self.seq} {' '.join(parts)} {spd}\n"
            elif self.speed_pct is not None:
                parts = [f"J{i+1}={angle:.2f}" for i, angle in enumerate(self.joint_angles_deg)]
                return f"{verb} {self.seq} {' '.join(parts)} V={self.speed_pct:.0f}\n"
            else:
                angles_str = " ".join(f"{angle:.2f}" for angle in self.joint_angles_deg)
                return f"{verb} {self.seq} {angles_str} {self.speed_deg_s:.2f}\n"
        else:
            if self.targets_dict:
                parts = [f"J{j}={val:.2f}" for j, val in sorted(self.targets_dict.items())]
                spd = f"V={self.speed_pct:.0f}" if self.speed_pct is not None else f"V={self.speed_deg_s:.0f}"
                return f"{verb} 0 {' '.join(parts)} {spd}\n"
            elif self.speed_pct is not None:
                parts = [f"J{i+1}={angle:.2f}" for i, angle in enumerate(self.joint_angles_deg)]
                return f"{verb} 0 {' '.join(parts)} V={self.speed_pct:.0f}\n"
            else:
                angles_str = " ".join(f"{angle:.2f}" for angle in self.joint_angles_deg)
                return f"MOVE {angles_str} {self.speed_deg_s:.2f}\n"


@dataclass(frozen=True)
class JogCommand:
    """Continuous velocity jog on a specific joint."""
    joint_id: int  # 1-indexed (1..6)
    velocity_deg_s: float  # Positive or negative velocity; 0 stops jog
    seq: Optional[int] = None

    def encode(self) -> str:
        if self.seq is not None:
            return f"JOG {self.seq} {self.joint_id} {self.velocity_deg_s:.2f}\n"
        return f"JOG {self.joint_id} {self.velocity_deg_s:.2f}\n"


@dataclass(frozen=True)
class StopCommand:
    """Immediate controlled deceleration stop and hold position."""

    def encode(self) -> str:
        return "STOP\n"


@dataclass(frozen=True)
class HomeCommand:
    """Home a specific joint or all joints if joint_id is None or 0."""
    joint_id: Optional[int] = None
    seq: Optional[int] = None

    def encode(self) -> str:
        seq_str = f" {self.seq}" if self.seq is not None else ""
        if self.joint_id is not None and self.joint_id > 0:
            return f"HOME{seq_str} {self.joint_id}\n"
        return f"HOME{seq_str}\n"


@dataclass(frozen=True)
class GripperCommand:
    """Set end-effector gripper target position (0=closed, 100=open)."""
    position: int
    seq: Optional[int] = None

    def encode(self) -> str:
        clamped = max(0, min(100, int(self.position)))
        if self.seq is not None:
            return f"GRIPPER {self.seq} {clamped}\n"
        return f"GRIPPER {clamped}\n"


@dataclass(frozen=True)
class ConfigCommand:
    """Runtime calibration configuration for a joint."""
    seq: int
    joint_id: int
    zero_offset: int
    counts_per_deg: float
    steps_per_deg: float
    min_deg: float
    max_deg: float
    sign: int = 1

    def encode(self) -> str:
        return (
            f"CONFIG {self.seq} J{self.joint_id} "
            f"zero={self.zero_offset} "
            f"counts_deg={self.counts_per_deg:.4f} "
            f"steps_deg={self.steps_per_deg:.4f} "
            f"min={self.min_deg:.1f} "
            f"max={self.max_deg:.1f} "
            f"sign={self.sign}\n"
        )


@dataclass(frozen=True)
class SetZeroCommand:
    """Set zero offset on encoder and step registers."""
    seq: int
    joint_id: int = 0  # 0 zeroes all joints

    def encode(self) -> str:
        return f"SET_ZERO {self.seq} {self.joint_id}\n"


@dataclass(frozen=True)
class GetPosCommand:
    """Query current measured joint angles."""

    def encode(self) -> str:
        return "GET_POS\n"


@dataclass(frozen=True)
class GetStatusCommand:
    """Query current arm operational state and fault codes."""

    def encode(self) -> str:
        return "GET_STATUS\n"


@dataclass(frozen=True)
class ClearFaultCommand:
    """Clear active fault lock after deliberate operator intervention."""
    seq: Optional[int] = None

    def encode(self) -> str:
        if self.seq is not None:
            return f"CLEAR_FAULT {self.seq}\n"
        return "CLEAR_FAULT\n"


@dataclass(frozen=True)
class SetSpeedCommand:
    """Dynamically scale motion speed factor (0.1 to 1.0)."""
    scale: float

    def encode(self) -> str:
        clamped = max(0.01, min(1.0, float(self.scale)))
        return f"SET_SPEED {clamped:.2f}\n"


CommandType = Union[
    PingCommand,
    MoveJointsCommand,
    JogCommand,
    StopCommand,
    HomeCommand,
    GripperCommand,
    ConfigCommand,
    SetZeroCommand,
    GetPosCommand,
    GetStatusCommand,
    ClearFaultCommand,
    SetSpeedCommand,
]


def encode_command(cmd: CommandType) -> str:
    """Encode any command dataclass into its ASCII wire string representation."""
    return cmd.encode()


# ------------------------------------------------------------------------------
# Incoming Telemetry & Responses (Arduino -> Laptop)
# ------------------------------------------------------------------------------

@dataclass(frozen=True)
class PongResponse:
    """Acknowledgment of a heartbeat PING."""
    seq: int


@dataclass(frozen=True)
class PositionResponse:
    """Measured joint angles (stepper counts and AS5600 encoder feedback)."""
    stepper_angles_deg: List[float]
    encoder_angles_deg: List[float] = field(default_factory=list)
    seq: Optional[int] = None


@dataclass(frozen=True)
class EnvironmentResponse:
    """Live motor temperatures and current draw feedback."""
    temperatures_c: List[float]
    currents_ma: List[float]
    seq: Optional[int] = None


@dataclass(frozen=True)
class StatusResponse:
    """Current controller operational state and fault code."""
    state: ArmState
    fault_code: FaultCode
    message: str = ""


@dataclass(frozen=True)
class AckResponse:
    """Command acknowledgment (ACK / OK)."""
    command: str = ""
    message: str = ""
    seq: Optional[int] = None


@dataclass(frozen=True)
class AchievedResponse:
    """Confirmation that commanded motion completed and settled within tolerance."""
    seq: int


@dataclass(frozen=True)
class FaultResponse:
    """Hardware or motion fault with failing component and diagnostic reason."""
    seq: int
    joint: Optional[int]
    reason: str


@dataclass(frozen=True)
class ConfigOkResponse:
    """Acknowledgment of a CONFIG command."""
    seq: int


@dataclass(frozen=True)
class DeltaControllerResponse:
    """Delta-Pen teleop controller telemetry (6 raw ADC channels + 3 buttons)."""
    raw_adc: List[int]
    clutch_pressed: bool = False
    gripper_pressed: bool = False
    op_pressed: bool = False
    seq: Optional[int] = None


@dataclass(frozen=True)
class ErrorResponse:
    """Error response (ERR)."""
    error_code: int
    message: str


ResponseType = Union[
    PongResponse,
    PositionResponse,
    EnvironmentResponse,
    DeltaControllerResponse,
    StatusResponse,
    AckResponse,
    AchievedResponse,
    FaultResponse,
    ConfigOkResponse,
    ErrorResponse,
]


# ------------------------------------------------------------------------------
# Decoder Function
# ------------------------------------------------------------------------------

def decode_line(line: str) -> Optional[ResponseType]:
    """Parse an incoming ASCII line from the Arduino into a typed Response object.

    Returns None if the line is empty or unrecognized.
    """
    clean = line.strip()
    if not clean:
        return None

    tokens = clean.split()
    verb = tokens[0].upper()

    try:
        if verb == "PONG":
            seq = int(tokens[1]) if len(tokens) > 1 else 0
            return PongResponse(seq=seq)

        elif verb == "ACK":
            seq = int(tokens[1]) if len(tokens) > 1 and tokens[1].isdigit() else None
            return AckResponse(command="ACK", message=f"Seq {seq}" if seq is not None else "", seq=seq)

        elif verb == "ACHIEVED":
            seq = int(tokens[1]) if len(tokens) > 1 and tokens[1].isdigit() else 0
            return AchievedResponse(seq=seq)

        elif verb == "FAULT":
            # Format: FAULT <seq> J<id> <reason> or FAULT <reason>
            seq = 0
            joint = None
            reason_start = 1
            if len(tokens) > 1 and tokens[1].isdigit():
                seq = int(tokens[1])
                reason_start = 2
                if len(tokens) > 2 and (tokens[2].startswith("J") or tokens[2].startswith("j")):
                    try:
                        joint = int(tokens[2][1:])
                        reason_start = 3
                    except ValueError:
                        pass
            reason = " ".join(tokens[reason_start:])
            return FaultResponse(seq=seq, joint=joint, reason=reason)

        elif verb == "CONFIG_OK":
            seq = int(tokens[1]) if len(tokens) > 1 and tokens[1].isdigit() else 0
            return ConfigOkResponse(seq=seq)

        elif verb == "POS":
            # Formats:
            # POS <seq> s1..s6 e1..e6 (13 tokens)
            # POS s1..s6 e1..e6 (12 tokens)
            # POS s1..s6 (6 tokens)
            args = tokens[1:]
            seq: Optional[int] = None
            if len(args) == 13:
                seq = int(args[0])
                numbers = [float(t) for t in args[1:]]
                return PositionResponse(
                    stepper_angles_deg=numbers[:6],
                    encoder_angles_deg=numbers[6:12],
                    seq=seq,
                )
            elif len(args) >= 12:
                numbers = [float(t) for t in args]
                return PositionResponse(
                    stepper_angles_deg=numbers[:6],
                    encoder_angles_deg=numbers[6:12],
                )
            else:
                numbers = [float(t) for t in args]
                return PositionResponse(stepper_angles_deg=numbers)

        elif verb == "ENV":
            # Format: ENV <seq> t1..t6 c1..c6 (13 tokens)
            args = tokens[1:]
            seq = None
            if len(args) == 13:
                seq = int(args[0])
                args = args[1:]
            numbers = [float(t) for t in args]
            temps = numbers[:6] if len(numbers) >= 6 else []
            currs = numbers[6:12] if len(numbers) >= 12 else []
            return EnvironmentResponse(
                temperatures_c=temps,
                currents_ma=currs,
                seq=seq,
            )

        elif verb == "CTRL":
            # Formats:
            # CTRL <seq> a0..a5 clutch grip op (10 args -> 11 tokens)
            # CTRL a0..a5 clutch grip op (9 args -> 10 tokens)
            args = tokens[1:]
            seq = None
            if len(args) == 10:
                seq = int(args[0])
                args = args[1:]
            if len(args) != 9:
                return ErrorResponse(
                    error_code=FaultCode.INVALID_COMMAND,
                    message=f"CTRL expected 9 or 10 fields, got {len(tokens) - 1}",
                )
            raw_adc = [max(0, min(1023, int(float(t)))) for t in args[:6]]
            clutch_pressed = int(args[6]) != 0
            gripper_pressed = int(args[7]) != 0
            op_pressed = int(args[8]) != 0
            return DeltaControllerResponse(
                raw_adc=raw_adc,
                clutch_pressed=clutch_pressed,
                gripper_pressed=gripper_pressed,
                op_pressed=op_pressed,
                seq=seq,
            )

        elif verb == "STATUS":
            # Arguments: STATUS <state> <fault_code> [message]
            state = ArmState.from_string(tokens[1]) if len(tokens) > 1 else ArmState.UNKNOWN
            fault_code = (
                FaultCode.from_int(int(tokens[2]))
                if len(tokens) > 2 and tokens[2].isdigit()
                else FaultCode.NONE
            )
            message = " ".join(tokens[3:]) if len(tokens) > 3 else ""
            return StatusResponse(state=state, fault_code=fault_code, message=message)

        elif verb == "OK":
            cmd = tokens[1] if len(tokens) > 1 else ""
            msg = " ".join(tokens[2:]) if len(tokens) > 2 else ""
            return AckResponse(command=cmd, message=msg)

        elif verb == "ERR":
            # Arguments: ERR <error_code> [message]
            err_code = int(tokens[1]) if len(tokens) > 1 and tokens[1].isdigit() else 1
            msg = " ".join(tokens[2:]) if len(tokens) > 2 else (" ".join(tokens[1:]) if len(tokens) > 1 else "")
            return ErrorResponse(error_code=err_code, message=msg)

    except (ValueError, IndexError):
        return ErrorResponse(
            error_code=FaultCode.INVALID_COMMAND,
            message=f"Failed to parse line: {clean}",
        )

    return None
