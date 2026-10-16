"""ASCII serial communication protocol encoder and decoder.

Architectural Rules:
- ZERO Qt / PySide6 imports. Pure backend logic.
- Maps typed dataclasses <-> serial command strings.
- Implements deterministic, robust parsing for all host commands and Arduino telemetry.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import List, Optional, Union


# ------------------------------------------------------------------------------
# Enums: States & Fault Codes
# ------------------------------------------------------------------------------

class ArmState(str, Enum):
    """Operational states reported by the Arduino Mega."""
    IDLE = "IDLE"
    MOVING = "MOVING"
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
    seq: int

    def encode(self) -> str:
        return f"PING {self.seq}\n"


@dataclass(frozen=True)
class MoveJointsCommand:
    """Command to drive all joints to specified target angles in degrees."""
    joint_angles_deg: List[float]
    speed_deg_s: float = 30.0

    def encode(self) -> str:
        angles_str = " ".join(f"{angle:.2f}" for angle in self.joint_angles_deg)
        return f"MOVE {angles_str} {self.speed_deg_s:.2f}\n"


@dataclass(frozen=True)
class JogCommand:
    """Continuous velocity jog on a specific joint."""
    joint_id: int  # 1-indexed (1..6)
    velocity_deg_s: float  # Positive or negative velocity; 0 stops jog

    def encode(self) -> str:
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

    def encode(self) -> str:
        if self.joint_id is not None and self.joint_id > 0:
            return f"HOME {self.joint_id}\n"
        return "HOME\n"


@dataclass(frozen=True)
class GripperCommand:
    """Set end-effector gripper target position (0=closed, 100=open)."""
    position: int

    def encode(self) -> str:
        clamped = max(0, min(100, int(self.position)))
        return f"GRIPPER {clamped}\n"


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

    def encode(self) -> str:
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
    """Measured joint angles (stepper counts and optional AS5600 encoder feedback)."""
    stepper_angles_deg: List[float]
    encoder_angles_deg: List[float] = field(default_factory=list)


@dataclass(frozen=True)
class StatusResponse:
    """Current controller operational state and fault code."""
    state: ArmState
    fault_code: FaultCode
    message: str = ""


@dataclass(frozen=True)
class AckResponse:
    """Command acknowledgment (OK)."""
    command: str = ""
    message: str = ""


@dataclass(frozen=True)
class ErrorResponse:
    """Error response (ERR)."""
    error_code: int
    message: str


ResponseType = Union[
    PongResponse,
    PositionResponse,
    StatusResponse,
    AckResponse,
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

        elif verb == "POS":
            # Arguments: j1 j2 j3 j4 j5 j6 [e1 e2 e3 e4 e5 e6]
            numbers = [float(t) for t in tokens[1:]]
            if len(numbers) >= 12:
                # 6 stepper angles + 6 encoder angles
                return PositionResponse(
                    stepper_angles_deg=numbers[:6],
                    encoder_angles_deg=numbers[6:12],
                )
            else:
                return PositionResponse(stepper_angles_deg=numbers)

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
