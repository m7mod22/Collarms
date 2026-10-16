"""Unit tests for app.core.protocol module."""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.protocol import (
    AckResponse,
    ArmState,
    ClearFaultCommand,
    ErrorResponse,
    FaultCode,
    GetPosCommand,
    GetStatusCommand,
    GripperCommand,
    HomeCommand,
    JogCommand,
    MoveJointsCommand,
    PingCommand,
    PongResponse,
    PositionResponse,
    SetSpeedCommand,
    StatusResponse,
    StopCommand,
    decode_line,
    encode_command,
)


def test_no_qt_imports():
    """Verify strictly that no Qt modules are loaded by app.core.protocol."""
    loaded_modules = sys.modules.keys()
    qt_modules = [m for m in loaded_modules if "Qt" in m or "PySide" in m]
    assert not qt_modules, f"Found unexpected Qt modules: {qt_modules}"


def test_command_encoding():
    # PING
    assert encode_command(PingCommand(seq=42)) == "PING 42\n"

    # MOVE
    move_cmd = MoveJointsCommand(
        joint_angles_deg=[0.0, 45.0, -90.0, 0.0, 30.0, 0.0],
        speed_deg_s=25.5,
    )
    assert encode_command(move_cmd) == "MOVE 0.00 45.00 -90.00 0.00 30.00 0.00 25.50\n"

    # JOG
    assert encode_command(JogCommand(joint_id=2, velocity_deg_s=15.0)) == "JOG 2 15.00\n"
    assert encode_command(JogCommand(joint_id=3, velocity_deg_s=-20.0)) == "JOG 3 -20.00\n"

    # STOP
    assert encode_command(StopCommand()) == "STOP\n"

    # HOME
    assert encode_command(HomeCommand()) == "HOME\n"
    assert encode_command(HomeCommand(joint_id=1)) == "HOME 1\n"

    # GRIPPER
    assert encode_command(GripperCommand(position=100)) == "GRIPPER 100\n"
    assert encode_command(GripperCommand(position=0)) == "GRIPPER 0\n"
    # Clamping test
    assert encode_command(GripperCommand(position=150)) == "GRIPPER 100\n"
    assert encode_command(GripperCommand(position=-10)) == "GRIPPER 0\n"

    # GET_POS & GET_STATUS & CLEAR_FAULT
    assert encode_command(GetPosCommand()) == "GET_POS\n"
    assert encode_command(GetStatusCommand()) == "GET_STATUS\n"
    assert encode_command(ClearFaultCommand()) == "CLEAR_FAULT\n"

    # SET_SPEED
    assert encode_command(SetSpeedCommand(scale=0.3)) == "SET_SPEED 0.30\n"


def test_response_decoding():
    # PONG
    resp = decode_line("PONG 42\r\n")
    assert isinstance(resp, PongResponse)
    assert resp.seq == 42

    # POS (steppers only)
    resp = decode_line("POS 0.00 45.00 -90.00 0.00 30.00 0.00\n")
    assert isinstance(resp, PositionResponse)
    assert resp.stepper_angles_deg == [0.0, 45.0, -90.0, 0.0, 30.0, 0.0]
    assert resp.encoder_angles_deg == []

    # POS (steppers + encoders)
    resp = decode_line("POS 0.0 45.0 -90.0 0.0 30.0 0.0 0.1 44.9 -90.1 0.0 29.8 0.1\n")
    assert isinstance(resp, PositionResponse)
    assert resp.stepper_angles_deg == [0.0, 45.0, -90.0, 0.0, 30.0, 0.0]
    assert resp.encoder_angles_deg == [0.1, 44.9, -90.1, 0.0, 29.8, 0.1]

    # STATUS
    resp = decode_line("STATUS MOVING 0 In motion to target\n")
    assert isinstance(resp, StatusResponse)
    assert resp.state == ArmState.MOVING
    assert resp.fault_code == FaultCode.NONE
    assert resp.message == "In motion to target"

    resp = decode_line("STATUS FAULT 1 Heartbeat timeout\n")
    assert isinstance(resp, StatusResponse)
    assert resp.state == ArmState.FAULT
    assert resp.fault_code == FaultCode.HEARTBEAT_TIMEOUT
    assert resp.message == "Heartbeat timeout"

    # OK
    resp = decode_line("OK MOVE Trajectory started\n")
    assert isinstance(resp, AckResponse)
    assert resp.command == "MOVE"
    assert resp.message == "Trajectory started"

    # ERR
    resp = decode_line("ERR 2 Limit exceeded on joint 2\n")
    assert isinstance(resp, ErrorResponse)
    assert resp.error_code == 2
    assert resp.message == "Limit exceeded on joint 2"

    # Empty / whitespace line
    assert decode_line("   \n") is None


if __name__ == "__main__":
    test_no_qt_imports()
    test_command_encoding()
    test_response_decoding()
    print("ALL PROTOCOL TESTS PASSED SUCCESSFULLY!")
