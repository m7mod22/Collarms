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
    import subprocess
    cmd = [
        sys.executable,
        "-c",
        "import sys, app.core.protocol; qt = [m for m in sys.modules if 'Qt' in m or 'PySide' in m]; assert not qt, qt",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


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


    # Protocol v2.0: Sequence-numbered commands
    move_seq_cmd = MoveJointsCommand(
        seq=17,
        targets_dict={1: 90.0, 3: -20.0},
        speed_pct=50.0,
    )
    assert encode_command(move_seq_cmd) == "MOVE 17 J1=90.00 J3=-20.00 V=50\n"

    move_quiet_cmd = MoveJointsCommand(
        seq=18,
        targets_dict={1: 91.2},
        quiet=True,
        speed_pct=80.0,
    )
    assert encode_command(move_quiet_cmd) == "MOVE_Q 18 J1=91.20 V=80\n"

    from app.core.protocol import (
        AchievedResponse,
        ConfigCommand,
        ConfigOkResponse,
        EnvironmentResponse,
        FaultResponse,
        SetZeroCommand,
    )

    # CONFIG
    cfg_cmd = ConfigCommand(
        seq=1,
        joint_id=1,
        zero_offset=1482,
        counts_per_deg=11.3778,
        steps_per_deg=44.4444,
        min_deg=-170.0,
        max_deg=170.0,
        sign=1,
    )
    assert encode_command(cfg_cmd) == "CONFIG 1 J1 zero=1482 counts_deg=11.3778 steps_deg=44.4444 min=-170.0 max=170.0 sign=1\n"

    # SET_ZERO
    assert encode_command(SetZeroCommand(seq=2, joint_id=1)) == "SET_ZERO 2 1\n"
    assert encode_command(SetZeroCommand(seq=3, joint_id=0)) == "SET_ZERO 3 0\n"


def test_protocol_v2_response_decoding():
    from app.core.protocol import (
        AchievedResponse,
        ConfigOkResponse,
        EnvironmentResponse,
        FaultResponse,
    )

    # ACK with sequence number
    resp = decode_line("ACK 17\n")
    assert isinstance(resp, AckResponse)
    assert resp.seq == 17

    # ACHIEVED
    resp = decode_line("ACHIEVED 17\n")
    assert isinstance(resp, AchievedResponse)
    assert resp.seq == 17

    # FAULT with joint and reason
    resp = decode_line("FAULT 17 J3 LOST_STEPS err=3.4deg\n")
    assert isinstance(resp, FaultResponse)
    assert resp.seq == 17
    assert resp.joint == 3
    assert resp.reason == "LOST_STEPS err=3.4deg"

    # CONFIG_OK
    resp = decode_line("CONFIG_OK 1\n")
    assert isinstance(resp, ConfigOkResponse)
    assert resp.seq == 1

    # ENV (temperatures + currents)
    resp = decode_line("ENV 22 25.0 26.1 24.8 30.2 27.5 25.0 450 480 320 600 510 350\n")
    assert isinstance(resp, EnvironmentResponse)
    assert resp.seq == 22
    assert resp.temperatures_c == [25.0, 26.1, 24.8, 30.2, 27.5, 25.0]
    assert resp.currents_ma == [450.0, 480.0, 320.0, 600.0, 510.0, 350.0]

    # POS with sequence number
    resp = decode_line("POS 101 0.0 45.0 -90.0 0.0 30.0 0.0 0.1 44.9 -90.1 0.0 29.8 0.1\n")
    assert isinstance(resp, PositionResponse)
    assert resp.seq == 101
    assert resp.stepper_angles_deg == [0.0, 45.0, -90.0, 0.0, 30.0, 0.0]
    assert resp.encoder_angles_deg == [0.1, 44.9, -90.1, 0.0, 29.8, 0.1]


def test_ctrl_delta_controller_decoding():
    from app.core.protocol import DeltaControllerResponse

    # Sequenced CTRL frame
    resp = decode_line("CTRL 55 512 520 500 612 412 800 1 0 1\n")
    assert isinstance(resp, DeltaControllerResponse)
    assert resp.seq == 55
    assert resp.raw_adc == [512, 520, 500, 612, 412, 800]
    assert resp.clutch_pressed is True
    assert resp.gripper_pressed is False
    assert resp.op_pressed is True

    # Unsequenced CTRL frame + ADC clamping
    resp2 = decode_line("CTRL -5 1024 512 512 512 0 0 1 0\n")
    assert isinstance(resp2, DeltaControllerResponse)
    assert resp2.seq is None
    assert resp2.raw_adc == [0, 1023, 512, 512, 512, 0]
    assert resp2.clutch_pressed is False
    assert resp2.gripper_pressed is True
    assert resp2.op_pressed is False

    # Malformed CTRL frame
    err = decode_line("CTRL 512 512 512\n")
    assert isinstance(err, ErrorResponse)
    assert err.error_code == FaultCode.INVALID_COMMAND


if __name__ == "__main__":
    test_no_qt_imports()
    test_command_encoding()
    test_response_decoding()
    test_protocol_v2_response_decoding()
    test_ctrl_delta_controller_decoding()
    print("ALL PROTOCOL TESTS PASSED SUCCESSFULLY!")
