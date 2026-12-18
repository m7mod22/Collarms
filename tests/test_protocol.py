"""Unit tests for app.core.protocol module (Protocol 2.1 CRC-8)."""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.protocol import (
    AckResponse,
    ArmState,
    CalResponse,
    ClearFaultCommand,
    ConfigDoneCommand,
    ConfigJointCommand,
    ConfigSysCommand,
    DeltaControllerResponse,
    DoneResponse,
    EngageCommand,
    EnvironmentResponse,
    ErrorResponse,
    EventResponse,
    FaultCode,
    GetPosCommand,
    GetStatusCommand,
    GripperCommand,
    HomeCommand,
    JogCommand,
    MoveJointsCommand,
    ParseError,
    PingCommand,
    PongResponse,
    PositionResponse,
    ReadyResponse,
    ReleaseCommand,
    SetSpeedCommand,
    StatusResponse,
    StepRawCommand,
    StopCommand,
    add_crc,
    crc8,
    decode_line,
    encode_command,
    verify_crc,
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
    assert encode_command(PingCommand(seq=42), seq=42) == add_crc("#42 PING") + "\n"
    assert verify_crc(encode_command(PingCommand(seq=42), seq=42).strip())

    # MOVE (Protocol 2.1 positional + optional speed_deg_s)
    move_cmd = MoveJointsCommand(
        joint_angles_deg=[0.0, 45.0, -90.0, 0.0, 30.0, 0.0],
        speed_deg_s=25.5,
    )
    assert encode_command(move_cmd, seq=7) == add_crc("#7 MOVE 0.00 45.00 -90.00 0.00 30.00 0.00 25.50") + "\n"

    # Quiet streaming MOVE with partial targets + speed_pct
    move_q = MoveJointsCommand(targets_dict={1: 10.0}, quiet=True, speed_deg_s=0.0, speed_pct=80.0, seq=18)
    assert encode_command(move_q) == add_crc("#18 MOVE 10.00 0.00 0.00 0.00 0.00 0.00 72.00") + "\n"

    # JOG / STOP / HOME / GRIPPER
    assert encode_command(JogCommand(joint_id=2, velocity_deg_s=15.0), seq=3) == add_crc("#3 JOG 2 15.00") + "\n"
    assert encode_command(StopCommand(), seq=4) == add_crc("#4 STOP") + "\n"
    assert encode_command(HomeCommand(), seq=5) == add_crc("#5 HOME") + "\n"
    assert encode_command(HomeCommand(joint_id=1), seq=6) == add_crc("#6 HOME 1") + "\n"
    assert encode_command(GripperCommand(position=150), seq=8) == add_crc("#8 GRIPPER 100") + "\n"
    assert encode_command(GripperCommand(position=-10), seq=9) == add_crc("#9 GRIPPER 0") + "\n"

    # Calibration, diagnostic & config commands
    assert encode_command(GetPosCommand(), seq=10) == add_crc("#10 GET_POS") + "\n"
    assert encode_command(GetStatusCommand(), seq=11) == add_crc("#11 GET_STATUS") + "\n"
    assert encode_command(ClearFaultCommand(), seq=12) == add_crc("#12 CLEAR_FAULT") + "\n"
    assert encode_command(SetSpeedCommand(scale=0.3), seq=13) == add_crc("#13 SET_SPEED 0.30") + "\n"
    assert encode_command(ReleaseCommand(joint_id=3), seq=15) == add_crc("#15 RELEASE 3") + "\n"
    assert encode_command(EngageCommand(joint_id=0), seq=16) == add_crc("#16 ENGAGE 0") + "\n"
    assert encode_command(StepRawCommand(joint_id=2, steps=400), seq=17) == add_crc("#17 STEP_RAW 2 400") + "\n"
    assert encode_command(
        ConfigJointCommand(
            joint_id=2,
            steps_per_deg=44.4444,
            min_deg=-30.0,
            max_deg=200.0,
            vmax_deg_s=60.0,
            amax_deg_s2=120.0,
            enc_offset_deg=0.0,
            enc_dir=1,
            dir_inv=0,
            deadband_deg=0.5,
            kp=0.5,
        ),
        seq=19,
    ).startswith("#19 CFG 2 ")
    assert encode_command(ConfigSysCommand(hb_timeout_ms=150, ocp_ma=4500), seq=20) == add_crc("#20 CFG_SYS 150 4500") + "\n"
    assert encode_command(ConfigDoneCommand(), seq=21) == add_crc("#21 CFG_DONE") + "\n"


def test_response_decoding_protocol_2_1():
    # READY / PONG / OK / DONE
    ready = decode_line(add_crc("READY A 2.1.0 2 6"))
    assert isinstance(ready, ReadyResponse) and ready.arm == "A" and ready.proto_version == 2

    pong = decode_line(add_crc("PONG 42"))
    assert isinstance(pong, PongResponse) and pong.seq == 42

    ack = decode_line(add_crc("OK 17 MOVE started"))
    assert isinstance(ack, AckResponse) and ack.seq == 17 and ack.command == "MOVE"

    done = decode_line(add_crc("DONE 17"))
    assert isinstance(done, DoneResponse) and done.seq == 17

    # POS with missing/disconnected encoder 'x'
    pos = decode_line(add_crc("POS 0.0 45.0 -90.0 0.0 30.0 0.0 0.1 x -90.1 0.0 29.8 0.1"))
    assert isinstance(pos, PositionResponse)
    assert pos.stepper_angles_deg == [0.0, 45.0, -90.0, 0.0, 30.0, 0.0]
    assert pos.encoder_angles_deg == [0.1, None, -90.1, 0.0, 29.8, 0.1]

    # STATUS
    st = decode_line(add_crc("STATUS FAULT 1 63 0 Heartbeat timeout"))
    assert isinstance(st, StatusResponse)
    assert st.state == ArmState.FAULT
    assert st.fault_code == FaultCode.HEARTBEAT_TIMEOUT

    # EVT / ERR / CAL
    ev = decode_line(add_crc("EVT FAULT 3 J2 LOST_STEPS err=3.5deg"))
    assert isinstance(ev, EventResponse) and ev.name == "FAULT" and "J2" in ev.args

    err = decode_line(add_crc("ERR 5 23 OUT_OF_RANGE Limit exceeded"))
    assert isinstance(err, ErrorResponse) and err.error_code == 23 and err.seq == 5 and err.name == "OUT_OF_RANGE"

    cal = decode_line(add_crc("CAL 2 400 180.25 189.10"))
    assert isinstance(cal, CalResponse) and cal.joint_id == 2 and cal.steps == 400 and cal.enc_after_deg == 189.10

    # ENV (temperatures + currents with 'x' thermistor)
    env = decode_line(add_crc("ENV 25.0 x 24.8 30.2 27.5 25.0 450 2800 320 600 510 350"))
    assert isinstance(env, EnvironmentResponse)
    assert env.temperatures_c == [25.0, None, 24.8, 30.2, 27.5, 25.0]
    assert env.currents_ma == [450.0, 2800.0, 320.0, 600.0, 510.0, 350.0]

    # LOSS (6 cumulative lost step counters)
    from app.core.protocol import LostStepsResponse

    loss = decode_line(add_crc("LOSS 0 155 4 0 0 12"))
    assert isinstance(loss, LostStepsResponse)
    assert loss.lost_steps == [0, 155, 4, 0, 0, 12]
    assert isinstance(decode_line(add_crc("LOSS 0 -5 0 0 0 0")), ParseError)
    assert isinstance(decode_line(add_crc("LOSS 0 1 2")), ParseError)

    # Bad CRC rejected with ParseError
    bad_crc = decode_line("PONG 1*00\n")
    assert isinstance(bad_crc, ParseError)
    assert crc8(b"PONG 1") != 0x00

    # Empty / whitespace line
    assert decode_line("   \n") is None


def test_ctrl_delta_controller_decoding():
    # Protocol 2.1 CTRL frame with CRC-8
    resp = decode_line(add_crc("CTRL 512 520 500 612 412 800 1 0 1"))
    assert isinstance(resp, DeltaControllerResponse)
    assert resp.raw_adc == [512, 520, 500, 612, 412, 800]
    assert resp.clutch_pressed is True
    assert resp.gripper_pressed is False
    assert resp.op_pressed is True

    # Invalid ADC range rejected cleanly with ParseError
    bad = decode_line(add_crc("CTRL 1024 512 512 512 0 0 1 0 0"))
    assert isinstance(bad, ParseError)

    # Wrong token count -> ParseError
    err = decode_line(add_crc("CTRL 512 512 512"))
    assert isinstance(err, ParseError)


if __name__ == "__main__":
    test_no_qt_imports()
    test_command_encoding()
    test_response_decoding_protocol_2_1()
    test_ctrl_delta_controller_decoding()
    print("ALL PROTOCOL TESTS PASSED SUCCESSFULLY!")
