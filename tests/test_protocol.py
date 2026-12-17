"""Unit tests for app.core.protocol module (Unified Protocol 2.1)."""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.protocol import (  # noqa: E402
    ALL_JOINTS_MASK,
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
    SeqCounter,
    SetSpeedCommand,
    StatusResponse,
    StepRawCommand,
    StopCommand,
    add_crc,
    build_config_sequence,
    crc8,
    decode_line,
    encode_command,
    verify_crc,
)


def wire(body: str) -> str:
    return add_crc(body)


def test_no_qt_imports():
    import subprocess

    cmd = [
        sys.executable,
        "-c",
        "import sys, app.core.protocol; qt = [m for m in sys.modules if 'Qt' in m or 'PySide' in m]; assert not qt, qt",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


def test_crc8_and_seq_counter():
    assert crc8(b"123456789") == 0xF4
    line = add_crc("PONG 7")
    assert verify_crc(line)
    assert not verify_crc("PONG 7")

    c = SeqCounter(start=65534)
    assert c.next() == 65535
    assert c.next() == 1


def test_command_encoding():
    assert encode_command(PingCommand(seq=1)) == "#1 PING*30\n"

    move_cmd = MoveJointsCommand(
        joint_angles_deg=[0.0, 45.0, -90.0, 0.0, 30.0, 0.0],
        speed_deg_s=35.0,
    )
    assert encode_command(move_cmd, seq=10) == "#10 MOVE 0.00 45.00 -90.00 0.00 30.00 0.00 35.00*8C\n"

    # App partial targets_dict + speed_pct resolves cleanly
    partial = MoveJointsCommand(seq=17, targets_dict={1: 90.0, 3: -20.0}, speed_pct=50.0)
    assert encode_command(partial) == add_crc("#17 MOVE 90.00 0.00 -20.00 0.00 0.00 0.00 45.00") + "\n"

    assert encode_command(JogCommand(2, 15.0), seq=12) == add_crc("#12 JOG 2 15.00") + "\n"
    assert encode_command(StopCommand(), seq=4) == add_crc("#4 STOP") + "\n"
    assert encode_command(HomeCommand(), seq=5) == add_crc("#5 HOME") + "\n"
    assert encode_command(HomeCommand(1), seq=6) == add_crc("#6 HOME 1") + "\n"
    assert encode_command(GripperCommand(150), seq=7) == add_crc("#7 GRIPPER 100") + "\n"
    assert encode_command(GripperCommand(-5), seq=8) == add_crc("#8 GRIPPER 0") + "\n"
    assert encode_command(GetPosCommand(), seq=9) == add_crc("#9 GET_POS") + "\n"
    assert encode_command(GetStatusCommand(), seq=11) == add_crc("#11 GET_STATUS") + "\n"
    assert encode_command(ClearFaultCommand(), seq=13) == add_crc("#13 CLEAR_FAULT") + "\n"
    assert encode_command(SetSpeedCommand(0.3), seq=14) == add_crc("#14 SET_SPEED 0.30") + "\n"
    assert encode_command(ReleaseCommand(2), seq=15) == add_crc("#15 RELEASE 2") + "\n"
    assert encode_command(EngageCommand(0), seq=16) == add_crc("#16 ENGAGE 0") + "\n"
    assert encode_command(StepRawCommand(3, 800), seq=18) == add_crc("#18 STEP_RAW 3 800") + "\n"

    cfg = ConfigJointCommand(1, 88.8889, -170, 170, 90, 200, 0, 1, 0, 0.5, 0.5)
    assert encode_command(cfg, seq=2) == "#2 CFG 1 88.8889 -170.00 170.00 90.00 200.00 0.00 1 0 0.50 0.50*35\n"
    assert encode_command(ConfigSysCommand(150, ocp_ma=4500), seq=3) == add_crc("#3 CFG_SYS 150 4500") + "\n"
    assert encode_command(ConfigDoneCommand(), seq=9) == "#9 CFG_DONE*05\n"


def test_build_config_sequence():
    arm_cfg = {
        "joints": [
            {
                "id": i,
                "min_deg": -150.0,
                "max_deg": 150.0,
                "max_speed_deg_s": 90.0,
                "max_accel_deg_s2": 200.0,
                "steps_per_deg": 88.8889,
                "dir_invert": False,
                "encoder": {"zero_offset_deg": 0.0, "direction": 1},
                "correction": {"deadband_deg": 0.5, "kp": 0.8},
            }
            for i in range(1, 7)
        ]
    }
    seq = build_config_sequence(arm_cfg, hb_timeout_ms=150, ocp_ma=4500)
    assert len(seq) == 8
    assert isinstance(seq[-2], ConfigSysCommand) and seq[-2].ocp_ma == 4500
    assert isinstance(seq[-1], ConfigDoneCommand)


def test_response_decoding():
    assert decode_line(wire("READY A 1.0.0 2 6")) == ReadyResponse("A", "1.0.0", 2, 6)
    assert decode_line(wire("PONG 42") + "\r\n") == PongResponse(seq=42)

    pos = decode_line(wire("POS 0.00 5.10 -10.20 0.00 3.40 0.00 0.05 5.02 -10.15 0.00 3.38 x"))
    assert isinstance(pos, PositionResponse)
    assert pos.encoder_angles_deg[5] is None

    env = decode_line(wire("ENV 25.0 26.1 x 30.2 27.5 25.0 450 1850 320 600 x 350"))
    assert isinstance(env, EnvironmentResponse)
    assert env.temperatures_c[2] is None and env.currents_ma[4] is None

    ctrl = decode_line(wire("CTRL 512 520 500 612 412 800 1 0 1"))
    assert isinstance(ctrl, DeltaControllerResponse)
    assert ctrl.raw_adc == [512, 520, 500, 612, 412, 800]
    assert ctrl.clutch_pressed is True and ctrl.gripper_pressed is False and ctrl.op_pressed is True

    st = decode_line(wire("STATUS FAULT 10 63 61 overcurrent j2 4600mA"))
    assert isinstance(st, StatusResponse)
    assert st.state == ArmState.FAULT
    assert st.fault_code == FaultCode.OVERCURRENT
    assert st.valid_mask == ALL_JOINTS_MASK
    assert st.released_mask == 61 and st.released_joints == [1, 3, 4, 5, 6]

    assert decode_line(wire("OK 10 MOVE")) == AckResponse(command="MOVE", message="", seq=10)
    assert decode_line(wire("ERR 11 10 SYNTAX expected 7 numbers")) == ErrorResponse(
        error_code=10, message="expected 7 numbers", seq=11, name="SYNTAX"
    )
    assert decode_line(wire("DONE 10")) == DoneResponse(seq=10)
    assert decode_line(wire("EVT LIMIT 2")) == EventResponse(name="LIMIT", args=("2",))
    assert decode_line(wire("CAL 3 800 x 21.77")) == CalResponse(3, 800, None, 21.77)

    # Missing CRC or NaN produces ParseError
    assert isinstance(decode_line("PONG 42\n"), ParseError)
    assert isinstance(decode_line(wire("POS 0 0 0 0 0 nan 0 0 0 0 0 0")), ParseError)
    assert decode_line("   \n") is None


if __name__ == "__main__":
    test_no_qt_imports()
    test_crc8_and_seq_counter()
    test_command_encoding()
    test_build_config_sequence()
    test_response_decoding()
    print("ALL PROTOCOL TESTS PASSED SUCCESSFULLY!")
