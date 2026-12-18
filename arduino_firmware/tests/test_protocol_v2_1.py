"""Tests for Unified Serial Protocol 2.1 (Collarms_Firmware_V1).

Compatible with both Python's built-in `unittest` and `pytest`:
    python -m unittest discover -s Collarms_Firmware_V1/tests -p "test_*.py" -v
    pytest Collarms_Firmware_V1/tests/test_protocol_v2_1.py -v
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

REF_DIR = Path(__file__).resolve().parents[1] / "pc_protocol_reference"
if str(REF_DIR) not in sys.path:
    sys.path.insert(0, str(REF_DIR))

from protocol import (  # noqa: E402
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
    ErrorCode,
    ErrorResponse,
    EventResponse,
    FaultCode,
    GetPosCommand,
    GetStatusCommand,
    GripperCommand,
    HomeCommand,
    JogCommand,
    LINE_MAX,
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
    describe_command,
    encode_command,
    verify_crc,
)


def wire(body: str) -> str:
    return add_crc(body)


class TestCrcAndSeq(unittest.TestCase):
    def test_crc8_standard_check_value(self) -> None:
        self.assertEqual(crc8(b"123456789"), 0xF4)

    def test_add_crc_and_verify(self) -> None:
        line = add_crc("PONG 7")
        self.assertTrue(line.startswith("PONG 7*"))
        self.assertTrue(verify_crc(line))
        bad_char = "0" if line[-1] != "0" else "1"
        self.assertFalse(verify_crc(line[:-1] + bad_char))
        self.assertFalse(verify_crc("PONG 7"))

    def test_seq_counter_wraps_to_one_and_never_zero(self) -> None:
        counter = SeqCounter(start=65534)
        self.assertEqual(counter.next(), 65535)
        self.assertEqual(counter.next(), 1)
        self.assertEqual(counter.next(), 2)


class TestEncoding(unittest.TestCase):
    def test_encode_ping_uses_its_own_seq(self) -> None:
        self.assertEqual(encode_command(PingCommand(seq=1)), "#1 PING*30\n")
        with self.assertRaises(ValueError):
            encode_command(PingCommand(seq=1), seq=2)

    def test_encode_move_matches_spec_example(self) -> None:
        cmd = MoveJointsCommand([0.0, 45.0, -90.0, 0.0, 30.0, 0.0], 35.0)
        self.assertEqual(
            encode_command(cmd, seq=10),
            "#10 MOVE 0.00 45.00 -90.00 0.00 30.00 0.00 35.00*8C\n",
        )

    def test_encode_never_writes_negative_zero(self) -> None:
        cmd = MoveJointsCommand([-0.001, 0, 0, 0, 0, 0], 10.0)
        self.assertNotIn(" -0.00", encode_command(cmd, seq=3))

    def test_command_bodies(self) -> None:
        cases = [
            (JogCommand(2, 15.0), "JOG 2 15.00"),
            (JogCommand(6, -7.5), "JOG 6 -7.50"),
            (StopCommand(), "STOP"),
            (HomeCommand(), "HOME"),
            (HomeCommand(0), "HOME"),
            (HomeCommand(3), "HOME 3"),
            (GripperCommand(150), "GRIPPER 100"),
            (GripperCommand(-5), "GRIPPER 0"),
            (GetPosCommand(), "GET_POS"),
            (GetStatusCommand(), "GET_STATUS"),
            (ClearFaultCommand(), "CLEAR_FAULT"),
            (SetSpeedCommand(0.3), "SET_SPEED 0.30"),
            (SetSpeedCommand(5.0), "SET_SPEED 1.00"),
            (SetSpeedCommand(0.0), "SET_SPEED 0.01"),
            (ConfigSysCommand(150), "CFG_SYS 150"),
            (ConfigSysCommand(200, ocp_ma=3200), "CFG_SYS 200 3200"),
            (ConfigDoneCommand(), "CFG_DONE"),
            (StepRawCommand(3, 800), "STEP_RAW 3 800"),
            (StepRawCommand(3, -800), "STEP_RAW 3 -800"),
            (ReleaseCommand(5), "RELEASE 5"),
            (ReleaseCommand(), "RELEASE 0"),
            (EngageCommand(5), "ENGAGE 5"),
            (EngageCommand(), "ENGAGE 0"),
        ]
        for cmd, body in cases:
            with self.subTest(body=body):
                self.assertEqual(describe_command(cmd), body)
                self.assertEqual(encode_command(cmd, seq=42), add_crc(f"#42 {body}") + "\n")

    def test_encode_config_joint(self) -> None:
        cmd = ConfigJointCommand(1, 66.6667, -200, 200, 90, 200, 0, 1, 0, 0.5, 0.5)
        self.assertEqual(
            encode_command(cmd, seq=2),
            "#2 CFG 1 66.6667 -200.00 200.00 90.00 200.00 0.00 1 0 0.50 0.50*69\n",
        )

    def test_line_max_supports_worst_case_pos(self) -> None:
        self.assertGreaterEqual(LINE_MAX, 128)
        worst_pos = wire("POS " + " ".join(["-179.99"] * 12))
        self.assertLessEqual(len(worst_pos), LINE_MAX)
        decoded = decode_line(worst_pos)
        self.assertIsInstance(decoded, PositionResponse)

    def test_build_config_sequence(self) -> None:
        joints = [
            {
                "id": i,
                "min_deg": -150.0,
                "max_deg": 150.0,
                "max_speed_deg_s": 90.0,
                "steps_per_deg": 88.8889,
                "encoder": {"zero_offset_deg": 12.5, "direction": -1},
                "correction": {"deadband_deg": 0.5, "kp": 0.8},
            }
            for i in (3, 1, 2, 6, 5, 4)
        ]
        seq = build_config_sequence({"joints": joints}, hb_timeout_ms=150)
        self.assertEqual(
            [type(c).__name__ for c in seq],
            ["ConfigJointCommand"] * 6 + ["ConfigSysCommand", "ConfigDoneCommand"],
        )
        self.assertEqual([c.joint_id for c in seq[:6]], [1, 2, 3, 4, 5, 6])


class TestDecodingProtocol21(unittest.TestCase):
    def test_decode_ready_pong_ok_err_done_evt_cal(self) -> None:
        self.assertEqual(
            decode_line(wire("READY A 1.0.0 2 6")),
            ReadyResponse(arm="A", fw_version="1.0.0", proto_version=2, joints=6),
        )
        self.assertEqual(decode_line(wire("PONG 1042")), PongResponse(seq=1042))
        self.assertEqual(
            decode_line(wire("OK 10 MOVE")),
            AckResponse(command="MOVE", message="", seq=10),
        )
        self.assertEqual(
            decode_line(wire("ERR 11 10 SYNTAX expected 7 numbers")),
            ErrorResponse(error_code=10, message="expected 7 numbers", seq=11, name="SYNTAX"),
        )
        self.assertEqual(decode_line(wire("DONE 10")), DoneResponse(seq=10))
        self.assertEqual(
            decode_line(wire("EVT LIMIT 2")),
            EventResponse(name="LIMIT", args=("2",)),
        )
        self.assertEqual(
            decode_line(wire("CAL 3 800 x 21.77")),
            CalResponse(3, 800, None, 21.77),
        )

    def test_decode_unified_fault_codes(self) -> None:
        cases = [
            (8, FaultCode.DRIVER_FAULT),
            (9, FaultCode.OVERTEMP),
            (10, FaultCode.OVERCURRENT),
            (11, FaultCode.ENCODER_FAULT),
            (77, FaultCode.UNKNOWN),
        ]
        for code, expected in cases:
            with self.subTest(code=code):
                msg = decode_line(wire(f"STATUS FAULT {code} 63 61 fault detail"))
                self.assertIsInstance(msg, StatusResponse)
                self.assertEqual(msg.fault_code, expected)
                self.assertEqual(msg.released_mask, 61)
                self.assertEqual(msg.released_joints, [1, 3, 4, 5, 6])

    def test_decode_pos_with_x(self) -> None:
        msg = decode_line(wire("POS 0.00 5.10 -10.20 0.00 3.40 0.00 0.05 5.02 -10.15 0.00 3.38 x"))
        self.assertIsInstance(msg, PositionResponse)
        self.assertIsNone(msg.encoder_angles_deg[5])

    def test_decode_env_valid_and_unavailable(self) -> None:
        msg = decode_line(wire("ENV 25.4 26.0 x 24.8 25.1 25.0 420 1850 310 290 x 150"))
        self.assertIsInstance(msg, EnvironmentResponse)
        self.assertEqual(msg.temperatures_c, [25.4, 26.0, None, 24.8, 25.1, 25.0])
        self.assertEqual(msg.currents_ma, [420.0, 1850.0, 310.0, 290.0, None, 150.0])

    def test_decode_env_rejects_bad_counts_and_nan(self) -> None:
        self.assertIsInstance(decode_line(wire("ENV 25.0 25.0")), ParseError)
        self.assertIsInstance(
            decode_line(wire("ENV 25.0 nan 25.0 25.0 25.0 25.0 0 0 0 0 0 0")),
            ParseError,
        )

    def test_decode_ctrl_valid(self) -> None:
        msg = decode_line(wire("CTRL 512 498 601 510 495 1023 1 0 1"))
        self.assertIsInstance(msg, DeltaControllerResponse)
        self.assertEqual(msg.raw_adc, [512, 498, 601, 510, 495, 1023])
        self.assertTrue(msg.clutch_pressed)
        self.assertFalse(msg.gripper_pressed)
        self.assertTrue(msg.op_pressed)

    def test_decode_ctrl_rejects_out_of_range_adc_or_button(self) -> None:
        self.assertIsInstance(decode_line(wire("CTRL 1024 0 0 0 0 0 0 0 0")), ParseError)
        self.assertIsInstance(decode_line(wire("CTRL -1 0 0 0 0 0 0 0 0")), ParseError)
        self.assertIsInstance(decode_line(wire("CTRL 0 0 0 0 0 0 2 0 0")), ParseError)
        self.assertIsInstance(decode_line(wire("CTRL 0 0 0 0 0 0 0 0")), ParseError)

    def test_decode_loss_valid_and_invalid(self) -> None:
        from protocol import LostStepsResponse

        msg = decode_line(wire("LOSS 0 12 0 3 0 5"))
        self.assertIsInstance(msg, LostStepsResponse)
        self.assertEqual(msg.lost_steps, [0, 12, 0, 3, 0, 5])
        self.assertIsInstance(decode_line(wire("LOSS 0 -1 0 0 0 0")), ParseError)
        self.assertIsInstance(decode_line(wire("LOSS 0 1 2")), ParseError)

    def test_bad_crc_and_nan_are_parse_error(self) -> None:
        self.assertIsInstance(decode_line("PONG 5"), ParseError)
        self.assertIsInstance(decode_line(wire("POS 0 0 0 0 0 nan 0 0 0 0 0 0")), ParseError)
        self.assertIsInstance(decode_line(wire("HELLO 1 2")), ParseError)
        self.assertEqual(FaultCode.OVERCURRENT, 10)
        self.assertEqual(ErrorCode.SYNTAX, 10)

    def test_host_command_over_96_bytes_raises(self) -> None:
        huge = ConfigJointCommand(6, 1.0e9, -179.0, 179.0, 1.0e9, 1.0e9, -179.99, -1, 1, 0.5, 0.5)
        with self.assertRaises(ValueError):
            encode_command(huge, seq=65535)


if __name__ == "__main__":
    unittest.main()
