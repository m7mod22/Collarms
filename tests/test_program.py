"""Unit tests for app.core.program module (TwoLaneProgram, DeadlockValidator, ProgramRunner)."""

import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate
from app.core.program import (
    CommandActionType,
    MotionPathType,
    ProgramCommand,
    ProgramRunner,
    ProgramState,
    ProgramValidator,
    TwoLaneProgram,
    WaitCondition,
)


def test_no_qt_imports():
    """Verify strictly that no Qt modules are loaded by app.core.program."""
    import subprocess
    cmd = [
        sys.executable,
        "-c",
        "import sys, app.core.program; qt = [m for m in sys.modules if 'Qt' in m or 'PySide' in m]; assert not qt, qt",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


def test_command_and_program_serialization():
    cmd = ProgramCommand(
        action_type=CommandActionType.POINT,
        name="Pick_Position",
        joint_angles_deg=[0.0, 45.0, -90.0, 0.0, 30.0, 0.0],
        cartesian_xyz_mm=[-250.0, 100.0, 50.0],
        path_type=MotionPathType.LINEAR,
        speed_deg_s=45.0,
    )
    d = cmd.to_dict()
    cmd2 = ProgramCommand.from_dict(d)
    assert cmd2.id == cmd.id
    assert cmd2.name == "Pick_Position"
    assert cmd2.path_type == MotionPathType.LINEAR
    assert cmd2.joint_angles_deg == [0.0, 45.0, -90.0, 0.0, 30.0, 0.0]

    prog = TwoLaneProgram(name="Assembly_Routine", description="Test dual arm sequence")
    idx_a = prog.add_command("arm_a", cmd)
    assert idx_a == 0

    prog_dict = prog.to_dict()
    prog2 = TwoLaneProgram.from_dict(prog_dict)
    assert prog2.name == "Assembly_Routine"
    assert len(prog2.arm_a_commands) == 1
    assert prog2.arm_a_commands[0].id == cmd.id


def test_command_reordering_preserves_uuids():
    prog = TwoLaneProgram(name="Reorder_Test")
    c1 = ProgramCommand(action_type=CommandActionType.POINT, name="Step 1")
    c2 = ProgramCommand(action_type=CommandActionType.POINT, name="Step 2")
    c3 = ProgramCommand(action_type=CommandActionType.POINT, name="Step 3")

    id1, id2, id3 = c1.id, c2.id, c3.id

    prog.add_command("arm_a", c1)
    prog.add_command("arm_a", c2)
    prog.add_command("arm_a", c3)

    # Move Step 3 to position 0
    prog.move_command("arm_a", from_index=2, to_index=0)
    assert prog.arm_a_commands[0].id == id3
    assert prog.arm_a_commands[1].id == id1
    assert prog.arm_a_commands[2].id == id2


def test_deadlock_detection_catches_mutual_waits():
    prog = TwoLaneProgram(name="Deadlock_Program")

    # Step A1: Move
    cmd_a1 = ProgramCommand(action_type=CommandActionType.POINT, name="A_Move")
    # Step B1: Move
    cmd_b1 = ProgramCommand(action_type=CommandActionType.POINT, name="B_Move")

    # Step A2: Wait for B2
    cmd_a2 = ProgramCommand(
        action_type=CommandActionType.WAIT_FOR_ARM,
        target_arm="arm_b",
        target_command_id="placeholder_b2",
    )
    # Step B2: Wait for A2 (DIRECT DEADLOCK!)
    cmd_b2 = ProgramCommand(
        action_type=CommandActionType.WAIT_FOR_ARM,
        target_arm="arm_a",
        target_command_id=cmd_a2.id,
    )
    cmd_a2.target_command_id = cmd_b2.id

    prog.add_command("arm_a", cmd_a1)
    prog.add_command("arm_a", cmd_a2)

    prog.add_command("arm_b", cmd_b1)
    prog.add_command("arm_b", cmd_b2)

    result = ProgramValidator.validate(prog)
    assert result.valid is False
    assert any("deadlock" in err.lower() for err in result.errors)


def test_deadlock_detection_passes_valid_sync():
    prog = TwoLaneProgram(name="Valid_Sync_Program")

    # Arm A moves to handoff point
    cmd_a1 = ProgramCommand(
        action_type=CommandActionType.POINT,
        name="A_Handoff",
        joint_angles_deg=[0, 30, -30, 0, 0, 0],
    )
    prog.add_command("arm_a", cmd_a1)

    # Arm B waits for Arm A to reach handoff
    cmd_b1 = ProgramCommand(
        action_type=CommandActionType.WAIT_FOR_ARM,
        name="B_Wait_For_A",
        target_arm="arm_a",
        target_command_id=cmd_a1.id,
        target_condition=WaitCondition.ON_FINISH,
    )
    prog.add_command("arm_b", cmd_b1)

    # Arm B takes item
    cmd_b2 = ProgramCommand(
        action_type=CommandActionType.POINT,
        name="B_Take",
        joint_angles_deg=[0, -30, 30, 0, 0, 0],
    )
    prog.add_command("arm_b", cmd_b2)

    result = ProgramValidator.validate(prog)
    assert result.valid is True
    assert len(result.errors) == 0


def test_program_runner_execution_and_controls():
    link_a = FakeArmLink("arm_a")
    link_b = FakeArmLink("arm_b")
    link_a.connect()
    link_b.connect()

    gate = CommandGate(arm_links={"arm_a": link_a, "arm_b": link_b})
    runner = ProgramRunner(gate=gate)

    prog = TwoLaneProgram(name="Fast_Test_Routine")
    # Quick points for A and B
    cmd_a = ProgramCommand(
        action_type=CommandActionType.POINT,
        joint_angles_deg=[5, 5, 5, 5, 5, 5],
        speed_deg_s=200.0,
    )
    cmd_b = ProgramCommand(
        action_type=CommandActionType.POINT,
        joint_angles_deg=[-5, -5, -5, -5, -5, -5],
        speed_deg_s=200.0,
    )
    prog.add_command("arm_a", cmd_a)
    prog.add_command("arm_b", cmd_b)

    val = runner.load_program(prog)
    assert val.valid is True

    # Start program
    started = runner.start()
    assert started is True
    assert runner.state in (ProgramState.RUNNING, ProgramState.COMPLETED)

    # Wait for completion with timeout
    for _ in range(20):
        if runner.state == ProgramState.COMPLETED:
            break
        time.sleep(0.1)
    assert runner.state == ProgramState.COMPLETED
    assert runner.cycle_count == 1

    link_a.disconnect()
    link_b.disconnect()


if __name__ == "__main__":
    test_no_qt_imports()
    test_command_and_program_serialization()
    test_command_reordering_preserves_uuids()
    test_deadlock_detection_catches_mutual_waits()
    test_deadlock_detection_passes_valid_sync()
    test_program_runner_execution_and_controls()
    print("ALL PROGRAM ENGINE TESTS PASSED SUCCESSFULLY!")
