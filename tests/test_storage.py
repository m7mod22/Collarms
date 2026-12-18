"""Unit tests for app.core.storage module."""

import sys
import tempfile
from pathlib import Path

# Add project root to sys.path so app.core can be imported directly
REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.storage import (
    PointRecord,
    ProgramRecord,
    StorageError,
    StorageManager,
)


def test_no_qt_imports():
    """Verify strictly that no Qt modules are loaded by app.core.storage."""
    import subprocess
    cmd = [
        sys.executable,
        "-c",
        "import sys, app.core.storage; qt = [m for m in sys.modules if 'Qt' in m or 'PySide' in m]; assert not qt, qt",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


def test_storage_initialization_and_config_seeding():
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_path = Path(tmp_dir)
        config_dir = tmp_path / "config"
        data_dir = tmp_path / "data"

        manager = StorageManager(
            config_dir=config_dir,
            data_dir=data_dir,
        )

        assert config_dir.exists()
        assert data_dir.exists()
        assert manager.points_dir.exists()
        assert manager.programs_dir.exists()
        assert manager.logs_dir.exists()

        # Check config file was seeded
        assert manager.config_file.exists()
        config = manager.load_config()
        assert "system" in config
        assert "arms" in config
        assert config["system"]["heartbeat_timeout_ms"] == 150
        assert "arm_a" in config["arms"]
        assert "arm_b" in config["arms"]
        assert config["arms"]["arm_a"]["base_transform"]["x_mm"] == -500.0
        assert config["arms"]["arm_b"]["base_transform"]["x_mm"] == 500.0


def test_point_lifecycle():
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_path = Path(tmp_dir)
        manager = StorageManager(
            config_dir=tmp_path / "config",
            data_dir=tmp_path / "data",
        )

        # Create PointRecord
        pt_a = PointRecord(
            name="pick_station_1",
            arm="arm_a",
            joint_angles_deg=[0.0, 45.0, -90.0, 0.0, 45.0, 0.0],
            cartesian_xyz_mm=[-250.0, 150.0, 80.0],
            notes="Pick location for component A",
        )
        saved_path = manager.save_point(pt_a)
        assert saved_path.exists()

        # Load point
        loaded_pt = manager.load_point("pick_station_1")
        assert loaded_pt.name == "pick_station_1"
        assert loaded_pt.arm == "arm_a"
        assert loaded_pt.joint_angles_deg == [0.0, 45.0, -90.0, 0.0, 45.0, 0.0]
        assert loaded_pt.cartesian_xyz_mm == [-250.0, 150.0, 80.0]
        assert loaded_pt.notes == "Pick location for component A"

        # List points
        all_pts = manager.list_points()
        assert len(all_pts) == 1
        assert all_pts[0].name == "pick_station_1"

        arm_b_pts = manager.list_points(arm="arm_b")
        assert len(arm_b_pts) == 0

        # Delete point
        deleted = manager.delete_point("pick_station_1")
        assert deleted is True
        assert not saved_path.exists()
        assert len(manager.list_points()) == 0


def test_program_lifecycle():
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_path = Path(tmp_dir)
        manager = StorageManager(
            config_dir=tmp_path / "config",
            data_dir=tmp_path / "data",
        )

        prog = ProgramRecord(
            name="assembly_routine_1",
            description="Routine for dual arm assembly",
            lanes={
                "arm_a": [
                    {"type": "MoveJ", "target_point": "pick_station_1", "speed": 50},
                    {"type": "Gripper", "action": "close"},
                    {"type": "Sync", "label": "handshake_1"},
                ],
                "arm_b": [
                    {"type": "Wait", "duration_s": 1.5},
                    {"type": "Sync", "label": "handshake_1"},
                ],
            },
        )
        saved_path = manager.save_program(prog)
        assert saved_path.exists()

        loaded_prog = manager.load_program("assembly_routine_1")
        assert loaded_prog.name == "assembly_routine_1"
        assert len(loaded_prog.lanes["arm_a"]) == 3
        assert len(loaded_prog.lanes["arm_b"]) == 2

        # List programs
        progs = manager.list_programs()
        assert len(progs) == 1

        # Delete program
        deleted = manager.delete_program("assembly_routine_1")
        assert deleted is True
        assert not saved_path.exists()


def test_log_creation():
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_path = Path(tmp_dir)
        manager = StorageManager(
            config_dir=tmp_path / "config",
            data_dir=tmp_path / "data",
        )
        log_file = manager.create_log_file("test_run")
        assert log_file.exists()
        assert log_file.name.startswith("test_run_")
        assert log_file.suffix == ".log"


def test_serial_and_camera_port_persistence_and_enumeration():
    from app.core.storage import list_available_camera_ports, list_available_serial_ports

    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_path = Path(tmp_dir)
        manager = StorageManager(config_dir=tmp_path / "config", data_dir=tmp_path / "data")
        assert manager.load_serial_ports() == {"arm_a": "/dev/ttyACM0", "arm_b": "/dev/ttyACM1"}
        manager.save_serial_ports(arm_a_port="/dev/ttyUSB2", arm_b_port="/dev/ttyACM3")
        assert manager.load_serial_ports() == {"arm_a": "/dev/ttyUSB2", "arm_b": "/dev/ttyACM3"}

        opts = manager.load_options()
        assert opts["camera_port"] == "/dev/video0"
        manager.save_options({"camera_port": "/dev/video2"})
        assert manager.load_options()["camera_port"] == "/dev/video2"

    assert "/dev/ttyACM0" in list_available_serial_ports()
    assert "/dev/ttyCUSTOM" in list_available_serial_ports(extra_ports=["/dev/ttyCUSTOM"])
    assert "/dev/video0" in list_available_camera_ports()
    assert "/dev/video7" in list_available_camera_ports(extra_ports=["/dev/video7"])


if __name__ == "__main__":
    test_no_qt_imports()
    test_storage_initialization_and_config_seeding()
    test_point_lifecycle()
    test_program_lifecycle()
    test_log_creation()
    print("ALL STORAGE TESTS PASSED SUCCESSFULLY!")
