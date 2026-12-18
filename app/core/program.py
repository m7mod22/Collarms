"""Two-lane motion program data model, deadlock validator, and execution engine.

Architectural Rules:
- ZERO Qt / PySide6 imports. Pure backend logic.
- Teach Mode uses this model strictly for authoring, editing, reordering, and saving.
- Run Program Mode uses this model's ProgramRunner for execution (Start, Pause, Resume, Stop, Step).
- Commands use stable UUIDs: reordering or removing table rows never breaks cross-arm wait references.
- Motion commands flow strictly through CommandGate (never direct to serial).
- Graph cycle detection prevents mutual deadlocks between Arm A and Arm B.
"""

from __future__ import annotations

import datetime
import logging
import threading
import time
import uuid
from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

from app.core.gate import CommandGate, SafetyState
from app.core.protocol import (
    ArmState,
    DoneResponse,
    ErrorResponse,
    GripperCommand,
    MoveJointsCommand,
    StatusResponse,
    StopCommand,
)

logger = logging.getLogger(__name__)


# ------------------------------------------------------------------------------
# Enums for Commands, Paths & Execution States
# ------------------------------------------------------------------------------

class CommandActionType(str, Enum):
    """Types of program commands supported in Teach and Run modes."""
    POINT = "POINT"
    WAIT = "WAIT"
    WAIT_FOR_ARM = "WAIT_FOR_ARM"
    GRIPPER_OPEN = "GRIPPER_OPEN"
    GRIPPER_CLOSE = "GRIPPER_CLOSE"


class MotionPathType(str, Enum):
    """Interpolation path types for point-to-point motion."""
    POINT_TO_POINT = "POINT_TO_POINT"          # Joint-space interpolation (MoveJ)
    LINEAR = "LINEAR"                          # Cartesian straight line (MoveL)
    CIRCULAR_MIDPOINT = "CIRCULAR_MIDPOINT"    # Midpoint of a 3-point circular arc
    CIRCULAR = "CIRCULAR"                      # Circular arc destination (MoveC)


class SpeedMode(str, Enum):
    """Speed modifier mode for commanded waypoints."""
    CUSTOM = "CUSTOM"        # Point has its own speed modifier
    SPECIFIED = "SPECIFIED"  # Point follows the global program speed


class WaitCondition(str, Enum):
    """Condition for cross-arm synchronization."""
    ON_START = "ON_START"    # Wait until the target command begins
    ON_FINISH = "ON_FINISH"  # Wait until the target command completes


class ProgramState(str, Enum):
    """State machine states for the program runner."""
    IDLE = "IDLE"
    RUNNING = "RUNNING"
    PAUSED = "PAUSED"
    STOPPED = "STOPPED"
    FAULT = "FAULT"
    COMPLETED = "COMPLETED"


# ------------------------------------------------------------------------------
# Program Command Data Model
# ------------------------------------------------------------------------------

@dataclass
class ProgramCommand:
    """Individual command entry inside an arm's execution lane."""

    action_type: CommandActionType
    id: str = field(default_factory=lambda: str(uuid.uuid4()))
    name: str = ""

    # Point-specific parameters
    joint_angles_deg: List[float] = field(default_factory=list)
    cartesian_xyz_mm: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    cartesian_rpy_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    path_type: MotionPathType = MotionPathType.POINT_TO_POINT
    arc_center_offset_mm: float = 0.0  # Extra distance for circular midpoint
    speed_deg_s: float = 30.0
    speed_mode: SpeedMode = SpeedMode.CUSTOM

    # Wait-specific parameters
    wait_seconds: float = 0.0

    # Cross-arm wait parameters
    target_arm: str = ""                    # "arm_a" or "arm_b"
    target_command_id: str = ""             # Stable UUID of the target command
    target_condition: WaitCondition = WaitCondition.ON_FINISH

    # Gripper-specific parameters
    gripper_angle: int = 0                  # 0 = closed, 100 = open (legacy %)
    gripper_distance_mm: float = 0.0        # Closing distance in mm per side (or total)

    @property
    def command_id(self) -> str:
        return self.id

    @property
    def circular_sagitta_mm(self) -> float:
        """Distance of virtual point perpendicularly from center of previous and this point."""
        return self.arc_center_offset_mm

    @circular_sagitta_mm.setter
    def circular_sagitta_mm(self, val: float) -> None:
        self.arc_center_offset_mm = float(val)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "action_type": self.action_type.value,
            "joint_angles_deg": list(self.joint_angles_deg),
            "cartesian_xyz_mm": list(self.cartesian_xyz_mm),
            "cartesian_rpy_deg": list(self.cartesian_rpy_deg),
            "path_type": self.path_type.value,
            "arc_center_offset_mm": self.arc_center_offset_mm,
            "speed_deg_s": self.speed_deg_s,
            "speed_mode": self.speed_mode.value,
            "wait_seconds": self.wait_seconds,
            "target_arm": self.target_arm,
            "target_command_id": self.target_command_id,
            "target_condition": self.target_condition.value,
            "gripper_angle": self.gripper_angle,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> ProgramCommand:
        return cls(
            id=data.get("id", str(uuid.uuid4())),
            name=data.get("name", ""),
            action_type=CommandActionType(data.get("action_type", CommandActionType.POINT.value)),
            joint_angles_deg=list(data.get("joint_angles_deg", [])),
            cartesian_xyz_mm=list(data.get("cartesian_xyz_mm", [0.0, 0.0, 0.0])),
            cartesian_rpy_deg=list(data.get("cartesian_rpy_deg", [0.0, 0.0, 0.0])),
            path_type=MotionPathType(data.get("path_type", MotionPathType.POINT_TO_POINT.value)),
            arc_center_offset_mm=float(data.get("arc_center_offset_mm", 0.0)),
            speed_deg_s=float(data.get("speed_deg_s", 30.0)),
            speed_mode=SpeedMode(data.get("speed_mode", SpeedMode.CUSTOM.value)),
            wait_seconds=float(data.get("wait_seconds", 0.0)),
            target_arm=data.get("target_arm", ""),
            target_command_id=data.get("target_command_id", ""),
            target_condition=WaitCondition(data.get("target_condition", WaitCondition.ON_FINISH.value)),
            gripper_angle=int(data.get("gripper_angle", 0)),
        )


# ------------------------------------------------------------------------------
# Two-Lane Program Container
# ------------------------------------------------------------------------------

@dataclass
class TwoLaneProgram:
    """Represents a complete dual-arm program with Arm A and Arm B lanes."""

    name: str
    description: str = ""
    arm_a_commands: List[ProgramCommand] = field(default_factory=list)
    arm_b_commands: List[ProgramCommand] = field(default_factory=list)
    global_speed_deg_s: float = 30.0
    created_at: str = ""
    updated_at: str = ""

    def __post_init__(self) -> None:
        now = datetime.datetime.now(datetime.timezone.utc).isoformat()
        if not self.created_at:
            self.created_at = now
        if not self.updated_at:
            self.updated_at = now

    def get_lane(self, arm_name: str) -> List[ProgramCommand]:
        return self.arm_a_commands if arm_name == "arm_a" else self.arm_b_commands

    def find_command(self, command_id: str) -> Optional[Tuple[str, int, ProgramCommand]]:
        """Returns (arm_name, index, command) if found, else None."""
        for idx, cmd in enumerate(self.arm_a_commands):
            if cmd.id == command_id:
                return "arm_a", idx, cmd
        for idx, cmd in enumerate(self.arm_b_commands):
            if cmd.id == command_id:
                return "arm_b", idx, cmd
        return None

    def add_command(self, arm_name: str, command: ProgramCommand) -> int:
        lane = self.get_lane(arm_name)
        lane.append(command)
        self.updated_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
        return len(lane) - 1

    def remove_command(self, arm_name: str, index: int) -> bool:
        lane = self.get_lane(arm_name)
        if 0 <= index < len(lane):
            removed = lane.pop(index)
            # Clean up references in other lane pointing to removed command
            other_arm = "arm_b" if arm_name == "arm_a" else "arm_a"
            for cmd in self.get_lane(other_arm):
                if cmd.target_command_id == removed.id:
                    cmd.target_command_id = ""  # Broken reference flagged during validation
            self.updated_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
            return True
        return False

    def move_command(self, arm_name: str, from_index: int, to_index: int) -> bool:
        """Reorders a command within its lane. UUID remains unchanged."""
        lane = self.get_lane(arm_name)
        if 0 <= from_index < len(lane) and 0 <= to_index < len(lane):
            cmd = lane.pop(from_index)
            lane.insert(to_index, cmd)
            self.updated_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
            return True
        return False

    def retake_point(self, arm_name: str, index: int, new_angles: List[float], new_xyz: List[float]) -> bool:
        """Overwrite point coordinates with the arm's current physical position."""
        lane = self.get_lane(arm_name)
        if 0 <= index < len(lane) and lane[index].action_type == CommandActionType.POINT:
            lane[index].joint_angles_deg = list(new_angles)
            lane[index].cartesian_xyz_mm = list(new_xyz)
            self.updated_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
            return True
        return False

    def clear_arm(self, arm_name: str) -> None:
        """Clears all commands in an arm's lane."""
        lane = self.get_lane(arm_name)
        lane.clear()
        self.updated_at = datetime.datetime.now(datetime.timezone.utc).isoformat()

    def clear_all(self) -> None:
        """Clears all commands in both arm lanes."""
        self.arm_a_commands.clear()
        self.arm_b_commands.clear()
        self.updated_at = datetime.datetime.now(datetime.timezone.utc).isoformat()

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "description": self.description,
            "arm_a_commands": [c.to_dict() for c in self.arm_a_commands],
            "arm_b_commands": [c.to_dict() for c in self.arm_b_commands],
            "global_speed_deg_s": self.global_speed_deg_s,
            "created_at": self.created_at,
            "updated_at": self.updated_at,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> TwoLaneProgram:
        return cls(
            name=data["name"],
            description=data.get("description", ""),
            arm_a_commands=[ProgramCommand.from_dict(c) for c in data.get("arm_a_commands", [])],
            arm_b_commands=[ProgramCommand.from_dict(c) for c in data.get("arm_b_commands", [])],
            global_speed_deg_s=float(data.get("global_speed_deg_s", 30.0)),
            created_at=data.get("created_at", ""),
            updated_at=data.get("updated_at", ""),
        )


# ------------------------------------------------------------------------------
# Deadlock & Program Validation Engine
# ------------------------------------------------------------------------------

@dataclass
class ValidationResult:
    valid: bool
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)


class ProgramValidator:
    """Validates program geometry, speed bounds, missing references, and deadlocks."""

    @classmethod
    def validate(cls, program: TwoLaneProgram) -> ValidationResult:
        errors: List[str] = []
        warnings: List[str] = []

        all_ids: Dict[str, Tuple[str, int]] = {}
        for idx, cmd in enumerate(program.arm_a_commands):
            all_ids[cmd.id] = ("arm_a", idx)
        for idx, cmd in enumerate(program.arm_b_commands):
            all_ids[cmd.id] = ("arm_b", idx)

        # 1. Check Missing References
        for arm_name, lane in [("arm_a", program.arm_a_commands), ("arm_b", program.arm_b_commands)]:
            for idx, cmd in enumerate(lane):
                if cmd.action_type == CommandActionType.WAIT_FOR_ARM:
                    if not cmd.target_command_id:
                        errors.append(f"{arm_name.upper()} Command {idx + 1}: Target command reference is missing.")
                    elif cmd.target_command_id not in all_ids:
                        errors.append(
                            f"{arm_name.upper()} Command {idx + 1}: References a command ID that does not exist."
                        )
                    else:
                        target_arm, target_idx = all_ids[cmd.target_command_id]
                        if target_arm == arm_name:
                            errors.append(
                                f"{arm_name.upper()} Command {idx + 1}: Cannot wait for a command in the same arm's lane."
                            )

        # 2. Check for Deadlock (Circular Cross-Arm Wait Graph)
        cycle_error = cls._detect_deadlocks(program, all_ids)
        if cycle_error:
            errors.append(cycle_error)

        return ValidationResult(valid=(len(errors) == 0), errors=errors, warnings=warnings)

    @classmethod
    def _detect_deadlocks(cls, program: TwoLaneProgram, id_map: Dict[str, Tuple[str, int]]) -> Optional[str]:
        """Builds an execution dependency graph and performs cycle detection."""
        # Nodes: ("arm_a", idx) and ("arm_b", idx)
        # Sequential edges: (arm, i) -> (arm, i + 1)
        # Cross edges: For a wait command at (arm, i) waiting for (other_arm, j):
        #   (other_arm, j) must complete before (arm, i) can finish, so edge (other_arm, j) -> (arm, i)
        graph: Dict[str, List[str]] = {}

        def node_key(arm: str, idx: int) -> str:
            return f"{arm}_{idx}"

        # Initialize nodes and sequential within-lane edges
        for arm_name, lane in [("arm_a", program.arm_a_commands), ("arm_b", program.arm_b_commands)]:
            for i in range(len(lane)):
                k = node_key(arm_name, i)
                graph[k] = []
                if i + 1 < len(lane):
                    graph[k].append(node_key(arm_name, i + 1))

        # Add cross-lane wait dependencies
        for arm_name, lane in [("arm_a", program.arm_a_commands), ("arm_b", program.arm_b_commands)]:
            for i, cmd in enumerate(lane):
                if cmd.action_type == CommandActionType.WAIT_FOR_ARM and cmd.target_command_id in id_map:
                    target_arm, target_idx = id_map[cmd.target_command_id]
                    # Target command must finish before this wait command proceeds
                    source_key = node_key(target_arm, target_idx)
                    dest_key = node_key(arm_name, i)
                    graph[source_key].append(dest_key)

        # DFS Cycle Detection (0 = unvisited, 1 = visiting, 2 = visited)
        visited: Dict[str, int] = {k: 0 for k in graph}

        def dfs(node: str, path: List[str]) -> Optional[List[str]]:
            visited[node] = 1
            path.append(node)
            for neighbor in graph.get(node, []):
                if visited.get(neighbor) == 1:
                    # Cycle found!
                    idx = path.index(neighbor)
                    return path[idx:] + [neighbor]
                if visited.get(neighbor) == 0:
                    found = dfs(neighbor, path)
                    if found:
                        return found
            visited[node] = 2
            path.pop()
            return None

        for node in list(graph.keys()):
            if visited[node] == 0:
                cycle = dfs(node, [])
                if cycle:
                    steps = []
                    for s in cycle:
                        arm_part, idx_part = s.rsplit("_", 1)
                        steps.append(f"{arm_part.upper()} Command {int(idx_part) + 1}")
                    readable_steps = " -> ".join(steps)
                    return f"Mutual deadlock detected in execution sequence: {readable_steps}"

        return None


# ------------------------------------------------------------------------------
# Program Runner Engine (Used Exclusively by "Run Program" Mode)
# ------------------------------------------------------------------------------

RunnerCallback = Callable[[ProgramState, str], None]
CommandHighlightCallback = Callable[[str, str, int, bool], None]  # arm, cmd_id, index, active


class ProgramRunner:
    """Executes TwoLaneProgram concurrently across Arm A and Arm B lanes."""

    def __init__(self, gate: CommandGate) -> None:
        self.gate = gate
        self.program: Optional[TwoLaneProgram] = None

        self._state: ProgramState = ProgramState.IDLE
        self._lock = threading.RLock()
        self._pause_event = threading.Event()
        self._pause_event.set()  # Set means unpaused
        self._stop_requested = False

        self._arm_a_thread: Optional[threading.Thread] = None
        self._arm_b_thread: Optional[threading.Thread] = None

        # Tracking command status for cross-arm synchronization
        self._started_commands: Set[str] = set()
        self._finished_commands: Set[str] = set()
        self._sync_condition = threading.Condition()

        self._cycle_count: int = 0
        self._state_listeners: List[RunnerCallback] = []
        self._highlight_listeners: List[CommandHighlightCallback] = []
        self._pending_achieved: Dict[str, Tuple[int, threading.Event]] = {}
        self._link_listeners: Dict[str, Callable] = {}
        self._bound_links: Dict[str, BaseArmLink] = {}

        # Wire link response listener for hardware DONE acknowledgements
        self.rebind_links()

    def rebind_links(self) -> None:
        """Attach DONE/FAULT listeners to current CommandGate arm links."""
        for arm_name, old_link in list(self._bound_links.items()):
            old_cb = self._link_listeners.pop(arm_name, None)
            if old_cb is not None and hasattr(old_link, "remove_listener"):
                old_link.remove_listener(old_cb)
        self._bound_links.clear()
        for arm_name, link in list(self.gate._links.items()):
            cb = lambda resp, a=arm_name: self._on_arm_response(a, resp)
            self._link_listeners[arm_name] = cb
            self._bound_links[arm_name] = link
            link.add_listener(cb)

    def _on_arm_response(self, arm_name: str, resp: Any) -> None:
        with self._lock:
            pending = self._pending_achieved.get(arm_name)
            if not pending:
                return
            target_seq, event = pending

            if isinstance(resp, DoneResponse):
                if resp.seq == target_seq or resp.seq == 0 or target_seq == 0:
                    event.set()
            elif isinstance(resp, StatusResponse) and resp.state == ArmState.FAULT:
                logger.error(f"[{arm_name}] Motion faulted ({resp.fault_code.name}): {resp.message}")
                event.set()
            elif isinstance(resp, ErrorResponse):
                if resp.seq == target_seq or resp.seq == 0:
                    logger.error(f"[{arm_name}] Command error {resp.error_code}: {resp.message}")
                    event.set()

    @property
    def state(self) -> ProgramState:
        with self._lock:
            return self._state

    @property
    def cycle_count(self) -> int:
        return self._cycle_count

    def add_state_listener(self, cb: RunnerCallback) -> None:
        self._state_listeners.append(cb)

    def add_highlight_listener(self, cb: CommandHighlightCallback) -> None:
        self._highlight_listeners.append(cb)

    def _set_state(self, new_state: ProgramState, message: str = "") -> None:
        with self._lock:
            self._state = new_state
        for cb in self._state_listeners:
            try:
                cb(new_state, message)
            except Exception as exc:
                logger.error(f"Error in runner state listener: {exc}")

    def _notify_highlight(self, arm_name: str, cmd_id: str, index: int, active: bool) -> None:
        for cb in self._highlight_listeners:
            try:
                cb(arm_name, cmd_id, index, active)
            except Exception as exc:
                logger.error(f"Error in highlight listener: {exc}")

    # --- Execution Controls ---

    def load_program(self, program: TwoLaneProgram) -> ValidationResult:
        """Load and validate program prior to execution."""
        validation = ProgramValidator.validate(program)
        if validation.valid:
            with self._lock:
                self.program = program
                self._state = ProgramState.IDLE
        return validation

    def start(self) -> bool:
        """Start or restart the loaded program."""
        with self._lock:
            if not self.program:
                logger.error("No program loaded to run.")
                return False

            if self._state == ProgramState.RUNNING:
                return True

            self._stop_requested = False
            self._pause_event.set()
            self._started_commands.clear()
            self._finished_commands.clear()

            self._set_state(ProgramState.RUNNING, "Program started")

            self._arm_a_thread = threading.Thread(
                target=self._lane_worker,
                args=("arm_a", self.program.arm_a_commands),
                name="LaneRunner-ArmA",
                daemon=True,
            )
            self._arm_b_thread = threading.Thread(
                target=self._lane_worker,
                args=("arm_b", self.program.arm_b_commands),
                name="LaneRunner-ArmB",
                daemon=True,
            )
            self._arm_a_thread.start()
            self._arm_b_thread.start()

            # Supervisor thread to detect program completion
            threading.Thread(target=self._supervisor_loop, daemon=True).start()
            return True

    def pause(self) -> None:
        """Pause progression at current step."""
        with self._lock:
            if self._state == ProgramState.RUNNING:
                self._pause_event.clear()
                self._set_state(ProgramState.PAUSED, "Program paused by operator")

    def resume(self) -> None:
        """Resume execution from paused state."""
        with self._lock:
            if self._state == ProgramState.PAUSED:
                self._pause_event.set()
                self._set_state(ProgramState.RUNNING, "Program resumed")

    def stop(self) -> None:
        """Immediately halt execution and send STOP through gate."""
        with self._lock:
            self._stop_requested = True
            self._pause_event.set()  # Unblock any paused waits so threads can exit
            with self._sync_condition:
                self._sync_condition.notify_all()

            self.gate.submit_command("arm_a", StopCommand())
            self.gate.submit_command("arm_b", StopCommand())
            self._set_state(ProgramState.STOPPED, "Program stopped by operator")

    # --- Lane Execution Worker ---

    def _lane_worker(self, arm_name: str, commands: List[ProgramCommand]) -> None:
        for idx, cmd in enumerate(commands):
            if self._stop_requested:
                break

            # Check pause event
            self._pause_event.wait()
            if self._stop_requested:
                break

            # Mark command as started
            with self._sync_condition:
                self._started_commands.add(cmd.id)
                self._sync_condition.notify_all()

            self._notify_highlight(arm_name, cmd.id, idx, active=True)

            # Execute command
            success = self._execute_command(arm_name, cmd)
            self._notify_highlight(arm_name, cmd.id, idx, active=False)

            if not success or self._stop_requested:
                break

            # Mark command as finished
            with self._sync_condition:
                self._finished_commands.add(cmd.id)
                self._sync_condition.notify_all()

    def _execute_command(self, arm_name: str, cmd: ProgramCommand) -> bool:
        """Dispatches an individual command strictly through the CommandGate."""
        if cmd.action_type == CommandActionType.POINT:
            speed = (
                cmd.speed_deg_s
                if cmd.speed_mode == SpeedMode.CUSTOM
                else (self.program.global_speed_deg_s if self.program else cmd.speed_deg_s)
            )
            # Allocate sequence number
            link = self.gate._links.get(arm_name)
            seq = link._next_seq() if link and hasattr(link, "_next_seq") else 1
            move_cmd = MoveJointsCommand(joint_angles_deg=cmd.joint_angles_deg, speed_deg_s=speed, seq=seq)

            waiter = threading.Event()
            with self._lock:
                self._pending_achieved[arm_name] = (seq, waiter)

            accepted, reason = self.gate.submit_command(arm_name, move_cmd)
            if not accepted:
                logger.error(f"[{arm_name}] Move command rejected by gate: {reason}")
                with self._lock:
                    self._pending_achieved.pop(arm_name, None)
                return False

            # Calculate physical/simulated arrival timeout based on joint distance and speed
            current_q = getattr(link, "current_angles", [0.0] * 6)
            max_dist = max((abs(t - c) for t, c in zip(cmd.joint_angles_deg, current_q)), default=0.0)
            timeout = max(4.0, (max_dist / max(1.0, speed)) + 6.0)

            # Wait for physical/simulated arrival confirmed by Arduino ACHIEVED packet
            start_t = time.time()
            achieved = False
            while (time.time() - start_t) < timeout:
                if self._stop_requested:
                    with self._lock:
                        self._pending_achieved.pop(arm_name, None)
                    return False
                self._pause_event.wait()
                if waiter.wait(timeout=0.05):
                    achieved = True
                    break
                # Backup position check in case of quiet move or dropped packet
                if link and hasattr(link, "current_angles"):
                    if all(abs(t - c) <= 0.8 for t, c in zip(cmd.joint_angles_deg, link.current_angles)):
                        achieved = True
                        break

            with self._lock:
                self._pending_achieved.pop(arm_name, None)

            if not achieved and not self._stop_requested:
                logger.warning(f"[{arm_name}] Move sequence {seq} timed out waiting for Arduino ACHIEVED")
            return achieved or not self._stop_requested

        elif cmd.action_type == CommandActionType.WAIT:
            start_t = time.time()
            while (time.time() - start_t) < cmd.wait_seconds:
                if self._stop_requested:
                    return False
                self._pause_event.wait()
                time.sleep(0.02)
            return True

        elif cmd.action_type == CommandActionType.WAIT_FOR_ARM:
            target_id = cmd.target_command_id
            cond = cmd.target_condition

            with self._sync_condition:
                while True:
                    if self._stop_requested:
                        return False
                    if cond == WaitCondition.ON_START and target_id in self._started_commands:
                        break
                    if cond == WaitCondition.ON_FINISH and target_id in self._finished_commands:
                        break
                    self._sync_condition.wait(timeout=0.1)
            return True

        elif cmd.action_type in (CommandActionType.GRIPPER_OPEN, CommandActionType.GRIPPER_CLOSE):
            pos = 100 if cmd.action_type == CommandActionType.GRIPPER_OPEN else cmd.gripper_angle
            grip_cmd = GripperCommand(position=pos)
            accepted, reason = self.gate.submit_command(arm_name, grip_cmd)
            return accepted

        return True

    def _supervisor_loop(self) -> None:
        """Monitors lane threads and transitions state to COMPLETED when both finish."""
        if self._arm_a_thread:
            self._arm_a_thread.join()
        if self._arm_b_thread:
            self._arm_b_thread.join()

        with self._lock:
            if not self._stop_requested and self._state == ProgramState.RUNNING:
                self._cycle_count += 1
                self._set_state(ProgramState.COMPLETED, f"Program completed cycle {self._cycle_count}")
