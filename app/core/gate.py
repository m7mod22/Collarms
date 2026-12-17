"""Single Command Gate for Dual Robotic Arm System.

Architectural Rules:
- The SINGLE chokepoint for all motion. No UI, runner, or safety node talks to serial directly.
- Evaluates /safety_state (SAFE / SLOW / STOP) on every command:
    SAFE: Passes motion through at commanded speed.
    SLOW: Automatically scales velocity down by slow_speed_scale.
    STOP: Blocks motion, rejects commands, and commands immediate deceleration hold.
- Persistent Emergency Stop (E-Stop) lock.
- Quad-Terminal stream routing for Protocol, Encoder, Temp/Power, and System/Safety channels.
- Interactive terminal command parsing (JOG, MOVE, HOME, GRIPPER, STOP, ESTOP, RESET).
- Collision-checked sequential homing orchestrator.
- ZERO Qt / PySide6 imports. Pure backend logic.
"""

from __future__ import annotations

import collections
import dataclasses
import logging
import math
import threading
import time
from enum import Enum
from typing import Callable, Deque, Dict, List, Optional, Tuple, Union

from app.core.arm_link import BaseArmLink
from app.core.protocol import (
    AchievedResponse,
    AckResponse,
    ArmState,
    ClearFaultCommand,
    CommandType,
    EnvironmentResponse,
    FaultResponse,
    GripperCommand,
    HomeCommand,
    JogCommand,
    MoveJointsCommand,
    PingCommand,
    PositionResponse,
    ResponseType,
    SetSpeedCommand,
    StatusResponse,
    StopCommand,
    encode_command,
)

logger = logging.getLogger(__name__)


class SafetyState(str, Enum):
    """Safety state determined by MoveIt2 collision checks and sensor bounds."""
    SAFE = "SAFE"
    CLOSE = "CLOSE"
    DANGER = "DANGER"
    SLOW = "SLOW"
    STOP = "STOP"


class StreamChannel(str, Enum):
    """Terminal output channels for the Quad-Terminal display."""
    PROTOCOL = "PROTOCOL"          # Terminal 1: Raw Serial TX/RX & ASCII frames
    ENCODER = "ENCODER"            # Terminal 2: AS5600 encoder streams and joint angles
    TEMPERATURE_POWER = "TEMP_PWR" # Terminal 3: Motor currents, temperatures, and power
    SYSTEM_SAFETY = "SYSTEM_SAFETY"# Terminal 4: Gate changes, E-Stop alerts, collisions


from dataclasses import dataclass, field


@dataclass
class TerminalMessage:
    channel: StreamChannel
    tag: str
    text: str
    arm_name: Optional[str]
    timestamp: float


GateListener = Callable[[SafetyState, bool, float], None]
StreamSubscriber = Callable[[str, str], None]  # (tag: str, text: str)


class TerminalStreamRouter:
    """Thread-safe Quad-Terminal stream multiplexer with backlog ring buffers."""

    def __init__(self, max_history: int = 500) -> None:
        self.max_history = max_history
        self._lock = threading.RLock()
        self._buffers: Dict[StreamChannel, Deque[TerminalMessage]] = {
            ch: collections.deque(maxlen=max_history) for ch in StreamChannel
        }
        # Channel subscribers: channel -> list of callbacks. None channel means subscribe to all.
        self._subscribers: Dict[Optional[StreamChannel], List[StreamSubscriber]] = {
            ch: [] for ch in StreamChannel
        }
        self._subscribers[None] = []

    def subscribe(self, channel: Optional[StreamChannel], callback: StreamSubscriber) -> None:
        """Subscribes callback to a specific channel or all channels (channel=None)."""
        with self._lock:
            if callback not in self._subscribers[channel]:
                self._subscribers[channel].append(callback)

    def unsubscribe(self, channel: Optional[StreamChannel], callback: StreamSubscriber) -> None:
        with self._lock:
            if callback in self._subscribers[channel]:
                self._subscribers[channel].remove(callback)

    def route(
        self,
        channel: StreamChannel,
        tag: str,
        text: str,
        arm_name: Optional[str] = None,
    ) -> None:
        """Pushes a message to a stream channel and dispatches to subscribers."""
        msg = TerminalMessage(
            channel=channel,
            tag=tag,
            text=text,
            arm_name=arm_name,
            timestamp=time.time(),
        )
        with self._lock:
            self._buffers[channel].append(msg)
            # Callbacks for specific channel
            callbacks = list(self._subscribers[channel]) + list(self._subscribers[None])

        for cb in callbacks:
            try:
                cb(tag, text)
            except Exception as exc:
                logger.error(f"Error in stream subscriber: {exc}")

    def get_history(self, channel: StreamChannel) -> List[TerminalMessage]:
        """Returns buffered messages for a channel in chronological order."""
        with self._lock:
            return list(self._buffers[channel])


def parse_terminal_command(command_str: str) -> Optional[Tuple[Optional[str], CommandType]]:
    """Parses raw text command from terminal into (target_arm, CommandType).

    If command applies globally (e.g. STOP), target_arm may be None.
    Supported command syntax:
      - JOG <arm> <joint_id> <velocity_deg_s>
      - MOVE <arm> <j1> <j2> <j3> <j4> <j5> <j6> [speed_deg_s]
      - HOME <arm> [joint_id=0]
      - GRIPPER <arm> <position_0_to_100>
      - STOP [arm]
      - CLEAR_FAULT <arm>
      - PING <arm>
    """
    tokens = command_str.strip().split()
    if not tokens:
        return None

    cmd_verb = tokens[0].upper()

    if cmd_verb == "JOG":
        if len(tokens) < 4:
            raise ValueError("Usage: JOG <arm> <joint_id> <velocity_deg_s>")
        arm = tokens[1].lower()
        joint_id = int(tokens[2])
        vel = float(tokens[3])
        return arm, JogCommand(joint_id=joint_id, velocity_deg_s=vel)

    if cmd_verb == "MOVE":
        if len(tokens) < 8:
            raise ValueError("Usage: MOVE <arm> <j1> <j2> <j3> <j4> <j5> <j6> [speed]")
        arm = tokens[1].lower()
        angles = [float(t) for t in tokens[2:8]]
        speed = float(tokens[8]) if len(tokens) > 8 else 30.0
        return arm, MoveJointsCommand(joint_angles_deg=angles, speed_deg_s=speed)

    if cmd_verb == "HOME":
        if len(tokens) < 2:
            raise ValueError("Usage: HOME <arm> [joint_id]")
        arm = tokens[1].lower()
        joint_id = int(tokens[2]) if len(tokens) > 2 else 0
        return arm, HomeCommand(joint_id=joint_id)

    if cmd_verb == "GRIPPER":
        if len(tokens) < 3:
            raise ValueError("Usage: GRIPPER <arm> <position_0_100>")
        arm = tokens[1].lower()
        pos = int(tokens[2])
        return arm, GripperCommand(position=pos)

    if cmd_verb == "STOP":
        arm = tokens[1].lower() if len(tokens) > 1 else None
        return arm, StopCommand()

    if cmd_verb in ("CLEAR_FAULT", "CLEARFAULT"):
        if len(tokens) < 2:
            raise ValueError("Usage: CLEAR_FAULT <arm>")
        arm = tokens[1].lower()
        return arm, ClearFaultCommand()

    if cmd_verb == "PING":
        arm = tokens[1].lower() if len(tokens) > 1 else None
        return arm, PingCommand()

    raise ValueError(f"Unrecognized command verb: {cmd_verb}")


class CommandGate:
    """Central arbiter for hardware motion commands across both robotic arms."""

    def __init__(
        self,
        arm_links: Dict[str, BaseArmLink],
        slow_speed_scale: float = 0.6,
        close_speed_scale: float = 0.6,
        danger_speed_scale: float = 0.8,
    ) -> None:
        self._links = arm_links
        self._slow_speed_scale = max(0.05, min(1.0, slow_speed_scale))
        self._close_speed_scale = max(0.05, min(1.0, close_speed_scale))
        self._danger_speed_scale = max(0.05, min(1.0, danger_speed_scale))

        self._safety_state: SafetyState = SafetyState.SAFE
        self._estop_active: bool = False
        self._collision_recovery_active: bool = False
        self._min_distance_mm: float = 999.0
        self._predictive_guard_enabled: bool = True
        self._expert_mode_enabled: bool = False
        self._expert_live_drag: bool = False
        self._expert_skip_danger_confirm: bool = False
        self._expert_suppress_warnings: bool = False
        self._collision_predictor = None
        self._pair_collision_predictor = None

        self._lock = threading.RLock()
        self._listeners: List[GateListener] = []
        self.router = TerminalStreamRouter()
        # Collaboration Modes (e.g. "symmetric": follower_arm -> {mode: leader_arm})
        self._collaboration_modes: Dict[str, Dict[str, str]] = {arm: {} for arm in arm_links}
        self._commanded_targets: Dict[str, List[float]] = {
            arm: list(getattr(link, "current_angles", [0.0] * 6))[:6]
            for arm, link in arm_links.items()
        }
        self._arm_moving: Dict[str, bool] = {arm: False for arm in arm_links}

        for arm_name, link in self._links.items():
            self._attach_link_listener(arm_name, link)

    def _attach_link_listener(self, arm_name: str, link: BaseArmLink) -> None:
        def on_response(resp: ResponseType) -> None:
            if isinstance(resp, AckResponse):
                self.router.route(
                    StreamChannel.PROTOCOL,
                    "[ACK]",
                    f"[{arm_name}] ACK {resp.seq or ''}".strip(),
                    arm_name=arm_name,
                )
            elif isinstance(resp, AchievedResponse):
                with self._lock:
                    self._arm_moving[arm_name] = False
                self.router.route(
                    StreamChannel.PROTOCOL,
                    "[ACHIEVED]",
                    f"[{arm_name}] ACHIEVED {resp.seq}",
                    arm_name=arm_name,
                )
            elif isinstance(resp, FaultResponse):
                with self._lock:
                    self._arm_moving[arm_name] = False
                self.router.route(
                    StreamChannel.PROTOCOL,
                    "[FAULT]",
                    f"[{arm_name}] FAULT {resp.seq} J{resp.joint or '?'} {resp.reason}",
                    arm_name=arm_name,
                )
            elif isinstance(resp, PositionResponse):
                enc_vals = []
                for idx in range(min(6, len(resp.stepper_angles_deg))):
                    ev = resp.encoder_angles_deg[idx] if idx < len(resp.encoder_angles_deg) else None
                    enc_vals.append(float(ev) if ev is not None else float(resp.stepper_angles_deg[idx]))
                if enc_vals:
                    with self._lock:
                        if not self._arm_moving.get(arm_name, False):
                            self._commanded_targets[arm_name] = list(enc_vals[:6])
                enc_str = " ".join(
                    f"{resp.encoder_angles_deg[i]:.1f}"
                    if (i < len(resp.encoder_angles_deg) and resp.encoder_angles_deg[i] is not None)
                    else "x"
                    for i in range(6)
                )
                self.router.route(
                    StreamChannel.ENCODER,
                    "[ENC]",
                    f"[{arm_name}] {enc_str}",
                    arm_name=arm_name,
                )
            elif isinstance(resp, EnvironmentResponse):
                temp_str = " ".join(f"{t:.1f}C" if t is not None else "x" for t in resp.temperatures_c)
                curr_str = " ".join(f"{int(c)}mA" if c is not None else "x" for c in resp.currents_ma)
                self.router.route(
                    StreamChannel.TEMPERATURE_POWER,
                    "[TEMP]",
                    f"[{arm_name}] {temp_str}",
                    arm_name=arm_name,
                )
                self.router.route(
                    StreamChannel.TEMPERATURE_POWER,
                    "[PWR]",
                    f"[{arm_name}] {curr_str}",
                    arm_name=arm_name,
                )
            elif isinstance(resp, StatusResponse):
                with self._lock:
                    if resp.state in (ArmState.IDLE, ArmState.STOPPED, ArmState.FAULT):
                        self._arm_moving[arm_name] = False
                self.router.route(
                    StreamChannel.SYSTEM_SAFETY,
                    "[STATUS]",
                    f"[{arm_name}] {resp.state.value} {resp.message}",
                    arm_name=arm_name,
                )
        link.add_listener(on_response)

    def add_listener(self, listener: GateListener) -> None:
        """Register callback for gate state changes: (safety_state, estop_active, min_distance_mm)."""
        if listener not in self._listeners:
            self._listeners.append(listener)

    def remove_listener(self, listener: GateListener) -> None:
        """Unregister a previously registered gate state listener."""
        if listener in self._listeners:
            self._listeners.remove(listener)

    def _notify(self) -> None:
        for listener in list(self._listeners):
            try:
                listener(self._safety_state, self._estop_active, self._min_distance_mm)
            except Exception as exc:
                logger.error(f"Error in gate listener: {exc}")

    @property
    def safety_state(self) -> SafetyState:
        with self._lock:
            return self._safety_state

    @property
    def is_estop_active(self) -> bool:
        with self._lock:
            return self._estop_active

    @property
    def min_distance_mm(self) -> float:
        with self._lock:
            return self._min_distance_mm

    # --------------------------------------------------------------------------
    # Safety State & E-Stop Controls
    # --------------------------------------------------------------------------

    @property
    def is_expert_mode_enabled(self) -> bool:
        with self._lock:
            return self._expert_mode_enabled

    @property
    def is_expert_live_drag_enabled(self) -> bool:
        with self._lock:
            return self._expert_mode_enabled and self._expert_live_drag

    @property
    def is_expert_skip_danger_confirm_enabled(self) -> bool:
        with self._lock:
            return self._expert_mode_enabled and self._expert_skip_danger_confirm

    @property
    def is_expert_suppress_warnings_enabled(self) -> bool:
        with self._lock:
            return self._expert_mode_enabled and self._expert_suppress_warnings

    def set_expert_mode(self, enabled: bool) -> None:
        """Enable or disable Expert Mode master switch and all sub-capabilities."""
        val = bool(enabled)
        with self._lock:
            self._expert_mode_enabled = val
            self._expert_live_drag = val
            self._expert_skip_danger_confirm = val
            self._expert_suppress_warnings = val
            state_str = "ENABLED" if val else "DISABLED"
            self.router.route(
                StreamChannel.SYSTEM_SAFETY,
                "[GATE]",
                f"Expert Mode {state_str}.",
            )
        self._notify()

    def set_expert_capability(self, capability: str, enabled: bool) -> None:
        """Enable or disable an individual Expert Mode capability."""
        val = bool(enabled)
        with self._lock:
            if capability == "live_drag":
                self._expert_live_drag = val
            elif capability == "skip_danger_confirm":
                self._expert_skip_danger_confirm = val
            elif capability == "suppress_warnings":
                self._expert_suppress_warnings = val
            else:
                raise ValueError(f"Unknown expert capability: {capability}")

            self._expert_mode_enabled = (
                self._expert_live_drag
                or self._expert_skip_danger_confirm
                or self._expert_suppress_warnings
            )
            state_str = "ENABLED" if val else "DISABLED"
            self.router.route(
                StreamChannel.SYSTEM_SAFETY,
                "[GATE]",
                f"Expert capability '{capability}' {state_str}.",
            )
        self._notify()

    @property
    def is_predictive_guard_enabled(self) -> bool:
        with self._lock:
            return self._predictive_guard_enabled

    def set_predictive_guard(self, enabled: bool) -> None:
        """Enable or disable predictive pre-motion collision checking."""
        with self._lock:
            self._predictive_guard_enabled = bool(enabled)
            state_str = "ENABLED" if self._predictive_guard_enabled else "DISABLED"
            self.router.route(
                StreamChannel.SYSTEM_SAFETY,
                "[GATE]",
                f"Predictive Collision Guard {state_str}.",
            )
        self._notify()

    def set_collision_predictor(self, predictor) -> None:
        """Register callable(arm_name, target_joints_deg) -> (SafetyState, min_dist_mm)."""
        with self._lock:
            self._collision_predictor = predictor
            self._pair_collision_predictor = None

    def set_pair_collision_predictor(self, predictor) -> None:
        """Register callable(q_a_deg, q_b_deg) -> (SafetyState, min_dist_mm)."""
        with self._lock:
            self._pair_collision_predictor = predictor

    def set_safety_state(self, state: SafetyState, min_distance_mm: float) -> None:
        """Update safety state from collision monitor or ROS client."""
        with self._lock:
            old_state = self._safety_state
            self._min_distance_mm = min_distance_mm

            if state == SafetyState.SAFE:
                self._collision_recovery_active = False
                self._safety_state = SafetyState.SAFE
            elif state == SafetyState.STOP and self._collision_recovery_active:
                # Stay in SLOW recovery until arms separate to SAFE so operator can jog apart
                self._safety_state = SafetyState.SLOW
            else:
                self._safety_state = state

            if old_state != self._safety_state:
                self.router.route(
                    StreamChannel.SYSTEM_SAFETY,
                    "[SAFETY]",
                    f"Safety state: {self._safety_state.value} (Min dist: {min_distance_mm:.1f}mm)",
                )

            # Apply real-time speed scaling to all links (affects in-flight moves & held jogs)
            if self._safety_state == SafetyState.CLOSE:
                active_scale = self._close_speed_scale
            elif self._safety_state == SafetyState.DANGER:
                active_scale = self._danger_speed_scale
            elif self._safety_state == SafetyState.SLOW:
                active_scale = self._slow_speed_scale
            else:
                active_scale = 1.0

            for link in self._links.values():
                if hasattr(link, "speed_scale"):
                    link.speed_scale = active_scale

            # If transitioning to STOP, engage E-Stop and command immediate deceleration hold on all arms
            if self._safety_state == SafetyState.STOP and old_state != SafetyState.STOP:
                self._estop_active = True
                logger.warning(
                    f"[CommandGate] Safety state changed to STOP (min dist: {min_distance_mm:.1f}mm). E-Stop engaged & halting arms."
                )
                self._broadcast_stop()

        self._notify()

    def trigger_estop(self, reason: str = "Operator E-Stop") -> None:
        """Activate Emergency Stop: immediately halts all arms and locks gate."""
        with self._lock:
            self._estop_active = True
            logger.critical(f"[CommandGate] EMERGENCY STOP ACTIVATED: {reason}")
            self.router.route(
                StreamChannel.SYSTEM_SAFETY,
                "[ESTOP]",
                f"EMERGENCY STOP TRIGGERED: {reason}",
            )
            self._broadcast_stop()

        self._notify()

    def clear_estop(self) -> None:
        """Clear Emergency Stop: operator deliberate recovery action."""
        with self._lock:
            self._estop_active = False
            if self._safety_state == SafetyState.STOP:
                self._safety_state = SafetyState.SLOW
                self._collision_recovery_active = True
            logger.info("[CommandGate] Emergency Stop cleared by operator.")
            self.router.route(
                StreamChannel.SYSTEM_SAFETY,
                "[GATE]",
                "Emergency Stop CLEARED by operator. Gate unlocked.",
            )
            # Clear fault on both arms
            for arm_name, link in self._links.items():
                if link.is_connected:
                    link.send(ClearFaultCommand())

        self._notify()

    def _broadcast_stop(self) -> None:
        """Internal helper to send STOP to all connected arm links."""
        for arm_name, link in self._links.items():
            if link.is_connected:
                link.send(StopCommand())
                self.router.route(
                    StreamChannel.PROTOCOL,
                    "[STOP]",
                    f"STOP dispatched to {arm_name}",
                    arm_name=arm_name,
                )

    # --------------------------------------------------------------------------
    # Command Dispatch Chokepoint
    # --------------------------------------------------------------------------

    def check_move_viability(
        self,
        arm_name: str,
        command: CommandType,
        _is_mirror: bool = False,
        require_connected: bool = True,
    ) -> Tuple[bool, Optional[SafetyState], float, str]:
        """Evaluates whether a command is viable before dispatching it to hardware.

        Checks arm existence/connection, E-Stop, active collision STOP, joint bounds,
        predictive collision clearance (MoveJointsCommand, HomeCommand, JogCommand),
        and mirrored symmetric follower viability.

        Returns (viable, predicted_state, predicted_distance_mm, reason).
        """
        with self._lock:
            link = self._links.get(arm_name)
            if not link:
                return False, self._safety_state, self._min_distance_mm, f"Unknown arm identifier: {arm_name}"

            if isinstance(command, (PingCommand, StopCommand)):
                if require_connected and not link.is_connected:
                    return False, self._safety_state, self._min_distance_mm, f"Arm '{arm_name}' is not connected."
                return True, self._safety_state, self._min_distance_mm, "Viable"

            if require_connected and not link.is_connected:
                return False, self._safety_state, self._min_distance_mm, f"Arm '{arm_name}' is not connected."

            if self._estop_active:
                if isinstance(command, ClearFaultCommand):
                    return False, self._safety_state, self._min_distance_mm, (
                        "Cannot clear faults while E-Stop is active. Release E-Stop first."
                    )
                return False, self._safety_state, self._min_distance_mm, "Command rejected: Emergency Stop is active."

            if self._safety_state == SafetyState.STOP and not isinstance(command, ClearFaultCommand):
                return False, SafetyState.STOP, self._min_distance_mm, (
                    f"Command rejected: Inter-arm collision STOP ({self._min_distance_mm:.1f} mm)."
                )

            # Mechanical joint bounds & numeric validity check (resolving active multi-axis targets)
            target_joints: Optional[List[float]] = None
            is_moving_now = link.is_connected and (
                getattr(link, "state", None) in (ArmState.MOVING, ArmState.HOMING)
                or self._arm_moving.get(arm_name, False)
            )
            if isinstance(command, MoveJointsCommand):
                if len(command.joint_angles_deg) != 6:
                    return False, self._safety_state, self._min_distance_mm, (
                        f"Move not viable: expected 6 joint angles, got {len(command.joint_angles_deg)}."
                    )
                for idx, val in enumerate(command.joint_angles_deg, start=1):
                    if not math.isfinite(val) or val < -180.0 or val > 180.0:
                        return False, self._safety_state, self._min_distance_mm, (
                            f"Move not viable: J{idx} target {val}° is out of [-180°, 180°] bounds."
                        )
                if command.targets_dict and is_moving_now:
                    active_base = list(
                        getattr(link, "target_angles", self._commanded_targets.get(arm_name, command.joint_angles_deg))
                    )[:6]
                    while len(active_base) < 6:
                        active_base.append(0.0)
                    for j_id, ang in command.targets_dict.items():
                        if not (1 <= j_id <= 6) or not math.isfinite(ang) or ang < -180.0 or ang > 180.0:
                            return False, self._safety_state, self._min_distance_mm, (
                                f"Move not viable: J{j_id} target {ang}° is out of [-180°, 180°] bounds."
                            )
                        active_base[j_id - 1] = float(ang)
                    target_joints = active_base
                elif command.targets_dict:
                    target_joints = list(command.joint_angles_deg)
                    for j_id, ang in command.targets_dict.items():
                        if not (1 <= j_id <= 6) or not math.isfinite(ang) or ang < -180.0 or ang > 180.0:
                            return False, self._safety_state, self._min_distance_mm, (
                                f"Move not viable: J{j_id} target {ang}° is out of [-180°, 180°] bounds."
                            )
                        target_joints[j_id - 1] = float(ang)
                else:
                    target_joints = list(command.joint_angles_deg)
            elif isinstance(command, HomeCommand):
                if command.joint_id is not None and 1 <= command.joint_id <= 6:
                    if is_moving_now:
                        base_q = list(
                            getattr(link, "target_angles", self._commanded_targets.get(arm_name, [0.0] * 6))
                        )[:6]
                    else:
                        base_q = list(getattr(link, "current_angles", [0.0] * 6))[:6]
                    while len(base_q) < 6:
                        base_q.append(0.0)
                    base_q[command.joint_id - 1] = 0.0
                    target_joints = base_q
                else:
                    target_joints = [0.0] * 6
            elif isinstance(command, JogCommand):
                if not math.isfinite(command.velocity_deg_s) or not (1 <= command.joint_id <= 6):
                    return False, self._safety_state, self._min_distance_mm, (
                        f"Move not viable: invalid jog J{command.joint_id} velocity {command.velocity_deg_s}."
                    )
                if abs(command.velocity_deg_s) > 1e-3:
                    cur_angles = getattr(link, "current_angles", None)
                    if cur_angles is not None and 1 <= command.joint_id <= len(cur_angles):
                        target_joints = list(cur_angles)
                        target_joints[command.joint_id - 1] += command.velocity_deg_s * 0.2

            predicted_state: Optional[SafetyState] = None
            predicted_dist: float = self._min_distance_mm
            if (
                self._predictive_guard_enabled
                and (self._collision_predictor is not None or self._pair_collision_predictor is not None)
                and target_joints is not None
            ):
                start_q = (
                    list(getattr(link, "current_angles", target_joints))[:6]
                    if link.is_connected
                    else list(target_joints)
                )
                while len(start_q) < 6:
                    start_q.append(0.0)

                max_delta = max(abs(target_joints[i] - start_q[i]) for i in range(6))
                if link.is_connected and max_delta > 1e-4:
                    num_steps = max(5, min(20, int(math.ceil(max_delta / 10.0))))
                    steps = tuple(k / num_steps for k in range(1, num_steps + 1))
                else:
                    steps = (1.0,)

                severity = {
                    SafetyState.SAFE: 0,
                    SafetyState.CLOSE: 1,
                    SafetyState.SLOW: 1,
                    SafetyState.DANGER: 2,
                    SafetyState.STOP: 3,
                }
                worst_sev = -1
                worst_state: Optional[SafetyState] = None
                min_eval_dist = float("inf")

                other_name = "arm_b" if arm_name == "arm_a" else ("arm_a" if arm_name == "arm_b" else None)
                other_link = self._links.get(other_name) if other_name else None
                use_pair = self._pair_collision_predictor is not None and other_link is not None
                if use_pair:
                    other_cur = list(getattr(other_link, "current_angles", [0.0] * 6))[:6]
                    while len(other_cur) < 6:
                        other_cur.append(0.0)
                    other_moving = other_link.is_connected and (
                        getattr(other_link, "state", None) in (ArmState.MOVING, ArmState.HOMING)
                        or self._arm_moving.get(other_name, False)
                    )
                    other_target = (
                        list(getattr(other_link, "target_angles", self._commanded_targets.get(other_name, other_cur)))[:6]
                        if other_moving
                        else other_cur
                    )
                    while len(other_target) < 6:
                        other_target.append(0.0)

                for t in steps:
                    q_arm = [start_q[i] + (target_joints[i] - start_q[i]) * t for i in range(6)]
                    if use_pair:
                        pairs = [(q_arm, other_cur)]
                        if other_moving:
                            q_other_t = [other_cur[i] + (other_target[i] - other_cur[i]) * t for i in range(6)]
                            pairs.append((q_arm, q_other_t))
                            pairs.append((q_arm, other_target))
                        for qa, qb in pairs:
                            st, dist = (
                                self._pair_collision_predictor(qa, qb)
                                if arm_name == "arm_a"
                                else self._pair_collision_predictor(qb, qa)
                            )
                            if dist < min_eval_dist:
                                min_eval_dist = dist
                            sv = severity.get(st, 0)
                            if sv > worst_sev:
                                worst_sev = sv
                                worst_state = st
                    elif self._collision_predictor is not None:
                        st, dist = self._collision_predictor(arm_name, q_arm)
                        if dist < min_eval_dist:
                            min_eval_dist = dist
                        sv = severity.get(st, 0)
                        if sv > worst_sev:
                            worst_sev = sv
                            worst_state = st

                if worst_state is not None:
                    predicted_state = worst_state
                    predicted_dist = min_eval_dist

                if predicted_state == SafetyState.STOP and not self._collision_recovery_active:
                    msg = (
                        f"Command rejected by Predictive Guard: target or path would collide "
                        f"(predicted air gap: {predicted_dist:.1f} mm)."
                    )
                    return False, SafetyState.STOP, predicted_dist, msg

            # Symmetric collaboration: verify follower arm's mirrored move is also viable
            if not _is_mirror and isinstance(command, (MoveJointsCommand, HomeCommand)):
                for follower_arm, modes in list(self._collaboration_modes.items()):
                    if follower_arm == arm_name or modes.get("symmetric") != arm_name:
                        continue
                    f_cmd: CommandType = (
                        MoveJointsCommand(
                            joint_angles_deg=list(target_joints if target_joints is not None else command.joint_angles_deg),
                            speed_deg_s=command.speed_deg_s,
                            speed_pct=command.speed_pct,
                        )
                        if isinstance(command, MoveJointsCommand)
                        else HomeCommand(joint_id=command.joint_id)
                    )
                    f_ok, f_state, f_dist, f_reason = self.check_move_viability(
                        follower_arm, f_cmd, _is_mirror=True, require_connected=require_connected
                    )
                    if not f_ok:
                        return False, f_state, f_dist, f"Symmetric follower ({follower_arm}) not viable: {f_reason}"

            return True, predicted_state, predicted_dist, "Viable"

    def submit_command(
        self,
        arm_name: str,
        command: CommandType,
        _is_mirror: bool = False,
    ) -> Tuple[bool, str]:
        """The single gateway for submitting motion to hardware.

        Returns (accepted: bool, reason: str).
        """
        with self._lock:
            viable, predicted_state, predicted_dist, reason = self.check_move_viability(
                arm_name, command, _is_mirror=_is_mirror
            )
            if not viable:
                if predicted_state == SafetyState.STOP and "Predictive Guard" in reason:
                    self.router.route(StreamChannel.SYSTEM_SAFETY, "[PREDICTIVE]", reason)
                return False, reason

            link = self._links[arm_name]

            # Heartbeat PINGs and explicit STOP commands are always allowed through
            if isinstance(command, (PingCommand, StopCommand)):
                link.send(command)
                if isinstance(command, StopCommand):
                    self._arm_moving[arm_name] = False
                    self._commanded_targets[arm_name] = list(getattr(link, "current_angles", [0.0] * 6))[:6]
                wire_text = encode_command(command).strip()
                self.router.route(
                    StreamChannel.PROTOCOL,
                    "[TX]",
                    f"[{arm_name}] {wire_text}",
                    arm_name=arm_name,
                )
                return True, "Executed"

            # 4. Safety State Speed Scaling (CLOSE / DANGER / SLOW)
            effective_state = self._safety_state
            if predicted_state in (SafetyState.CLOSE, SafetyState.DANGER) and effective_state == SafetyState.SAFE:
                effective_state = predicted_state

            final_command = command
            if effective_state in (SafetyState.CLOSE, SafetyState.DANGER, SafetyState.SLOW):
                if effective_state == SafetyState.CLOSE:
                    scale = self._close_speed_scale
                elif effective_state == SafetyState.DANGER:
                    scale = self._danger_speed_scale
                else:
                    scale = self._slow_speed_scale

                if isinstance(command, MoveJointsCommand):
                    scaled_speed = max(1.0, command.speed_deg_s * scale)
                    scaled_pct = (
                        max(1.0, command.speed_pct * scale)
                        if command.speed_pct is not None
                        else None
                    )
                    final_command = dataclasses.replace(
                        command,
                        speed_deg_s=scaled_speed,
                        speed_pct=scaled_pct,
                    )
                    logger.info(
                        f"[{arm_name}] Motion scaled down by {effective_state.value} state ({command.speed_deg_s} -> {scaled_speed} deg/s)"
                    )
                elif isinstance(command, JogCommand):
                    scaled_vel = command.velocity_deg_s * scale
                    final_command = dataclasses.replace(
                        command,
                        velocity_deg_s=scaled_vel,
                    )

            # 4. Dispatch to Link
            success = link.send(final_command)
            if success:
                if isinstance(final_command, MoveJointsCommand):
                    if hasattr(link, "target_angles") and link.target_angles:
                        self._commanded_targets[arm_name] = list(link.target_angles)[:6]
                    else:
                        self._commanded_targets[arm_name] = list(final_command.joint_angles_deg)[:6]
                    self._arm_moving[arm_name] = True
                elif isinstance(final_command, HomeCommand):
                    if final_command.joint_id is not None and 1 <= final_command.joint_id <= 6:
                        self._commanded_targets[arm_name][final_command.joint_id - 1] = 0.0
                    else:
                        self._commanded_targets[arm_name] = [0.0] * 6
                    self._arm_moving[arm_name] = True

            wire_text = encode_command(final_command).strip()
            self.router.route(
                StreamChannel.PROTOCOL,
                "[TX]",
                f"[{arm_name}] {wire_text}",
                arm_name=arm_name,
            )

            # 5. Symmetric / Collaboration Propagation
            if success and not _is_mirror:
                self._dispatch_collaborations(arm_name, final_command)

            return success, "Dispatched" if success else "Failed to send to link"

    def enable_collaboration_mode(self, follower_arm: str, mode: str, leader_arm: str) -> None:
        """Enables a multi-arm collaboration mode (e.g. mode='symmetric', leader='arm_b')."""
        with self._lock:
            if follower_arm not in self._collaboration_modes:
                self._collaboration_modes[follower_arm] = {}
            self._collaboration_modes[follower_arm][mode] = leader_arm
            self.router.route(
                StreamChannel.SYSTEM_SAFETY,
                "[COLLAB]",
                f"Enabled collaboration mode '{mode}': {follower_arm} follows {leader_arm}",
            )

    def disable_collaboration_mode(self, follower_arm: str, mode: str) -> None:
        """Disables an active collaboration mode on a follower arm."""
        with self._lock:
            if follower_arm in self._collaboration_modes and mode in self._collaboration_modes[follower_arm]:
                del self._collaboration_modes[follower_arm][mode]
                self.router.route(
                    StreamChannel.SYSTEM_SAFETY,
                    "[COLLAB]",
                    f"Disabled collaboration mode '{mode}' on {follower_arm}",
                )

    def is_collaboration_enabled(self, follower_arm: str, mode: str) -> bool:
        with self._lock:
            return follower_arm in self._collaboration_modes and mode in self._collaboration_modes[follower_arm]

    def _dispatch_collaborations(self, leader_arm: str, command: CommandType) -> None:
        """Propagates mirrored/coordinated movements to follower arms."""
        for follower_arm, modes in list(self._collaboration_modes.items()):
            if follower_arm == leader_arm:
                continue
            if modes.get("symmetric") == leader_arm:
                if isinstance(command, MoveJointsCommand):
                    q = command.joint_angles_deg
                    if len(q) == 6:
                        mirrored_q = list(q)
                        mirrored_cmd = MoveJointsCommand(joint_angles_deg=mirrored_q, speed_deg_s=command.speed_deg_s, speed_pct=command.speed_pct)
                        self.submit_command(follower_arm, mirrored_cmd, _is_mirror=True)
                elif isinstance(command, JogCommand):
                    mirrored_cmd = JogCommand(joint_id=command.joint_id, velocity_deg_s=command.velocity_deg_s)
                    self.submit_command(follower_arm, mirrored_cmd, _is_mirror=True)

    # --------------------------------------------------------------------------
    # Interactive Terminal Execution & Sequential Homing
    # --------------------------------------------------------------------------

    def execute_terminal_string(self, command_str: str) -> Tuple[bool, str]:
        """Parses and executes an interactive string typed into the terminal."""
        clean_str = command_str.strip()
        if not clean_str:
            return False, "Empty command"

        upper_cmd = clean_str.upper()
        if upper_cmd in ("ESTOP", "E-STOP", "EMERGENCY_STOP"):
            self.trigger_estop("Operator Terminal ESTOP")
            return True, "Emergency Stop Triggered"

        if upper_cmd in ("RESET", "CLEAR_ESTOP", "CLEARESTOP"):
            self.clear_estop()
            return True, "Emergency Stop Cleared"

        try:
            parsed = parse_terminal_command(clean_str)
        except Exception as exc:
            return False, f"Syntax error: {exc}"

        if parsed is None:
            return False, "Unrecognized command"

        target_arm, command = parsed
        if target_arm is None:
            # Broadcast to all arms (e.g. STOP)
            self._broadcast_stop()
            return True, "Executed on all arms"

        return self.submit_command(target_arm, command)

    def home_arm(self, arm_name: str, joint_id: int = 0, speed_pct: Optional[float] = None) -> Tuple[bool, str]:
        """Dispatches homing command to a single arm with safety verification."""
        with self._lock:
            if self._estop_active:
                return False, "Cannot home: Emergency Stop is active."
            if self._safety_state == SafetyState.STOP:
                return False, f"Cannot home: Inter-arm collision STOP ({self._min_distance_mm:.1f} mm)."

            effective_speed = speed_pct if speed_pct is not None else 25.0
            cmd = MoveJointsCommand(
                joint_angles_deg=[0.0] * 6,
                targets_dict={i: 0.0 for i in range(1, 7)},
                speed_pct=effective_speed,
                speed_deg_s=effective_speed * 1.5,
                quiet=False,
            )
            return self.submit_command(arm_name, cmd)

    def home_all(
        self,
        first_arm: str = "arm_a",
        second_arm: str = "arm_b",
        speed_pct: Optional[float] = None,
        speed_pct_first: Optional[float] = None,
        speed_pct_second: Optional[float] = None,
    ) -> Tuple[bool, str]:
        """Sequentially homes arms to prevent simultaneous motion collisions."""
        with self._lock:
            if self._estop_active:
                return False, "Cannot home: Emergency Stop is active."
            if self._safety_state == SafetyState.STOP:
                return False, f"Cannot home: Inter-arm collision STOP ({self._min_distance_mm:.1f} mm)."

        self.router.route(
            StreamChannel.SYSTEM_SAFETY,
            "[HOMING]",
            f"Initiating sequential homing: {first_arm} first, followed by {second_arm}.",
        )

        spd1 = speed_pct_first if speed_pct_first is not None else (speed_pct if speed_pct is not None else 25.0)
        spd2 = speed_pct_second if speed_pct_second is not None else (speed_pct if speed_pct is not None else 25.0)

        # 1. Home first arm
        ok1, msg1 = self.home_arm(first_arm, joint_id=0, speed_pct=spd1)
        if not ok1:
            return False, f"Failed homing {first_arm}: {msg1}"

        # 2. Home second arm
        ok2, msg2 = self.home_arm(second_arm, joint_id=0, speed_pct=spd2)
        if not ok2:
            return False, f"Failed homing {second_arm}: {msg2}"

        self.router.route(
            StreamChannel.SYSTEM_SAFETY,
            "[HOMING]",
            f"Sequential homing dispatched to both arms successfully.",
        )
        return True, "Sequential homing dispatched successfully"
