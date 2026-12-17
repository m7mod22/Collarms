"""Hardware communication link abstraction for Dual Robotic Arm System.

Architectural Rules:
- ZERO Qt / PySide6 imports. Pure backend logic.
- Serial I/O runs on its own background thread, never blocking caller.
- Provides two implementations:
    1. SerialArmLink: Communicates over physical USB serial to Arduino Mega using
       Protocol 2.1 (CRC-8 `*XX`, `#seq`, READY -> CFG* -> CFG_DONE handshake).
    2. FakeArmLink: Full software simulation for headless testing and development
       without hardware attached (triggered via --fake).
"""

from __future__ import annotations

import dataclasses
import logging
import queue
import random
import re
import threading
import time
from abc import ABC, abstractmethod
from typing import Any, Callable, List, Mapping, Optional, Set

from app.core.protocol import (
    ALL_JOINTS_MASK,
    AchievedResponse,
    AckResponse,
    ArmState,
    ClearFaultCommand,
    CommandType,
    DoneResponse,
    EnvironmentResponse,
    FaultCode,
    FaultResponse,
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
    ResponseType,
    SEQ_MAX,
    SetSpeedCommand,
    StatusResponse,
    StopCommand,
    build_config_sequence,
    decode_line,
    encode_command,
)

logger = logging.getLogger(__name__)

ResponseListener = Callable[[ResponseType], None]
_JOINT_TOKEN_RE = re.compile(r"\bj([1-6])\b", re.IGNORECASE)


class BaseArmLink(ABC):
    """Abstract interface for arm communication links."""

    def __init__(self, arm_name: str) -> None:
        self.arm_name = arm_name
        self._listeners: List[ResponseListener] = []
        self._connected = False
        self._seq_counter: int = 0

    def _next_seq(self) -> int:
        self._seq_counter = (self._seq_counter % SEQ_MAX) + 1
        return self._seq_counter

    def add_listener(self, listener: ResponseListener) -> None:
        """Register a callback for incoming telemetry and responses."""
        if listener not in self._listeners:
            self._listeners.append(listener)

    def remove_listener(self, listener: ResponseListener) -> None:
        if listener in self._listeners:
            self._listeners.remove(listener)

    def _notify(self, response: ResponseType) -> None:
        for listener in list(self._listeners):
            try:
                listener(response)
            except Exception as exc:
                logger.error(f"[{self.arm_name}] Error in response listener: {exc}")

    @property
    def is_connected(self) -> bool:
        return self._connected

    @abstractmethod
    def connect(self) -> bool:
        """Open communication link."""

    @abstractmethod
    def disconnect(self) -> None:
        """Close communication link."""

    @abstractmethod
    def send(self, command: CommandType) -> bool:
        """Transmit a command to the arm."""


# ------------------------------------------------------------------------------
# SerialArmLink (Physical Hardware Link — Protocol 2.1)
# ------------------------------------------------------------------------------

class SerialArmLink(BaseArmLink):
    """Serial communication link managing USB connection to an Arduino Mega."""

    def __init__(
        self,
        arm_name: str,
        port: str,
        baudrate: int = 250000,
        timeout_s: float = 0.1,
        arm_cfg: Optional[Mapping[str, Any]] = None,
        hb_timeout_ms: int = 150,
        ocp_ma: Optional[int] = None,
        require_crc: bool = True,
    ) -> None:
        super().__init__(arm_name)
        self.port = port
        self.baudrate = baudrate
        self.timeout_s = timeout_s
        self.arm_cfg = arm_cfg
        self.hb_timeout_ms = hb_timeout_ms
        self.ocp_ma = ocp_ma
        self.require_crc = require_crc

        self.current_angles: List[float] = [0.0] * 6
        self.target_angles: List[float] = [0.0] * 6
        self.state: ArmState = ArmState.BOOT
        self.fault_code: FaultCode = FaultCode.NONE
        self.valid_mask: int = 0
        self.released_mask: int = 0
        self.parse_error_count: int = 0

        self._serial: Optional[Any] = None
        self._tx_queue: queue.Queue[str] = queue.Queue(maxsize=100)
        self._running = False
        self._io_thread: Optional[threading.Thread] = None
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._quiet_seqs: Set[int] = set()
        self._configured_pushed: bool = False
        self._last_fault_emitted: FaultCode = FaultCode.NONE
        self._state_lock = threading.Lock()

    def connect(self) -> bool:
        if self._connected:
            return True

        try:
            import serial
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout_s,
            )
            self._connected = True
            self._running = True
            self._configured_pushed = False
            self._last_fault_emitted = FaultCode.NONE

            self._io_thread = threading.Thread(
                target=self._io_loop,
                name=f"SerialIO-{self.arm_name}",
                daemon=True,
            )
            self._io_thread.start()

            self._heartbeat_thread = threading.Thread(
                target=self._heartbeat_loop,
                name=f"SerialHeartbeat-{self.arm_name}",
                daemon=True,
            )
            self._heartbeat_thread.start()

            logger.info(f"[{self.arm_name}] Connected on {self.port} at {self.baudrate} baud.")
            return True
        except Exception as exc:
            logger.error(f"[{self.arm_name}] Failed to connect on {self.port}: {exc}")
            self._connected = False
            self._serial = None
            return False

    def disconnect(self) -> None:
        self._running = False
        if self._io_thread and self._io_thread.is_alive():
            self._io_thread.join(timeout=1.0)
        if self._heartbeat_thread and self._heartbeat_thread.is_alive():
            self._heartbeat_thread.join(timeout=0.5)

        if self._serial:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

        self._connected = False
        logger.info(f"[{self.arm_name}] Disconnected.")

    def _heartbeat_loop(self) -> None:
        """Periodic 50ms (20Hz) heartbeat keeping Arduino watchdog alive."""
        while self._running and self._connected:
            try:
                self.send(PingCommand(seq=self._next_seq()))
            except Exception:
                pass
            time.sleep(0.05)

    def _push_config_sequence(self) -> None:
        """Push CFG x6, CFG_SYS, CFG_DONE after receiving READY when arm_cfg is configured."""
        if not self.arm_cfg:
            return
        try:
            cmds = build_config_sequence(
                self.arm_cfg,
                hb_timeout_ms=self.hb_timeout_ms,
                ocp_ma=self.ocp_ma,
            )
            for c in cmds:
                self.send(c)
            self._configured_pushed = True
            logger.info(f"[{self.arm_name}] Pushed Protocol 2.1 configuration sequence ({len(cmds)} commands).")
        except Exception as exc:
            logger.error(f"[{self.arm_name}] Failed building config sequence: {exc}")

    def send(self, command: CommandType) -> bool:
        if not self._connected:
            return False

        cmd_seq = getattr(command, "seq", None)
        line_seq = int(cmd_seq) if cmd_seq is not None else self._next_seq()
        if not 1 <= line_seq <= SEQ_MAX:
            line_seq = ((line_seq - 1) % SEQ_MAX) + 1

        if isinstance(command, MoveJointsCommand):
            with self._state_lock:
                base = (
                    list(self.target_angles)
                    if self.state in (ArmState.MOVING, ArmState.HOMING)
                    else list(self.current_angles)
                )
                resolved = command.resolve(base_angles=base)
                self.target_angles = list(resolved.joint_angles_deg)
                if command.quiet:
                    self._quiet_seqs.add(line_seq)
                else:
                    self._quiet_seqs.discard(line_seq)
                command = resolved

        wire_str = encode_command(command, seq=line_seq)
        try:
            self._tx_queue.put_nowait(wire_str)
            return True
        except queue.Full:
            logger.warning(f"[{self.arm_name}] TX queue full, dropping command: {wire_str.strip()}")
            return False

    def _handle_incoming(self, response: ResponseType) -> None:
        """Update cached link state and emit any compatibility notifications."""
        extra_events: List[ResponseType] = []

        if isinstance(response, ReadyResponse):
            with self._state_lock:
                self.state = ArmState.BOOT
                self._configured_pushed = False
                self._last_fault_emitted = FaultCode.NONE
            self._push_config_sequence()

        elif isinstance(response, PositionResponse):
            with self._state_lock:
                updated = list(self.current_angles)
                for i in range(min(6, len(response.stepper_angles_deg))):
                    enc = (
                        response.encoder_angles_deg[i]
                        if i < len(response.encoder_angles_deg)
                        else None
                    )
                    updated[i] = float(enc) if enc is not None else float(response.stepper_angles_deg[i])
                self.current_angles = updated

        elif isinstance(response, DoneResponse):
            with self._state_lock:
                is_quiet = response.seq in self._quiet_seqs
                self._quiet_seqs.discard(response.seq)
                self.state = ArmState.IDLE
            if not is_quiet:
                extra_events.append(AchievedResponse(seq=response.seq))

        elif isinstance(response, StatusResponse):
            with self._state_lock:
                self.state = response.state
                self.fault_code = response.fault_code
                self.valid_mask = response.valid_mask
                self.released_mask = response.released_mask
                if response.state == ArmState.FAULT and response.fault_code != self._last_fault_emitted:
                    self._last_fault_emitted = response.fault_code
                    m = _JOINT_TOKEN_RE.search(response.message or "")
                    joint = int(m.group(1)) if m else None
                    reason = f"{response.fault_code.name} {response.message}".strip()
                    extra_events.append(FaultResponse(seq=0, joint=joint, reason=reason))
                elif response.state != ArmState.FAULT:
                    self._last_fault_emitted = FaultCode.NONE

        self._notify(response)
        for ev in extra_events:
            self._notify(ev)

    def _io_loop(self) -> None:
        """Background thread handling continuous RX and queued TX."""
        while self._running and self._serial and self._serial.is_open:
            while not self._tx_queue.empty():
                try:
                    payload = self._tx_queue.get_nowait()
                    self._serial.write(payload.encode("ascii", errors="replace"))
                    self._serial.flush()
                except Exception as exc:
                    logger.error(f"[{self.arm_name}] TX write error: {exc}")
                    break

            try:
                lines_read = 0
                while self._running and self._serial and self._serial.is_open:
                    if getattr(self._serial, "in_waiting", 0) == 0 and lines_read > 0:
                        break
                    raw_line = self._serial.readline()
                    if not raw_line:
                        break
                    lines_read += 1
                    line_str = raw_line.decode("ascii", errors="ignore").strip()
                    if line_str:
                        response = decode_line(line_str, require_crc=self.require_crc)
                        if isinstance(response, ParseError):
                            self.parse_error_count += 1
                            logger.warning(f"[{self.arm_name}] ParseError ({response.reason}): {response.line}")
                        elif response is not None:
                            self._handle_incoming(response)
                    if lines_read >= 50:
                        break
            except Exception as exc:
                logger.error(f"[{self.arm_name}] RX read error: {exc}")
                time.sleep(0.01)

            time.sleep(0.001)


# ------------------------------------------------------------------------------
# FakeArmLink (Simulation & Headless Testing)
# ------------------------------------------------------------------------------

class FakeArmLink(BaseArmLink):
    """Software simulated arm link for testing without hardware connected."""

    def __init__(
        self,
        arm_name: str,
        initial_angles: Optional[List[float]] = None,
        joint_count: int = 6,
    ) -> None:
        super().__init__(arm_name)
        self.joint_count = joint_count
        self.current_angles: List[float] = (
            list(initial_angles) if initial_angles else [0.0] * joint_count
        )
        self.target_angles: List[float] = list(self.current_angles)
        self.jog_velocities: List[float] = [0.0] * joint_count

        self.speed_deg_s: float = 30.0
        self.speed_scale: float = 1.0
        self.state: ArmState = ArmState.IDLE
        self.fault_code: FaultCode = FaultCode.NONE
        self.gripper_position: int = 0

        self._active_seq: int = 0
        self._quiet_move: bool = False
        self._move_start_angles: List[float] = list(self.current_angles)
        self._move_max_delta: float = 0.0
        self._move_progress: float = 1.0

        is_arm_b = "b" in self.arm_name.lower()
        base_mult = 1.03 if is_arm_b else 1.0
        temp_shift = 0.8 if is_arm_b else 0.0

        self._idle_currents = [
            round(620.0 * base_mult, 1),
            round(1180.0 * base_mult, 1),
            round(890.0 * base_mult, 1),
            round(540.0 * base_mult, 1),
            round(490.0 * base_mult, 1),
            round(410.0 * base_mult, 1),
        ][:joint_count]

        self._moving_currents = [
            round(1080.0 * base_mult, 1),
            round(1460.0 * base_mult, 1),
            round(1210.0 * base_mult, 1),
            round(760.0 * base_mult, 1),
            round(680.0 * base_mult, 1),
            round(570.0 * base_mult, 1),
        ][:joint_count]

        self._idle_temps = [
            round(36.5 + temp_shift, 1),
            round(47.5 + temp_shift, 1),
            round(41.0 + temp_shift, 1),
            round(33.5 + temp_shift, 1),
            round(31.8 + temp_shift, 1),
            round(28.5 + temp_shift, 1),
        ][:joint_count]

        self._moving_temps = [
            round(41.0 + temp_shift, 1),
            round(53.0 + temp_shift, 1),
            round(45.0 + temp_shift, 1),
            round(36.5 + temp_shift, 1),
            round(34.0 + temp_shift, 1),
            round(30.5 + temp_shift, 1),
        ][:joint_count]

        self._raw_temps: List[float] = list(self._idle_temps)
        self.temperatures_c: List[float] = list(self._idle_temps)
        self.currents_ma: List[float] = list(self._idle_currents)

        self._running = False
        self._sim_thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    def connect(self) -> bool:
        if self._connected:
            return True

        self._connected = True
        self._running = True
        self._sim_thread = threading.Thread(
            target=self._sim_loop,
            name=f"FakeSim-{self.arm_name}",
            daemon=True,
        )
        self._sim_thread.start()
        logger.info(f"[{self.arm_name}] FakeArmLink connected in simulation mode.")
        return True

    def disconnect(self) -> None:
        self._running = False
        if self._sim_thread and self._sim_thread.is_alive():
            self._sim_thread.join(timeout=1.0)
        self._connected = False
        logger.info(f"[{self.arm_name}] FakeArmLink disconnected.")

    def send(self, command: CommandType) -> bool:
        if not self._connected:
            return False

        if hasattr(command, "seq") and getattr(command, "seq") is None:
            try:
                command = dataclasses.replace(command, seq=self._next_seq())
            except Exception:
                pass

        with self._lock:
            if isinstance(command, PingCommand):
                self._notify(PongResponse(seq=command.seq))
                return True

            elif isinstance(command, MoveJointsCommand):
                if command.targets_dict:
                    for j_id, ang in command.targets_dict.items():
                        if 1 <= j_id <= self.joint_count:
                            self.target_angles[j_id - 1] = ang
                elif command.joint_angles_deg:
                    angles = list(command.joint_angles_deg)
                    if len(angles) < self.joint_count:
                        angles.extend([0.0] * (self.joint_count - len(angles)))
                    self.target_angles = angles[:self.joint_count]

                self._active_seq = command.seq or 0
                self._quiet_move = command.quiet
                if command.speed_pct is not None:
                    self.speed_deg_s = (command.speed_pct / 100.0) * 90.0
                else:
                    self.speed_deg_s = command.speed_deg_s

                self._move_start_angles = list(self.current_angles)
                self._move_max_delta = max(
                    (abs(self.target_angles[i] - self._move_start_angles[i]) for i in range(self.joint_count)),
                    default=0.0,
                )
                self._move_progress = 1.0 if self._move_max_delta <= 1e-6 else 0.0

                self.jog_velocities = [0.0] * self.joint_count
                self.state = ArmState.MOVING
                self._notify(AckResponse(command="MOVE", message=f"Seq {self._active_seq}", seq=self._active_seq))
                return True

            elif isinstance(command, JogCommand):
                idx = command.joint_id - 1
                if 0 <= idx < self.joint_count:
                    self.jog_velocities[idx] = command.velocity_deg_s
                    any_jog = any(abs(v) > 1e-3 for v in self.jog_velocities)
                    self.state = ArmState.JOGGING if any_jog else ArmState.IDLE
                    self._notify(AckResponse(command="JOG", message=f"Joint {command.joint_id} jogging", seq=command.seq or 0))
                return True

            elif isinstance(command, StopCommand):
                self.target_angles = list(self.current_angles)
                self._move_start_angles = list(self.current_angles)
                self._move_max_delta = 0.0
                self._move_progress = 1.0
                self.jog_velocities = [0.0] * self.joint_count
                self.state = ArmState.STOPPED
                self._notify(AckResponse(command="STOP", message="Controlled stop executed"))
                return True

            elif isinstance(command, HomeCommand):
                self.target_angles = [0.0] * self.joint_count
                self.speed_deg_s = 20.0
                self._move_start_angles = list(self.current_angles)
                self._move_max_delta = max(
                    (abs(self.target_angles[i] - self._move_start_angles[i]) for i in range(self.joint_count)),
                    default=0.0,
                )
                self._move_progress = 1.0 if self._move_max_delta <= 1e-6 else 0.0
                self.state = ArmState.HOMING
                self._notify(AckResponse(command="HOME", message="Homing started"))
                return True

            elif isinstance(command, GripperCommand):
                self.gripper_position = command.position
                self._notify(AckResponse(command="GRIPPER", message=f"Gripper at {command.position}%", seq=command.seq or 0))
                return True

            elif isinstance(command, SetSpeedCommand):
                self.speed_scale = command.scale
                self._notify(AckResponse(command="SET_SPEED", message=f"Speed scale {command.scale}"))
                return True

            elif isinstance(command, GetPosCommand):
                self._emit_position()
                return True

            elif isinstance(command, GetStatusCommand):
                self._emit_status()
                return True

            elif isinstance(command, ClearFaultCommand):
                self.state = ArmState.IDLE
                self.fault_code = FaultCode.NONE
                self._notify(AckResponse(command="CLEAR_FAULT", message="Fault cleared", seq=command.seq or 0))
                return True

        return True

    def _emit_position(self) -> None:
        encoder_noisy = [round(a, 2) for a in self.current_angles]
        self._notify(
            PositionResponse(
                stepper_angles_deg=[round(a, 2) for a in self.current_angles],
                encoder_angles_deg=encoder_noisy,
                seq=0,
            )
        )

    def _emit_status(self) -> None:
        self._notify(
            StatusResponse(
                state=self.state,
                fault_code=self.fault_code,
                message=f"State: {self.state.value}",
                valid_mask=ALL_JOINTS_MASK,
                released_mask=0,
            )
        )

    def _emit_environment(self) -> None:
        self._notify(
            EnvironmentResponse(
                temperatures_c=list(self.temperatures_c),
                currents_ma=list(self.currents_ma),
                seq=0,
            )
        )

    def _sim_loop(self) -> None:
        """Simulation physics loop running at ~50 Hz."""
        dt = 0.02
        telemetry_counter = 0

        while self._running:
            to_notify: List[ResponseType] = []
            with self._lock:
                effective_speed = max(1.0, self.speed_deg_s * self.speed_scale)
                max_step = effective_speed * dt

                if self.state in (ArmState.MOVING, ArmState.HOMING):
                    if self._move_max_delta <= 1e-6:
                        self._move_progress = 1.0
                    else:
                        self._move_progress = min(
                            1.0,
                            self._move_progress + (max_step / self._move_max_delta),
                        )

                    p = self._move_progress
                    smooth = 3.0 * (p ** 2) - 2.0 * (p ** 3)
                    for i in range(self.joint_count):
                        if p >= 1.0:
                            self.current_angles[i] = self.target_angles[i]
                        else:
                            start_a = self._move_start_angles[i]
                            self.current_angles[i] = start_a + (self.target_angles[i] - start_a) * smooth

                    if self._move_progress >= 1.0:
                        self.state = ArmState.IDLE
                        if not self._quiet_move and self._active_seq > 0:
                            to_notify.append(AchievedResponse(seq=self._active_seq))
                            self._active_seq = 0

                elif self.state == ArmState.JOGGING:
                    for i in range(self.joint_count):
                        self.current_angles[i] += self.jog_velocities[i] * self.speed_scale * dt

                for i in range(self.joint_count):
                    is_active = (
                        self.state in (ArmState.MOVING, ArmState.JOGGING, ArmState.HOMING)
                        and (abs(self.target_angles[i] - self.current_angles[i]) > 0.02 or abs(self.jog_velocities[i]) > 0.01)
                    )
                    target_c = self._moving_currents[i] if is_active else self._idle_currents[i]
                    target_t = self._moving_temps[i] if is_active else self._idle_temps[i]

                    noise_i = random.uniform(-3.5, 3.5)
                    self.currents_ma[i] = round(max(50.0, target_c + noise_i), 1)

                    alpha = 0.025 if is_active else 0.005
                    self._raw_temps[i] += alpha * (target_t - self._raw_temps[i])
                    noise_t = random.uniform(-0.22, 0.22)
                    self.temperatures_c[i] = round(self._raw_temps[i] + noise_t, 1)

                telemetry_counter += 1
                if telemetry_counter >= 5:
                    telemetry_counter = 0
                    to_notify.append(
                        PositionResponse(
                            stepper_angles_deg=list(self.current_angles),
                            encoder_angles_deg=list(self.current_angles),
                            seq=0,
                        )
                    )
                    to_notify.append(
                        StatusResponse(
                            state=self.state,
                            fault_code=self.fault_code,
                            message=f"Simulated {self.arm_name}",
                            valid_mask=ALL_JOINTS_MASK,
                            released_mask=0,
                        )
                    )
                    to_notify.append(
                        EnvironmentResponse(
                            temperatures_c=list(self.temperatures_c),
                            currents_ma=list(self.currents_ma),
                            seq=0,
                        )
                    )

            for resp in to_notify:
                self._notify(resp)

            time.sleep(dt)
