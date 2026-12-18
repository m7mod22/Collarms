"""Hardware communication link abstraction for Dual Robotic Arm System.

Architectural Rules:
- ZERO Qt / PySide6 imports. Pure backend logic.
- Serial I/O runs on its own background thread, never blocking caller.
- Provides two implementations:
    1. SerialArmLink: Communicates over physical USB serial to Arduino Mega.
    2. FakeArmLink: Full software simulation for headless testing and development
       without hardware attached (triggered via --fake).
"""

from __future__ import annotations

import dataclasses
import logging
import queue
import random
import threading
import time
from abc import ABC, abstractmethod
from typing import Callable, List, Optional

from app.core.kinematics import default_ready_angles
from app.core.protocol import (
    AckResponse,
    ArmState,
    CalResponse,
    ClearFaultCommand,
    CommandType,
    ConfigDoneCommand,
    ConfigJointCommand,
    ConfigSysCommand,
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
    LostStepsResponse,
    MoveJointsCommand,
    ParseError,
    PingCommand,
    PongResponse,
    PositionResponse,
    ReadyResponse,
    ReleaseCommand,
    ResponseType,
    SEQ_MAX,
    SetSpeedCommand,
    StatusResponse,
    StepRawCommand,
    StopCommand,
    decode_line,
    encode_command,
)

logger = logging.getLogger(__name__)

ResponseListener = Callable[[ResponseType], None]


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
# SerialArmLink (Physical Hardware Link)
# ------------------------------------------------------------------------------

class SerialArmLink(BaseArmLink):
    """Serial communication link managing USB connection to an Arduino Mega (Protocol 2.1)."""

    def __init__(
        self,
        arm_name: str,
        port: str,
        baudrate: int = 250000,
        timeout_s: float = 0.1,
        verify_firmware: bool = True,
        handshake_timeout_s: float = 2.5,
    ) -> None:
        super().__init__(arm_name)
        self.port = port
        self.baudrate = baudrate
        self.timeout_s = timeout_s
        self.verify_firmware = verify_firmware
        self.handshake_timeout_s = handshake_timeout_s

        self.current_angles: List[float] = [0.0] * 6
        self.target_angles: List[float] = [0.0] * 6
        self.lost_steps: List[int] = [0] * 6
        self.state: ArmState = ArmState.UNKNOWN
        self.fault_code: FaultCode = FaultCode.NONE
        self.firmware_verified: bool = False
        self.fw_version: Optional[str] = None
        self.arm_id: Optional[str] = None

        self._serial: Optional[Any] = None
        self._tx_queue: queue.Queue[str] = queue.Queue(maxsize=100)
        self._running = False
        self._io_thread: Optional[threading.Thread] = None
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._firmware_event = threading.Event()

    def connect(self) -> bool:
        if self._connected:
            return True

        self.firmware_verified = False
        self._firmware_event.clear()
        self.state = ArmState.UNKNOWN
        while not self._tx_queue.empty():
            try:
                self._tx_queue.get_nowait()
            except queue.Empty:
                break

        try:
            import serial
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout_s,
            )
            self._connected = True
            self._running = True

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

            if self.verify_firmware:
                self.send(GetStatusCommand())
                if not self._firmware_event.wait(timeout=self.handshake_timeout_s):
                    logger.error(
                        f"[{self.arm_name}] No valid Collarms Protocol 2.1 firmware response on {self.port} "
                        f"within {self.handshake_timeout_s:.1f}s."
                    )
                    self.disconnect()
                    return False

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
        self.firmware_verified = False
        self.state = ArmState.UNKNOWN
        logger.info(f"[{self.arm_name}] Disconnected.")

    def _heartbeat_loop(self) -> None:
        """Periodic 50ms (20Hz) heartbeat keeping Arduino watchdog alive."""
        while self._running and self._connected:
            try:
                self.send(PingCommand(seq=self._next_seq()))
            except Exception:
                pass
            time.sleep(0.05)

    def send(self, command: CommandType) -> bool:
        if not self._connected:
            return False

        if isinstance(command, MoveJointsCommand):
            base = self.target_angles if any(abs(v) > 1e-4 for v in self.target_angles) else self.current_angles
            resolved = command.resolved_angles(base_angles=base)
            spd = command.resolved_speed_deg_s()
            self.target_angles = list(resolved)
            command = dataclasses.replace(
                command,
                joint_angles_deg=resolved,
                speed_deg_s=spd,
                targets_dict=None,
            )

        if hasattr(command, "seq") and getattr(command, "seq") is None:
            try:
                command = dataclasses.replace(command, seq=self._next_seq())
            except Exception:
                pass

        wire_str = encode_command(command)
        try:
            self._tx_queue.put_nowait(wire_str)
            return True
        except queue.Full:
            logger.warning(f"[{self.arm_name}] TX queue full, dropping command: {wire_str.strip()}")
            return False

    def _io_loop(self) -> None:
        """Background thread handling continuous RX and queued TX."""
        while self._running and self._serial and self._serial.is_open:
            # 1. Handle Transmit
            while not self._tx_queue.empty():
                try:
                    payload = self._tx_queue.get_nowait()
                    self._serial.write(payload.encode("ascii", errors="replace"))
                    self._serial.flush()
                except Exception as exc:
                    logger.error(f"[{self.arm_name}] TX write error: {exc}")
                    break

            # 2. Handle Receive: drain waiting lines to prevent buffer lag & telemetry stutter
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
                        response = decode_line(line_str)
                        if isinstance(response, ParseError):
                            logger.warning(f"[{self.arm_name}] RX parse error ({response.reason}): {response.line}")
                        elif response is not None:
                            if not self.firmware_verified and isinstance(
                                response,
                                (ReadyResponse, PongResponse, StatusResponse, PositionResponse, AckResponse),
                            ):
                                self.firmware_verified = True
                                self._firmware_event.set()
                            if isinstance(response, ReadyResponse):
                                self.arm_id = response.arm
                                self.fw_version = response.fw_version
                                self.state = ArmState.BOOT
                            elif isinstance(response, StatusResponse):
                                self.state = response.state
                                self.fault_code = response.fault_code
                            elif isinstance(response, PositionResponse):
                                enc = response.encoder_angles_deg
                                stp = response.stepper_angles_deg
                                if enc and len(enc) == 6 and len(stp) == 6:
                                    merged = [e if e is not None else s for s, e in zip(stp, enc)]
                                    self.current_angles = merged
                                elif stp and len(stp) == 6:
                                    self.current_angles = list(stp)
                            elif isinstance(response, LostStepsResponse):
                                if len(response.lost_steps) == 6:
                                    self.lost_steps = list(response.lost_steps)
                            self._notify(response)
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
        default_ready = default_ready_angles(arm_name)[:joint_count]
        self.current_angles: List[float] = (
            list(initial_angles) if initial_angles else default_ready
        )
        self.target_angles: List[float] = list(self.current_angles)
        self.jog_velocities: List[float] = [0.0] * joint_count
        self.lost_steps: List[int] = [0] * joint_count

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

        # Realistic 24 V PCB v2 motor profiles:
        # J1, J3-J6: NEMA 17 on DRV8825 (<= 2600 mA); J2: NEMA 23 on TB6600 (<= 4500 mA)
        is_arm_b = "b" in self.arm_name.lower()
        base_mult = 1.03 if is_arm_b else 1.0
        temp_shift = 0.8 if is_arm_b else 0.0

        self._idle_currents = [
            round(520.0 * base_mult, 1),   # J1: NEMA 17 Base
            round(1380.0 * base_mult, 1),  # J2: NEMA 23 Shoulder (TB6600, up to 4500 mA)
            round(780.0 * base_mult, 1),   # J3: NEMA 17 Elbow
            round(480.0 * base_mult, 1),   # J4: NEMA 17 Wrist 1
            round(430.0 * base_mult, 1),   # J5: NEMA 17 Wrist 2
            round(360.0 * base_mult, 1),   # J6: NEMA 17 Wrist 3
        ][:joint_count]

        self._moving_currents = [
            round(1080.0 * base_mult, 1),
            round(2950.0 * base_mult, 1),
            round(1320.0 * base_mult, 1),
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

                # Zero out jogging
                self.jog_velocities = [0.0] * self.joint_count
                self.state = ArmState.MOVING
                self._notify(AckResponse(command="MOVE", message=f"Seq {self._active_seq}", seq=self._active_seq))
                return True

            elif isinstance(command, (ConfigJointCommand, ConfigSysCommand, ConfigDoneCommand)):
                verb = command.body().split()[0]
                self._notify(AckResponse(command=verb, message="Configured", seq=command.seq or 0))
                return True

            elif isinstance(command, ReleaseCommand):
                self.state = ArmState.STOPPED
                self._notify(AckResponse(command="RELEASE", message=f"Joint {command.joint_id}", seq=command.seq or 0))
                return True

            elif isinstance(command, EngageCommand):
                self.state = ArmState.IDLE
                self._notify(AckResponse(command="ENGAGE", message=f"Joint {command.joint_id}", seq=command.seq or 0))
                return True

            elif isinstance(command, StepRawCommand):
                self._notify(
                    CalResponse(
                        joint_id=command.joint_id,
                        steps=command.steps,
                        enc_before_deg=self.current_angles[command.joint_id - 1],
                        enc_after_deg=self.current_angles[command.joint_id - 1],
                    )
                )
                self._notify(AckResponse(command="STEP_RAW", message=f"Joint {command.joint_id}", seq=command.seq or 0))
                return True

            elif isinstance(command, JogCommand):
                idx = command.joint_id - 1
                if 0 <= idx < self.joint_count:
                    self.jog_velocities[idx] = command.velocity_deg_s
                    any_jog = any(abs(v) > 1e-3 for v in self.jog_velocities)
                    self.state = ArmState.JOGGING if any_jog else ArmState.IDLE
                    self._notify(AckResponse(command="JOG", message=f"Joint {command.joint_id} jogging", seq=command.seq))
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
                home_q = default_ready_angles(self.arm_name)[:self.joint_count]
                if command.joint_id is not None and 1 <= int(command.joint_id) <= self.joint_count:
                    j_idx = int(command.joint_id) - 1
                    tgt = list(self.current_angles)
                    tgt[j_idx] = home_q[j_idx]
                    self.target_angles = tgt
                else:
                    self.target_angles = list(home_q)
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
                self._notify(AckResponse(command="GRIPPER", message=f"Gripper at {command.position}%", seq=command.seq))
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
                self._notify(AckResponse(command="CLEAR_FAULT", message="Fault cleared", seq=command.seq))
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
        loss_counter = 0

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
                            to_notify.append(DoneResponse(seq=self._active_seq))
                            self._active_seq = 0

                elif self.state == ArmState.JOGGING:
                    for i in range(self.joint_count):
                        self.current_angles[i] += self.jog_velocities[i] * self.speed_scale * dt

                # Dynamically update current draw and thermal progression per joint
                for i in range(self.joint_count):
                    is_active = (
                        self.state in (ArmState.MOVING, ArmState.JOGGING, ArmState.HOMING)
                        and (abs(self.target_angles[i] - self.current_angles[i]) > 0.02 or abs(self.jog_velocities[i]) > 0.01)
                    )
                    target_c = self._moving_currents[i] if is_active else self._idle_currents[i]
                    target_t = self._moving_temps[i] if is_active else self._idle_temps[i]

                    # Current responds instantly with realistic +-3mA sensor noise
                    noise_i = random.uniform(-3.5, 3.5)
                    self.currents_ma[i] = round(max(50.0, target_c + noise_i), 1)

                    # Temperature responds smoothly with thermal inertia and thermodynamic breathing
                    alpha = 0.025 if is_active else 0.005
                    self._raw_temps[i] += alpha * (target_t - self._raw_temps[i])
                    # Real thermistor ADC / ambient micro-fluctuation noise (+-0.2 C)
                    noise_t = random.uniform(-0.22, 0.22)
                    self.temperatures_c[i] = round(self._raw_temps[i] + noise_t, 1)

                # Periodic telemetry output (at 10 Hz)
                telemetry_counter += 1
                if telemetry_counter >= 5:
                    telemetry_counter = 0
                    to_notify.append(
                        PositionResponse(
                            stepper_angles_deg=list(self.current_angles),
                            encoder_angles_deg=list(self.current_angles),
                        )
                    )
                    to_notify.append(
                        StatusResponse(
                            state=self.state,
                            fault_code=self.fault_code,
                            message=f"Simulated {self.arm_name}",
                        )
                    )
                    to_notify.append(
                        EnvironmentResponse(
                            temperatures_c=list(self.temperatures_c),
                            currents_ma=list(self.currents_ma),
                        )
                    )

                loss_counter += 1
                if loss_counter >= 25:  # 2 Hz matching Mega LOSS_INTERVAL_MS
                    loss_counter = 0
                    to_notify.append(LostStepsResponse(lost_steps=list(self.lost_steps)))

            # Emit outside lock so GUI or command threads calling send() never block
            for resp in to_notify:
                self._notify(resp)

            time.sleep(dt)
