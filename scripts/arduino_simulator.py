#!/usr/bin/env python3
"""Virtual Arduino Mega Serial Simulator for Collarms Dual-Arm System.

Creates two virtual serial devices (using POSIX pseudo-terminals / PTYs)
emulating the Collarms Arduino Mega 2560 firmware v2.0:
- Baud rate: 250,000 baud
- 50 Hz POS telemetry (stepper target steps vs AS5600 12-bit magnetic encoder feedback)
- 10 Hz ENV telemetry (thermistors and motor currents)
- MoveJ multi-axis synchronized motion profile (starts/stops together)
- Safe Mode (MOVE -> ACK -> ACHIEVED) vs Expert Mode (MOVE_Q live streaming)
- 150 ms settling window with ±0.5° deadband and 3.0° lost-steps detection
- Heartbeat watchdog (PING -> PONG, halts if watchdog expires)
- Interactive CLI for real-time status and hardware fault injection

Usage:
    python3 scripts/arduino_simulator.py
    # In another terminal:
    .venv/bin/python3 app/main.py --port-a /tmp/ttyACM0 --port-b /tmp/ttyACM1
"""

from __future__ import annotations

import argparse
import atexit
import math
import os
import pty
import random
import select
import signal
import sys
import termios
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from app.core.protocol import ErrorCode, FaultCode, _strip_crc, add_crc


# Joint speed limits (deg/s) matching arms.yaml.template
DEFAULT_MAX_SPEEDS = [60.0, 60.0, 90.0, 90.0, 120.0, 120.0]


@dataclass
class SimulatedArm:
    name: str
    slave_name: str
    master_fd: int
    symlink_path: str

    # State machine: IDLE, MOVING, SETTLING, FAULT
    state: str = "IDLE"

    # Current joint positions (degrees)
    stepper_angles: List[float] = field(default_factory=lambda: [0.0] * 6)
    target_angles: List[float] = field(default_factory=lambda: [0.0] * 6)
    start_angles: List[float] = field(default_factory=lambda: [0.0] * 6)

    # 12-bit AS5600 Encoder emulation (degrees, quantized to 4096 counts/rev)
    encoder_offsets: List[float] = field(default_factory=lambda: [0.0] * 6)
    encoder_noise_deg: float = 0.03

    # Environment emulation (thermistors, currents, cumulative lost steps)
    temperatures_c: List[float] = field(default_factory=lambda: [28.0 + random.uniform(-0.5, 0.5) for _ in range(6)])
    currents_ma: List[float] = field(default_factory=lambda: [180.0 + random.uniform(-10.0, 10.0) for _ in range(6)])
    lost_steps: List[int] = field(default_factory=lambda: [0] * 6)

    # Trajectory timing
    move_seq: int = 0
    move_start_time: float = 0.0
    move_duration: float = 0.0
    is_quiet_move: bool = False
    settling_start_time: float = 0.0

    # Heartbeat watchdog
    last_ping_time: float = field(default_factory=time.time)
    watchdog_timeout_s: float = 0.150  # 150 ms timeout

    # Fault injection
    injected_fault_joint: Optional[int] = None
    injected_fault_type: Optional[str] = None  # "lost_steps", "overtemp", "overcurrent"
    fault_code: int = 0
    fault_reason: str = ""

    # Telemetry sequence counters
    pos_seq: int = 0
    env_seq: int = 0

    # Thread control
    running: bool = True
    rx_buffer: str = ""
    lock: threading.RLock = field(default_factory=threading.RLock)


class ArduinoSimulator:
    def __init__(self, port_a: str = "/tmp/ttyACM0", port_b: str = "/tmp/ttyACM1") -> None:
        self.port_a_path = port_a
        self.port_b_path = port_b
        self.arms: Dict[str, SimulatedArm] = {}
        self.lock = threading.RLock()
        self.running = True

        self._setup_pty("arm_a", self.port_a_path)
        self._setup_pty("arm_b", self.port_b_path)

        atexit.register(self.cleanup)
        signal.signal(signal.SIGINT, self._handle_signal)
        signal.signal(signal.SIGTERM, self._handle_signal)

    def _setup_pty(self, arm_name: str, symlink_path: str) -> None:
        master_fd, slave_fd = pty.openpty()
        slave_name = os.ttyname(slave_fd)

        # Set raw mode on pseudo-terminal to match 250000 baud 8N1 serial
        attrs = termios.tcgetattr(master_fd)
        attrs[3] = attrs[3] & ~termios.ECHO  # Disable local echo
        termios.tcsetattr(master_fd, termios.TCSANOW, attrs)

        # Remove existing symlink or file if present
        if os.path.exists(symlink_path) or os.path.islink(symlink_path):
            try:
                os.unlink(symlink_path)
            except Exception:
                pass

        # Set non-blocking mode so simulator threads never block on slow PTY consumption
        os.set_blocking(master_fd, False)

        try:
            os.symlink(slave_name, symlink_path)
        except Exception as exc:
            print(f"[ERROR] Failed to create symlink {symlink_path} -> {slave_name}: {exc}")

        self.arms[arm_name] = SimulatedArm(
            name=arm_name,
            slave_name=slave_name,
            master_fd=master_fd,
            symlink_path=symlink_path,
        )

    def cleanup(self) -> None:
        self.running = False
        for arm in self.arms.values():
            arm.running = False
            try:
                if os.path.islink(arm.symlink_path) or os.path.exists(arm.symlink_path):
                    os.unlink(arm.symlink_path)
            except Exception:
                pass
            try:
                os.close(arm.master_fd)
            except Exception:
                pass

    def _handle_signal(self, signum, frame) -> None:
        print("\n[SIMULATOR] Shutting down virtual serial ports...")
        self.cleanup()
        sys.exit(0)

    def send_frame(self, arm: SimulatedArm, seq: int, body: str) -> None:
        """Transmit CRC-8 Protocol 2.1 device line to host application."""
        # Device responses in Protocol 2.1 carry seq as positional field where applicable, ending in *CRC8
        self.send_line(arm, add_crc(body))

    def send_line(self, arm: SimulatedArm, line: str) -> None:
        """Transmit ASCII line to host application."""
        if not line.endswith("\n"):
            line += "\n"
        try:
            os.write(arm.master_fd, line.encode("ascii", errors="replace"))
        except (OSError, BlockingIOError):
            pass  # Host may not have opened port yet or buffer is full

    def run(self) -> None:
        """Start simulator threads and interactive console."""
        threads = []
        for arm in self.arms.values():
            t_io = threading.Thread(target=self._arm_io_loop, args=(arm,), daemon=True)
            t_motion = threading.Thread(target=self._arm_motion_loop, args=(arm,), daemon=True)
            t_pos = threading.Thread(target=self._arm_pos_telemetry_loop, args=(arm,), daemon=True)
            t_env = threading.Thread(target=self._arm_env_telemetry_loop, args=(arm,), daemon=True)
            threads.extend([t_io, t_motion, t_pos, t_env])
            for t in [t_io, t_motion, t_pos, t_env]:
                t.start()

        self._print_banner()
        self._interactive_cli()

    def _print_banner(self) -> None:
        print("=" * 66)
        print("         COLLARMS ARDUINO MEGA SERIAL SIMULATOR (v2.0)         ")
        print("=" * 66)
        for name, arm in self.arms.items():
            print(f" [{name.upper()}] PTY: {arm.slave_name} -> {arm.symlink_path} (250000 baud)")
        print("=" * 66)
        print(" App connection flags:")
        print(f"   .venv/bin/python3 app/main.py --port-a {self.port_a_path} --port-b {self.port_b_path}")
        print("-" * 66)
        print(" Interactive Fault Injection & Debug Commands:")
        print("   f <a|b> <1-6> lost_steps  : Simulate 3.5° lost steps / stall on joint")
        print("   f <a|b> <1-6> overtemp    : Simulate 85°C thermistor overheating")
        print("   f <a|b> <1-6> overcurrent : Simulate 2.6A ammeter trip")
        print("   clear <a|b>               : Clear active faults on arm")
        print("   status                    : Show live joint angles & temperatures")
        print("   q                         : Quit simulator")
        print("=" * 66)

    # --------------------------------------------------------------------------
    # Serial RX & Command Parser Loop
    # --------------------------------------------------------------------------

    def _arm_io_loop(self, arm: SimulatedArm) -> None:
        while self.running and arm.running:
            try:
                r, _, _ = select.select([arm.master_fd], [], [], 0.05)
                if not r:
                    continue
                chunk = os.read(arm.master_fd, 512).decode("ascii", errors="ignore")
                if not chunk:
                    continue

                arm.rx_buffer += chunk
                while "\n" in arm.rx_buffer:
                    line, arm.rx_buffer = arm.rx_buffer.split("\n", 1)
                    line = line.strip()
                    if line:
                        self._handle_command(arm, line)
            except Exception:
                time.sleep(0.01)

    def _handle_command(self, arm: SimulatedArm, line: str) -> None:
        has_crc = "*" in line
        body = _strip_crc(line.strip(), require_crc=has_crc)
        if body is None:
            self.send_frame(arm, 0, f"ERR 0 {ErrorCode.BAD_CRC.value} BAD_CRC")
            return

        tokens = body.split()
        if not tokens:
            return

        frame_seq = 0
        if tokens[0].startswith("#") and tokens[0][1:].isdigit():
            frame_seq = int(tokens[0][1:])
            tokens = tokens[1:]
            if not tokens:
                return

        verb = tokens[0].upper()
        arg_tokens = tokens[1:]
        seq = frame_seq
        if frame_seq == 0 and arg_tokens and arg_tokens[0].isdigit() and verb in ("PING", "CLEAR_FAULT", "SET_ZERO", "CONFIG", "MOVE", "MOVE_Q"):
            seq = int(arg_tokens[0])
            arg_tokens = arg_tokens[1:]

        with arm.lock:
            # 1. Heartbeat PING
            if verb == "PING":
                arm.last_ping_time = time.time()
                self.send_frame(arm, seq, f"PONG {seq}")
                return

            # 2. Emergency STOP
            if verb == "STOP":
                arm.state = "IDLE"
                arm.target_angles = list(arm.stepper_angles)
                self.send_frame(arm, seq, f"OK {seq} STOP")
                return

            # 3. Clear Fault
            if verb in ("CLEAR_FAULT", "CLEARFAULT"):
                arm.state = "IDLE"
                arm.injected_fault_joint = None
                arm.injected_fault_type = None
                arm.fault_code = 0
                arm.fault_reason = ""
                self.send_frame(arm, seq, f"OK {seq} CLEAR_FAULT")
                return

            # 4. Calibration & Zero / Firmware Configuration
            if verb == "SET_ZERO":
                joint_idx = int(arg_tokens[0]) if arg_tokens and arg_tokens[0].isdigit() else 0
                if joint_idx == 0:
                    arm.stepper_angles = [0.0] * 6
                    arm.target_angles = [0.0] * 6
                    arm.encoder_offsets = [0.0] * 6
                elif 1 <= joint_idx <= 6:
                    arm.stepper_angles[joint_idx - 1] = 0.0
                    arm.target_angles[joint_idx - 1] = 0.0
                    arm.encoder_offsets[joint_idx - 1] = 0.0
                self.send_frame(arm, seq, f"OK {seq} SET_ZERO")
                return

            if verb in ("CFG", "CONFIG", "CFG_JOINT", "CFG_SYS", "CFG_DONE", "RELEASE", "ENGAGE", "SET_SPEED"):
                self.send_frame(arm, seq, f"OK {seq} {verb}")
                return

            # 5. MoveJ Multi-Axis Motion (Protocol 2.1 positional OR legacy J1=.. V=..)
            if verb in ("MOVE", "MOVE_Q"):
                is_quiet = (verb == "MOVE_Q")
                speed_deg_s: Optional[float] = None
                speed_pct = 50.0

                if arm.state == "FAULT":
                    self.send_frame(
                        arm,
                        seq,
                        f"ERR {seq} {ErrorCode.FAULTED.value} FAULTED {arm.fault_reason or 'Fault locked'}",
                    )
                    return

                new_targets = list(arm.target_angles)
                if arg_tokens and "=" not in arg_tokens[0]:
                    # Protocol 2.1: MOVE a1 a2 a3 a4 a5 a6 [speed_deg_s]
                    for idx, val_str in enumerate(arg_tokens[:6]):
                        try:
                            new_targets[idx] = float(val_str)
                        except ValueError:
                            pass
                    if len(arg_tokens) > 6:
                        try:
                            speed_deg_s = max(1.0, float(arg_tokens[6]))
                        except ValueError:
                            pass
                else:
                    for t in arg_tokens:
                        if "=" in t:
                            k, v = t.split("=", 1)
                            k = k.upper()
                            try:
                                if k.startswith("J") and k[1:].isdigit():
                                    j_idx = int(k[1:]) - 1
                                    if 0 <= j_idx < 6:
                                        new_targets[j_idx] = float(v)
                                elif k == "V":
                                    speed_pct = max(1.0, min(100.0, float(v)))
                            except ValueError:
                                pass

                speed_factor = speed_pct / 100.0
                max_time = 0.05
                for j in range(6):
                    dist = abs(new_targets[j] - arm.stepper_angles[j])
                    spd = speed_deg_s if speed_deg_s is not None else (DEFAULT_MAX_SPEEDS[j] * speed_factor)
                    dur = dist / spd if spd > 0 else 0
                    if dur > max_time:
                        max_time = dur

                arm.move_seq = seq
                arm.is_quiet_move = is_quiet
                arm.start_angles = list(arm.stepper_angles)
                arm.target_angles = new_targets
                arm.move_start_time = time.time()
                arm.move_duration = max_time
                arm.state = "MOVING"
                self.send_frame(arm, seq, f"OK {seq} MOVE")
                return

            if verb == "HOME":
                arm.start_angles = list(arm.stepper_angles)
                arm.target_angles = [0.0] * 6
                arm.move_seq = seq
                arm.is_quiet_move = False
                arm.move_start_time = time.time()
                arm.move_duration = 0.4
                arm.state = "HOMING"
                self.send_frame(arm, seq, f"OK {seq} HOME")
                return

            if verb == "GRIPPER":
                self.send_frame(arm, seq, f"OK {seq} GRIPPER")
                return

            if verb == "GET_POS":
                self._send_pos_packet(arm, seq=seq)
                return

            if verb == "GET_STATUS":
                msg = arm.fault_reason or "Ready"
                self.send_frame(arm, seq, f"STATUS {arm.state} {arm.fault_code} 63 0 {msg}")
                return

    # --------------------------------------------------------------------------
    # Motion Profile & Trajectory Interpolation Loop (50 Hz)
    # --------------------------------------------------------------------------

    def _arm_motion_loop(self, arm: SimulatedArm) -> None:
        rate_s = 0.02  # 50 Hz
        while self.running and arm.running:
            time.sleep(rate_s)
            with arm.lock:
                now = time.time()

                # Watchdog check: If moving and ping lost for >150ms -> fault
                if arm.state in ("MOVING", "HOMING") and (now - arm.last_ping_time) > arm.watchdog_timeout_s:
                    arm.state = "FAULT"
                    arm.fault_code = FaultCode.HEARTBEAT_TIMEOUT.value
                    arm.fault_reason = "Heartbeat timeout"
                    self.send_frame(arm, 0, f"STATUS FAULT {arm.fault_code} 63 0 Heartbeat timeout")
                    self.send_frame(arm, arm.move_seq, f"EVT FAULT {arm.fault_code} J1 Heartbeat watchdog expired (>150ms)")
                    continue

                if arm.state in ("MOVING", "HOMING"):
                    elapsed = now - arm.move_start_time
                    frac = min(1.0, elapsed / arm.move_duration) if arm.move_duration > 0 else 1.0

                    # Smooth S-curve interpolation: 3*t^2 - 2*t^3
                    smooth_frac = 3 * (frac ** 2) - 2 * (frac ** 3)
                    for j in range(6):
                        arm.stepper_angles[j] = arm.start_angles[j] + (
                            arm.target_angles[j] - arm.start_angles[j]
                        ) * smooth_frac

                    if frac >= 1.0:
                        arm.stepper_angles = list(arm.target_angles)
                        arm.state = "SETTLING"
                        arm.settling_start_time = now

                elif arm.state == "SETTLING":
                    # 150 ms settling window
                    if (now - arm.settling_start_time) >= 0.150:
                        # Check for injected lost-steps fault
                        if arm.injected_fault_type == "lost_steps" and arm.injected_fault_joint:
                            fj = arm.injected_fault_joint
                            arm.lost_steps[fj - 1] += 155
                            arm.state = "FAULT"
                            arm.fault_code = FaultCode.LOST_STEPS.value
                            arm.fault_reason = f"LOST_STEPS joint {fj} err=3.5deg"
                            loss_str = " ".join(str(x) for x in arm.lost_steps)
                            self.send_frame(arm, 0, f"LOSS {loss_str}")
                            self.send_frame(arm, 0, f"STATUS FAULT {arm.fault_code} 63 0 {arm.fault_reason}")
                            self.send_frame(arm, arm.move_seq, f"EVT FAULT {arm.fault_code} J{fj} LOST_STEPS err=3.5deg")
                        else:
                            arm.state = "IDLE"
                            if not arm.is_quiet_move:
                                self.send_frame(arm, arm.move_seq, f"DONE {arm.move_seq}")

    # --------------------------------------------------------------------------
    # 50 Hz Position Telemetry Loop (POS s1..s6 e1..e6)
    # --------------------------------------------------------------------------

    def _arm_pos_telemetry_loop(self, arm: SimulatedArm) -> None:
        rate_s = 0.02  # 50 Hz
        while self.running and arm.running:
            time.sleep(rate_s)
            with arm.lock:
                self._send_pos_packet(arm)

    def _send_pos_packet(self, arm: SimulatedArm, seq: int = 0) -> None:
        arm.pos_seq = (arm.pos_seq + 1) & 0xFFFF
        stepper_str = " ".join(f"{a:.2f}" for a in arm.stepper_angles)

        # Calculate AS5600 12-bit encoder angles (quantized to 4096 counts = 0.088° per count)
        encoder_angles = []
        for j in range(6):
            base_angle = arm.stepper_angles[j]
            # If lost steps injected on this joint, shift encoder angle by -3.5°
            if arm.injected_fault_type == "lost_steps" and arm.injected_fault_joint == (j + 1):
                base_angle -= 3.5

            # Simulate 12-bit quantization + realistic noise (±0.03°)
            noise = random.uniform(-arm.encoder_noise_deg, arm.encoder_noise_deg)
            quantized = round((base_angle + noise) * 4096.0 / 360.0) * (360.0 / 4096.0)
            encoder_angles.append(quantized)

        encoder_str = " ".join(f"{a:.2f}" for a in encoder_angles)
        self.send_frame(arm, seq, f"POS {stepper_str} {encoder_str}")

    # --------------------------------------------------------------------------
    # 10 Hz Environmental Telemetry Loop (ENV t1..t6 c1..c6)
    # --------------------------------------------------------------------------

    def _arm_env_telemetry_loop(self, arm: SimulatedArm) -> None:
        rate_s = 0.10  # 10 Hz ENV, 2 Hz LOSS
        loss_ticks = 0
        while self.running and arm.running:
            time.sleep(rate_s)
            with arm.lock:
                arm.env_seq = (arm.env_seq + 1) & 0xFFFF

                # Thermistor heating & cooling model
                is_active = (arm.state in ("MOVING", "HOMING", "SETTLING"))
                for j in range(6):
                    target_temp = 38.0 if is_active else 28.0
                    if arm.injected_fault_type == "overtemp" and arm.injected_fault_joint == (j + 1):
                        target_temp = 86.5

                    # Gradual temperature convergence
                    arm.temperatures_c[j] += (target_temp - arm.temperatures_c[j]) * 0.05
                    arm.temperatures_c[j] += random.uniform(-0.1, 0.1)

                # 24V Ammeter current draw model (J2 = NEMA 23 TB6600 up to 4500 mA; J1,J3..J6 = DRV8825)
                for j in range(6):
                    if arm.injected_fault_type == "overcurrent" and arm.injected_fault_joint == (j + 1):
                        oc_ma = 4600.0 if j == 1 else 2650.0
                        arm.currents_ma[j] = oc_ma + random.uniform(-20, 20)
                    elif is_active:
                        base_ma = 2950.0 if j == 1 else 850.0
                        arm.currents_ma[j] = base_ma + random.uniform(-40, 40)
                    else:
                        idle_ma = 1380.0 if j == 1 else 180.0
                        arm.currents_ma[j] = idle_ma + random.uniform(-10, 10)

                temp_str = " ".join(f"{t:.1f}" for t in arm.temperatures_c)
                curr_str = " ".join(f"{c:.0f}" for c in arm.currents_ma)
                self.send_frame(arm, 0, f"ENV {temp_str} {curr_str}")

                loss_ticks += 1
                if loss_ticks >= 5:
                    loss_ticks = 0
                    loss_str = " ".join(str(x) for x in arm.lost_steps)
                    self.send_frame(arm, 0, f"LOSS {loss_str}")

    # --------------------------------------------------------------------------
    # Interactive CLI for Debugging & Fault Injection
    # --------------------------------------------------------------------------

    def _interactive_cli(self) -> None:
        while self.running:
            try:
                line = input("sim> ").strip()
                if not line:
                    continue

                tokens = line.split()
                cmd = tokens[0].lower()

                if cmd in ("q", "quit", "exit"):
                    print("Exiting simulator...")
                    self.cleanup()
                    break

                elif cmd == "status":
                    for name, arm in self.arms.items():
                        with arm.lock:
                            angles_str = ", ".join(f"{a:.1f}°" for a in arm.stepper_angles)
                            temps_str = ", ".join(f"{t:.1f}°C" for t in arm.temperatures_c)
                            print(f"[{name.upper()}] State: {arm.state} | Angles: [{angles_str}] | Temps: [{temps_str}]")

                elif cmd in ("f", "fault"):
                    if len(tokens) < 4:
                        print("Usage: fault <a|b> <joint 1-6> <lost_steps|overtemp|overcurrent>")
                        continue
                    arm_key = f"arm_{tokens[1].lower().replace('arm_', '')}"
                    joint_num = int(tokens[2])
                    fault_kind = tokens[3].lower()

                    if arm_key in self.arms and 1 <= joint_num <= 6:
                        arm = self.arms[arm_key]
                        with arm.lock:
                            arm.injected_fault_joint = joint_num
                            arm.injected_fault_type = fault_kind
                            print(f"[SIMULATOR] Injected {fault_kind} on {arm_key.upper()} Joint {joint_num}.")
                    else:
                        print(f"Invalid arm or joint index.")

                elif cmd == "clear":
                    arm_key = f"arm_{tokens[1].lower().replace('arm_', '')}" if len(tokens) > 1 else None
                    for name, arm in self.arms.items():
                        if arm_key is None or name == arm_key:
                            with arm.lock:
                                arm.injected_fault_joint = None
                                arm.injected_fault_type = None
                                arm.state = "IDLE"
                                print(f"[SIMULATOR] Cleared faults on {name.upper()}.")

                elif cmd == "help":
                    print("Commands:")
                    print("  status                               - Show live positions & status")
                    print("  fault <a|b> <1-6> lost_steps         - Simulate 3.5° encoder slip")
                    print("  fault <a|b> <1-6> overtemp           - Simulate 86.5°C overtemperature")
                    print("  fault <a|b> <1-6> overcurrent        - Simulate 2.6A overcurrent trip")
                    print("  clear [a|b]                          - Clear faults")
                    print("  q                                    - Quit simulator")
                else:
                    print(f"Unknown command: '{cmd}'. Type 'help' for available commands.")

            except (EOFError, KeyboardInterrupt):
                print("\nExiting simulator...")
                self.cleanup()
                break
            except Exception as exc:
                print(f"[SIMULATOR ERROR] {exc}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Collarms Arduino Mega Serial Simulator")
    parser.add_argument("--port-a", default="/tmp/ttyACM0", help="Virtual serial symlink for Arm A")
    parser.add_argument("--port-b", default="/tmp/ttyACM1", help="Virtual serial symlink for Arm B")
    args = parser.parse_args()

    sim = ArduinoSimulator(port_a=args.port_a, port_b=args.port_b)
    sim.run()


if __name__ == "__main__":
    main()
