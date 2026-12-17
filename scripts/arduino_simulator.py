#!/usr/bin/env python3
"""Virtual Arduino Mega Serial Simulator for Collarms Dual-Arm System (Protocol 2.1).

Creates two virtual serial devices (using POSIX pseudo-terminals / PTYs)
emulating the Collarms_Firmware_V1 Arduino Mega 2560 + STM32 PCB v2 firmware:
- Baud rate: 250,000 baud, CRC-8 (`*XX`) and `#<seq>` command framing
- 50 Hz POS telemetry (planned angles vs AS5600 12-bit magnetic encoder feedback)
- 20 Hz ENV telemetry (NTC thermistors and STM32 shunt currents)
- Coordinated MoveJ motion profile (starts/arrives together, emits OK then DONE)
- 150 ms deadband settling window with +/-0.5 deg deadband and 3.0 deg lost-steps detection
- Heartbeat watchdog (PING -> PONG, halts if watchdog expires > 150 ms)
- Interactive CLI for real-time status and hardware fault injection
"""

from __future__ import annotations

import argparse
import atexit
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
from typing import Dict, List, Optional

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from app.core.protocol import ALL_JOINTS_MASK, FaultCode, add_crc, crc8  # noqa: E402

DEFAULT_MAX_SPEEDS = [90.0, 75.0, 90.0, 120.0, 120.0, 150.0]


@dataclass
class SimulatedArm:
    name: str
    slave_name: str
    master_fd: int
    symlink_path: str

    state: str = "IDLE"
    fault_code: int = FaultCode.NONE
    valid_mask: int = ALL_JOINTS_MASK
    released_mask: int = 0

    stepper_angles: List[float] = field(default_factory=lambda: [0.0] * 6)
    target_angles: List[float] = field(default_factory=lambda: [0.0] * 6)
    start_angles: List[float] = field(default_factory=lambda: [0.0] * 6)

    encoder_noise_deg: float = 0.03
    temperatures_c: List[float] = field(default_factory=lambda: [28.0 + random.uniform(-0.5, 0.5) for _ in range(6)])
    currents_ma: List[float] = field(default_factory=lambda: [180.0 + random.uniform(-10.0, 10.0) for _ in range(6)])

    move_seq: int = 0
    move_start_time: float = 0.0
    move_duration: float = 0.0
    settling_start_time: float = 0.0
    speed_scale: float = 1.0
    gripper_pct: int = 0

    last_ping_time: float = field(default_factory=time.time)
    watchdog_timeout_s: float = 0.150
    watchdog_armed: bool = False

    injected_fault_joint: Optional[int] = None
    injected_fault_type: Optional[str] = None
    fault_reason: str = ""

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

        attrs = termios.tcgetattr(master_fd)
        attrs[3] = attrs[3] & ~termios.ECHO
        termios.tcsetattr(master_fd, termios.TCSANOW, attrs)

        if os.path.exists(symlink_path) or os.path.islink(symlink_path):
            try:
                os.unlink(symlink_path)
            except Exception:
                pass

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

    def send_body(self, arm: SimulatedArm, body: str) -> None:
        """Append CRC-8 `*XX\\n` and transmit to host."""
        wire = add_crc(body) + "\n"
        try:
            os.write(arm.master_fd, wire.encode("ascii", errors="replace"))
        except (OSError, BlockingIOError):
            pass

    def run(self) -> None:
        threads = []
        for arm in self.arms.values():
            t_io = threading.Thread(target=self._arm_io_loop, args=(arm,), daemon=True)
            t_motion = threading.Thread(target=self._arm_motion_loop, args=(arm,), daemon=True)
            t_pos = threading.Thread(target=self._arm_pos_telemetry_loop, args=(arm,), daemon=True)
            t_env = threading.Thread(target=self._arm_env_telemetry_loop, args=(arm,), daemon=True)
            threads.extend([t_io, t_motion, t_pos, t_env])
            for t in (t_io, t_motion, t_pos, t_env):
                t.start()

        self._print_banner()
        self._interactive_cli()

    def _print_banner(self) -> None:
        print("=" * 66)
        print("       COLLARMS ARDUINO MEGA SERIAL SIMULATOR (Protocol 2.1)    ")
        print("=" * 66)
        for name, arm in self.arms.items():
            print(f" [{name.upper()}] PTY: {arm.slave_name} -> {arm.symlink_path} (250000 baud)")
        print("=" * 66)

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

    def _send_status(self, arm: SimulatedArm, text: str = "") -> None:
        suffix = f" {text}" if text else ""
        self.send_body(
            arm,
            f"STATUS {arm.state} {int(arm.fault_code)} {arm.valid_mask} {arm.released_mask}{suffix}",
        )

    def _handle_command(self, arm: SimulatedArm, line: str) -> None:
        star_idx = line.rfind("*")
        if star_idx <= 0:
            self.send_body(arm, "ERR 0 20 BAD_CRC")
            return
        body, crc_hex = line[:star_idx], line[star_idx + 1:]
        try:
            expected_crc = int(crc_hex, 16)
        except ValueError:
            self.send_body(arm, "ERR 0 20 BAD_CRC")
            return
        if len(crc_hex) != 2 or crc8(body.encode("ascii", errors="replace")) != expected_crc:
            self.send_body(arm, "ERR 0 20 BAD_CRC")
            return

        tokens = body.split()
        if not tokens or not tokens[0].startswith("#"):
            self.send_body(arm, "ERR 0 10 SYNTAX")
            return
        try:
            seq = int(tokens[0][1:])
        except ValueError:
            self.send_body(arm, "ERR 0 10 SYNTAX")
            return

        if len(tokens) < 2:
            self.send_body(arm, f"ERR {seq} 10 SYNTAX")
            return

        verb = tokens[1].upper()
        args = tokens[2:]

        with arm.lock:
            if verb == "PING":
                arm.watchdog_armed = True
                arm.last_ping_time = time.time()
                self.send_body(arm, f"PONG {seq}")
                return

            if verb == "STOP":
                arm.target_angles = list(arm.stepper_angles)
                if arm.state != "FAULT":
                    arm.state = "STOPPED"
                self.send_body(arm, f"OK {seq} STOP")
                self._send_status(arm)
                return

            if verb == "GET_POS":
                self.send_body(arm, f"OK {seq} GET_POS")
                self._send_pos_packet(arm)
                return

            if verb == "GET_STATUS":
                self.send_body(arm, f"OK {seq} GET_STATUS")
                self._send_status(arm, arm.fault_reason)
                return

            if verb == "SET_SPEED" and args:
                arm.speed_scale = max(0.01, min(1.0, float(args[0])))
                self.send_body(arm, f"OK {seq} SET_SPEED")
                return

            if verb == "CLEAR_FAULT":
                arm.state = "STOPPED"
                arm.fault_code = FaultCode.NONE
                arm.injected_fault_joint = None
                arm.injected_fault_type = None
                arm.fault_reason = ""
                self.send_body(arm, f"OK {seq} CLEAR_FAULT")
                self._send_status(arm)
                return

            if arm.state == "FAULT":
                self.send_body(arm, f"ERR {seq} 25 FAULTED")
                return

            if verb == "CFG":
                self.send_body(arm, f"OK {seq} CFG")
                return

            if verb == "CFG_SYS":
                if args:
                    arm.watchdog_timeout_s = max(0.1, min(1.0, float(args[0]) / 1000.0))
                self.send_body(arm, f"OK {seq} CFG_SYS")
                return

            if verb == "CFG_DONE":
                arm.state = "IDLE"
                arm.valid_mask = ALL_JOINTS_MASK
                self.send_body(arm, f"OK {seq} CFG_DONE")
                self._send_status(arm)
                return

            if verb == "MOVE":
                if len(args) != 7:
                    self.send_body(arm, f"ERR {seq} 10 SYNTAX expected 7 numbers")
                    return
                new_targets = [float(x) for x in args[:6]]
                lead_speed = max(1.0, float(args[6])) * arm.speed_scale
                max_delta = max(abs(new_targets[j] - arm.stepper_angles[j]) for j in range(6))
                dur = max(0.05, max_delta / lead_speed) if max_delta > 0 else 0.05

                arm.move_seq = seq
                arm.start_angles = list(arm.stepper_angles)
                arm.target_angles = new_targets
                arm.move_start_time = time.time()
                arm.move_duration = dur
                arm.state = "MOVING"
                self.send_body(arm, f"OK {seq} MOVE")
                self._send_status(arm)
                return

            if verb == "HOME":
                arm.start_angles = list(arm.stepper_angles)
                arm.target_angles = [0.0] * 6
                arm.move_seq = seq
                arm.move_start_time = time.time()
                arm.move_duration = 0.5
                arm.state = "HOMING"
                self.send_body(arm, f"OK {seq} HOME")
                self._send_status(arm)
                return

            if verb == "GRIPPER":
                if args:
                    arm.gripper_pct = max(0, min(100, int(args[0])))
                self.send_body(arm, f"OK {seq} GRIPPER")
                return

            if verb == "RELEASE":
                j = int(args[0]) if args else 0
                if j == 0:
                    arm.released_mask = ALL_JOINTS_MASK
                elif j == 2:
                    arm.released_mask |= 0x02
                elif 1 <= j <= 6:
                    arm.released_mask |= 0x3D
                self.send_body(arm, f"OK {seq} RELEASE")
                self._send_status(arm)
                return

            if verb == "ENGAGE":
                j = int(args[0]) if args else 0
                if j == 0:
                    arm.released_mask = 0
                elif j == 2:
                    arm.released_mask &= ~0x02
                elif 1 <= j <= 6:
                    arm.released_mask &= ~0x3D
                self.send_body(arm, f"OK {seq} ENGAGE")
                self._send_status(arm)
                return

            if verb == "STEP_RAW" and len(args) == 2:
                j_id = int(args[0])
                steps = int(args[1])
                before = arm.stepper_angles[j_id - 1]
                after = before + steps / 88.8889
                self.send_body(arm, f"OK {seq} STEP_RAW")
                self.send_body(arm, f"CAL {j_id} {steps} {before:.2f} {after:.2f}")
                return

            self.send_body(arm, f"ERR {seq} 12 UNKNOWN_CMD")

    def _arm_motion_loop(self, arm: SimulatedArm) -> None:
        while self.running and arm.running:
            time.sleep(0.02)
            with arm.lock:
                now = time.time()
                if arm.watchdog_armed and arm.state != "FAULT" and (now - arm.last_ping_time) > arm.watchdog_timeout_s:
                    arm.state = "FAULT"
                    arm.fault_code = FaultCode.HEARTBEAT_TIMEOUT
                    arm.fault_reason = "heartbeat timeout"
                    self._send_status(arm, arm.fault_reason)
                    continue

                if arm.state in ("MOVING", "HOMING"):
                    elapsed = now - arm.move_start_time
                    frac = min(1.0, elapsed / arm.move_duration) if arm.move_duration > 0 else 1.0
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
                    if (now - arm.settling_start_time) >= 0.150:
                        if arm.injected_fault_type == "lost_steps" and arm.injected_fault_joint:
                            fj = arm.injected_fault_joint
                            arm.state = "FAULT"
                            arm.fault_code = FaultCode.LOST_STEPS
                            arm.fault_reason = f"lost steps j{fj}"
                            self._send_status(arm, arm.fault_reason)
                        else:
                            arm.state = "IDLE"
                            if arm.move_seq > 0:
                                self.send_body(arm, f"DONE {arm.move_seq}")
                                arm.move_seq = 0
                            self._send_status(arm)

    def _arm_pos_telemetry_loop(self, arm: SimulatedArm) -> None:
        while self.running and arm.running:
            time.sleep(0.02)
            with arm.lock:
                self._send_pos_packet(arm)

    def _send_pos_packet(self, arm: SimulatedArm) -> None:
        stepper_str = " ".join(f"{a:.2f}" for a in arm.stepper_angles)
        encoder_angles = []
        for j in range(6):
            base_angle = arm.stepper_angles[j]
            if arm.injected_fault_type == "lost_steps" and arm.injected_fault_joint == (j + 1):
                base_angle -= 3.5
            noise = random.uniform(-arm.encoder_noise_deg, arm.encoder_noise_deg)
            quantized = round((base_angle + noise) * 4096.0 / 360.0) * (360.0 / 4096.0)
            encoder_angles.append(quantized)
        encoder_str = " ".join(f"{a:.2f}" for a in encoder_angles)
        self.send_body(arm, f"POS {stepper_str} {encoder_str}")

    def _arm_env_telemetry_loop(self, arm: SimulatedArm) -> None:
        while self.running and arm.running:
            time.sleep(0.05)
            with arm.lock:
                is_active = arm.state in ("MOVING", "HOMING", "SETTLING")
                for j in range(6):
                    target_temp = 38.0 if is_active else 28.0
                    if arm.injected_fault_type == "overtemp" and arm.injected_fault_joint == (j + 1):
                        target_temp = 86.5
                    arm.temperatures_c[j] += (target_temp - arm.temperatures_c[j]) * 0.05
                    arm.temperatures_c[j] += random.uniform(-0.1, 0.1)

                    if arm.injected_fault_type == "overcurrent" and arm.injected_fault_joint == (j + 1):
                        arm.currents_ma[j] = 2650.0 + random.uniform(-20, 20)
                    elif is_active:
                        arm.currents_ma[j] = 850.0 + random.uniform(-40, 40)
                    else:
                        arm.currents_ma[j] = 180.0 + random.uniform(-10, 10)

                temp_str = " ".join(f"{t:.1f}" for t in arm.temperatures_c)
                curr_str = " ".join(f"{c:.0f}" for c in arm.currents_ma)
                self.send_body(arm, f"ENV {temp_str} {curr_str}")

    def _interactive_cli(self) -> None:
        while self.running:
            try:
                line = input("sim> ").strip()
                if not line:
                    continue
                tokens = line.split()
                cmd = tokens[0].lower()
                if cmd in ("q", "quit", "exit"):
                    self.cleanup()
                    break
                elif cmd == "status":
                    for name, arm in self.arms.items():
                        with arm.lock:
                            angles_str = ", ".join(f"{a:.1f} deg" for a in arm.stepper_angles)
                            print(f"[{name.upper()}] State: {arm.state} | Angles: [{angles_str}]")
                elif cmd in ("f", "fault") and len(tokens) >= 4:
                    arm_key = f"arm_{tokens[1].lower().replace('arm_', '')}"
                    joint_num = int(tokens[2])
                    fault_kind = tokens[3].lower()
                    if arm_key in self.arms and 1 <= joint_num <= 6:
                        with self.arms[arm_key].lock:
                            self.arms[arm_key].injected_fault_joint = joint_num
                            self.arms[arm_key].injected_fault_type = fault_kind
                elif cmd == "clear":
                    for arm in self.arms.values():
                        with arm.lock:
                            arm.injected_fault_joint = None
                            arm.injected_fault_type = None
                            arm.fault_code = FaultCode.NONE
                            arm.state = "IDLE"
            except (EOFError, KeyboardInterrupt):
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
