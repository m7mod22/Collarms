"""Single Command Gate for Dual Robotic Arm System.

Architectural Rules:
- The SINGLE chokepoint for all motion. No UI, runner, or safety node talks to serial directly.
- Evaluates /safety_state (SAFE / SLOW / STOP) on every command:
    SAFE: Passes motion through at commanded speed.
    SLOW: Automatically scales velocity down by slow_speed_scale.
    STOP: Blocks motion, rejects commands, and commands immediate deceleration hold.
- Persistent Emergency Stop (E-Stop) lock.
- ZERO Qt / PySide6 imports. Pure backend logic.
"""

from __future__ import annotations

import logging
import threading
from enum import Enum
from typing import Callable, Dict, List, Optional, Tuple

from app.core.arm_link import BaseArmLink
from app.core.protocol import (
    ClearFaultCommand,
    CommandType,
    JogCommand,
    MoveJointsCommand,
    PingCommand,
    SetSpeedCommand,
    StopCommand,
)

logger = logging.getLogger(__name__)


class SafetyState(str, Enum):
    """Safety state determined by MoveIt2 collision checks and sensor bounds."""
    SAFE = "SAFE"
    SLOW = "SLOW"
    STOP = "STOP"


GateListener = Callable[[SafetyState, bool, float], None]


class CommandGate:
    """Central arbiter for hardware motion commands across both robotic arms."""

    def __init__(
        self,
        arm_links: Dict[str, BaseArmLink],
        slow_speed_scale: float = 0.3,
    ) -> None:
        self._links = arm_links
        self._slow_speed_scale = max(0.05, min(1.0, slow_speed_scale))

        self._safety_state: SafetyState = SafetyState.SAFE
        self._estop_active: bool = False
        self._min_distance_mm: float = 999.0

        self._lock = threading.Lock()
        self._listeners: List[GateListener] = []

    def add_listener(self, listener: GateListener) -> None:
        """Register callback for gate state changes: (safety_state, estop_active, min_distance_mm)."""
        if listener not in self._listeners:
            self._listeners.append(listener)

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

    def set_safety_state(self, state: SafetyState, min_distance_mm: float) -> None:
        """Update safety state from collision monitor or ROS client."""
        with self._lock:
            old_state = self._safety_state
            self._safety_state = state
            self._min_distance_mm = min_distance_mm

            # If transitioning to STOP, command immediate deceleration hold on all arms
            if state == SafetyState.STOP and old_state != SafetyState.STOP:
                logger.warning(
                    f"[CommandGate] Safety state changed to STOP (min dist: {min_distance_mm:.1f}mm). Halting arms."
                )
                self._broadcast_stop()

        self._notify()

    def trigger_estop(self, reason: str = "Operator E-Stop") -> None:
        """Activate Emergency Stop: immediately halts all arms and locks gate."""
        with self._lock:
            self._estop_active = True
            logger.critical(f"[CommandGate] EMERGENCY STOP ACTIVATED: {reason}")
            self._broadcast_stop()

        self._notify()

    def clear_estop(self) -> None:
        """Clear Emergency Stop: operator deliberate recovery action."""
        with self._lock:
            self._estop_active = False
            logger.info("[CommandGate] Emergency Stop cleared by operator.")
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

    # --------------------------------------------------------------------------
    # Command Dispatch Chokepoint
    # --------------------------------------------------------------------------

    def submit_command(self, arm_name: str, command: CommandType) -> Tuple[bool, str]:
        """The single gateway for submitting motion to hardware.

        Returns (accepted: bool, reason: str).
        """
        with self._lock:
            link = self._links.get(arm_name)
            if not link:
                return False, f"Unknown arm identifier: {arm_name}"

            if not link.is_connected:
                return False, f"Arm '{arm_name}' is not connected."

            # Heartbeat PINGs and explicit STOP commands are always allowed through
            if isinstance(command, (PingCommand, StopCommand)):
                link.send(command)
                return True, "Executed"

            # 1. E-Stop Check
            if self._estop_active:
                if isinstance(command, ClearFaultCommand):
                    return False, "Cannot clear faults while E-Stop is active. Release E-Stop first."
                return False, "Command rejected: Emergency Stop is active."

            # 2. Safety State STOP Check
            if self._safety_state == SafetyState.STOP:
                if not isinstance(command, ClearFaultCommand):
                    return False, (
                        f"Command rejected: Inter-arm collision STOP ({self._min_distance_mm:.1f} mm)."
                    )

            # 3. Safety State SLOW Speed Scaling
            final_command = command
            if self._safety_state == SafetyState.SLOW:
                if isinstance(command, MoveJointsCommand):
                    scaled_speed = max(1.0, command.speed_deg_s * self._slow_speed_scale)
                    final_command = MoveJointsCommand(
                        joint_angles_deg=command.joint_angles_deg,
                        speed_deg_s=scaled_speed,
                    )
                    logger.info(
                        f"[{arm_name}] Motion scaled down by SLOW state ({command.speed_deg_s} -> {scaled_speed} deg/s)"
                    )
                elif isinstance(command, JogCommand):
                    scaled_vel = command.velocity_deg_s * self._slow_speed_scale
                    final_command = JogCommand(
                        joint_id=command.joint_id,
                        velocity_deg_s=scaled_vel,
                    )

            # 4. Dispatch to Link
            success = link.send(final_command)
            return success, "Dispatched" if success else "Failed to send to link"
