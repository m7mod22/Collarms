"""Application entry point for Dual Robotic Arm Control System.

Wires everything:
- Loads config from ~/.config/robotarm/arms.yaml via storage.py
- Parses command-line arguments (--fake, --config, --port-a, --port-b)
- Initializes hardware links (SerialArmLink or FakeArmLink)
- Initializes CommandGate chokepoint
- Applies Qt style.qss and icon
- Starts Qt event loop
"""

from __future__ import annotations

import argparse
import logging
import os
import sys
from pathlib import Path

# Ensure project root is in sys.path
PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from PySide6.QtCore import Qt
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QApplication

from app.core import storage
from app.core.arm_link import BaseArmLink, FakeArmLink, SerialArmLink
from app.core.gate import CommandGate
from app.ui.main_window import MainWindow

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] (%(name)s) %(message)s",
)
logger = logging.getLogger("Collarms")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Collarms - Dual Robotic Arm Control System",
    )
    parser.add_argument(
        "--fake",
        action="store_true",
        help="Run in software simulation mode using FakeArmLink (no serial hardware required)",
    )
    parser.add_argument(
        "--port-a",
        type=str,
        default=None,
        help="Override serial port for Arm A (e.g. /dev/ttyACM0)",
    )
    parser.add_argument(
        "--port-b",
        type=str,
        default=None,
        help="Override serial port for Arm B (e.g. /dev/ttyACM1)",
    )
    return parser.parse_args()


def load_stylesheet() -> str:
    qss_path = PROJECT_ROOT / "app" / "ui" / "resources" / "style.qss"
    if qss_path.exists():
        try:
            with open(qss_path, "r", encoding="utf-8") as f:
                return f.read()
        except Exception as exc:
            logger.warning(f"Could not read style.qss: {exc}")
    return ""


def main() -> int:
    args = parse_args()
    logger.info("Initializing Collarms Control System...")

    # 1. Load Configuration
    config = storage.load_config()
    system_cfg = config.get("system", {})
    serial_cfg = config.get("serial", {})
    safety_cfg = config.get("safety", {})
    arms_cfg = config.get("arms", {})
    slow_speed_scale = float(safety_cfg.get("slow_speed_scale", 0.3))
    hb_timeout_ms = int(system_cfg.get("heartbeat_timeout_ms", 150))
    ocp_ma = system_cfg.get("ocp_ma")
    ocp_ma_int = int(ocp_ma) if ocp_ma is not None else None

    port_a = args.port_a or serial_cfg.get("arm_a", {}).get("port", "/dev/ttyACM0")
    port_b = args.port_b or serial_cfg.get("arm_b", {}).get("port", "/dev/ttyACM1")
    baud_a = int(serial_cfg.get("arm_a", {}).get("baudrate", 250000))
    baud_b = int(serial_cfg.get("arm_b", {}).get("baudrate", 250000))

    # 2. Instantiate Hardware Links
    arm_links: dict[str, BaseArmLink] = {}

    if args.fake:
        logger.info("Starting in FAKE / SIMULATION mode (--fake).")
        arm_links["arm_a"] = FakeArmLink("arm_a")
        arm_links["arm_b"] = FakeArmLink("arm_b")
    else:
        logger.info(f"Connecting to hardware: Arm A -> {port_a}, Arm B -> {port_b}")
        link_a = SerialArmLink(
            "arm_a",
            port=port_a,
            baudrate=baud_a,
            arm_cfg=arms_cfg.get("arm_a"),
            hb_timeout_ms=hb_timeout_ms,
            ocp_ma=ocp_ma_int,
        )
        link_b = SerialArmLink(
            "arm_b",
            port=port_b,
            baudrate=baud_b,
            arm_cfg=arms_cfg.get("arm_b"),
            hb_timeout_ms=hb_timeout_ms,
            ocp_ma=ocp_ma_int,
        )

        # Attempt to connect; if ports don't exist, offer fallback to fake simulation
        connected_a = link_a.connect()
        connected_b = link_b.connect()

        if not connected_a or not connected_b:
            logger.warning(
                "Hardware serial ports not found or failed to connect. Falling back to FakeArmLink simulation."
            )
            link_a.disconnect()
            link_b.disconnect()
            arm_links["arm_a"] = FakeArmLink("arm_a")
            arm_links["arm_b"] = FakeArmLink("arm_b")
        else:
            arm_links["arm_a"] = link_a
            arm_links["arm_b"] = link_b

    # Ensure links are connected
    for name, link in arm_links.items():
        if not link.is_connected:
            link.connect()

    # 3. Create Command Gate
    gate = CommandGate(arm_links=arm_links, slow_speed_scale=slow_speed_scale)

    # 4. Initialize Qt Application
    app = QApplication(sys.argv)
    app.setApplicationName("Collarms")
    app.setOrganizationName("Collarms")

    # Set icon
    icon_path = PROJECT_ROOT / "app" / "ui" / "resources" / "Collarms_logo.jpeg"
    if not icon_path.exists():
        icon_path = PROJECT_ROOT / "app" / "ui" / "resources" / "icon.png"
    if icon_path.exists():
        app.setWindowIcon(QIcon(str(icon_path)))

    # Apply Dark Industrial Theme & Palette (prevents light/white fallback framing)
    from app.ui.theme import apply_dark_palette

    apply_dark_palette(app)
    stylesheet = load_stylesheet()
    if stylesheet:
        app.setStyleSheet(stylesheet)

    # 5. Build and Show Main Window Shell (Maximized for full screen workstation usage)
    window = MainWindow(gate=gate, arm_links=arm_links)
    window.showMaximized()

    # 6. Run Event Loop & Cleanup on Exit
    try:
        exit_code = app.exec()
    finally:
        logger.info("Shutting down ROS 2 workspace and hardware links...")
        if hasattr(window, "twin_view"):
            window.twin_view._stop_workspace()
        for link in arm_links.values():
            link.disconnect()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
