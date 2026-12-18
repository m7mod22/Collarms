# Application Shell & Operator Interface

> **Purpose:** Walk through every persistent part of the Collarms desktop window — the Top Toolbar, split-pane layout, 6 Mode Tabs, Bottom Quad Terminals, and the background signal bridge that keeps the screen smooth.

---

## At a Glance

| Component | Source File | Responsibility |
| :--- | :--- | :--- |
| **Main Window Shell** | `app/ui/main_window.py` | Toolbar, splitters, mode tabs, status bar, E-Stop & homing dispatch |
| **Dark Theme Helper** | `app/ui/theme.py` | Dark Qt palette & scroll-area repaint rules preventing white flashes |
| **Quad Terminal Panel** | `app/ui/widgets/terminal_panel.py` | Dual CLI senders + filtered telemetry/safety receivers |
| **3D Digital Twin Panel** | `app/ui/widgets/twin_view.py` | Left-side live 3D robot view, 2D blueprint, camera feed & ROS 2 controls |
| **Window Size** | `1280×800` default (`1150×720` min) | Resizable splitters adapt cleanly to laptops and projectors |

---

## 1. Why the Shell Is Laid Out This Way

A robot operator should never have to hunt across hidden menus to find **Emergency Stop**, check whether the arms are about to collide, or see if hardware is real or simulated. Everything critical stays **pinned at all times**, while specialized tools swap neatly inside the right-hand tab pane.

```mermaid
flowchart TB
    TB["Top Toolbar (Brand | E-Stop | Home All/A/B | Arm States | Health A/B | Collision | SIM/REAL | Live Clock)"]
    subgraph MID["Middle Horizontal Splitter"]
        TWIN["Left Pane: 3D Digital Twin / 2D Blueprint / Camera Feed"]
        TABS["Right Pane: 6 Mode Tabs (Monitor | Manual jog | Teach | Run program | Analytics | Options)"]
    end
    TERM["Bottom Panel: Quad Terminals (4-Pane Default / 2-Pane / Hidden)"]
    SB["Status Bar (Ready / Live Messages)"]

    TB --> MID
    MID --> TERM
    TERM --> SB
```

---

## 2. The Top Toolbar (Always Visible)

From left to right, every badge and button gives instant situational awareness:

| Control | States / Behavior | Why It Matters |
| :--- | :--- | :--- |
| **Logo & `COLLARMS`** | Static brand identity | Immediately identifies the control suite during demos |
| **`EMERGENCY STOP`** | Red checkable latch; changes to **`E-STOP ENGAGED (CLICK TO CLEAR)`** | Immediately halts both arms through `CommandGate` and rejects new motion until cleared |
| **`Home All` / `Home A` / `Home B`** | Direct clickable action buttons | Safely returns both arms sequentially or one arm individually to `0°` |
| **`Arm States`** | `Arm A` & `Arm B` badges (`IDLE`, `MOVING`, `MANUAL`, `RUNNING`, `FAULT`, etc.) | Shows at a glance which arm is busy and what mode it is in |
| **`Arm A Health` / `Arm B Health`** | `Perfect`, `Good`, `Poor`, `Faulty` | Summarizes the latest compiled diagnosis from the *Analytics* tab |
| **`Collision`** | `Far` (green), `Close` (yellow), `Danger` (orange), `Collided!` (red) | Displays real-time surface air-gap zone; tooltip shows exact distance in mm |
| **`SIM` / `REAL` Badge** | Indicates Simulation vs. Real Hardware mode | Prevents mistaking virtual testing for energized physical robots |
| **Live Clock** | `YYYY-MM-DD HH:MM:SS` updated at `1 Hz` | Helpful for correlating events, logs, and recorded photos/videos |

> **[PHOTO PLACEHOLDER — `02_top_toolbar_closeup.png`]**
> - **What to capture:** Cropped close-up screenshot of the entire Top Toolbar showing `COLLARMS`, `EMERGENCY STOP`, Home buttons, Arm States, Health badges, Collision badge, `SIM` badge, and live clock.
> - **Suggested caption:** *Figure 1 — Persistent Top Toolbar keeping Emergency Stop, homing, health, collision state, and hardware mode visible across every tab.*

---

## 3. The 6 Mode Tabs (Right Pane)

Each tab serves one clear operator workflow, with dedicated specific reports:

| Tab | Sub-Tabs | Main Role | Detailed Report |
| :--- | :--- | :--- | :--- |
| **Monitor** | *Monitoring numbers*, *Monitoring graphs* | Live electrical, thermal, torque & lost-step telemetry | [Monitor Tab](../specific/01_tab_monitor.md) |
| **Manual jog** | *Direct manual jog*, *Delta Teleop* | Hands-on joint/Cartesian jogging and physical Delta-Pen control | [Manual Jog Tab](../specific/02_tab_manual_jog.md) |
| **Teach** | — | Author and save two-lane robot programs (no execution) | [Teach Tab](../specific/03_tab_teach.md) |
| **Run program** | — | Load, loop, pause, resume, and monitor saved programs | [Run Program Tab](../specific/04_tab_run_program.md) |
| **Analytics and diagnosis** | *Health & Diagnosis*, *Historical Graphs* | Long-term motor health comparisons & past database replay | [Analytics Tab](../specific/05_tab_analytics_and_diagnosis.md) |
| **Options** | *Show & Hide*, *Safety Options*, *Hardware & Ports* | Layout customization, safety guards, Expert Mode & real-hardware setup | [Options Tab](../specific/06_tab_options.md) |

---

## 4. The Bottom Quad Terminals

Located inside the lower vertical splitter (`app/ui/widgets/terminal_panel.py`), this console lets students and engineers inspect raw communication and send direct text commands without opening a separate Linux terminal:

- **Top row (2 Command Senders):** One input box + port selector (`/dev/ttyACM0`, `/dev/ttyUSB0`, or `FakeArmLink`) + **`Send`** button for each arm.
- **Bottom row (2 Filtered Receivers):** Displays color-coded live messages with toggleable filter checkboxes and an **`Unhide All`** button per arm.
- **4 Routed Channels** (from `TerminalStreamRouter` in `app/core/gate.py`):
  1. `PROTOCOL` — raw serial TX/RX lines
  2. `ENCODER` — AS5600 encoder angles and joint feedback
  3. `TEMP_PWR` — temperatures, currents, and power data
  4. `SYSTEM_SAFETY` — E-Stop alerts, collision transitions, and gate rejections
- **Layout Modes (controlled in *Options*):** `4 Terminals` (default), `2 Terminals` (receivers only), or `Hide All` (maximum screen height for teaching or graphs).
- **Performance Protection:** Messages are queued in memory and flushed in batches so fast `50 Hz` telemetry never freezes the GUI.

> **[PHOTO PLACEHOLDER — `02_quad_terminals.png`]**
> - **What to capture:** Screenshot of the bottom Quad Terminals panel showing the two CLI input bars above the two filtered output streams with live Arm A / Arm B logs.
> - **Suggested caption:** *Figure 2 — Quad Terminal panel exposing raw Protocol 2.1 traffic, encoder streams, thermal/power telemetry, and safety alerts side by side.*

---

## 5. Keeping the Screen Responsive (`BridgeSignals`)

Serial links, ROS 2 callbacks, and the SQLite database writer all run on **background threads**. In Qt/PySide6, touching buttons or labels directly from a background thread causes crashes or freezes.

`MainWindow` solves this with `BridgeSignals`, a lightweight thread-safe signal relay:
- `safety_changed(state, estop, min_dist_mm)` → updates the Collision badge and E-Stop latch.
- `telemetry_received(arm_name, response)` → fans packets out cleanly to the 3D Twin, Monitor, Manual Jog, Teach, and ROS 2 bridge.
- `log_emitted(text)` → appends formatted lines safely to the UI console.

The dark theme (`app/ui/theme.py`) also forces consistent dark `QPalette` colors onto every scroll area and viewport so scrolling never leaves bright white artifacts during live presentations.

---

## 6. Clean Startup & Shutdown Behavior

- **On launch:** Loads saved joint limits and options from `~/.config/robotarm/arms.yaml`, attaches background listeners, starts `RosClientBridge`, and (unless running headless tests) automatically launches the ROS 2 workspace.
- **On exit:** Stops timers, disconnects listeners cleanly, flushes queued telemetry safely, and terminates any managed ROS 2 / RViz2 child processes so nothing hangs in the background.

---

## Quick Glossary

- **Splitter:** A draggable divider bar separating panels (3D view vs. tabs, or workcell vs. terminals) so the operator can resize freely.
- **Latching Button:** A toggle button that stays engaged (like a physical mushroom E-Stop) until explicitly clicked again to release.
- **Thread-Safe Signal:** A safe message box passed from a background worker thread to the GUI thread so the interface never crashes or stutters.
- **Headless Test:** An automated test that checks UI logic without opening a visible desktop window (`QT_QPA_PLATFORM=offscreen`).
