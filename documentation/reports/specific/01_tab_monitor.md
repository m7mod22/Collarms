# Tab Report 1 — Monitor

> **Purpose:** Show operators, students, and professors what every motor on both robotic arms is doing electrically, thermally, and mechanically in real time — without slowing down the desktop app or losing past history.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Tab Name** | `Monitor` |
| **Sub-Tabs** | `Monitoring numbers` and `Monitoring graphs` |
| **UI Source** | `app/ui/modes/monitor_mode.py` |
| **Backend Engine** | `app/core/telemetry.py` (`TelemetryManager` + SQLite `history.db`) |
| **Supply Voltage** | **24 V** (`arm_controller_24v` PCB v2; `monitoring.voltage_v: 24.0`) |
| **Sampling / Flush** | `3.0 Hz` DB recording, `300 s` background flush, `30` days / `1500 MB` retention |

---

## 1. Why It Exists

Stepper arms rarely fail without warning. Before a joint stalls or overheats, you see rising **current (A)**, climbing **temperature (°C)**, higher **power draw (W)**, or creeping **lost steps**. The *Monitor* tab turns raw `ENV` (`20 Hz`) and `LOSS` (`2 Hz`) packets from both arms into clean cards and fixed-scale graphs that are easy to read at a glance.

---

## 2. Sub-Tab 1 — `Monitoring numbers`

Displays live numeric telemetry separated into **Arm A** and **Arm B** groups (each labeled with the configured supply voltage, e.g., `24V Supply`):

- **Total Arm Power (per arm):** Shows the electrical power consumed by Arm A and Arm B *separately* (never summed blindly), so you can spot which arm is working harder.
- **12 Motor Cards (6 per arm):** Each card shows:
  - **Current (A)** — measured by the STM32 Blue Pill `0.2 Ω` low-side shunts in real mode (or simulated model in `--fake` mode).
  - **Power (W)** — electrical power drawn by that joint (`V × I`).
  - **Temperature (°C)** — read from the motor's `NTC B3950` thermistor (`A0–A5`).
  - **Estimated Torque (N·m)** — scales cleanly with large numbers so labels do not clip.
  - **Health Badge** — synced directly from the compiled diagnosis report in *Analytics and diagnosis* (`PERFECT`, `GOOD`, `POOR`, `FAULTY`).

> **[PHOTO PLACEHOLDER — `tab_01_monitor_numbers.png`]**
> - **What to capture:** Screenshot of `Monitor` → `Monitoring numbers` showing both Arm A and Arm B telemetry panels with total arm power and all 12 motor cards visible.
> - **Suggested caption:** *Figure 1 — Monitoring Numbers view displaying per-arm total power alongside live current, temperature, torque, and health for all 12 joints.*

---

## 3. Sub-Tab 2 — `Monitoring graphs`

Plots **14 PyQtGraph charts** (7 per arm): six individual joint charts (**J1–J6**) plus a **7th locked Total Power chart** underneath each arm.

### Controls

| Control | Options | What It Does |
| :--- | :--- | :--- |
| **Info Type** | `Ampere`, `Temperature`, `Power`, `Lost Steps` | Switches all 12 individual joint charts simultaneously |
| **Timeline** | `Last minute`, `Last 10 minutes`, `Last hour`, `Last day`, `Last week`, `Last month`, `Last 3 months`, `Last 6 months`, `Last program cycle` | Selects how far back the X-axis reaches — or compares repeated program cycles |
| **`⏸ Pause Recording`** | Toggle button | Pauses or resumes saving telemetry into `history.db` |
| **`🗑 Clear History`** | Action button | Permanently wipes stored records and resets graph history (after confirmation) |

### Fixed, Non-Auto-Zooming Axes (Crucial for Presentations)

Graphs **do not auto-zoom**, so a tiny `0.1 A` noise ripple never looks like an emergency spike:

| Metric / Chart | Fixed Y-Axis Range | Notes |
| :--- | :--- | :--- |
| **J1, J3, J4, J5, J6 — Ampere** | `0 – 3.0 A` | Matches `DRV8825` driver range |
| **J2 — Ampere** | `0 – 4.5 A` | Matches high-torque `NEMA 23` / `TB6600` (`4500 mA` OCP) |
| **J1, J3, J4, J5, J6 — Power** | `0 – 72 W` | `24 V × 3.0 A` |
| **J2 — Power** | `0 – 108 W` | `24 V × 4.5 A` |
| **Total Arm Power (7th graph)** | **Always `0 – 240 W`** | Locked to `Total Power (W)` regardless of Info Type selector |
| **Temperature / Lost Steps** | Fixed YAML limits | Prevents jittery rescaling during live demos |

### `Last program cycle` 3-Cycle Overlay

Choosing **`Last program cycle`** switches the X-axis to **`Cycle Progress (%)` (`0–100%`)** and overlays up to the last **3 completed runs** at full, medium, and dim brightness. Students can immediately see if a joint starts drawing more current on repeat runs.

> **[PHOTO PLACEHOLDER — `tab_01_monitor_graphs.png`]**
> - **What to capture:** Screenshot of `Monitor` → `Monitoring graphs` showing the Info Type & Timeline bar, Pause/Clear buttons, joint charts, and the locked `Total Power (W)` 7th chart.
> - **Suggested caption:** *Figure 2 — Fixed-scale monitoring charts with a locked 0–240 W Total Power graph per arm and selectable historical timelines.*

---

## 4. Behind the Scenes (How It Stays Smooth)

```mermaid
flowchart LR
    RX["ENV (20 Hz) & LOSS (2 Hz) Packets"] --> RAM["In-Memory Ring Buffer (Fast Live View)"]
    RAM --> UI["Qt UI Timer (Smooth Updates, No SetTitle Churn)"]
    RAM --> BG["Background Queue (3.0 Hz Sampling)"]
    BG --> DB["SQLite history.db (Flush Every 300 s, Never on GUI Thread)"]
    DB -->|"Queried Once per Timeline Change or Flush"| UI
```

- **Why it never stutters:** SQLite disk writes (`flush`) and database cleanup (`VACUUM`) run strictly on a **background thread**, never blocking the Qt GUI thread.
- **No fake lines across downtime:** When querying long timelines, gaps where the robot was powered off insert `NaN` breaks so charts show honest blank spaces instead of misleading straight lines.
- **Sim vs. Real honesty:** On real hardware arms, Monitor strictly reflects actual incoming STM32/Mega telemetry rather than synthetic curves.

---

## 5. Edge Cases & Safety Links

- If a motor thermistor disconnects or reports open/short (`x` in Protocol 2.1 `ENV`), the UI flags missing data rather than inventing `0 °C`.
- High current or temperature readings also trigger independent hardware/firmware protection inside the STM32 and Mega (see [Dual-MCU Firmware](../specific/10_dual_mcu_firmware_and_pcb_v2_hardware.md)).
- For deeper past-timestamp playback, jump to [Analytics & Diagnosis Tab](./05_tab_analytics_and_diagnosis.md).

---

## Quick Glossary

- **Rolling Window:** A live chart window (e.g., last 60 seconds) where old samples slide off the left as new ones arrive on the right.
- **Lost Steps:** Cumulative microsteps where the magnetic encoder noticed the motor lagged behind the commanded pulse count (corrected by firmware).
- **Ring Buffer:** A fixed-size memory queue that overwrites the oldest reading when full so RAM usage stays flat forever.
- **`NaN` Gap:** A "Not a Number" marker telling the plotter to lift the pen during offline periods.
