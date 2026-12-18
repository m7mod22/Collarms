# Tab Report 5 — Analytics and Diagnosis

> **Purpose:** Turn weeks or months of stored motor data into plain-English **health ratings, degradation trends, and interactive past-timestamp replay** — so students and professors can diagnose wear or inspect any past Delta-Pen operation.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Tab Name** | `Analytics and diagnosis` |
| **Sub-Tabs** | `Health & Diagnosis` and `Historical Graphs` |
| **UI Sources** | `app/ui/modes/analytics_mode.py`, `app/ui/widgets/historical_graphs_panel.py` |
| **Backend Engine** | `app/core/telemetry.py` (`TelemetryManager` + SQLite `history.db`) |
| **Compile Schedule** | Startup, every `1 hour`, manual **`Compile Now`**, period change, and shutdown |

---

## 1. Sub-Tab 1 — `Health & Diagnosis`

Compares each motor's **early baseline** readings against its **recent window** readings across a chosen period, and matches them against built-in **rated motor datasheet profiles**.

### Motor Datasheet Profiles (`app/core/telemetry.py`)

| Joints | Motor Model | Nominal / Max Current | Nominal / Warn / Fault Temp | Lost Steps (Warn / Fault per hr) |
| :--- | :--- | :--- | :--- | :--- |
| **J1, J3, J4** | `NEMA 17 (5 kg·cm)` | `1600 / 2600 mA` | `55 / 65 / 80 °C` | `10 / 40` |
| **J2** | `NEMA 23 (15 kg·cm)` | `3500 / 4500 mA` | `60 / 70 / 85 °C` | `10 / 40` |
| **J5, J6** | `NEMA 17 (3 kg·cm)` | `1200 / 2000 mA` | `52 / 62 / 78 °C` | `10 / 40` |

### What Each of the 12 Diagnosis Cards Shows

- **Health State:** `PERFECT`, `GOOD`, `POOR`, or `FAULTY` (rolled up to the Top Toolbar's `Arm A Health` / `Arm B Health` badges and synced to *Monitor* motor cards).
- **Condition Trend:** `HEALTHIER`, `STABLE`, `DEGRADING`, or `EXTREMELY DEGRADING`.
- **Plain-English "Why":** Explains *why* the rating was assigned by comparing early vs. recent averages (temperature, current, and lost steps/hour).
- **Period Selector (`DIAGNOSIS_PERIOD_SPECS`):**
  - `1 Day` (first hour vs. last hour)
  - `1 Week` (first day vs. last day)
  - `1 Month` (first day vs. last day)
  - `3 Months` (first day vs. last day)
  - `6 Months` (first day vs. last day)
- **`Compile Now` Button + `Last Compiled` Timestamp:** Triggers an immediate re-evaluation anytime without waiting for the hourly timer.

> **Why not recompile at 10 Hz?** Health trends change over hours and days, not milliseconds. Compiling once at startup, hourly, manually, and at shutdown keeps CPU usage near zero and avoids unnecessary database reads.

> **[PHOTO PLACEHOLDER — `tab_05_health_diagnosis.png`]**
> - **What to capture:** Screenshot of `Analytics and diagnosis` → `Health & Diagnosis` showing the system status header, Period dropdown, `Compile Now` button, and the 12 joint diagnosis cards.
> - **Suggested caption:** *Figure 1 — Health & Diagnosis sub-tab comparing early vs. recent averages against rated motor datasheet profiles with plain-English explanations.*

---

## 2. Sub-Tab 2 — `Historical Graphs`

A DVR-style **playback player** for past sensor data stored in SQLite `history.db`, completely decoupled from live monitoring so scrubbing through months of data never disrupts real-time control.

### Controls

| Control | Options | Purpose |
| :--- | :--- | :--- |
| **Info Type** | `Ampere`, `Temperature`, `Power`, `Lost Steps` | Selects which metric to plot across all 12 joints (Total Power remains locked `0–240 W`) |
| **Window** | `1 minute`, `10 minutes`, `1 hour`, `1 day`, `Full Range` | Controls visible time span around the playback cursor |
| **Speed** | `1x`, `5x`, `15x`, `60x`, `300x` | Controls replay playback speed |
| **Operation Selector** | Dropdown of saved Delta-Pen sessions | Jumps straight to the exact start/end timestamps of any recorded Delta-Pen operation |
| **Start / End Range + `Load DB Range` / `↻`** | Date/time pickers | Loads a custom time slice from `history.db` |
| **Timeline Scrubber + `▶ Start` / `⏸ Pause` / `↺ Reset`** | Interactive play controls | Scrubs or animates smoothly through historical events |

```mermaid
flowchart LR
    OP["Delta-Pen Operation History (teleop_operations.json)"] -->|"Jump to Start/End"| PANEL["HistoricalGraphsPanel"]
    DB["SQLite history.db"] -->|"Cached Slice Query (with NaN Offline Gaps)"| PANEL
    PANEL --> PLAY["Smooth Playback (1x to 300x) & Scrubber"]
```

> **[PHOTO PLACEHOLDER — `tab_05_historical_graphs.png`]**
> - **What to capture:** Screenshot of `Analytics and diagnosis` → `Historical Graphs` showing the metric/window/speed selectors, Operation dropdown, scrubber bar, and replayed plots.
> - **Suggested caption:** *Figure 2 — Historical Graphs DVR-style replay allowing fast inspection of any past time window or recorded Delta-Pen operation.*

---

## 3. Data Integrity Rules

- Missing offline intervals are plotted as **`NaN` gaps** (blank spaces), never straight bridges connecting separate sessions.
- Cached range slices avoid re-querying SQLite on every animation tick.
- `on_telemetry()` inside `AnalyticsMode` is intentionally a no-op so real-time `50 Hz` packets never trigger heavy recomputation on the UI thread.

---

## Quick Glossary

- **Baseline Window:** The earliest slice of data in a selected period (e.g., Day 1) used as a healthy reference point.
- **Condition Trend:** Direction of change — whether a motor is running cooler/smoother or hotter/harder over time.
- **Datasheet Profile:** Rated safe current and temperature limits defined for each motor size (`NEMA 17` vs. `NEMA 23`).
- **Scrubber:** A draggable timeline slider (like a video progress bar) that moves through past recorded data.
