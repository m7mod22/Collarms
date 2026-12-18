# Tab Report 6 — Options

> **Purpose:** Centralize screen customization, advanced safety toggles (**Predictive Guard** & **Expert Mode**), and **Simulation vs. Real Hardware** connection management inside one clean, scrollable settings panel.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Tab Name** | `Options` |
| **UI Source** | `app/ui/modes/show_hide_mode.py` (`ShowHideMode`) |
| **Layout Structure** | Title + Subtitle above a 3-sub-tab `QTabWidget` (each inside a `QScrollArea`) |
| **Sub-Tabs** | `Show & Hide`, `Safety Options`, `Hardware & Ports` |
| **Persistence** | Saved automatically to `~/.config/robotarm/arms.yaml` via `StorageManager` |

---

## 1. Sub-Tab 1 — `Show & Hide`

Lets operators tailor screen real estate to whatever task — or projector resolution — they are using:

- **3D Digital Twin Toggle:** Switches between the standard **50/50 split** (3D Twin + Tabs) and **full-width mode tabs**.
- **External RViz2 Control Sync:** Stays synchronized with the Twin panel's external RViz2 window button.
- **Lower Terminal Panel Preference:**
  - `4 Terminals (2 CLI Senders + 2 Telemetry Receivers)` — standard default
  - `2 Terminals (Arm A & Arm B Telemetry Receivers Only)`
  - `Hide All Terminals (Maximum Vertical Workspace)`
- **Teach Mode Dynamic Adaptation:**
  - Auto-adapt when the 3D view is hidden
  - Force Side-by-Side (Commands left, Embedded Jog right)
  - Force Vertical Stack (Commands top, Embedded Jog bottom)
- **`Reset Layout to Defaults`:** One click restores the clean factory arrangement.

> **[PHOTO PLACEHOLDER — `tab_06_options_show_hide.png`]**
> - **What to capture:** Screenshot of `Options` → `Show & Hide` showing the 3D twin toggle, terminal radio options, Teach layout controls, and Reset button.
> - **Suggested caption:** *Figure 1 — Show & Hide sub-tab letting operators customize panel visibility and terminal density for control or presentation.*

---

## 2. Sub-Tab 2 — `Safety Options`

Houses the two high-level safety switches controlling `CommandGate` during manual operation:

- **Predictive Collision Guard Checkbox:** Enables/disables pre-move collision checking (`STOP` blocks & `DANGER` prompts) across all jog and move paths.
- **Expert Mode Master Toggle + 3 Independent Nested Capabilities:**
  1. **`Live Slider Drag (25 Hz continuous motion while dragging)`** — streams slider changes smoothly instead of waiting for mouse release (still clamped before any STOP collision edge when Predictive Guard is ON).
  2. **`Skip Danger Zone Confirmation Popups (50–90 mm)`** — allows entering the orange `DANGER` zone without clicking a modal confirmation each time (speed still scales to `0.8×`).
  3. **`Suppress Blocking Warning Popups`** — silences modal warning dialogs only; **actual collision STOP blocking stays enforced by `CommandGate`** whenever Predictive Guard is enabled.

> **[PHOTO PLACEHOLDER — `tab_06_options_safety.png`]**
> - **What to capture:** Screenshot of `Options` → `Safety Options` displaying the Predictive Collision Guard checkbox alongside Expert Mode and its three indented capability toggles.
> - **Suggested caption:** *Figure 2 — Safety Options sub-tab providing granular control over predictive checks and Expert Mode capabilities.*

---

## 3. Sub-Tab 3 — `Hardware & Ports`

Manages the strict boundary between virtual testing and energized physical robots:

| Control | Behavior |
| :--- | :--- |
| **`Simulation Mode`** | Connects virtual `FakeArmLink` arms — zero Arduino hardware required |
| **`Real Operation`** | Requires physical Arduino Mega boards verified with **Protocol 2.1** firmware |
| **`Reconnect Real Hardware`** | Re-attempts USB handshake and Protocol 2.1 verification for Arm A & Arm B |
| **Status Message Label** | Color-coded status: blue (Sim active), green (Real A & B verified), red (error / missing arm) |
| **Hardware Ports (`Arm A`, `Arm B`, `Camera`)** | Combo boxes selecting serial ports (`/dev/ttyACM*`, `/dev/ttyUSB*`) and live camera device (`/dev/video*`) |
| **`Refresh Ports`** | Re-scans currently connected USB serial ports and webcams |

### Strict No-Silent-Fallback Rule

When **`Real Operation`** is selected, Collarms **refuses** to silently switch back to virtual simulation if an Arduino cable is unplugged or firmware fails verification. Operators always see an explicit red status message — ensuring nobody ever thinks they are moving real hardware when they are only moving a simulator (or vice versa).

> **[PHOTO PLACEHOLDER — `tab_06_options_hardware.png`]**
> - **What to capture:** Screenshot of `Options` → `Hardware & Ports` showing the Simulation vs. Real Operation toggle, color-coded connection status, and Arm A / Arm B / Camera port selectors.
> - **Suggested caption:** *Figure 3 — Hardware & Ports sub-tab enforcing explicit Simulation vs. Real Operation selection with Protocol 2.1 verification.*

---

## 4. Settings Persistence

Every checkbox, radio button, and port selection writes immediately to `~/.config/robotarm/arms.yaml` via `StorageManager.save_options()` and restores automatically on next launch via `StorageManager.load_options()`.

---

## Quick Glossary

- **Predictive Guard:** Pre-checking a move *before* sending a single motor pulse to see if it enters a collision zone.
- **Expert Mode:** Optional power-user toggles that speed up manual jogging without turning off core safety gates.
- **Protocol 2.1 Handshake:** The startup check confirming that a connected USB device is genuinely a Collarms Mega running compatible firmware.
- **Silent Fallback:** Quietly switching from real hardware to a simulator on error — intentionally forbidden here for safety.
