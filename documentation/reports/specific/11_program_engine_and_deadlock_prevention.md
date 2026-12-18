# Subsystem Report 11 — Program Engine & Deadlock Prevention

> **Purpose:** Explain how Collarms models two robotic arms working in parallel inside one program file, synchronizes them cleanly without fragile row numbers, and mathematically catches **deadlocks** before either arm ever moves.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Source File** | `app/core/program.py` (`TwoLaneProgram`, `ProgramValidator`, `ProgramRunner`) |
| **Design Rule** | Pure Python (zero Qt imports) — shared cleanly by *Teach* and *Run program* |
| **Identity Strategy** | Every command carries a permanent **UUID** (`id`), never a fragile row index |
| **Motion Execution** | Dispatches strictly through **`CommandGate`** (never directly to serial) |
| **IK Note** | Linear (`MoveL`) and circular (`MoveC`) path generation calls the separate Kinematics/IK service (documented externally) |

---

## 1. The Two-Lane Data Model

A **`TwoLaneProgram`** stores two ordered lists — `arm_a` and `arm_b` — where every row is a `ProgramCommand` belonging to one of five action types:

| Action Type | Purpose | Key Data |
| :--- | :--- | :--- |
| **`POINT`** | Move the arm to a saved joint pose | `joint_angles_deg`, `path_type`, `speed_deg_s`, `speed_mode` |
| **`WAIT`** | Pause this arm for a fixed time | `wait_seconds` |
| **`WAIT_FOR_ARM`** | Wait until partner arm reaches a linked command | `target_arm`, `target_command_id` (UUID), `ON_START` / `ON_FINISH` |
| **`GRIPPER_OPEN`** | Open gripper | `gripper_angle` / mm |
| **`GRIPPER_CLOSE`** | Close gripper to width | `gripper_distance_mm` / `%` |

### Supported Motion Path Types (Conceptual)

- **`POINT_TO_POINT` (`MoveJ`):** Smooth joint-space arc where all 6 joints start and finish together.
- **`LINEAR` (`MoveL`):** Straight-line tool path in 3D space *(computed by the external Kinematics/IK service)*.
- **`CIRCULAR_MIDPOINT` + `CIRCULAR` (`MoveC`):** Two consecutive points defining a curved 3-point arc through a midpoint to the destination *(computed by the external Kinematics/IK service)*.

---

## 2. How Two Parallel Lanes Synchronize

Imagine two chefs working on the same dish: each follows their own recipe list at their own pace, pausing only at explicit handoff steps (*"Wait until Chef A finishes slicing"*).

```mermaid
flowchart LR
    subgraph A["Arm A Lane"]
        A1["1. MoveJ Pick"] --> A2["2. Close Gripper"] --> A3["3. MoveL Handoff"] --> A4["4. Wait for B#2 (ON_FINISH)"] --> A5["5. Open Gripper"]
    end
    subgraph B["Arm B Lane"]
        B1["1. Wait for A#3 (ON_FINISH)"] --> B2["2. Close Gripper"] --> B3["3. MoveJ Place"]
    end
    A3 -.->|"Unblocks B#1"| B1
    B2 -.->|"Unblocks A#4"| A4
```

- **Why UUIDs matter:** If the operator inserts a `Wait` step above `A3` in *Teach*, `A3` becomes row `4` visually — but its hidden **UUID** never changes, so `B1` still waits for the exact right handoff step!

---

## 3. Catching Deadlocks Before Motion (`ProgramValidator`)

What happens if two arms wait on each other in a circle? Both sit frozen forever:

```mermaid
flowchart LR
    A1["Arm A Step 1: Wait for Arm B Step 1"] -.->|"Waiting on"| B1["Arm B Step 1: Wait for Arm A Step 1"]
    B1 -.->|"Cycle = DEADLOCK!"| A1
```

Before saving in *Teach* or running in *Run program*, `ProgramValidator` builds a **dependency graph** combining:
1. **Sequential edges** inside each lane (Step `k+1` depends on Step `k`).
2. **Cross-arm wait edges** (`WAIT_FOR_ARM` pointing to the partner's UUID).

It then runs **graph cycle detection**:
- If **any cycle exists**, validation fails and lists the exact deadlock loop so `deadlock_dialog.py` can warn the user clearly.
- It also flags dangling references (e.g., if a user deleted a step that the other arm was waiting on) before execution begins.

> **[PHOTO PLACEHOLDER — `sub_11_deadlock_example.png`]**
> - **What to capture:** Screenshot of the `deadlock_dialog.py` warning popup triggered by a mutual `Wait for other arm` test program (or a photographed whiteboard sketch of a valid vs. deadlocked two-lane flow).
> - **Suggested caption:** *Figure 1 — ProgramValidator catching a circular wait dependency before either arm is allowed to move.*

---

## 4. `ProgramRunner` Execution Lifecycle

- Maintains two independent execution pointers (Arm A & Arm B) inside a thread-safe state machine: `IDLE`, `RUNNING`, `PAUSED`, `STOPPED`, `FAULT`, `COMPLETED`.
- Checks `CommandGate` health, E-Stop latch, and hardware faults continuously between commands.
- Honors `Loop Execution` and `Global Speed Scaling` without mutating the saved program file on disk.
- Notifies the *Run program* UI cleanly via callbacks so the active row highlight tracks real progress on both lanes simultaneously.

---

## Quick Glossary

- **Deadlock:** A circular waiting trap where Arm A cannot continue until Arm B finishes, and Arm B cannot continue until Arm A finishes.
- **Dependency Graph:** A map of arrows showing which step must happen before another step can proceed.
- **Sync Barrier:** A cross-arm pause ensuring two independent lanes coordinate safely at a handoff point.
- **UUID:** A permanent unique ID string keeping wait links intact even after reordering or deleting rows.
