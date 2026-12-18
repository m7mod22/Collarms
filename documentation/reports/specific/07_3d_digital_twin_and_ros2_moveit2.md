# Subsystem Report 7 — 3D Digital Twin & ROS 2 / MoveIt 2

> **Purpose:** Explain how Collarms renders a live 60 FPS 3D model of both arms inside the desktop window, integrates a live webcam feed and 2D blueprint view, and coordinates with ROS 2 + MoveIt 2 for full-mesh collision checking.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **UI Panel** | `app/ui/widgets/twin_view.py` (`TwinViewWidget`, `PyVistaTwinViewport`, `TwinCanvas`, `CameraFeedWidget`) |
| **ROS 2 Bridge** | `app/core/ros_client.py` (`CollisionCalculator`, `RosClientBridge`) |
| **ROS 2 Workspace** | `ros2_ws/src/` (`arm_description`, `arm_moveit_config`, `arm_collision_monitor`, `arm_bringup`) |
| **Render Rate** | `~60 FPS` (`16 ms` timer) using `actor.user_matrix` transforms |
| **World Separation** | Arm A at `x = -600 mm` (`yaw = 0°`), Arm B at `x = +600 mm` (`yaw = 180°`) — `1.2 m` apart |
| **Current Stand-In Meshes** | Kinova Gen3 6-DOF STL meshes in `arm_description/meshes/` (modular swap for final CAD) |

---

## 1. Why Native In-App PyVista ("Path A") Instead of Embedded RViz2?

Early prototypes tested embedding an external RViz2 window inside PySide6 using X11 `XReparentWindow`. On modern Ubuntu Wayland/Mutter desktops, that approach causes blank windows, focus bugs, and UI deadlocks.

Collarms solves this cleanly with **Path A**:
- **Primary view:** A native **PyVista/VTK 3D viewport** embedded directly inside the Qt app — smooth, flicker-free, and zero window-manager hacks.
- **Secondary inspection:** A **`Launch External RViz2`** button opens standalone RViz2 anytime so professors or engineers can compare the in-app twin side by side against standard ROS 2 visualization.

---

## 2. View Modes Inside the Left Panel

Operators can switch cleanly between three views right in the panel header:

- **`Robot` / `Camera` Toggle:** Flips between the robot visualizer and a live USB webcam feed (`CameraFeedWidget`, port selected in *Options → Hardware & Ports*).
- **`3D View` / `2D Blueprint` Toggle:** Switches between the 3D STL Digital Twin and a lightweight top-down 2D clearance blueprint (`TwinCanvas`).
- **`Start ROS 2 Workspace` / `Stop ROS 2 Workspace`:** Auto-launches on desktop startup (skipped in headless tests) and terminates cleanly when closing the app.
- **`Launch External RViz2`:** Opens standalone RViz2 using `dual_arm.rviz`.

> **[PHOTO PLACEHOLDER — `sub_07_3d_digital_twin.png`]**
> - **What to capture:** Screenshot of the left-side `TwinViewWidget` showing both 3D STL robotic arms facing each other with the `Robot/Camera`, `3D View/2D Blueprint`, `Launch External RViz2`, and `Start/Stop ROS 2 Workspace` buttons.
> - **Suggested caption:** *Figure 1 — Native 60 FPS PyVista/VTK 3D Digital Twin showing both arms positioned relative to the central workcell origin.*

> **[PHOTO PLACEHOLDER — `sub_07_rviz2_comparison.png`]**
> - **What to capture:** Side-by-side screenshot showing Collarms's embedded 3D Twin next to the standalone external RViz2 window in matching poses.
> - **Suggested caption:** *Figure 2 — Live pose parity between the in-app Digital Twin and external ROS 2 RViz2.*

---

## 3. Keeping 3D Rendering Fast & Honest

- **No Polygon Rebuilds per Packet:** Rebuilding 3D tubes/spheres on every serial message freezes Qt. Instead, the STL meshes are loaded **once** at startup and simply repositioned via GPU/VTK **`actor.user_matrix`** transforms at `60 FPS` (`16 ms` interval).
- **Encoder Truth First:** `TwinViewWidget` reads **`encoder_angles_deg`** (actual AS5600 magnetic encoder feedback) ahead of commanded stepper counts, so any lag or drift is immediately visible.
- **URDF Sync Rule:** After editing `robot.urdf`, `robot.srdf`, STL meshes, or `dual_arm.rviz`, running `colcon build` inside `ros2_ws/` keeps `ros2_ws/install/` synchronized with the app's 3D meshes.
- **Standalone Fallback:** If `rclpy` / ROS 2 is not running, `RosClientBridge` seamlessly relies on its built-in Python `CollisionCalculator` so testing never stops.

---

## 4. Hybrid Inter-Arm Collision Pipeline

Collarms combines **two complementary checks** so you get both speed and geometric precision:

```mermaid
flowchart LR
    ENC["Actual Joint Angles (encoder_angles_deg)"] --> ANAL["Analytical CollisionCalculator (Line-Segment Air Gap, Minus 95 mm)"]
    ENC --> JS["ROS 2 /joint_states"]
    JS --> CM["collision_monitor Node (Default 10 Hz)"]
    CM -->|"GetStateValidity"| MG["MoveIt 2 move_group (Full STL Meshes)"]
    MG --> CM
    CM -->|"/safety_state (SAFE / COLLISION / UNKNOWN)"| BRIDGE["RosClientBridge"]
    ANAL -->|"SAFE / CLOSE / DANGER / STOP + mm"| GATE["CommandGate"]
    BRIDGE -->|"COLLISION Latches STOP"| GATE
```

- **Analytical Checker (`CollisionCalculator`):** Measures shortest 3D distance between every link segment on Arm A and every link segment on Arm B, subtracting `47.5 mm × 2 = 95.0 mm` to report the **surface air gap** continuously in millimeters.
- **MoveIt 2 `collision_monitor` Node:** Queries full STL mesh validity via `/check_state_validity` (default `check_rate_hz: 10.0`), publishing `"SAFE"`, `"COLLISION"`, or `"UNKNOWN"` on `/safety_state`. Any MoveIt 2 `COLLISION` latches `SafetyState.STOP` until the arms separate into a safe state. *(Its `/min_distance` topic currently publishes `-1.0` as a placeholder while `CollisionCalculator` supplies the live millimeter distance.)*

---

## 5. Quick Glossary

- **MoveIt 2:** The standard ROS 2 robotics framework used here for full-3D STL mesh collision checking.
- **STL Mesh:** A 3D triangle surface model representing each physical link of the robot arm.
- **`actor.user_matrix`:** A 4×4 transform applied to an already-loaded 3D mesh — moving it cheaply without rebuilding geometry.
- **Wayland:** Ubuntu's modern display server, which restricts cross-app window embedding like `XReparentWindow`.
