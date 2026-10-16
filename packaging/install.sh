#!/usr/bin/env bash
# ==============================================================================
# Dual Robotic Arm Control System - Desktop Installation Script
# ==============================================================================
# Installs the desktop application shortcut, launcher binary symlink, and icon
# into user standard XDG directories (~/.local/share/applications and ~/.local/bin).
# ==============================================================================

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAUNCHER_PATH="$PROJECT_ROOT/packaging/launch_app.sh"
ICON_SOURCE="$PROJECT_ROOT/app/ui/resources/icon.png"

APPLICATIONS_DIR="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
ICONS_DIR="${XDG_DATA_HOME:-$HOME/.local/share}/icons"
BIN_DIR="$HOME/.local/bin"

echo "==> Installing Dual Robotic Arm Control System..."

# 1. Ensure launcher script is executable
chmod +x "$LAUNCHER_PATH"

# 2. Create destination directories
mkdir -p "$APPLICATIONS_DIR"
mkdir -p "$ICONS_DIR"
mkdir -p "$BIN_DIR"

# 3. Create symlink in ~/.local/bin for CLI execution
ln -sf "$LAUNCHER_PATH" "$BIN_DIR/robotarm"
echo "  [+] CLI launcher linked: $BIN_DIR/robotarm -> $LAUNCHER_PATH"

# 4. Copy / Link Application Icon
if [ -s "$ICON_SOURCE" ]; then
    cp "$ICON_SOURCE" "$ICONS_DIR/robotarm.png"
    ICON_REF="robotarm"
    echo "  [+] Application icon installed: $ICONS_DIR/robotarm.png"
else
    # Fallback to system generic robotics / application icon if empty
    ICON_REF="applications-engineering"
    echo "  [*] Notice: $ICON_SOURCE is empty; using fallback system icon reference: $ICON_REF"
fi

# 5. Generate tailored .desktop entry with absolute paths
DESKTOP_TARGET="$APPLICATIONS_DIR/robotarm.desktop"
cat <<EOF > "$DESKTOP_TARGET"
[Desktop Entry]
Version=1.0
Type=Application
Name=Dual Arm Controller
GenericName=Robotic Arm Control System
Comment=Precision motion control and collision avoidance for dual robotic arms
Exec=$LAUNCHER_PATH
Icon=$ICON_REF
Terminal=false
Categories=Development;Engineering;Robotics;
StartupNotify=true
StartupWMClass=DualArmController
Keywords=robot;arm;stepper;control;kinematics;moveit;ros2;
EOF

chmod +x "$DESKTOP_TARGET"
echo "  [+] Desktop launcher created: $DESKTOP_TARGET"

# 6. Update desktop database if available
if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "$APPLICATIONS_DIR" >/dev/null 2>&1 || true
    echo "  [+] Desktop database updated."
fi

echo "==> Installation complete!"
echo "    You can now launch the app via your system application menu or run 'robotarm'."
