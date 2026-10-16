#!/usr/bin/env bash
# ==============================================================================
# Dual Robotic Arm Control System - Desktop Installation Script
# ==============================================================================
# Installs the desktop application shortcut, launcher binary symlink, and icon:
# 1. In ~/.local/share/applications/ (appears in Ubuntu Application Menu / Dash)
# 2. On ~/Desktop/ (double-clickable icon on your physical desktop screen)
# 3. In ~/.local/bin/ (run via terminal as 'robotarm')
# ==============================================================================

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAUNCHER_PATH="$PROJECT_ROOT/packaging/launch_app.sh"
ICON_PATH="$PROJECT_ROOT/app/ui/resources/icon.png"

APPLICATIONS_DIR="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
ICONS_DIR="${XDG_DATA_HOME:-$HOME/.local/share}/icons"
BIN_DIR="$HOME/.local/bin"
DESKTOP_DIR="$HOME/Desktop"

echo "==> Installing Dual Robotic Arm Control System..."

# 1. Ensure launcher script is executable
chmod +x "$LAUNCHER_PATH"

# 2. Create destination directories
mkdir -p "$APPLICATIONS_DIR"
mkdir -p "$ICONS_DIR"
mkdir -p "$BIN_DIR"

# 3. Create CLI symlink in ~/.local/bin for terminal execution
ln -sf "$LAUNCHER_PATH" "$BIN_DIR/robotarm"
echo "  [+] CLI command linked: $BIN_DIR/robotarm -> $LAUNCHER_PATH"

# 4. Install Application Icon
if [ -s "$ICON_PATH" ]; then
    cp "$ICON_PATH" "$ICONS_DIR/robotarm.png"
    ICON_ENTRY="$ICON_PATH"
    echo "  [+] Application icon installed: $ICONS_DIR/robotarm.png"
else
    ICON_ENTRY="applications-engineering"
    echo "  [*] Using fallback system icon: $ICON_ENTRY"
fi

# 5. Generate .desktop Entry Content
make_desktop_file() {
    cat <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=Dual Arm Controller
GenericName=Robotic Arm Control System
Comment=Precision motion control and collision avoidance for dual robotic arms
Exec=$LAUNCHER_PATH
Icon=$ICON_ENTRY
Terminal=false
Categories=Development;Engineering;Robotics;
StartupNotify=true
StartupWMClass=DualArmController
Keywords=robot;arm;stepper;control;kinematics;moveit;ros2;
EOF
}

# 6. Install to System Application Menu (~/.local/share/applications/)
APP_MENU_ENTRY="$APPLICATIONS_DIR/robotarm.desktop"
make_desktop_file > "$APP_MENU_ENTRY"
chmod +x "$APP_MENU_ENTRY"
echo "  [+] Installed to Applications Menu: $APP_MENU_ENTRY"

# 7. Install to Physical Desktop Screen (~/Desktop/)
if [ -d "$DESKTOP_DIR" ]; then
    DESKTOP_SCREEN_ENTRY="$DESKTOP_DIR/robotarm.desktop"
    make_desktop_file > "$DESKTOP_SCREEN_ENTRY"
    chmod +x "$DESKTOP_SCREEN_ENTRY"
    
    # Mark as trusted in GNOME so it allows direct launching without right-clicking
    if command -v gio >/dev/null 2>&1; then
        gio set "$DESKTOP_SCREEN_ENTRY" metadata::trusted true >/dev/null 2>&1 || true
    fi
    echo "  [+] Desktop screen icon created: $DESKTOP_SCREEN_ENTRY"
fi

# 8. Update desktop database
if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "$APPLICATIONS_DIR" >/dev/null 2>&1 || true
fi

echo ""
echo "==> Installation complete!"
echo "    - Double-click the 'Dual Arm Controller' icon on your Desktop"
echo "    - Or search 'Dual Arm' in your Ubuntu Application Menu"
echo "    - Or type 'robotarm' in any terminal"
