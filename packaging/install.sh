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
mkdir -p "$ICONS_DIR/hicolor/128x128/apps"
mkdir -p "$ICONS_DIR/hicolor/256x256/apps"
mkdir -p "$ICONS_DIR/hicolor/512x512/apps"

# 3. Create CLI symlink in ~/.local/bin for terminal execution
ln -sf "$LAUNCHER_PATH" "$BIN_DIR/robotarm"
echo "  [+] CLI command linked: $BIN_DIR/robotarm -> $LAUNCHER_PATH"

# 4. Install Application Icon into standard hicolor directories
if [ -s "$ICON_PATH" ]; then
    cp "$ICON_PATH" "$ICONS_DIR/robotarm.png"
    cp "$ICON_PATH" "$ICONS_DIR/hicolor/128x128/apps/robotarm.png"
    cp "$ICON_PATH" "$ICONS_DIR/hicolor/256x256/apps/robotarm.png"
    cp "$ICON_PATH" "$ICONS_DIR/hicolor/512x512/apps/robotarm.png"
    ICON_NAME="robotarm"
    ICON_DESKTOP_PATH="$ICONS_DIR/hicolor/128x128/apps/robotarm.png"
    echo "  [+] Application icon installed into hicolor theme."
else
    ICON_NAME="applications-engineering"
    ICON_DESKTOP_PATH="applications-engineering"
    echo "  [*] Using fallback system icon: $ICON_NAME"
fi

# 5. Generate .desktop Entry Content (Exec MUST be quoted to handle directory spaces)
cat <<EOF > "$APPLICATIONS_DIR/robotarm.desktop"
[Desktop Entry]
Version=1.0
Type=Application
Name=Dual Arm Controller
GenericName=Robotic Arm Control System
Comment=Precision motion control and collision avoidance for dual robotic arms
Exec="$LAUNCHER_PATH" %U
Icon=$ICON_NAME
Terminal=false
Categories=Development;Engineering;
StartupNotify=true
StartupWMClass=DualArmController
Keywords=robot;arm;stepper;control;kinematics;moveit;ros2;dual;
EOF

chmod +x "$APPLICATIONS_DIR/robotarm.desktop"
echo "  [+] Installed to Applications Menu: $APPLICATIONS_DIR/robotarm.desktop"

# 6. Install to Physical Desktop Screen (~/Desktop/)
if [ -d "$DESKTOP_DIR" ]; then
    cat <<EOF > "$DESKTOP_DIR/robotarm.desktop"
[Desktop Entry]
Version=1.0
Type=Application
Name=Dual Arm Controller
GenericName=Robotic Arm Control System
Comment=Precision motion control and collision avoidance for dual robotic arms
Exec="$LAUNCHER_PATH" %U
Icon=$ICON_DESKTOP_PATH
Terminal=false
Categories=Development;Engineering;
StartupNotify=true
StartupWMClass=DualArmController
Keywords=robot;arm;stepper;control;kinematics;moveit;ros2;dual;
EOF
    chmod +x "$DESKTOP_DIR/robotarm.desktop"
    
    # Mark as trusted in GNOME so it allows direct launching
    if command -v gio >/dev/null 2>&1; then
        gio set "$DESKTOP_DIR/robotarm.desktop" metadata::trusted true >/dev/null 2>&1 || true
    fi
    echo "  [+] Desktop screen icon created: $DESKTOP_DIR/robotarm.desktop"
fi

# 7. Update caches
if command -v gtk-update-icon-cache >/dev/null 2>&1; then
    gtk-update-icon-cache -f -t "$ICONS_DIR/hicolor" >/dev/null 2>&1 || true
fi

if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "$APPLICATIONS_DIR" >/dev/null 2>&1 || true
fi

echo ""
echo "==> Installation complete!"
echo "    - Double-click the 'Dual Arm Controller' icon on your Desktop"
echo "    - Or search 'Dual Arm' in your Ubuntu Application Menu"
echo "    - Or type 'robotarm' in any terminal"
