#!/usr/bin/env bash
# ==============================================================================
# Collarms - Dual Robotic Arm Control System - Desktop Installation Script
# ==============================================================================
# Installs the desktop application shortcut, launcher binary symlink, and icon:
# 1. In ~/.local/share/applications/ (appears in Ubuntu Application Menu / Dash)
# 2. On ~/Desktop/ (double-clickable icon on your physical desktop screen)
# 3. In ~/.local/bin/ (run via terminal as 'collarms' or 'robotarm')
# ==============================================================================

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAUNCHER_PATH="$PROJECT_ROOT/packaging/launch_app.sh"
ICON_PATH="$PROJECT_ROOT/app/ui/resources/Collarms_logo.jpeg"
if [ ! -f "$ICON_PATH" ]; then
    ICON_PATH="$PROJECT_ROOT/app/ui/resources/icon.png"
fi

APPLICATIONS_DIR="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
ICONS_DIR="${XDG_DATA_HOME:-$HOME/.local/share}/icons"
BIN_DIR="$HOME/.local/bin"
DESKTOP_DIR="$HOME/Desktop"

echo "==> Installing Collarms - Dual Robotic Arm Control System..."

# 1. Ensure launcher script is executable
chmod +x "$LAUNCHER_PATH"

# 2. Create destination directories
mkdir -p "$APPLICATIONS_DIR"
mkdir -p "$ICONS_DIR"
mkdir -p "$BIN_DIR"
mkdir -p "$ICONS_DIR/hicolor/128x128/apps"
mkdir -p "$ICONS_DIR/hicolor/256x256/apps"
mkdir -p "$ICONS_DIR/hicolor/512x512/apps"

# 3. Create CLI symlinks in ~/.local/bin
ln -sf "$LAUNCHER_PATH" "$BIN_DIR/collarms"
ln -sf "$LAUNCHER_PATH" "$BIN_DIR/robotarm"
echo "  [+] CLI commands linked: $BIN_DIR/collarms and $BIN_DIR/robotarm -> $LAUNCHER_PATH"

# 4. Install Application Icon into standard hicolor directories
ICON_PY="python3"
if [ -x "$PROJECT_ROOT/.venv/bin/python3" ]; then
    ICON_PY="$PROJECT_ROOT/.venv/bin/python3"
fi
if [ -s "$ICON_PATH" ]; then
    "$ICON_PY" -c "
from PIL import Image
try:
    img = Image.open('$ICON_PATH')
    for sz in [128, 256, 512]:
        d = '$ICONS_DIR/hicolor/' + str(sz) + 'x' + str(sz) + '/apps'
        img.resize((sz, sz), Image.Resampling.LANCZOS).save(d + '/collarms.png', 'PNG')
        img.resize((sz, sz), Image.Resampling.LANCZOS).save(d + '/robotarm.png', 'PNG')
    img.save('$ICONS_DIR/collarms.png', 'PNG')
    img.save('$ICONS_DIR/robotarm.png', 'PNG')
except Exception:
    pass
" 2>/dev/null || true
    ICON_NAME="collarms"
    ICON_DESKTOP_PATH="$ICON_PATH"
    echo "  [+] Application icon installed into hicolor theme."
else
    ICON_NAME="applications-engineering"
    ICON_DESKTOP_PATH="applications-engineering"
    echo "  [*] Using fallback system icon: $ICON_NAME"
fi

# 5. Generate .desktop Entry Content (Exec MUST be quoted to handle directory spaces)
make_desktop_file() {
    cat <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=Collarms
GenericName=Dual Robotic Arm Control System
Comment=Precision motion control and collision avoidance for dual robotic arms
Exec="$LAUNCHER_PATH" %U
Icon=$1
Terminal=false
Categories=Development;Engineering;
StartupNotify=true
StartupWMClass=Collarms
Keywords=robot;arm;stepper;control;kinematics;moveit;ros2;dual;collarms;
EOF
}

# 6. Install to System Application Menu (~/.local/share/applications/)
# Remove legacy robotarm.desktop to prevent duplicate icons
rm -f "$APPLICATIONS_DIR/robotarm.desktop"
make_desktop_file "$ICON_NAME" > "$APPLICATIONS_DIR/collarms.desktop"
chmod +x "$APPLICATIONS_DIR/collarms.desktop"
echo "  [+] Installed to Applications Menu: $APPLICATIONS_DIR/collarms.desktop"

# 7. Install to Physical Desktop Screen (~/Desktop/)
if [ -d "$DESKTOP_DIR" ]; then
    rm -f "$DESKTOP_DIR/robotarm.desktop"
    make_desktop_file "$ICON_DESKTOP_PATH" > "$DESKTOP_DIR/collarms.desktop"
    chmod +x "$DESKTOP_DIR/collarms.desktop"
    
    # Mark as trusted in GNOME so it allows direct launching
    if command -v gio >/dev/null 2>&1; then
        gio set "$DESKTOP_DIR/collarms.desktop" metadata::trusted true >/dev/null 2>&1 || true
    fi
    echo "  [+] Desktop screen icon created: $DESKTOP_DIR/collarms.desktop"
fi

# 8. Update caches
if command -v gtk-update-icon-cache >/dev/null 2>&1; then
    gtk-update-icon-cache -f -t "$ICONS_DIR/hicolor" >/dev/null 2>&1 || true
fi

if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "$APPLICATIONS_DIR" >/dev/null 2>&1 || true
fi

echo ""
echo "==> Installation complete!"
echo "    - Double-click the 'Collarms' icon on your Desktop"
echo "    - Or search 'Collarms' in your Ubuntu Application Menu"
echo "    - Or type 'collarms' (or 'robotarm') in any terminal"
