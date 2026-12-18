#!/bin/sh
# Add "Rokae control panel" to this user's application menu, with the UTM crest as its icon.
# Run once from a terminal on the PC that shows the window:   sh rokae_gui/install_launcher.sh
# Remove with:                                                 sh rokae_gui/install_launcher.sh --remove
# The launcher starts run_panel.sh, which sources ROS and any workspace install/setup.bash under ~ first.
set -e
here=$(cd "$(dirname "$0")" && pwd)
apps="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
icons="${XDG_DATA_HOME:-$HOME/.local/share}/icons/hicolor/512x512/apps"
entry="$apps/rokae-control-panel.desktop"
if [ "$1" = "--remove" ]; then
    rm -f "$entry" "$icons/rokae-control-panel.png"
    echo "removed"; exit 0
fi
mkdir -p "$apps" "$icons"
cp "$here/assets/utm_icon.png" "$icons/rokae-control-panel.png"
cat > "$entry" <<DESKTOP
[Desktop Entry]
Type=Application
Name=Rokae control panel
Comment=Mirror, relay and MoveIt control for the Rokae CR12
Exec="$here/run_panel.sh"
Icon=rokae-control-panel
Terminal=false
Categories=Development;Robotics;
StartupWMClass=rokae-control-panel
StartupNotify=false
DESKTOP
chmod 644 "$entry"
command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$apps" >/dev/null 2>&1 || true
command -v gtk-update-icon-cache >/dev/null 2>&1 && gtk-update-icon-cache -q -t "${XDG_DATA_HOME:-$HOME/.local/share}/icons/hicolor" >/dev/null 2>&1 || true
echo "installed: $entry"
