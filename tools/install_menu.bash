#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
ws="$PWD"
mkdir -p "$HOME/.local/share/applications"
cat > "$HOME/.local/share/applications/ros-airprint.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=ROS Air Print
Comment=Walk to a station and trace an STL
Exec=/bin/bash "$ws/tools/open_operator.bash"
Icon=applications-engineering
Terminal=false
Categories=Education;Science;
EOF
