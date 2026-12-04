#!/usr/bin/env bash
set -e
source "$(dirname "$0")/activate.bash"
exec ros2 run airprint operator
