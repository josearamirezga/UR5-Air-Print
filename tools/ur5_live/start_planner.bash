#!/bin/bash
set -e
cd "$(dirname "$0")/../.."
source tools/activate.bash
exec python3 tools/ur5_live/planner_service.py
