# Source from Bash in the Ubuntu guest.
source /opt/ros/jazzy/setup.bash
_airprint_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$_airprint_ws/install/setup.bash"
export PYTHONPATH="$_airprint_ws/.venv/lib/python3.12/site-packages:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
unset _airprint_ws
