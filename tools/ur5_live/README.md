# Windows UR5 operator

Open **Start UR5 Air Print.cmd** in the project folder. It uses Python 3.10+ with Tk and the standard library, checking the workspace's `.venv-win` before the system Python. The Windows operator uses the shared project slicer. The installed ROS 2 Jazzy VM supplies the MoveIt validation service at `127.0.0.1:48651`. The operator can start that VM for validation.

On a fresh Ubuntu VM, build the ROS workspace including `airprint_preflight`, then run `bash tools/ur5_live/start_planner.bash` from its root. Forward TCP from **host loopback** port 48651 to the guest NAT address `10.0.2.15`, port 48651. The supplied user service assumes a workspace at `~/ros_print_ws`. Automatic startup from Windows expects the VirtualBox machine name `ROS 2 Jazzy`.

## Ethernet and local pendant bundle

The top bar accepts the PC’s robot-facing IPv4 address. The lab defaults are PC **192.168.10.1** and UR5 **192.168.10.2**, subnet mask **255.255.255.0**. The robot opens TCP control **50001** and data **50000** toward Windows. Windows and the pendant must already have the chosen addresses configured. The settings tab lets you change the expected robot address. Air Print saves its own preferences in `%LOCALAPPDATA%\UR5 Air Print\airprint.json`.

Use **Export matching URP** to configure the PC address in build 71125. The public release provides `airprint.script` and the program template in `make_bundle.py`. Supply a locally saved CB3 PolyScope 3.15.8.106339 program beside verified `default.installation` and `default.variables` files. The exporter replaces the executable tree, retains local kinematics, copies the local installation files, and writes a new folder with SHA-256 checksums. A locally supplied original Air Print bundle in `tools/ur5_live/UR5_AirPrint_71125/` is selected automatically. Keep generated bundles private.

## First square at the lab

1. Check availability, present the simulation and obtain lab authorization. Verify the 174 mm TCP, empty gripper and all occupied space for the actual setup. A pointer or other attachment needs its own measured tool envelope, payload and TCP review. Check the ready configuration. The connected operator can capture ready joints in Settings. The planner checks approach and return from these joints.
2. Choose **Demonstration Ethernet** and click **Connect PC**. Load `UR5_AirPrint_71125/UR5_AirPrint_71125.urp` with its matching script and the appropriate gripper installation. Press **Play** to connect both channels. The UI shows the measured TCP when telemetry arrives.
3. Review **Connection & cell settings** and confirm the cell. Leave the job as **square**, then click **Preview and validate**. Changing an input or connection invalidates the route. Use the pendant speed slider for the first physical pass and press **Start trace** when ready.
4. Choose the STL and units. **Contours only** uses optional contour simplification up to 0.1 mm. **Contours + infill** keeps the original slice boundaries and adds direction-alternating hatches. Layer height and hatch spacing use millimetres. Inspect each layer in the preview. **Pause** takes effect at a waypoint. **STOP MOTION** requests an operational stop. A stopped or interrupted arm can be away from the ready pose. Reconcile its position, restart the pendant session if needed, and validate again.

**Loopback rehearsal** uses the same two channels on localhost with a simulated peer. It exercises the Windows job controls without a robot or camera.

## Position, model and speed

The first trace uses the prior lab picture point at Base Z **158.593 mm**. The nominal XY center is **432.209, −450.894 mm**, the average of the eight destination-pallet corner positions. Raised transfer is 35 mm. The model estimates the tabletop at Base Z **25.937 mm** from the pallet reference plus a 20 mm allowance. It uses three pallet envelopes, the camera dock and an inspection fixture, with a 100 × 85 × 174 mm assumed empty-tool envelope, 0.92 kg payload and 58 mm center-of-gravity offset. Treat these dimensions as estimates. Edit cell assumptions or import the optional factory calibration when available.

The nominal CB3 UR5 planner samples the complete interpolated joint path, including ingress and return, and checks collisions, a 50 mm tool-to-table clearance threshold, joint limits and Jacobian conditioning. The controller compares its own forward kinematics with planned targets before each move and checks the reported TCP within 5 mm after each move. Both Air Print motion-enable flags are on. All moves use `movej` with zero blend radius. The joint speed calculation uses 100 mm/s for tracing, 160 mm/s for transfer and a joint-speed cap. The controller stops at waypoints. Short segments, acceleration and the pendant slider affect actual speed.

## Per-run records

**Open records** opens the latest job folder under `%LOCALAPPDATA%\UR5 Air Print\runs`. Each new job gets a timestamp and unique suffix.

- `plan.json` and `planned.csv` store input and command hashes, settings, model predictions, Base XYZ, six joint targets and speed for each row.
- `samples.csv` stores PC receipt times, reported TCP and joints, completed-row counter, candidate active row, layer, stroke type, faults, pauses and gaps.
- `summary.json` identifies physical, URSim or loopback execution, completion state, received sample counts and sampled cross-track RMS and peak with location. An unfinalized session is marked incomplete.

The pendant reports about every 250 ms. Consecutive running reports with the same completed-row index and at most 0.5 s between them qualify for an estimate. The estimate uses the distance from the reported TCP to the next planned straight segment. Short moves, gaps and ambiguous changes can leave many segments unobserved. Empty estimates are blank in CSV and null in JSON. This describes sampled controller positions. Actual accuracy between reports and the position of an attached pointer require independent measurement. The physical demonstration preceded this recorder and the addition of infill.

## Offline validation and tests

From a sourced Ubuntu workspace, export a modeled route with `python3 tools/ur5_live/export_route.py /path/to/part.stl --mode infill --out results/route`. On Windows add `--bridge` to use the local VM. The output directory must be new. This produces only the two planning files.

On Windows run `python tools/ur5_live/test_operator.py results/operator-test` for a loopback and MoveIt test. Add `--synthetic` to exercise only the interface, recorder and protocol without the planner. Optional screenshots require Pillow. The guest's `test_ursim.py` is restricted to the isolated Docker CB3 simulator.
