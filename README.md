# UR5 Air Print

**José Abel Ramírez García** · O26-LRT4032-1 TEMAS SELECTOS 2 · UDLAP

One STL slicer generates closed perimeters and optional interior strokes. A fixed UR5 traces them in Gazebo Harmonic with MoveIt 2. A Unitree B1 carrying a Z1 walks to the station, balances and traces the same part in MuJoCo. A standalone Windows operator validates and sends joint targets to a physical CB3 UR5 over Ethernet. All three perform air tracing.

[Technical report (PDF)](docs/Technical_Report.pdf) · [LaTeX source](docs/Overleaf/main.tex) · [UR5 simulation video](videos/UR5-infill.mp4) · [B1 + Z1 simulation video](videos/B1-infill.mp4)

## What the lab demonstrated

On November 26, 2026, the physical UR5 traced the rail clip in **contour mode**. The operator displayed **Trace complete** and **1,494 / 1,494 joint targets**. The video is the record of that run. The software gained infill and per-run recording afterward, so the demonstration has no measured tracking-error history or physical infill result.

| Tool above the worktable | End of the lab run |
|---|---|
| ![Physical UR5 holding a red pointer above the lab worktable](docs/images/ur5.jpg) | ![Live operator shows Trace complete](docs/images/complete.jpg) ![1,494 of 1,494 targets](docs/images/targets.jpg) |

The filmed interface includes settings absent from the archived build. Its exact revision is uncertain. The count in the reconstructed route matches the video. The recorded clip exceeds the course's 10 mm height limit, so we also simulated a uniformly reduced clip.

## From mesh to motion

The clip measures **44.185 × 17.300 × 12.104 mm**. At 1 mm layer height, the slicer produces 13 layers and 13 contours. At 1 mm hatch spacing, infill adds 101 strokes. The slicer alternates hatch direction by layer, clips strokes to the interior and raises the tool 35 mm for disconnected transfers. The open jaws remain clear.

![Rail-clip cross sections with contours, infill, and elevated transfers](docs/images/clip_sections.png)

The rail-clip STL is distributed separately by its designer. The built-in `square` runs without an STL. For the report case, obtain the mesh under its original terms. <https://cults3d.com/es/modelo-3d/herramientas/clip-double-inverse-rail-alu-20x20mm>

| Component | Where to start |
|---|---|
| Mesh fitting, slicing and hatch placement | [stl_slice.py](src/airprint/airprint/stl_slice.py) and [toolpath.py](src/airprint/airprint/toolpath.py) |
| ROS job controls and RViz | [Operator](src/airprint/airprint/operator.py), [TraceJob action](src/airprint_interfaces/action/TraceJob.action), [server](src/airprint/airprint/server.py) and [display settings](src/airprint/config/airprint.rviz) |
| UR5 simulation and Ethernet route validation | [Gazebo executor](src/airprint/airprint/fixed.py) and [offline MoveIt checker](src/airprint_preflight/src/check_route.cpp) |
| B1 + Z1 model, gait and tracing | [Model](src/airprint/airprint/model.py), [walking controller](src/airprint/airprint/walker.py) and [mobile executor](src/airprint/airprint/mobile.py) |
| Windows operator and pendant | [Ethernet guide](tools/ur5_live/README.md), [operator](tools/ur5_live/operator_ui.py) and [URScript](tools/ur5_live/airprint.script) |

The B1 uses a project-specific timed crawl. It shifts weight before each foot lift and distributes support forces using the loaded center of mass. The research repository supplies the robot description and meshes. The report identifies the balance literature and explains the feedback controller. <https://github.com/Improbable-AI/learning-compliance/tree/c760e1d74ad165d3c069d4f57ab5d066f6a41eb6>

## Run a simulation in Ubuntu

Use Ubuntu 24.04 with ROS 2 Jazzy Desktop installed and the ROS package repository enabled. The repository root is the colcon workspace. The installer uses `sudo apt` for system dependencies, installs MuJoCo 3.3.7 in `.venv`, builds the ROS packages and adds the **ROS Air Print** desktop shortcut.

```bash
git clone https://github.com/josearamirezga/UR5-Air-Print.git ~/ros_print_ws
cd ~/ros_print_ws
bash tools/install.bash
source tools/activate.bash
python3 tools/check_geometry.py
ros2 run airprint operator
```

Select the robot, click **Connect simulator**, and wait for **Simulation connected**. Leave the input as `square` for a short run or choose an STL and its units. Select **Contours only** or **Contours + infill**, then **Start trace**. RViz shows planned paths, measured perimeters in green and measured infill in orange. Select **Print detail** in the Views panel for a close-up.

![Ubuntu Air Print window connected to the simulated test peer](docs/images/ubuntu-operator.png)

### Terminal workflow

Run `cd ~/ros_print_ws` and `source tools/activate.bash` in each terminal. Start one simulator in the first terminal.

```bash
ros2 launch airprint fixed.launch.py ui:=false
```

For the mobile trials shown here, use `ros2 launch airprint mobile.launch.py ui:=false spawn_pose:="-1.65,0,0"`. The values are world X and Y in metres and heading in radians. Add `rviz:=false` for a headless run. In the second terminal, wait for `"ready": true` on the status topic and submit a job. Replace `fixed` with `mobile` for the B1 + Z1.

```bash
ros2 topic echo /airprint/fixed/status --once
ros2 run airprint submit fixed square --pattern infill --spacing-mm 25
ros2 run airprint submit fixed "/path/to/clip.stl" --units mm \
    --pattern infill --layer-mm 1 --spacing-mm 1
```

For the rail-clip figures and 10 mm-high derivative, run `python3 tools/clip_diagrams.py "/path/to/clip.stl" --scaled --output ~/clip-study`. This checks the original mesh hash. The generated `clip10.stl` can be submitted like any other mesh.

Use `python3 tools/check_mesh.py "/path/to/clip.stl" --compare-paths` to check the mesh and the effect of retriangulating collinear faces. For the table diagram, export a fresh Ethernet plan using the command in `tools/ur5_live/README.md` and run `python3 tools/cell_plot.py results/route cell.pdf`. That diagram uses the example cell and its assumed tool dimensions.

## Results and verification

Each ROS job saves its summary under `~/ros_print_runs/<run>/`. Completed physics runs include the planned route, timestamped tool samples and joint feedback. Fixed-arm runs also include trajectory commands. To recalculate errors and render figures from a complete local run, use its folder name below.

```bash
python3 tools/verify_run.py "$HOME/ros_print_runs/RUN_FOLDER" --plots
```

For a comparison across robots, use **geometric error**, the sampled 3D distance to the nearest point on the active stroke. The mobile run additionally measures distance to the target at that instant, which includes tracking lag. Logs use metres. The verification files identify strokes without samples.

The complete rail-clip runs with infill finished **114/114 strokes** in each simulator. Geometric RMS / peak was **0.624 / 2.403 mm** on the UR5 and **0.218 / 1.231 mm** on the B1 + Z1. The mobile time-based RMS / peak was **1.094 / 2.305 mm**. A tool can cut a corner and still stay close to an edge. Use the first-layer overlays to inspect those turns. Each video plays at four times the original screen-capture rate. The on-screen RMS uses each simulator's original definition.

| UR5 approaching the first layer in RViz | UR5 after completing the infill job |
|---|---|
| ![UR5 RViz approach view](docs/images/ur5-rviz-approach.png) | ![UR5 RViz completion view](docs/images/ur5-rviz-complete.png) |

These views come from the saved UR5 simulation recording. The [full completion view](docs/images/ur5-rviz-recording.png) includes the measured-path and progress overlay; [image provenance](docs/images/ur5-rviz-images.json) records the source and crops. Appendix J of the report includes that view and the planned route.

![B1 and Z1 after completing the clip with infill](docs/images/B1-infill.png)

| Physics run | Run summary | Independent checks | Plots |
|---|---|---|---|
| UR5 · contours | [JSON](results/fixed-contours/summary.json) | [JSON](results/fixed-contours/checks/checks.json) | [Figures](results/fixed-contours/checks/) |
| UR5 · contours + infill | [JSON](results/fixed-infill/summary.json) | [JSON](results/fixed-infill/checks/checks.json) | [Figures](results/fixed-infill/checks/) |
| B1 + Z1 · contours | [JSON](results/mobile-contours/summary.json) | [JSON](results/mobile-contours/checks/checks.json) | [Figures](results/mobile-contours/checks/) |
| B1 + Z1 · contours + infill | [JSON](results/mobile-infill/summary.json) | [JSON](results/mobile-infill/checks/checks.json) | [Figures](results/mobile-infill/checks/) |
| UR5 · 10 mm-high clip | [JSON](results/fixed-scaled/summary.json) | [JSON](results/fixed-scaled/checks/checks.json) | [Figures](results/fixed-scaled/checks/) |

## Separate planar dynamics study

The [MATLAB study](studies/planar_ur5/README.md) reduces the shoulder, elbow and wrist to three revolute joints in a vertical plane. It imports a recorded layer from the same ROS slicer, then independently builds IK references and simulates coupled dynamics with PID torque control. Base MATLAB R2025a is sufficient; the ROS VM is not required for this study.

The nominal timed TCP RMS / peak was **0.418 / 1.128 mm**. Removing gravity compensation with the same gains gave **4.478 mm RMS**. Increasing distal mass and inertia by 20% with the nominal controller gave **0.742 mm RMS**. [Saved histories and checks](results/planar-ur5/) include all three runs and an integration-refinement check. These results explain the control model; they do not replace the full ROS collision checks or establish physical tracking accuracy. The report includes the equations, assumptions, PID gains, joint plots, editable TikZ diagram and APA references.

## Windows Ethernet operator

The operator runs independently of the Vision Sorter. It needs a Windows copy of this workspace and Python 3.10+ with Tk. It uses a **local VM connection** for route checks and a **separate Ethernet connection** for pendant commands.

1. Build the Ubuntu workspace as above. In VirtualBox, add a TCP forwarding rule to the VM's NAT adapter with host IP `127.0.0.1`, host port `48651`, guest IP `10.0.2.15` and guest port `48651`. If the guest has a different NAT address, update the rule and the planner's bind and allowed addresses together.
2. In Ubuntu, run `bash tools/ur5_live/start_planner.bash` from the workspace root and leave it open. In Windows PowerShell, run `Invoke-RestMethod http://127.0.0.1:48651/health` and check that the planner reports `CB3`.
3. Open **Start UR5 Air Print.cmd** on Windows. Choose **Loopback rehearsal**, click **Connect PC**, select a pattern, then **Preview and validate**. Inspect each layer before selecting **Start trace**. The loopback peer acknowledges targets and supplies synthetic positions.
4. For authorized lab use, review the tool, TCP, fixtures, ready pose and work area with the instructor. Follow the [Ethernet and pendant guide](tools/ur5_live/README.md) to configure the two robot-facing connections and export a matching private PolyScope bundle. A local verified installation is required.

![Windows operator showing the first clip layer with contours, interior strokes and raised transfers](docs/images/windows-operator.png)

**Open records** shows the latest job in `%LOCALAPPDATA%\UR5 Air Print\runs`. The operator saves the checked joint route, controller samples, status and sampled tracking estimates. The pendant reports about four times a second. Short moves can fall between reports. The recorder flags gaps and ambiguous transitions and leaves unavailable error estimates empty.

Full clip replay through the synthetic peer acknowledged **1,494 contour-mode** and **6,324 infill-mode** targets. The CB3 URSim controller completed **52/52** targets on a separate infilled square with 25 mm spacing. [Clip protocol checks](results/ethernet/clip-loopback.json) · [URSim result](results/ursim/summary.json)

## License and documentation

José Abel Ramírez García maintains the project. Original code is licensed under the [MIT License](LICENSE). Third-party assets retain their own terms. See [sources and licenses](THIRD_PARTY_NOTICES.md) and [AI use and verification](AI_USE.md).
