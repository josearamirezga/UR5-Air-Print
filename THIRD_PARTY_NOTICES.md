# Sources, software versions and third-party notices

The project code by **josearamirezga** is available under the [MIT license](LICENSE). Third-party software, robot assets, reference documents and STL designs retain their own terms. Package manifests and upstream notices govern the components listed below. Versions describe the environments used for the report.

## Models, data and earlier work

- **B1 and Z1**. The combined robot description and meshes come from revision `c760e1d74ad165d3c069d4f57ab5d066f6a41eb6` of the learning-compliance research repository. Preserve the accompanying [MIT notice](src/airprint/assets/b1/LICENSE) with these files. At runtime, the project removes legacy plugin declarations, replaces the gripper with a 120 g nozzle and adds conservative collision shapes. <https://github.com/Improbable-AI/learning-compliance/tree/c760e1d74ad165d3c069d4f57ab5d066f6a41eb6>
- **UR5 CB3**. Gazebo and MoveIt use the nominal UR5 description supplied by the installed Universal Robots packages. The project adds its own tool model. PolyScope and URScript are Universal Robots software and interfaces. The independent FK check uses the manufacturer's standard UR5 Denavit–Hartenberg table and the ROS Base transform. <https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/> · <https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/jazzy/urdf/ur_macro.xacro> · <https://www.universal-robots.com/articles/ur/robot-care-maintenance/protective-stop-cb3-service-note/>
- **Rail clip**. Cults3D design 81169, *Clip double inverse rail alu 20x20mm*, by CE_FABLAB_FREE_WORK_EXCHANGE. Obtain the design under the terms on its listing. Redistribution rights for the STL have not been verified. The public project omits both the native mesh and the uniformly resized derivative. The local reproduction tool verifies their SHA-256 digests. <https://cults3d.com/es/modelo-3d/herramientas/clip-double-inverse-rail-alu-20x20mm>
- **Project handoff**. The STL parser, triangle-plane intersection routine, square reference and earlier operator workflow derive from the supplied `Robotics-ROS-Handoff.zip`. The original printer-test mesh is an optional private regression fixture. The prior Vision project supplied operator styling and cell assumptions. Air Print runs independently. <https://github.com/josearamirezga/UR5-Vision-Sorter>

## Source of the walking gait

The timed crawl is implemented in this project's [`Walker.walk_to()`](src/airprint/airprint/walker.py). Each cycle shifts weight before lifting each foot. The controller uses proportional and derivative feedback, bias compensation and a least-squares distribution of contact forces clipped by friction and motor limits. MuJoCo advances the floating base. The executable controller uses no learned policy, checkpoint or training data.

The following publications informed model selection and controller design. The code implements a project-specific crawl and balancing controller.

- *Learning Force Control for Legged Manipulation* documents the B1–Z1 research platform. <https://arxiv.org/abs/2405.01402>
- *Passive Whole-Body Control for Quadruped Robots* provides background on balancing under contact constraints. <https://arxiv.org/abs/1811.00884>
- *A Framework for Deploying Learning-based Quadruped Loco-Manipulation* discusses transfer across simulators and sensitivity to contact parameters. <https://arxiv.org/abs/2512.18938>

## Simulation and operator dependencies

| Component | Use and license | Source |
|---|---|---|
| Ubuntu 24.04 LTS and Oracle VirtualBox | Guest and VM host. Ubuntu licenses vary by package. VirtualBox base and extension packages have separate terms. | <https://ubuntu.com/legal/intellectual-property-policy> · <https://www.virtualbox.org/wiki/Licensing_FAQ> |
| ROS 2 Jazzy | `rclpy`, launch, ROS actions, interface generation, message definitions and package lookup. Apache-2.0 and BSD-family terms vary by package. | <https://docs.ros.org/en/jazzy/> · <https://github.com/ros2/rclpy> · <https://github.com/ros2/common_interfaces> |
| colcon, ament, CMake, setuptools | Workspace build, package indexing and installation. Apache-2.0 for colcon-core and common ament components, BSD-3-Clause for CMake, MIT for setuptools. | <https://github.com/colcon/colcon-core> · <https://github.com/ament> · <https://cmake.org/licensing/> · <https://github.com/pypa/setuptools> |
| RViz2 14.1.24, TF2, robot_state_publisher, Xacro | Displays, transforms and robot description. BSD-family licenses. | <https://github.com/ros2/rviz/tree/jazzy> · <https://github.com/ros2/geometry2> · <https://github.com/ros/robot_state_publisher> · <https://github.com/ros/xacro> |
| Gazebo Harmonic, gz-sim-vendor 0.0.13, ros_gz, gz_ros2_control | Fixed-arm simulation and integration. Gazebo Sim and gz_ros2_control use Apache-2.0. The vendor package version identifies the ROS wrapper. | <https://gazebosim.org/docs/harmonic/> · <https://github.com/gazebosim/ros_gz> · <https://github.com/ros-controls/gz_ros2_control> |
| ros2_control and ros2_controllers | Controller manager and joint trajectory controller, Apache-2.0. | <https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html> |
| ur_description 3.6.1, ur_simulation_gz 2.6.0, ur_robot_driver and ur_moveit_config 3.10.0 | Nominal robot, simulation and planning configuration. Package code is BSD-3-Clause. Individual assets may carry additional terms. | <https://github.com/UniversalRobots/Universal_Robots_ROS2_Description> · <https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation> · <https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver> |
| Universal Robots Client Library 2.17.0 | Installed driver dependency. Apache-2.0 with component-specific notices. The Air Print pendant communicates over its own socket protocol. | <https://github.com/UniversalRobots/Universal_Robots_Client_Library> |
| MoveIt core 2.12.4, OMPL, URDF and SRDF libraries | Kinematics, planning, collision checks and model parsing. BSD-family licenses. | <https://github.com/moveit/moveit2> · <https://ompl.kavrakilab.org/> · <https://github.com/ros/urdfdom> · <https://github.com/moveit/srdfdom> |
| Eigen 3.4.0 and JSON for Modern C++ 3.11.3 | Matrix operations and route exchange for the offline checker. Eigen core is MPL-2.0. JSON for Modern C++ is MIT. | <https://eigen.tuxfamily.org/> · <https://json.nlohmann.me/> |
| MuJoCo 3.3.7 | Mobile dynamics, contacts and Jacobians. Apache-2.0. | <https://github.com/google-deepmind/mujoco> |
| Python 3.12.3 in Ubuntu, Tkinter and Tcl/Tk | UI, sockets, threading, compressed CSV and JSON. Python Software Foundation license and Tcl/Tk license. | <https://docs.python.org/3/license.html> · <https://www.tcl-lang.org/software/tcltk/license.html> |
| NumPy 1.26.4, SciPy 1.11.4, PyYAML 6.0.1 in Ubuntu | Array calculations, spatial rotations and model parameters. BSD-3-Clause for NumPy and SciPy, MIT for PyYAML. | <https://numpy.org/> · <https://scipy.org/> · <https://pyyaml.org/> |

## Report and verification tools

The separate planar UR5 study uses base **MATLAB R2025a, Update 1** (25.1.0.2973910), proprietary software from The MathWorks, Inc. MATLAB itself is not included. The original `.m` study source is MIT licensed. The planar lengths and masses use the official CB3 DH data; effort bounds use `ur_description` 3.6.1. Uniform-rod inertias, midpoint COM locations, viscous friction and PID gains are project assumptions. The input is one derived two-dimensional layer of the credited rail clip, not a new original STL design; the underlying design retains its own terms. Source dates and APA references appear in `studies/planar_ur5/README.md`. <https://www.mathworks.com/products/matlab.html> · <https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/3.6.1>

The original planar schematic uses **PGF/TikZ** in LaTeX. PGF/TikZ is distributed under GPL/LPPL terms; the generated diagram is project material. <https://ctan.org/pkg/pgf>

The host used NumPy 2.2.6 and Matplotlib 3.10.9 for recorded-run plots, and NumPy 2.3.5, Pillow 13.0.0 and ReportLab 4.4.9 for the mesh and section figures. Matplotlib has a PSF-derived license, Pillow retains the PIL license and ReportLab uses a BSD-style license. <https://matplotlib.org/stable/project/license.html> · <https://pillow.readthedocs.io/en/stable/about.html> · <https://www.reportlab.com/opensource/>

LaTeX (LPPL), Tectonic (MIT with component-specific notices), Poppler (GPL), pypdf (BSD-3-Clause) and PDFium via pypdfium2 were used for document production and review. FFmpeg's LGPL/GPL terms depend on the build. <https://www.latex-project.org/lppl/> · <https://github.com/tectonic-typesetting/tectonic> · <https://poppler.freedesktop.org/> · <https://github.com/py-pdf/pypdf> · <https://github.com/pypdfium2-team/pypdfium2> · <https://ffmpeg.org/legal.html>
