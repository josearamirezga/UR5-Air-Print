# AI use and verification

**Project author and maintainer** · José Abel Ramírez García

OpenAI ChatGPT and Codex supported research, software development, troubleshooting and preparation of the report. The December 2026 work used GPT-6 through Codex. Earlier sessions did not preserve a complete model-version history. The requests below are paraphrased. The author supplied the assignment, lab observations, source files and draft conclusion.

| Period and request | AI-assisted work used | How the result was checked |
|---|---|---|
| November · Select a quadruped that can carry an arm, walk to a station and hold its balance. | Compared research platforms, adapted the B1 + Z1 model and developed a timed crawl with contact-force feedback. | Traced the model to a specific upstream revision. The controller code and simulation records distinguish the custom gait from the learned policies in the literature. Checks included walking from multiple starts, docking, foot load, slip and body tilt. |
| November · Adapt the supplied slicer and build the UR5 simulation and Ethernet operator. | Implemented unit conversion, layer intersections, ROS action controls, motion checks and joint-target transfer. | Compared the square against the handoff coordinates. Recorded small plane adjustments where horizontal faces interrupted slicing. Compared the archived pendant script with the proposed description of motion. |
| December · Add an interior-fill option that respects the clip openings. | Generated alternating hatch rows and tested connectors against the section boundaries. Added layer and spacing controls. | Tested holes, nested and disconnected islands, and retractions at open stroke ends. Checked points along hatch strokes against the clip sections. The original clip produced 13 perimeters and 101 infill strokes. |
| December · Save measurements and separate the operator from the Vision package. | Added per-job records and an independent Windows launcher, settings file and pendant exporter. | Tested a known 1 mm synthetic deviation, a gap, a fault, pause/resume, stop and disconnection. Checked exported script consistency and replayed both clip command files through a synthetic Ethernet peer. A separate CB3 URSim test completed 52 joint targets on an infilled square. |
| December · Prepare diagrams, results and the conclusion. | Drafted and edited the technical explanation, prepared figures and organized the evidence. | Matched the video’s completion count to the reconstructed contour route. Checked the active stroke, coordinate frame and error definition in each backend. The verification script recomputes tracking statistics and checks selected UR5 endpoints using forward kinematics. |

## Corrections that affected the report

On December 4, the author requested a separate planar UR5 study and an explicit connection to the ROS implementation. AI assisted with the three-body energy model, PID simulation, ROS-layer exporter, TikZ schematic and APA references. MATLAB executed the nominal, refined-step, uncompensated and heavier-distal-body cases. Checks covered analytical derivatives, mass-matrix properties, IK/FK consistency, integration refinement and independent CSV statistics. The study shares slicer geometry with ROS but uses its own placement, timing, dynamics and control law.

The final prose revision used Write Like Me and HumanWriting with the author's local academic writing profile. Two candidate passes were compared with the preceding draft. Checks preserved the measurements, names, links and qualifications, and screened for phrase reuse from the style reference. The reference was used for writing style only. The report's layout was also compared with the supplied Overleaf laboratory template.

- **Physical evidence.** The November video shows the contour job completing. The later infill option and recorder have separate simulation and protocol evidence. The recording contains no physical trajectory samples from which to calculate RMS or peak error.
- **Controller behavior.** The archived pendant uses `movej` with zero blend radius. Path blending and learned control are possible extensions. The report makes no claim of automatic avoidance of every singularity or of measured smoothness on the physical arm.
- **Error definitions.** Distance to the active stroke and distance to a simultaneous target answer different questions. Only the common geometric metric supports a direct comparison between the physics runs. The Ethernet estimates use sparse controller reports and exclude ambiguous transitions.

## Verification materials

- [Geometry checks](tools/check_geometry.py), [clip sections](docs/images/clip_sections.png) and [model and source notices](THIRD_PARTY_NOTICES.md)
- [Physics verification script](tools/verify_run.py) and [run summaries, figures and checks](results/)
- [Operator tests](tools/ur5_live/test_operator.py), [clip replay results](results/ethernet/clip-loopback.json) and [URSim result](results/ursim/summary.json)
- [Lab completion frame](docs/images/complete.jpg) and [technical report](docs/Technical_Report.pdf)
