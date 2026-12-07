# Strawberry greenhouse simulation

ROS 2 Humble and Gazebo Classic simulation of a TIAGo robot in a strawberry greenhouse.

See the [workspace README](strawberry_sim_ws/README.md) for setup, launch commands, controls, sensor topics, and the current simulation status. Run the commands there from `strawberry_sim_ws/`.

The current Quest 3 and Touch X integration is included in
[`cogrobo_quest3/`](cogrobo_quest3/README.md), alongside the ROS/Unity changes it
uses. It provides robot-eye streaming in every mode, Manual-mode robot-head
tracking, Assisted Touch X control with a flower-sized hemisphere and force
feedback, and live XYZ position plots with horizontal approach-target references.
See its setup instructions before using the Windows launch files. Detailed
[operator](cogrobo_quest3/OPERATOR-GUIDE.txt) and
[technical](cogrobo_quest3/TECHNICAL-REFERENCE.txt) guides describe the current controls.

The active simulation package is `strawberry_sim_ws/src/strawberry_greenhouse_sim/`; its plant and texture assets include attribution and license information. Third-party reference checkouts are listed in [VENDOR_SOURCES.md](VENDOR_SOURCES.md) and are not needed to build the package.

The [project paper](paper/README.md) includes editable LaTeX sources, the
[compiled PDF](paper/project-paper.pdf), and recorded position, alignment and
force figures. The public [course-project website](https://myassinh.github.io/robotic-pollination/)
presents the method, recorded examples, team, acknowledgements and paper.
