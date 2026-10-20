# Third-party reference sources

The local `strawberry_sim_ws/vendor/` checkouts are reference material and are not required to build or run the greenhouse package. The simulation includes the selected Plant2Sim mesh and textures under its own package with the original license and attribution.

| Local checkout | Source | Local revision |
| --- | --- | --- |
| `Plant2SimDynamics` | <https://github.com/LCAS/Plant2SimDynamics.git> | `8074dbfd1704b7e75e36a1edcb100313c9a4a78c` |
| `aoc_tomato_farm` | <https://github.com/LCAS/aoc_tomato_farm.git> | `0f4bc757348923dff618ca3b3eac7ce9aa1b4d35` |
| `tiago_simulation` | <https://github.com/pal-robotics/tiago_simulation.git> | `43cb13f383216c4a36210374ebffe220f6c9469d` |

The ROS 2 Humble `ros-humble-tiago-gazebo` package supplies TIAGo and MoveIt runtime dependencies. The project uses the local `tiago_gazebo_near_flower.launch.py` copy for robot spawn placement.
