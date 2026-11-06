# Preview asset attribution

- `Assets/Resources/Plant/AG06_7.dae` and the `AG06*.png` textures: copied from the existing [Plant2SimDynamics adaptation](../src/strawberry_greenhouse_sim/models/textured_strawberry_trial/ATTRIBUTION.md). Apache License 2.0; see [`LICENSE.txt`](Assets/Resources/Plant/LICENSE.txt). The Unity preview hides the fruit visuals to match the Gazebo world.
- `Assets/Resources/Textures/wood_planks_diff_1k.jpg`: [Poly Haven Wood Planks](https://polyhaven.com/a/wood_planks), CC0 1.0.
- `Assets/Resources/Textures/farm_soil_diff_1k.jpg`: [Poly Haven Farm Soil](https://polyhaven.com/a/farm_soil), CC0 1.0.
- `Assets/Resources/Textures/gravel_floor_04_diff_1k.jpg`: [Poly Haven Gravel Floor 04](https://polyhaven.com/a/gravel_floor_04), CC0 1.0.
- `robot_description.urdf` and `Assets/Resources/Robot/*.obj`: exported from the running TIAGo robot description and visual STL meshes in the ROS Humble packages `tiago_description`, `pmb2_description`, `pal_gripper_description`, and `pal_urdf_utils`. These packages declare the Apache License 2.0. The OBJ files retain the source mesh coordinates after the ROS-to-Unity axis conversion.

The greenhouse primitive geometry and flower coordinates are exported from this workspace's Gazebo world and ground-truth CSV.
