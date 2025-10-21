# roslu_moslu_olaylar - ROS 2 Stanley Controller

This repository contains a ROS 2 implementation of the Stanley controller for path tracking with TurtleSim.

## Packages

- **manuel_kontrol**: Contains the Stanley controller and path builder nodes
  - stanley_publisher.cpp: Stanley path tracking controller
  - path_builder.cpp: Creates a square path with rounded corners
  - publisher_manuel.cpp: Manual control for TurtleSim using WASD keyboard input

## Usage

1. Build the workspace:
```
colcon build --packages-select manuel_kontrol
source install/setup.bash
```

2. Run TurtleSim:
```
ros2 run turtlesim turtlesim_node
```

3. For autonomous path tracking:
   
   a. Run the path builder:
   ```
   ros2 run manuel_kontrol path_builder
   ```

   b. Run the Stanley controller:
   ```
   ros2 run manuel_kontrol stanley_publisher
   ```

4. For manual control:
   ```
   ros2 run manuel_kontrol publisher_manuel
   ```
   - Use WASD keys:
     - W: Move forward
     - S: Move backward
     - A: Rotate counter-clockwise
     - D: Rotate clockwise
     - X: Toggle autonomous mode (enables both linear and angular motion)

5. Visualize in RViz (optional):
```
rviz2
```
Add Path display for topics `/stanley_path` and `/turtle_trajectory`
