### Installation
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

### Bringup turtlebot3
```bash
# Start turtle bot
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Control the bot
export TURTLEBOT3_MODEL=waffle
sudo apt install ros-jazzy-turtlebot3-teleop
ros2 run turtlebot3_teleop teleop_keyboard

# Show lidar
`...`button -> Visualize lidar -> scan


```

### Making map
```bash
# Install necessary packages
sudo apt install ros-jazzy-turtlebot3-cartographer

# Launch bot
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Launch SLAM
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True

# Control the bot to explore the environment
export TURTLEBOT3_MODEL=waffle
ros2 run turtlebot3_teleop teleop_keyboard

# Save the map
ros2 run nav2_map_server map_saver_cli -f ./map
```

### Navigation with the saved map

```bash
# Install dds
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
sudo apt install ros-jazzy-turtlebot3-navigation2

# Start the robot 
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Launch navigation with the saved map
ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=./map/map.yaml use_sim_time:=True

# Tap(for position) and long tap (for orientation) 2D Pose Estimate in RViz to set the initial pose of the robot

# Start navigation by tapping Nav2 Goal in RViz
```