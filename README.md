# P3O MoveIt workspace

ROS 2 Jazzy, Gazebo, MoveIt 2. Kinova Jaco2 meshes from kinova-ros.

## Build
```bash
git clone https://github.com/<your-username>/p3o_moveit_ws.git
cd p3o_moveit_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## Run
```bash
ros2 launch robot_bringup p3o_bringup.launch.xml
```