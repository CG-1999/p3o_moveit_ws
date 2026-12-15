# P3O Pick-and-Place

A simulated **Kinova Jaco2 robot arm** (6-DOF arm with a 2-finger gripper) that picks up a small red cube from one box and places it on
another box, navigating around a wall.

The project uses **ROS 2 Jazzy**, **Gazebo Harmonic**, **ros2_control**, and **MoveIt 2**. You can control the robot by sending commands from a terminal or, optionally, by speaking them through a microphone connected to a serial audio device.

------------------------------------------------------------------------

## 1. What you need

  -----------------------------------------------------------------------
  Requirement                         Notes
  ----------------------------------- -----------------------------------
  Ubuntu 24.04                        Windows 11 users can use WSL2; see
                                      [Section
                                      2](#2-windows-users-install-wsl2)

  ROS 2 Jazzy                         The ROS 2 distribution used by this
                                      project

  Gazebo Harmonic                     The simulator used by this project


  A reasonably capable computer       A GPU can improve simulation
                                      performance
  -----------------------------------------------------------------------

**Optional for voice control:** a microphone board that streams 16-bit, 16 kHz PCM audio over a serial connection, plus the Vosk speech-recognition model.
------------------------------------------------------------------------

## 2. Windows users: install WSL2

Skip this section if you already have Ubuntu 24.04.

1.  Open **PowerShell as Administrator**.

2.  Run:
    ``` powershell
    wsl --install -d Ubuntu-24.04
    ```
3.  Restart Windows if prompted.

4.  Open **Ubuntu 24.04** from the Start menu and create your Linux
    username and password.

5.  Run all Linux commands in the Ubuntu terminal.

Windows 11 with WSLg can display Linux GUI application
------------------------------------------------------------------------

## 3. Install ROS 2 Jazzy

Follow the official ROS 2 installation guide:

[ROS 2 Jazzy --- Ubuntu (Debian
packages)](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

Choose **ROS 2 Jazzy** and **Ubuntu 24.04 (Noble)**. Install the `ros-jazzy-desktop` package as described in the guide.

After completing the official installation, open a new terminal and run:

``` bash
sudo apt update
sudo apt install -y \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pip
```

------------------------------------------------------------------------

## 4. Install Gazebo Harmonic, ros2_control, and MoveIt 2

This project uses Gazebo Harmonic with its ROS 2 integration. Install the required ROS packages:

``` bash
sudo apt update

sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-moveit \
  ros-jazzy-moveit-py \
  ros-jazzy-xacro
```

These packages provide:

  Package                        Purpose
  ------------------------------ ------------------------------------------
  `ros-jazzy-ros-gz`             ROS 2 integration with Gazebo
  `ros-jazzy-ros2-control`       Robot hardware and controller interfaces
  `ros-jazzy-ros2-controllers`   Standard ROS 2 controllers
  `ros-jazzy-gz-ros2-control`    Connects `ros2_control` to Gazebo
  `ros-jazzy-moveit`             Robot motion planning and manipulation
  `ros-jazzy-moveit-py`          Python interface for MoveIt
  `ros-jazzy-xacro`              Processes Xacro robot-description files

Verify the installations:

``` bash
source /opt/ros/jazzy/setup.bash

gz sim --version

ros2 pkg list | grep -E \
'ros_gz|controller_manager|moveit|gz_ros2_control'
```
------------------------------------------------------------------------

## 5. Download and build the project

### 5.1 Clone the repository

``` bash
cd ~

git clone https://github.com/CG-1999/p3o_moveit_ws.git

cd ~/p3o_moveit_ws
```

### 5.2 Install package dependencies

Initialize `rosdep` if it has not already been initialized:

``` bash
sudo rosdep init
```

If the command reports that the default sources list already exists, continue.

Update `rosdep` and install the dependencies declared by the packages in the workspace:

``` bash
rosdep update

source /opt/ros/jazzy/setup.bash

rosdep install --from-paths src --ignore-src -r -y
```

### 5.3 Build the workspace

``` bash
colcon build
```
------------------------------------------------------------------------

## 6. Run the simulation

Every new terminal that uses this workspace must source ROS 2 and the workspace overlay:

``` bash
source /opt/ros/jazzy/setup.bash
source ~/p3o_moveit_ws/install/setup.bash
```

In the first terminal, launch the simulation:

``` bash
ros2 launch robot_bringup p3o_bringup.launch.xml
```

Wait for the simulation and planning tools to start. You should see:

-   **Gazebo:** the Jaco2 robot, two boxes, a wall, and a small red
    cube.
-   **RViz:** the robot model and MoveIt planning scene.

To stop the launch, focus the terminal and press **Ctrl+C**.

------------------------------------------------------------------------

## 7. Control the robot using terminal commands

Keep the simulation running. Open a **second terminal**, source the ROS 2 and workspace setup files, and send commands to the `voice_command` service:

``` bash
source /opt/ros/jazzy/setup.bash
source ~/p3o_moveit_ws/install/setup.bash
```

Send one command at a time. Wait for the robot to finish moving before sending the next command.

  -----------------------------------------------------------------------
  Command                             Action
  ----------------------------------- -----------------------------------
  `object`                            Moves the hand to the approach
                                      position in front of the cube

  `pick the object`                   Opens the gripper, approaches and
                                      grips the cube, then lifts it

  `go to destination`                 Moves the hand to the destination
                                      position without placing the cube

  `place the object`                  Carries the cube around the wall,
                                      lowers it, and releases it
  -----------------------------------------------------------------------

For example:

``` bash
ros2 service call /voice_command robot_interfaces/srv/VoiceCommand "{command: 'object'}"
```

To send another command, replace `object` with the desired phrase:

``` bash
ros2 service call /voice_command robot_interfaces/srv/VoiceCommand "{command: 'pick the object'}"
```

``` bash
ros2 service call /voice_command robot_interfaces/srv/VoiceCommand "{command: 'place the object'}"
```

### Understanding the service response

The service response contains:

-   `accepted`: whether the command was accepted by the command handler.
-   `message`: a text explanation of the result.

**Important:** `accepted: true` means that the command was accepted. It does not necessarily mean that the robot has completed the movement. Wait until the robot stops moving before sending the next command.

The command handler refuses the same command twice in a row. To clear this command restriction, call the reset service:

``` bash
ros2 service call /reset_command std_srvs/srv/Trigger
```

------------------------------------------------------------------------

## 8. Reset the simulation scene

The cube may remain where it was dropped. To restore the original scene, stop the launch with **Ctrl+C** in the first terminal and launch it again:

``` bash
ros2 launch robot_bringup p3o_bringup.launch.xml
```
Restarting the simulation resets the Gazebo world and robot state.

------------------------------------------------------------------------

## 9. Optional: voice control

Voice control requires:

-   A microphone board or audio device that streams **16-bit signed PCM,
    16 kHz** audio over a serial port.
-   A serial connection accessible from Ubuntu or WSL2.
-   The Vosk English speech-recognition model.

### 9.1 Create a Python virtual environment

The voice recognizer uses both Vosk and ROS 2 Python packages. Create the virtual environment with `--system-site-packages` so it can also access packages such as `rclpy` and the ROS 2 interfaces installed by your workspace.

``` bash
python3 -m venv --system-site-packages ~/ros_venv
source ~/ros_venv/bin/activate
python3 -m pip install vosk pyserial
```

Whenever you work on the voice recognizer, activate this environment after sourcing ROS 2 and your workspace. If you already have a virtual environment containing Vosk, you can use it instead, provided it was created with `--system-site-packages` and can import `rclpy` and `robot_interfaces`.

Check that the required packages are available:

``` bash
python3 -c "import vosk; print('Vosk OK')"
python3 -c "import rclpy; print('rclpy OK')"
python3 -c "from robot_interfaces.srv import VoiceCommand; print('VoiceCommand interface OK')"
```

If you have already built the workspace without this virtual environment, rebuild the `robot_voice` package while the environment is active so its installed executable uses the virtual environment's Python interpreter:

``` bash
cd ~/p3o_moveit_ws
source /opt/ros/jazzy/setup.bash
source ~/ros_venv/bin/activate
colcon build --packages-select robot_voice
source install/setup.bash
```

### 9.2 Download the Vosk model

Download `vosk-model-small-en-us-0.15` from the [Vosk models page](https://alphacephei.com/vosk/models).

Extract it into a directory such as:

``` text
~/models/vosk-model-small-en-us-0.15
```

### 9.3 Start the voice recognizer

Open another terminal and source the ROS 2 and workspace setup files:

``` bash
source /opt/ros/jazzy/setup.bash
source ~/p3o_moveit_ws/install/setup.bash
```

Start the recognizer, replacing the serial port if your device uses a different name:

``` bash
ros2 run robot_voice voice_recognizer --ros-args \
  -p port:=/dev/ttyUSB0 \
  -p model_path:=$HOME/models/vosk-model-small-en-us-0.15
```

Say one of the supported phrases:

-   **"object"**
-   **"pick the object"**
-   **"place the object"**
-   **"go to destination"**

The recognizer detects the phrase and sends it to the same `/voice_command` service used by terminal control.

------------------------------------------------------------------------


## 10. Repository structure

The source code is organized into ROS 2 packages under `src/`.

  -----------------------------------------------------------------------
  Package                             Purpose
  ----------------------------------- -----------------------------------
  `robot_description`                 Robot model, meshes, joints,
                                      gripper, and robot description
                                      files

  `robot_moveit_config`               MoveIt configuration, planning
                                      settings, and planning-scene setup

  `robot_bringup`                     Launch files and controller
                                      configuration

  `robot_interfaces`                  Custom interfaces, including
                                      `PoseCommand` and `VoiceCommand`

  `robot_commander`                   Robot command handling and
                                      pick-and-place motion execution

  `robot_voice`                       Speech recognition and
                                      voice-command service client
  -----------------------------------------------------------------------

### Simulation environment

The simulated environment contains:

-   A Kinova Jaco2 arm with six joints and a two-finger gripper.
-   Two boxes on opposite sides of a wall.
-   A small red cube initially resting on the left box near its edge.
-   A wall positioned between the pickup and destination areas.

The documented world layout places the wall near `x = 0.7 m`, with the boxes approximately `0.6 m` on either side.

------------------------------------------------------------------------

## 13. Credits and licensing

-   The Kinova Jaco2 robot and gripper models include assets originating from [Kinova's 
`kinova-ros` repository](https://github.com/Kinovarobotics/kinova-ros). Those assets remain subject to their original license and copyright notices.
-   This project's original code is released under the **MIT License**. See the [`LICENSE`](LICENSE) file.
-   Third-party packages, models, meshes, and other assets retain their respective licenses. Check their original repositories and license files before redistributing them.

Contributions, bug reports, and suggestions are welcome. Please open an issue in the repository with relevant terminal output and steps to reproduce the problem.
