
# Hand held HMI for UR3

This gitlab repository is made for the Mechatronics project of the Hand held HMI for UR3 robotic arm. In this project, a UR3 robot is to be controlled wirelessly via an IMU. The data from the IMU is processed and transmitted by a ESP32 microcontroller, received by a computer with ROS2 humble via UDP communication, used by MoveIt 2 to manipulate the robot arm via the robot drivers. 

During the entire development process, the project went in various directions. This git repo is a guide to reach where the project currently stands, the neccessary packages and commands required to run the project, some code explanations and some common problems we faced and how to solve them.  

##  Package Requirements

Along side the packages above, there are some packages required to run the robot arm and the simulation via ROS2. The project was first developed onto a simulation and then tested on the real robot. This section covers the required packages for both the development phases.

- ur_description: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description
- ur_robot_driver: https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver.git
- gazebo_ros2_control: https://github.com/ros-simulation/gazebo_ros2_control.git
- moveit2: https://github.com/ros-planning/moveit2.git
- moveit_messages: https://github.com/ros-planning/moveit_msgs.git
- ros2_control: https://github.com/ros-controls/ros2_control.git
- ros2_controller: https://github.com/ros-controls/ros2_controllers.git
- rqt: https://docs.ros.org/en/humble/Concepts/Intermediate/About-RQt.html

The Gazebo simulation package is to be downloaded from its git: https://github.com/UniversalRobots/Universal_Robots_ROS2_Gazebo_Simulation 

Most of these packages can be also directly downloaded as debian from CLI with: 
```bash
sudo apt install ros-humble-<package_name>
```
All the packages related to a certain package can also be downloaded by: 
```bash 
sudo apt install ros-humble-ur* (for example)
```

##  Library Requirements for the ESP32-S
The libraries required to run the code on the ESP32-S are as follows:

1. The Wire library is included with the Arduino IDE, so no additional installation is required.

2. Adafruit Sensor Library : A common interface for various sensors.
https://github.com/adafruit/Adafruit_Sensor

3. Adafruit ADXL345 Unified Library : Used to get the accelerometer data - 
https://github.com/adafruit/Adafruit_ADXL345/blob/master/README.md

4. ITG3200 library: Used to get the gyroscope data -
https://github.com/Seeed-Studio/Grove_3_Axis_Digital_Gyro

5. Wifi.h: Enables network connection (local and Internet) with the ESP32-S -
https://github.com/arduino-libraries/WiFi

6. WifiUDP class: This class is part of the WiFi library and facilitates UDP communication over Wi-Fi. 

7. MadgwickAHRS Library: This library performs sensor fusion with the accelerometer and gyroscope data.
https://github.com/arduino-libraries/MadgwickAHRS

8. The github repository to all the default arduino libraries is:
https://github.com/arduino-libraries/WiFi


## Building the packages

After the prerequisite packages are installed, the packages from above are to be build in a ROS2 workspace. Due to certain package bindings, the packages are to be built in:

`~/proj_ws/src`.

After a successeful colcon build, there are a certain changes also to be made in certain files. Changes such as: 

- Turning off gravity in the Gazebo simulation:

    In the `empty.world` file located in `/opt/ros/humble/share/gazebo_ros/worlds` directory, the gravity is to be turned off by adding the following code:
    ```
    <?xml version="1.0" ?>
    <sdf version="1.5">
    <world name="default">
        <!-- Turn off gravity -->
        <physics type="ode">
        <gravity>0 0 0</gravity>
        </physics>
        <!-- A global light source -->
        <include>
        <uri>model://sun</uri>
        </include>
        <!-- A ground plane -->
        <include>
        <uri>model://ground_plane</uri>
        </include>
    </world>
    </sdf>
    ```
    Gravity is disabled from the simulation to stop the robot from falling down after the controller switching.

- Robot start position is to be set to "test configuration" for the simualtion:

    The initial position of the robot is to be changed from the up position to avoid start up singularity in the simulation. This file is found in the directory `/opt/ros/humble/share/ur_description/initial_postitions.yaml` 
    ```
    shoulder_pan_joint: 1.536
    shoulder_lift_joint: -1.623
    elbow_joint: 1.396
    wrist_1_joint: -1.204
    wrist_2_joint: -1.6057
    wrist_3_joint: -1.047
    ```
    
    This issue is not met in the real robot control, as by launching the drivers the robot starts up in the real time state of all the joints. It is still to be noted that incase of singularity, the real robot is to be moved out of singularity manually by shifting to headless mode by holding the button behind the robot control touch panel.
    
## Deployment

In this section the various CLI ROS2 commands are to be called to start the different process are shown.

- Simulation:

    The simulation is launched from the `ur_simulation_gazebo` package. This package offers two launch options, with and without MoveIt. For this project the launch file with MoveIt is used.
    ```bash
  ros2 launch ur_simulation_gazebo ur_sim_moveit.launch.py 
    ```
    This launches Rviz with Moveit motion planning. Here the robot can be controlled by giving the goal position in the motion planning panel. This simulation uses joint_trajectory_controller.
- Robot driver:

    If the real robot is to be used then the instead of the simulation, the ur driver and robot control is to be launched. Before the robot driver is launched, it is a good prectice to test the connection with the robot:
    ```bash
    ping 192.168.56.101
    ```    
    after a successful response, the robot driver is to be launched:
    ```bash
    ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3 robot_ip:=192.168.56.101
    ```
    this should launch Rviz with the robot in its actual state. If the robot is not showing there is a communication issue and must be dealt with first.
    
    After the driver is launched, the remote_control program is to be started in the ur control panel. Then the controller and moveit is launched by:
    ```bash
    ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur3 launch_servo:=true
    ```
    With this the robot can be already controlled by moveit via the scaled_joint_trajectory_controller.

- Joy stick control:

    To control the robot (simulation or real) can be done by a joystick (example: XBOX controller). It can be done with launch file located in the servo package from the git. Due to a different requiremnt for the controller switching, there are two launch files made.
    
    For the simulation:
    ```bash
    ros2 launch moveit_servo ur_joy_sim.launch.py
    ```

    For the real robot:
    ```bash
    ros2 launch moveit_servo ur_joy_robot.launch.py
    ```
    This code runs the joy node, creates an instance of the servo node and switches controllers to forward_velocity controller.

- IMU control:

    To use the IMU to control the robot, firstly in the `udp_ros2_receiver` from the `imu_receiver` package, the UDP communication is to be setup with the correct wifi and receiver ip and port. After this adaptation, just like the joy stick control, depending on the requirement, the imu receiver is launched: 

    For the sim:
    ```bash 
    ros2 launch imu_receiver imu_sim.launch.py
    ```
    For the real robot:
    ```bash 
    ros2 launch imu_receiver imu_robot.launch.py
    ```

    This launch file runs the `udp_ros2_receiver` node which launches the communication with the ESP32 and switches controllers to forward_velocity_controller.

- Mod_Lin_vel_ZUPT.ino:

    This code makes use of the gyroscope to control the angular rotation of the robot arm. The linear motion of the robot arm however does not work as intended based purely on the acceleration data due to a equal and opposite signal on the movement of hand. For set threshold values, the corresponding magnitude of the linear velocity is set.
    The sensor data are only read when the button is pressed. On releasing the button, only zero values are sent.

- Use_tilt_1click_2clicks_ctt_Vel.ino:

    This code uses the orientation of the hand to control both the linear and angular motion of the robot arm.
    On pressing the button once, the hand motion controls only the angular motion.
    On pressing the button twice, the hand motion controls only the linear motion.
    The button has no other additional feature.