# Assignment-Control
**Minor Embedded System and Autonomous Machines, Assignment Control**

The 'Control Assignment' is a ROS2 project for the Minor ESAM. It controls a Phidget stepper motor and will move a certain trajectory. 
In this repository all the code has come together, some parts work independently of the trajectory controller.
## Installation Guide
---
### Prerequisites
To install this project, you need to have ROS2 Jazzy installed. Follow the instructions on the [official ROS2 website](https://docs.ros.org/en/jazzy/Installation/Alternatives/Ubuntu-Development-Setup.html). To run and build this project, additionally the Phidget 22 library is also required. Follow the instructions on the [Phidget website](https://www.phidgets.com/docs/OS_-_Linux) to install the library.

### Cloning and Building
Clone this repository to the src directory of your ROS2 workspace:
```bash
git clone https://github.com/RianneKramer/Assignment-Control.git
```
Build it in your workspace:
```bash
cd ~ws
colcon build
```
Don't forget to source the project before trying to run it.
```bash
cd ~ws/install
source setup.bash
```

### Starting and Running the Project
To launch the project make sure your Phidget is connected. Make sure the Hub Serial and Hub Port are correctly changed in your code. You can launch the code by using the following command:
```bash
ros2 launch phidget_control_pkg phidget_position_trajectory.launch.xml
```
or
```bash
ros2 launch phidget_control_pkg phidget_velocity_trajectory.launch.xml
```


## The IMU Sensor
---
The IMU sensor does not get launched with the rest of the project, but can be started alongside of it. The ESP32 code for the sensor is in the `ext` directory. Upload this to your ESP32, do not forget to check the pins if they correspond with your development board.

To run the code make sure the IMU sensor is connected, check the port it's on (`ls /dev/tty*`) and launch the code.
```bash
ros2 launch hardware_description_pkg imu.launch.xml
```
From this point you can check the topics it broadcasts to: `/imu_broadcaster/imu` and `/imu_broadcaster/odom`

### Testing
In the `test` directory, under imu, two Python files exist. These were used to capture and validate the IMU data. `python3 capture_imu.py data/rest --seconds 240` will record the IMU serial port and output the data to `data/rest`. `python3 validate_odometry.py data/rest` will then calculate the positions using numerical integrations.