# Cubic Doggo 06R: Homemade 12-DOF 4-Legged Robot Recipe, With IMU

Cubic Doggo Doggo 06R High Mobility is an upgrade from the base <a href="https://github.com/SphericalCowww/CubicDoggo">Cubic Doggo</a>. It receives several mechanical improvements and uses an IMU for balance. The upgraded CADv2 files can be found in <a href="https://github.com/SphericalCowww/CubicDoggo_06R/tree/main/src/my_robot_description/mesh/CADv2">GitHub directory</a>/<a href="https://www.printables.com/model/1790901-cubic-doggo-06r-high-mobility">Printables</a>.

Demos: wobbly IMU (<a href="https://www.reddit.com/r/robotics/comments/1u1iql9/cubic_doggo_update_wobbly_imu/">Reddit</a>/<a href="https://www.reddit.com/r/ROS/comments/1u1j9yf/cubic_doggo_update_wobbly_imu/">Reddit</a>), standing IMU tunning (<a href="https://www.reddit.com/r/robotics/comments/1ugo3kj/cubic_doggo_update_returning_to_basics_after_all/">Reddit</a>/<a href="https://www.reddit.com/r/ROS/comments/1ugw66z/cubic_doggo_update_returning_to_basics_after_all/">Reddit</a>), leg lifting (<a href="https://www.reddit.com/r/robotics/comments/1ux2n51/cubic_doggo_update_what_does_it_takes_to_lift_its/">Reddit</a>), walking with IMU (<a href="https://www.reddit.com/r/robotics/comments/1v69uqf/cubic_doggo_upgrade_walking_with_imu/">Reddit</a>)

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo_highLift.gif" height="220"><img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo_IMU.gif" height="220">

* Left: the following shows the high-lift mode available after all the mechanical improvements. The black notepad in the center is 1cm in height, and the robot is able to land on it with all 4 of its feet. However, you can see that landing off the notepad gives a rather high impact load to the landing leg.
* Right: walking with IMU balance correction based on BNO055, controlled using PID (technically on kP to avoid diverging oscillation). It's walking down from the notepad because the current IMU system cannot support the high-lift mode. Although the effect is not obvious, the robot is constantly trying to balance itself after standing up and during walking.
* Note also that a servo (or servos) from the robot's back-right leg is likely damaged/performance-reduced from dimension collisions during the test using the spring/compliant feet (see <a href="https://www.reddit.com/r/robotics/comments/1ux2n51/cubic_doggo_update_what_does_it_takes_to_lift_its/">Reddit</a>) 

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo_foward.webp" height="200"><img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo_right_left.webp" height="200"> 

* Left: walk gait forward
* Right: walk gait turn right then turn left

## Ingredients

### CAD Improvements

1. Support on the 1st servos on both sides
2. Support on the 3rd servos. These joints always broke first
3. Spring-like feet (<a href="https://www.reddit.com/r/robotics/comments/1un8jxc/3dprinted_compliant_robot_legs/">Reddit</a>)
4. Smaller feet tip. Swinging less mass should cause less wobbling
5. Start using PLA+

Also updated the initial leg position such that the center of mass is optimized at trotting in place.

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo1.png" height="300"> <img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo2.png" height="300"> 

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo3.png" height="200"> <img 
src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo6.png" height="200"> <img 
src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/CubicDoggo7.png" height="200"> 

### IMU Hardware 

| device | models | count | specification |
| - | - | - | - |
| IMU | Adafruit <a href="https://www.adafruit.com/product/2472?srsltid=AfmBOopFaOJasrKIi1FkizYHaVd5CtUsoR6xX3qAALgU8sYoLY70Q55M">BNO055 [ADA2472]</a> | 1 | in-system Kalman Filter, but rate capped at 100 Hz |
| IMU | <a href="https://de.aliexpress.com/item/1005009869623539.html">BMI088</a> | 1 | rate available at 200 Hz after ROS2 ``imu_filter_madgwick`` |
| IMU | <a href="https://de.aliexpress.com/item/1005010500159119.html">ICM-42688-P</a> | 1 | rate available at 200-400 Hz after ROS2 ``imu_filter_madgwick`` |

So far, only BNO055 has been tested. Future incorporation with BMI088 or ICM-42688-P will likely improve the IMU performance: the current PID oscillation is potentially caused by delayed IMU correction at the BNO055 readout rate set to 50 Hz.

## Testing IMU/Peripherals

### Testing IMU BNO055

Follow <a href="https://cdn-learn.adafruit.com/downloads/pdf/bno055-absolute-orientation-sensor-with-raspberry-pi-and-beaglebone-black.pdf">link</a>; it's a bit outdated, so do change it up a bit and actually connect via I2C instead for RaspPi > 3:

  * Vin to 1
  * GND to 9 
  * SDA to 3
  * SCL to 5
  * RST to 11

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/fig_IMUconnection.png" width="400">

Then do:

    sudo apt update && sudo apt install -y i2c-tools gpiod libgpiod-dev
    sudo gpiodetect
    sudo gpioset gpiochip4 17=1                                         # enable reset pin
    sudo i2cdetect -y 1                                                 # if 28 lights up, it's alive

    sudo usermod -aG i2c $USER
    sudo usermod -aG dialout $USER
    sudo reboot
    i2cdetect -y 1

To test BNO055 without ROS:
    
    sudo apt install -y python3-venv python3-pip python3-lgpio
    cd CubicDoggo_06R/python_test_scripts
    python3 -m venv env
    source env/bin/activate
    pip install adafruit-circuitpython-bno055 rpi-lgpio
    python bno_test.py
    
To test BNO055 with ROS:

    cd CubicDoggo_06R
    colcon build
    source install/setup.bash
    ros2 run my_robot_peripheral imu_bno055_node
    # on another terminal
    ros2 topic echo /imu/euler              # show IMU content
    ros2 topic hz /imu/euler                # show IMU read speed

### Testing the joystick controller:

    ls /dev/input/js*
    # output: /dev/input/js0
    # otherwise do: sudo jstest /dev/input/js0
    ros2 run joy joy_enumerate_devices
    # if no device found
    sudo usermod -aG input $USER
    sudo reboot

    cd CubicDoggo_06R
    colcon build
    source install/setup.bash
    ros2 run joy joy_node
    # on another terminal
    ros2 run my_robot_controller cubic_doggo_joy_control
    # on yet another terminal
    ros2 node info /cubic_doggo_joy_control    
    ros2 topic info /joy --verbose
    ros2 topic echo /joy

### Checking RaspPi power

    for d in /sys/class/hwmon/hwmon*; do echo -n "$d: "; cat "$d/name"; done   # find the correct path for power alarm
    # update /home/cubicdoggo/Documents/CubicDoggo_06R/src/my_robot_bringup/launch/cubic_doggo.with_lifecycle.launch.py
    echo timer | sudo tee /sys/class/leds/ACT/trigger                          # trigger LED first
    sudo chmod -R 777 /sys/class/leds/ACT/                                     # enable LED to indicate battery condition
    sudo chmod -R 777 /sys/class/hwmon/hwmon*/                                 # enable reading of power alarm/voltage
    # test the node 
    echo 0 > /tmp/fake_alarm                                                   # create a fake alarm by
    ros2 run my_robot_peripheral rasp_pi_peripheral_node --ros-args -p alarm_path:=/tmp/fake_alarm
    echo 1 > /tmp/fake_alarm                                                   # create a fake alarm by

## Running the robot

Follow this <a href="https://github.com/SphericalCowww/CubicDoggo/tree/main#running-a-single-servo-on-ros2">GitHub section</a> to set up the servos.

### Assembly and Launching URDF

Run the following to view the moving parts:

    cd CubicDoggo_06R
    colcon build
    source install/setup.bash
    ros2 launch my_robot_description cubic_doggo.rviz.launch.xacro.py

Notice that the placement of the first servo is different between the front and back legs.

### Launching with commands

Under: ``CubicDoggo_06R/src/my_robot_description/urdf/cubic_doggo.ros2_control.xacro``

   * use ``<plugin>mock_components/GenericSystem</plugin>`` if just want rViz
   * use ``<<plugin>cubic_doggo_namespace/HardwareInterfaceU2D2_cubic_doggo</plugin>`` if want to control hardware

Under: ``CubicDoggo_06R/src/my_robot_bringup/launch/cubic_doggo.with_lifecycle.launch.py``

   * choose from:
     * ``executable="cubic_doggo_lifecycle"`` for no IMU
     * ``executable="cubic_doggo_lifecycle_imuNode"`` for standing with an IMU node
     * ``executable="cubic_doggo_lifecycle_imuController"`` for standing with an IMU controller using ``ros2_control``
     * ``executable="cubic_doggo_lifecycle_imuController_walking"`` for standing/walking with an IMU controller using ``ros2_control``
     * ``executable="cubic_doggo_lifecycle_imuController_walkingToggle"`` to start with no IMU, but can toggle on for standing/walking with an IMU controller using ``ros2_control``

   * comment out ``imu_node`` unless using ``executable="cubic_doggo_lifecycle_imuNode"``
   * comment out ``rviz_node`` if don't want rViz to show
   * comment out ``joy_driver_node`` and ``joy_controller_node`` if don't want the joystick controller
   * comment out ``peripheral_node`` if don't want warning from low power

Start the robot (skip launching rviz_node, joy_driver_node, or joy_controller_node if needed):

    cd CubicDoggo_06R
    colcon build
    source install/setup.bash
    # comment in rvis node in CubicDoggo_06R/src/my_robot_bringup/launch/cubic_doggo.with_lifecycle.launch.py
    ros2 launch my_robot_bringup cubic_doggo.with_lifecycle.launch.py
    # on another terminal
    ros2 topic pub -1 /leg_set_named example_interfaces/msg/String "{data: "rest"}"
    ros2 topic pub -1 /leg_set_named example_interfaces/msg/String "{data: "stand"}"
    ros2 topic pub -1 /leg_set_named example_interfaces/msg/String "{data: "sit"}"
    ros2 topic pub -1 /leg_set_named example_interfaces/msg/String "{data: "bow"}"
    ros2 topic pub -1 /leg_set_joint example_interfaces/msg/Float64MultiArray "{data: [0, 3.14, 3.14, 3.54]}"
    ros2 topic pub -1 /leg_set_pose my_robot_interface/msg/CubicDoggoLegPoseTarget "{leg_index: 0, x: -0.092, y: 0.053, z: 0.135}" 
    ros2 service call /leg_walk_toggle std_srvs/srv/SetBool "{data: true}"
    ros2 service call /leg_walk_toggle std_srvs/srv/SetBool "{data: false}"

Check out all the gait/IMU options under ``CubicDoggo_06R/src/my_robot_commander/src/cubic_doggo_lifecycle_imuController_walking.cpp``:

    # rclcpp::get_logger("").set_level(rclcpp::Logger::Level::Warn);        // for silencing output
    ...
    # aw_strat.i_max =  0.05;
    # aw_strat.i_min = -0.05;
    # double kP = 0.0016, kI = 0.0001, kD = 0.0;     // NOTE: PID
    # double corr_v_thres = 3.0, corr_d_thres = 1.0;              // threshold on pitch/roll and their vel 
    # double corr_z_limit_kD = 0.01, corr_z_limit = 0.025;       // limit on +/- z
    # double pitch_shift = 0.643, roll_shift = -2.917;              // basic on-support reference

    # auto loop_rate = rclcpp::WallRate(update_rate_);        // Hz, for consistent loop rate
    # double maxVelScale = 1.0, maxAccScale = 1.0;
    # int    waypoint_N_walk   = 40;                         // number of waypoints for each cycle
    # double waypoint_dt_walk  = 0.5/double(update_rate_);    // second for each waypoint, to match loop rate
    # int    waypoint_N_stand  = 1;                           // standing require immidiate reaction
    # double waypoint_dt_stand = 1.0/double(update_rate_);    // standing require faster trajectory
    # double IK_bufferTime     = 0.10;                        // time at end of cycle buffer for IK calc
    # double swing_fraction    = 0.32;                        // creep < 0.25 < stable trot < 0.5 < trot
    # double lift = 0.02, x_stride_max = 0.02, y_stride_max = 0.03, x_shift = 0.0, y_shift = -0.007;

### Launching at the start of RaspPi

    chmod +x /home/cubicdoggo/Documents/CubicDoggo_06R/start_robot.sh
    sudo cp /home/cubicdoggo/Documents/CubicDoggo_06R/robot_startup.service /etc/systemd/system/robot_startup.service
    sudo chmod 644 /etc/systemd/system/robot_startup.service
    sudo systemctl enable robot_startup.service                                # now will start at reboot
    sudo systemctl daemon-reload                                               # reload whenever there is a change
    # sudo systemctl restart robot_startup.service                             # restart, even if is rrunning
    # sudo systemctl stop    robot_startup.service                             # stop right now, kill all relevant nodes
    # sudo systemctl disable robot_startup.service                             # disable at reboot
    # journalctl -u robot_startup.service -n 100 > start_robot_output.txt      # to check the output
    # journalctl -u robot_startup.service -f

## Tracking the variables

Run the robot first:

    cd CubicDoggo_06R
    colcon build
    source install/setup.bash
    ros2 launch my_robot_bringup cubic_doggo.with_lifecycle.launch.py

### Reading out variables from ROS

    # on another terminal for joint states
    ros2 topic echo /joint_states
    # on another terminal for IMU
    ros2 topic echo /imu/euler

### Tracking/plotting variables using PlotJuggler

To track the values (remember to connect the RaspPi to a monitor):

    # on another terminal for plotjuggler
    sudo apt install ros-jazzy-plotjuggler-ros
    ros2 run plotjuggler plotjuggler
    # load CubicDoggo_06R/monitor_plot.xml 
    # or starting over again:
    ## start => locate the following
    ### /imu/data
    ### /imu/euler
    ### /joint_states
    ## OK
    ## on the left panel, expand /imu and /joint_states and drag the variable to the center for live plotting

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/plotJuggler0.png" width="500">

Note that to enable plotting, the robot needs an HDMI cable to connect to the monitor, a mouse, a keyboard, and a direct power source (it's rather energy-consuming). The controller is still remote. This means extra weights are placed on the robot, and so what's being plotted is not exactly equivalent to battery mode. The photo shows the connections:

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/fig_plotConnections.png" width="400">

### IMU balancing

Configuration (update the code if direction differs):

    roll, negative when tilting forward
    pitch, negative when tilting leftward

Checking loop speed for latency, including IK calculation and IMU readout:

    ros2 topic hz /joint_states

Standing up and then changing to a slope, with Kp parameter only. Never correct to the exact values:

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/plotJuggler1_standThenSlope_Ponly.png" width="500">

Standing up and then changing to a slope, with full PID parameters. Large oscillations:

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/plotJuggler1_standThenSlope_PID.png" width="500">

### Walking gaits

Walking gait, trotting in place:

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/plotJuggler2_walkingGait.png" width="500">

Walking gait with IMU, trotting in place:

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/plotJuggler2_walkingGait_IMU.png" width="500">

High-lift walking gait, trotting in place:

<img src="https://github.com/SphericalCowww/CubicDoggo_06R/blob/main/plotJuggler2_walkingGait_HighLift.png" width="500">

## Next directions

- <a href="https://github.com/SphericalCowww/CubicDoggo_07B">Cubic Doggo 07B Wouf</a>: ST-3215-C018 servo adaptation (higher torque, cheaper, but harder to develop)
- <a href="https://github.com/SphericalCowww/CubicDoggo_06Z">Cubic Doggo 06Z Neucommu</a>: AI and simulation testbed for reinforcement learning

## References:

- Dr Jon EA: Pico & Pico 2, The BNO055: At Last, an IMU I Can Tame Quickly - C/C++ (<a href="https://www.youtube.com/watch?v=x6I02YAyZmU">YouTube</a>) 
- ROS1 Packages for CHAMP Quadruped Controller (<a href="https://github.com/chvmp/champ">GitHub</a>) => node based IMU control with classical walk gait
- Spot Micro (<a href="https://github.com/mike4192/spotMicro">GitHub</a>, <a href="https://spotmicroai.readthedocs.io/en/latest/">link</a>) => node based IMU control with classical walk gait
- Pupper V3 (<a href="https://pupper-v3-documentation.readthedocs.io/en/latest/">link</a>) => ros2_control based IMU control with RL walk gait

## Acknowledgements

- Some utility programs are adapted from the ROBOTIS DYNAMIXEL Workbench examples: https://github.com/ROBOTIS-GIT/dynamixel-workbench/tree/main/dynamixel_workbench_toolbox/examples/src. These files remain licensed under the Apache License 2.0. Modifications are documented in the source files.

- Thanks to all the Redditors for their nice comments/advices :)


