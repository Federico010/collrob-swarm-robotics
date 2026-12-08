# collrob — behaviour-based robots in Gazebo (exercise sheet 2)

This repository contains the solution for Exercise Sheet 2: **Behavior-based robotics and collective behaviors**.
All the code is organized inside a single ROS 2 package called collrob, created to manage nodes, launch files, robot descriptions, worlds, and configuration files using the standard ROS 2 workflow with package.xml and CMakeLists.txt.

The simulations are executed using Gazebo Ignition, which is connected to ROS 2 through the ros_gz_bridge. This choice was made because of previous experience with Gazebo Ignition and its stable integration with ROS 2, allowing us to simulate sensors such as LaserScan and Odometry and to control the robots through ROS topics. Instances of the three single robot simulations are in the `images/` folder.

To run the code, make sure to source the environment by staying in the `collrob/` folder and running:
~~~bash
source ros2.sh
~~~

### Exercise 1: Behaviors of a single robot
Each robot follows the same control architecture. High-level behavior nodes publish string-based commands such as forward, backward, left, right, stop, turn_slow_left, and turn_slow_right. These commands are converted into velocity commands by the low-level controller move.py, which subscribes to /robot_behavior and publishes cmd_vel. This separation keeps the behavior logic simple and independent from low-level motion control.

1a. The single-robot collision avoidance behavior is implemented in collision_avoidance.py. The robot continuously reads LaserScan data and checks a frontal sector. When an obstacle is detected closer than a predefined threshold, the robot switches from forward motion to a backward motion for a fixed amount of time, then rotates to the left, and finally resumes forward motion only if the frontal area is free. The behavior is implemented as a finite state machine with time-based transitions to avoid oscillations and local minima.
To run this robot:
~~~bash
ros2 launch collrob gazebo.launch.py
~~~

1b. The wall-following behavior is implemented in wall_follower.py. The robot moves forward until a wall is detected in front. It then stops, computes a 90-degree rotation target using odometry, and turns left until the target orientation is reached. Once the rotation is completed, the robot resumes forward motion. By repeatedly applying this logic, the robot follows the walls of the environment without sliding along them. The behavior is implemented using a small state machine with explicit braking and turning phases.
To run this robot:
~~~bash
ros2 launch collrob wall.launch.py
~~~

1c. The cleaning robot behavior is implemented in cleaning_robot.py. This behavior uses both LaserScan and Odometry and is based on a strip-by-strip coverage strategy. During the initialization phase, the robot aligns itself with the environment by detecting walls and performing 90-degree and 180-degree rotations. During the cleaning phase, the robot moves forward until it reaches a wall, turns 90 degrees, moves sideways by approximately the robot width, turns again by 90 degrees, and starts a new sweep in the opposite direction. This logic is encoded as a finite state machine that allows systematic coverage of the environment.
To run this robot:
~~~bash
ros2 launch collrob cleaning.launch.py
~~~

### Exercise 2: Behaviors of robot swarms
The swarm behavior is implemented in swarm_robot.py and launched using swarm.launch.py. The launch file spawns 20 robots in a shared environment. Each robot is spawned at a random position and orientation, runs in its own ROS namespace, and executes exactly the same controller code. For each robot, the nodes move.py, swarm_robot.py, and main.py are launched.

Robots stop when they get close to another robot by reusing LaserScan data as a fake proximity sensor. If several laser beams in front are below a distance threshold, the robot assumes another robot is nearby and switches to a STOP state. The time spent in the STOP state is limited using a timer, after which the robot enters a WAKEUP state and performs a small random motion before returning to forward motion. By tuning the stopping distance, stop duration, and wakeup motion, an aggregation behavior emerges in which robots tend to form clusters, occasionally leave them, and rejoin them shortly after.
To run the swarm:
~~~bash
ros2 launch collrob swarm.launch.py
~~~

### Limitations (original text) and what changed

*"Due to computational limitations, the swarm simulation with 20 robots caused crashes and performance issues on our
machine."* The re-test in simulation found the causes; see the main README of the repository. The swarm now runs with
20 robots in one process (`control/swarm_runner.py`), with working lidars. `HEADLESS=1` runs any launch file without a
Gazebo window.
