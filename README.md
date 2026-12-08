# CollRob — collective robotics in ROS 2 and Gazebo

<p align="center">
  <img src="docs/media/swarm.gif" width="640" alt="Top view of 20 simulated robots forming clusters in a closed room"><br>
  <sub>20 robots in Gazebo Fortress, all running the same controller: drive, stop next to another robot, leave after a
  while. Orange = a neighbour within 1 m. Top view drawn from the simulator's ground-truth poses; time is simulated time.</sub>
</p>

Exercises of a Collective Robotics course, solved as a ROS 2 Humble package plus Python simulations:

- **Single-robot behaviours in Gazebo:** collision avoidance, wall following and a cleaning robot that covers a room in
  back-and-forth strips. They are built on a two-level architecture: behaviour nodes publish symbolic commands
  (`forward`, `left`, `stop`…), and one motion node turns them into velocities.
- **Swarm aggregation in Gazebo:** 20 differential-drive robots with lidars. They use the laser as a proximity sensor,
  stop next to each other and leave clusters after a timeout.
- **Swarm models in Python:**
  - Poisson-process and swarm models (sheet 1);
  - Buffon's needle and aggregation with anti-agents (sheet 3);
  - a reduced model of a locust swarm on a ring, and delayed rate equations for searching and homing (sheet 4).

## What the simulation re-test found

I ran every behaviour again, headless, in Gazebo Fortress, and logged the true robot poses
([`sim_test/`](sim_test)). Several things did not work as the code intended. They are fixed in separate commits.

<p align="center">
  <img src="docs/media/behaviours.gif" width="900" alt="The three single-robot behaviours in the simulated room: collision avoidance, wall following at a constant distance, cleaning in straight parallel strips"><br>
  <sub>The single-robot behaviours after the fixes, replayed from the simulator's ground-truth poses (each panel plays its whole run).</sub>
</p>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/behaviours_dark.png">
  <img src="docs/media/behaviours_light.png" alt="Paths of the single-robot behaviours in the simulated room">
</picture>

| problem | effect in simulation | fix |
|---|---|---|
| `collision_avoidance.py` checked samples `[0:120]` and `[-120:]` of a 180° scan as "front". | Those samples are the two **sides**: an obstacle straight ahead was never seen. The robot stayed pressed against the box for the last 27 s of a 3-minute run. | The front cone (±30°) is chosen from the scan's own angles. Never stuck in the same run: longest pause 1 s. |
| `wall_follower.py` and `cleaning_robot.py` import `tf_transformations`, which the package does not declare. | On a clean ROS 2 install the node dies at start-up, and the robot does not move at all (0 m in 180 s). | The yaw is computed from the quaternion directly. The package now declares its real dependencies. |
| The wall follower and the cleaning robot steered only on the wheel odometry. | Every in-place turn over-rotates by a few percent (wheel slip), so the heading drifts: the wall follower traced tilted rectangles across the room, and the cleaning strips bent by 3-4° and crossed each other. | The wall follower now follows the right wall on the lidar: a line fitted to the side beams gives distance and direction, and it steers with arc commands; it stayed 0.3-0.8 m from the wall 100 % of the time over 5.4 laps. The cleaning robot squares up on the far wall before each strip, keeps measuring it while driving, and corrects the odometry heading; strips are straight (median heading error 0.9° per strip) and it stops when the room is done. |
| The swarm robot declared its lidar as `type="lidar"`. | Gazebo Fortress implements only `gpu_lidar`: no scan was ever published, so **the swarm was blind**. Every robot drove straight into a wall. | `gpu_lidar`, and one `Sensors` system in the world instead of one per robot. |
| Three Python processes per robot (60 for the swarm), two of them logging every command at 10 Hz. | About 48 MB per process, so roughly 2.8 GB for 60 processes and about 400 log lines per second. This is the likely cause of the crashes the original README mentions. | [`control/swarm_runner.py`](collrob/control/swarm_runner.py) runs the 60 nodes in one process (52 MB). The per-message logs are at debug level. `SINGLE_PROCESS=0` keeps the old layout. |
| The swarm controller treated walls as neighbours, re-drew its random "wake-up" move every 0.1 s, and read "closer than the lidar's minimum range" as free space. | Robots lined the walls instead of aggregating; they jittered in place when waking up; a robot touching a wall kept pushing. | Close obstacles wider than a robot are walls: the robot turns away instead of stopping (`ignore_walls` parameter). One move per wake-up, never forward into an obstacle. `-inf` ranges count as contact. |

Aggregation with 20 robots, same spawn poses (seed 7). Averages over simulated time 130–190 s, computed by
[`sim_test/swarm_metrics.py`](sim_test/swarm_metrics.py); a cluster is a group of robots linked by distances below 1 m:

| controller | largest cluster | robots in a cluster | robots within 0.8 m of a wall |
|---|---|---|---|
| original logic, with the lidar fixed | 4.0 | 9 / 20 | 20 / 20 |
| one wake-up move, walls told apart | 7.2 | 19.1 / 20 | 17.6 / 20 |
| final: also `-inf` handling and a safe wake-up | **7.8** | 18.0 / 20 | **14.9 / 20** |

Clusters still form mostly in the corners, where the walls slow robots down. With software rendering of 20 lidars,
Gazebo ran at about 0.4× real time on the test PC.

## Run it

```bash
./install.sh                                  # apt packages (ROS 2 Humble repository needed), colcon build, tests
cd collrob && source install/setup.bash
ros2 launch collrob gazebo.launch.py          # collision avoidance   (wall / cleaning .launch.py for the others)
ros2 launch collrob swarm.launch.py           # 20 robots; NUM_ROBOTS=<n> SEED=<int> SINGLE_PROCESS=0|1
HEADLESS=1 ros2 launch collrob swarm.launch.py    # no Gazebo window: server only, sensors rendered off-screen
```

The headless re-test runs a launch file for a fixed time and logs the true poses:
`./sim_test/run.sh swarm.launch.py 600 swarm swarm_world`. It uses its own ROS domain and Gazebo partition and stops only
the processes it started. Then `python3 sim_test/swarm_metrics.py sim_test/out/swarm.csv` prints the swarm metrics,
`wall_metrics.py` and `coverage.py` the wall-following and cleaning metrics, and `swarm_gif.py` / `behaviours_gif.py`
draw the animations.

The exercise sheets:

```bash
cd sheet3 && python3 buffon_needles.py && python3 anti_aggregation.py
cd sheet4 && python3 exercise1.py && python3 exercise2.py
jupyter notebook sheet1/main.ipynb
```

## Testing

| What | Result |
|---|---|
| `colcon build` of the package (ROS 2 Humble) | OK |
| Unit tests on synthetic scans ([`collrob/test`](collrob/test)): front cone, wall vs robot, one wake-up move, yaw, wall distance and direction, heading error on a wall | 6 / 6 pass |
| Every behaviour in Gazebo, headless, ground-truth poses | 180-480 s per single-robot behaviour; 4–10 min (wall clock) per swarm run; results above |
| `sheet3/buffon_needles.py`, `sheet4/exercise1.py`, `sheet4/exercise2.py` | run and regenerate their figures (π estimated 3.138) |
| `sheet1/main.ipynb` | not re-run in full: its simulations need more than 10 minutes; the saved outputs are the original ones |

The exercise texts are not included: they belong to the course.

## My contribution

This was a two-person project. We worked together across all four sheets: the ROS 2 package, the Gazebo worlds and
robot models, the behaviours, and the Python simulations and analyses. The simulation re-test and the fixes above
were done for this public version.

## Credits

**Federico Urbini** and Daniele Petrini, Collective Robotics course, winter term 2025/26.
