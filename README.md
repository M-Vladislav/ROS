# ROS 2 Navigation Experiments

Educational experiments in mobile robotics: waypoint navigation, odometry-based motion and trajectory visualization using ROS 2 and Python.

## Experiments

| Script | Purpose | Output |
| --- | --- | --- |
| `nav_goals.py` | Send a sequence of goal poses to Nav2 and record navigation outcomes. | `nav_odom.csv` |
| `pentagon_mover.py` | Follow a pentagonal path using odometry feedback. | `pentagon_odom.csv` |
| `plot_trajectory.py` | Plot a recorded path and mark its start and finish. | `trajectory.png` |
| `plot_map_and_traj.py` | Overlay recorded navigation data and goals on a ROS occupancy grid. | `map_and_trajectory.png` |

## Environment

- ROS 2 with `rclpy`, `geometry_msgs` and `nav_msgs`
- Nav2 and `nav2_simple_commander` for waypoint navigation
- Python 3, NumPy and Matplotlib for visualization

The scripts are intended for an educational simulation with a compatible robot, odometry, map and navigation stack already configured. This repository does not include the simulator or its complete launch configuration. Use the robot's simulation environment before running navigation or motion scripts; the scripts are not a standalone robot deployment.

## Visualizing recorded data

After collecting the odometry CSV in a suitable simulation environment, generate a trajectory plot:

```bash
python3 plot_trajectory.py pentagon_odom.csv trajectory.png
```

The map overlay additionally requires a running ROS 2 node publishing `/map` and a recorded `nav_odom.csv` file.

## Focus

Coordinate frames, geometric trajectories, feedback from odometry, and visual inspection of recorded paths. The experiments are coursework, not a production navigation system.
