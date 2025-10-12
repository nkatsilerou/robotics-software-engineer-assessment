# Robotics Software Engineer Technical Assessment — Step 1

## Build & Run

```bash
docker compose build
docker compose up -d

#Enter the ROS 2 container
docker compose exec ros2 bash

#Build the workspace inside the container
source /opt/ros/humble/setup.bash
colcon build   
source install/setup.bash

#Step 2
#Run the Server and Client in Separate Terminals

# Terminal 1 (server)
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
ros2 run linear_algebra_nodes lsq_server

# Terminal 2 (client)
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
ros2 run linear_algebra_nodes lsq_client \
  --ros-args -p config_path:=/ros2_ws/install/linear_algebra_nodes/share/linear_algebra_nodes/config/input.yaml

#Expected Output:
[lsq_server]: Solved x = [-0.333333, 0.666667, -0.000000]; sent x' = [-0.428692, -0.693077, -1.335853]
[lsq_server]: Server received x on /x_estimated: [-0.333333, 0.666667, -0.000000]
[lsq_client]: Client computed x = [-0.333333, 0.666667, -0.000000]


#Step 3 
#Dependencies
#NOTE : The workspace already includes ur_description and ur20_display. No need to add submodules.

#Build and Launch
source /opt/ros/humble/setup.bash
colcon build --packages-select ur20_display
source install/setup.bash
ros2 launch ur20_display ur20_launch.py

#RViz configuration (auto-loaded)
# Fixed Frame: world
# RobotModel: UR20 with gripper
# TF: TF tree overlay
# MarkerArray: Topic /ur20_display_markers

#If RViz doesn’t open on Windows, make sure your X server is running.

#One command to run everything:
docker compose exec ros2 bash -lc "source /opt/ros/humble/setup.bash && colcon build --packages-select ur20_display && source install/setup.bash && ros2 launch ur20_display ur20_launch.py"


<img width="1496" height="830" alt="Screenshot 2025-10-08 220927" src="https://github.com/user-attachments/assets/79dc9124-52fe-447e-a0b8-61cde9098b4d" />
<img width="283" height="357" alt="Screenshot 2025-10-08 215737" src="https://github.com/user-attachments/assets/dd59205f-68f1-4530-ada1-6621d551a398" />
