python3 pub_scan_odom.py 

ros2 topic echo /localization_3d_confidence
ros2 topic echo /localization_3d_delay_ms

# CHeck pose and movement
ros2 topic echo /Odometry --field pose.pose



# TEST 2
python3 sim_moving_scan_odom.py --path-map /tmp/sim_map.ply

ros2 launch open3d_global_localization global_localization.launch.py \
  path_map:=/tmp/sim_map.ply \
  initialpose:="[0.0, 0.0, 0.2, 0.0, 0.0, 0.0]"

# Check localization
ros2 topic echo /localization_3d_confidence
ros2 topic echo /localization_3d_delay_ms

# CHeck pose and movement
ros2 topic echo /Odometry --field pose.pose



#### WORKING CHECKS

ros2 topic echo /baselink2map --field pose.pose


ros2 run tf2_ros tf2_echo map odom


# The one published artifitially to simulate teh movement of teh robot.
ros2 topic echo /Odometry --field pose.pose


#### LAUNCH LOCALIZATION WITH FAST LEO

ros2 launch open3d_global_localization  global_localization_g1.launch.py

ros2 launch fast_lio odometry_only.launch.py use_sim_time:=true





