#!/bin/bash
echo "# add custom bashrc" >> ~/.bashrc
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
echo "export CYCLONEDDS_URI='<Disc><DefaultMulticastAddress>0.0.0.0</></>'" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
echo >> ~/.bashrc

echo "source ~/khepri_env/bin/activate" >> ~/.bashrc
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/khepri_slams/install/setup.bash" >> ~/.bashrc
echo >> ~/.bashrc

echo "cd ~/khepri_slams" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias ca='colcon build --symlink-install --cmake-args -DROS_EDITION=\"ROS2\" -DDISTRO_ROS=\"jazzy\"'" >> ~/.bashrc
echo "alias rosbag_rec='ros2 bag record -a --exclude-regex \"(.*)compressed(.*)|(.*)theora(.*)\" -o'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias shut='sudo shutdown now'" >> ~/.bashrc
echo "alias ktlop='ros2 run teleop_twist_keyboard teleop_twist_keyboard'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias lpc2map='ros2 launch control_pointcloud pc2map.launch.xml'" >> ~/.bashrc
echo "alias lpc2load='ros2 service call /pc2map/cmd pc2map_msgs/srv/SaveMap \"filepath: ~/khepri_slams/map.pcd\"'" >> ~/.bashrc
echo "alias lpc2save='ros2 run nav2_map_server map_saver_cli -f ~/khepri_slams/map --ros-args -p save_map_timeout:=5000.0'" >> ~/.bashrc
echo "alias fpc2map='ros2 launch control_pointcloud pc2map.launch.xml map_min_z:=-0.1 map_max_z:=0.1'" >> ~/.bashrc
echo "alias fpc2load='ros2 service call /pc2map/cmd pc2map_msgs/srv/SaveMap \"filepath: ~/khepri_slams/test.pcd\"'" >> ~/.bashrc
echo "alias fpc2save='ros2 run nav2_map_server map_saver_cli -f ~/khepri_slams/test --ros-args -p save_map_timeout:=5000.0'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias rmap='ros2 launch slam_launch rtabmap_mapping_launch.py map_save_dir:=/home/khepri/khepri_slams/rtabmap.db'" >> ~/.bashrc
echo "alias rmapviz='rviz2 -d ~/khepri_slams/src/slam_launch/rviz/rtabmap_mapping.rviz'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias rlocal='ros2 launch slam_launch rtabmap_localization_launch.py map_save_dir:=/home/khepri/khepri_slams/rtabmap.db'" >> ~/.bashrc
echo "alias rnav='ros2 launch slam_launch bringup_nav2_launch.py params_file:=/home/khepri/khepri_slams/src/slam_launch/config/navigation_only_rtabmap.yaml'" >> ~/.bashrc
echo "alias rnavviz='rviz2 -d ~/khepri_slams/src/slam_launch/rviz/rtabmap_navigation.rviz'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias lmap='cd ~/khepri_slams && ros2 launch slam_launch lidarslam_mapping_launch.py'" >> ~/.bashrc
echo "alias lmapviz='rviz2 -d ~/khepri_slams/src/slam_launch/rviz/lidarslam_mapping.rviz'" >> ~/.bashrc
echo "alias lmapsave='ros2 service call /map_save std_srvs/Empty'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias llocal='ros2 launch slam_launch lidarslam_localization_launch.py map_pcd_file:=/home/khepri/khepri_slams/map.pcd'" >> ~/.bashrc
echo "alias lnav='ros2 launch slam_launch bringup_nav2_launch.py map:=/home/khepri/khepri_slams/map.yaml params_file:=/home/khepri/khepri_slams/src/slam_launch/config/navigation_only_lidarslam.yaml'" >> ~/.bashrc
echo "alias lnavviz='rviz2 -d ~/khepri_slams/src/slam_launch/rviz/lidarslam_navigation.rviz'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias fmap='cd ~/khepri_slams && ros2 launch slam_launch fastlio_mapping_launch.py'" >> ~/.bashrc
echo "alias fmapviz='rviz2 -d ~/khepri_slams/src/slam_launch/rviz/fastlio_mapping.rviz'" >> ~/.bashrc
echo "alias fmapsave='ros2 service call /map_save std_srvs/srv/Trigger'" >> ~/.bashrc
echo >> ~/.bashrc

echo "alias flocal='ros2 launch slam_launch fastlio_localization_launch.py map_pcd_file:=/home/khepri/khepri_slams/test.pcd'" >> ~/.bashrc
echo "alias fnav='ros2 launch slam_launch bringup_nav2_launch.py map:=/home/khepri/khepri_slams/test.yaml params_file:=/home/khepri/khepri_slams/src/slam_launch/config/navigation_only_fastlio.yaml'" >> ~/.bashrc
echo "alias fnavviz='rviz2 -d ~/khepri_slams/src/slam_launch/rviz/fastlio_navigation2.rviz'" >> ~/.bashrc





