#!/bin/bash

set -e

# xrdp設定
xrdp_config=$(cat /etc/xrdp/startwm.sh)
if echo "$xrdp_config" | grep -q "export GNOMW_SHELL_SESSION_MODE=ubuntu"; then
  :
else
  sudo sed -i "1i export GNOMW_SHELL_SESSION_MODE=ubuntu" "/etc/xrdp/startwm.sh"
  sudo sed -i "2i export XDG_CURRENT_DESKTOP=ubuntu:GNOME" "/etc/xrdp/startwm.sh"
fi

# スワップサイズを設定
sudo swapoff /swap.img
sudo rm /swap.img
sudo fallocate -l 16G /swap.img
sudo chmod 600 /swap.img
sudo mkswap /swap.img
sudo swapon /swap.img

# ユーザをdialoutに追加
sudo adduser khepri dialout

# ROSのインストール

sudo apt update && sudo apt install gnupg wget -y
sudo apt install software-properties-common
sudo add-apt-repository universe -y

sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update
sudo apt upgrade

sudo apt install ros-jazzy-desktop -y
sudo apt install ros-jazzy-rmw-cyclonedds-cpp -y

# colconのインストール
sudo apt install python3-colcon-common-extensions -y

# rosdepのインストール
sudo apt install python3-bloom python3-rosdep fakeroot debhelper dh-python -y
sudo rosdep init || true
rosdep update

MID360_IP=$1
if [[ $MID360_IP =~ ^[1-9][0-9]$ ]]; then
  :
else
  echo "MID360のシリアルナンバー下２桁を入力してください。"
  exit
fi

# 関連パッケージのインストール
cd ~/khepri_slams
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y

# realsense SDKのインストール
# Ensure the directory exists
sudo mkdir -p /etc/apt/keyrings

# Download and dearmor
curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | \
gpg --dearmor | sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null

echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo `lsb_release -cs` main" | \
sudo tee /etc/apt/sources.list.d/librealsense.list
sudo apt-get update

sudo apt-get install librealsense2-dkms -y
sudo apt-get install librealsense2-utils -y

sudo apt-get install librealsense2-dev -y
sudo apt-get install librealsense2-dbg -y

# livox SDKのインストール
sudo apt install cmake git -y
cd ~/ && [ -d Livox-SDK2 ] || git clone https://github.com/Livox-SDK/Livox-SDK2.git

# https://github.com/Livox-SDK/Livox-SDK2/issues/76
ADD_INCLUDE="#include <cstdint>"
sed -i "36i $ADD_INCLUDE" "Livox-SDK2/sdk_core/comm/define.h"
sed -i "31i $ADD_INCLUDE" "Livox-SDK2/sdk_core/logger_handler/file_manager.h"

cd ./Livox-SDK2/
mkdir -p build
cd build
cmake .. && make -j
sudo make install


# 必要モジュールのインストール
sudo apt install python3-pip python3-venv git -y

cd ~/ && python3 -m venv khepri_env
source ~/khepri_env/bin/activate

pip install open3d
# sudo apt install llvm-18-dev -y
# sudo ln -sf /usr/bin/llvm-config-18 /usr/bin/llvm-config
# pip install numba==0.57.0
# pip uninstall numpy -y
# pip install numpy --no-build-isolation
pip install --upgrade pip setuptools wheel
pip install numpy
pip install numpy-quaternion==2022.4.3

sudo apt install ros-jazzy-tf-transformations -y
pip install transforms3d --upgrade

# fastlio
pip install ros2-numpy --no-deps
pip install transformations

# colcon build
pip install catkin_pkg lark empy==3.3.4

# livoxドライバー
cd ~/khepri_slams/src
[ -d livox_ros_driver2 ] || git clone -b 1.2.6 https://github.com/Livox-SDK/livox_ros_driver2.git --recursive

# --symlink-installの挿入
sed -i -e '65s/colcon build --cmake-args/colcon build --symlink-install --cmake-args/' ~/khepri_slams/src/livox_ros_driver2/build.sh

# livoxドライバーからのビルド
source /opt/ros/jazzy/setup.bash && ~/khepri_slams/src/livox_ros_driver2/build.sh jazzy
source ~/khepri_slams/install/setup.bash

# IPアドレスの置換
sed -i -E '14,20s/([0-9]{1,3}\.){3}[0-9]{1,3}/192.168.1.203/' ~/khepri_slams/src/livox_ros_driver2/config/MID360_config.json
sed -i -E '28s/([0-9]{1,3}\.){3}[0-9]{1,3}/192.168.1.1'${MID360_IP}'/' ~/khepri_slams/src/livox_ros_driver2/config/MID360_config.json
sed -i -E '14,20s/([0-9]{1,3}\.){3}[0-9]{1,3}/192.168.1.203/' ~/khepri_slams/src/slam_launch/config/mid360_config.json
sed -i -E '28s/([0-9]{1,3}\.){3}[0-9]{1,3}/192.168.1.1'${MID360_IP}'/' ~/khepri_slams/src/slam_launch/config/mid360_config.json

# FAST_LIO
cd ~/khepri_slams/src
[ -d FAST_LIO ] || git clone https://github.com/hku-mars/FAST_LIO.git -b ROS2 --recursive

FILE=~/khepri_slams/src/FAST_LIO/CMakeLists.txt

# 古いC++指定を削除
sed -i '/ADD_COMPILE_OPTIONS(-std=c++14)/d' $FILE
sed -i '/set(CMAKE_CXX_FLAGS "-std=c++14 -O3")/d' $FILE
sed -i '/set(CMAKE_CXX_STANDARD 14)/d' $FILE
sed -i '/set(CMAKE_CXX_FLAGS ".*c++0x.*")/d' $FILE

# set(CMAKE_CXX_STANDARD_REQUIRED ON) の直前に新設定を挿入
sed -i '/set(CMAKE_CXX_STANDARD_REQUIRED ON)/i\
set(CMAKE_CXX_STANDARD 17)\
\
add_compile_options(\
  -O3\
  -pthread\
  -fexceptions\
)\
' $FILE

# FAST_LIO_LOCALIZATION2
cd ~/khepri_slams/src
[ -d FAST_LIO_LOCALIZATION2 ] || git clone https://github.com/Smart-Wheelchair-RRC/FAST_LIO_LOCALIZATION2.git --recursive


FILE=~/khepri_slams/src/FAST_LIO_LOCALIZATION2/CMakeLists.txt

cp $FILE ${FILE}.bak

# 古いC++指定を削除
sed -i '/ADD_COMPILE_OPTIONS(-std=c++14)/d' $FILE
sed -i '/set(CMAKE_CXX_FLAGS "-std=c++14 -O3")/d' $FILE
sed -i '/set(CMAKE_CXX_STANDARD 14)/d' $FILE
sed -i '/set(CMAKE_CXX_FLAGS ".*c++0x.*")/d' $FILE

# set(CMAKE_CXX_STANDARD_REQUIRED ON) の直前に新設定を挿入
sed -i '/set(CMAKE_CXX_STANDARD_REQUIRED ON)/i\
set(CMAKE_CXX_STANDARD 17)\
\
add_compile_options(\
  -O3\
  -pthread\
  -fexceptions\
)\
' $FILE

sed -i -E '39,45s/dense_publish_en: false/dense_publish_en: true/' ~/khepri_slams/src/FAST_LIO/config/mid360.yaml


# lidar_slam_ros2
cd ~/khepri_slams/src
[ -d lidar_slam_ros2 ] || git clone https://github.com/technoroad/lidar_slam_ros2.git -b technoroad/jazzy --recursive

# lidar_localization_ros2
cd ~/khepri_slams/src
[ -d lidar_localization_ros2 ] || git clone https://github.com/technoroad/lidar_localization_ros2.git --recursive
cd lidar_localization_ros2
git checkout 7204195a10ad3382c7833753a3d4bf83dec4c1c9


# build
cd ~/khepri_slams
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --cmake-args -DROS_EDITION="ROS2" -DDISTRO_ROS="jazzy"

bashrc=$(cat ~/.bashrc)
if echo "$bashrc" | grep -q "# add custom bashrc"; then
  :
else
  chmod +x ~/khepri_slams/scripts/add_alias.sh
  ~/khepri_slams/scripts/add_alias.sh
fi

echo "completed!"

