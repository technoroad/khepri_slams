# 本リポジトリについて
本リポジトリは[Khepri](https://techno-road.com/products/khepri.html)で試せる、3D SLAMのサンプルプログラムを格納しています。  
製品型番: `TR-Khepri01`

## 1. 各サンプル共通内容
大まかに「地図作成（Mapping）」と「自律移動(Navigation)」となっており、次のような流れで実行します。
1. 各SLAMを使った3D Mapの作成
2. 自律移動で使用する2D Mapを同梱のアプリで作成（3D Mapをもとに適当な高さzで輪切りにするイメージ）
3. 3D Mapを用いた自己位置の推定をしながら、2D Mapを用いた自律移動
 
 
以降の章より、各SLAMの実行方法について解説していきます。
ロボットの取り扱い方法については[こちら](./02InstructionManual.md)を参照してください。

## 2. サンプルプログラム概要

### 一覧

- [RTAB-Map](https://introlab.github.io/rtabmap/)  
  RGB-D、ステレオ、およびLiDARを使用できるグラフベースのSLAMを用いたパッケージ。
  本リポジトリではRealSense(RGB-D)を使用。
- [lidar_slam_ros2](https://github.com/rsasaki0109/lidar_slam_ros2)  
  3D LiDARを用いたNDT/GICP-スキャンマッチングとグラフベースのSLAMを用いたパッケージ。
  本リポジトリでは3D LiDAR(MID360)を使用。
- [FAST_LIO](https://github.com/hku-mars/FAST_LIO)
  3D LiDARとIMUを用いたLiDAR慣性オドメトリを使用したSLAMパッケージ。
  本リポジトリでは3D LiDAR(MID360)とIMUを使用。


### ソフトウェア構成
- RTAB-Mapの構成
 ![](fig/image_slam.dio.svg)

- FAST_LIOとlidar_slam_ros2の構成
 ![](fig/pointcloud_slam.dio.svg)

### SLAM方式の比較

|方式|使用センサ|特徴|向いている用途|主な生成ファイル|
|:--|:--|:--|:--|:--|
|RTAB-Map|RealSense(RGB-D)|RGB-Dカメラを使ったグラフベースSLAM。カメラ画像を利用して地図作成と自己位置推定を行う。|RealSenseのみでSLAMを試したい場合。近距離の特徴がある屋内環境での確認。|`rtabmap.db`|
|lidar_slam_ros2|MID360(3D LiDAR)|3D LiDARの点群を使ったNDT/GICPスキャンマッチングとグラフベースSLAM。|3D LiDARによる点群地図作成を試したい場合。カメラ特徴に依存しにくい環境での確認。|`map.pcd`、`pose_graph.g2o`、`map.pgm`、`map.yaml`|
|FAST_LIO|MID360(3D LiDAR)、IMU|3D LiDARとIMUを使ったLiDAR慣性オドメトリ。|LiDARとIMUを組み合わせた地図作成・自己位置推定を試したい場合。|`test.pcd`、`test.pgm`、`test.yaml`|

### 動作確認済み環境
`Khepri` 付属のNUC
対応環境: Ubuntu 24.04 LTS / ROS 2 Jazzy

### ディレクトリ構成

```
src  
├── FAST_LIO                ：3D SLAMパッケージ  
├── FAST_LIO_LOCALIZATION2  ：FAST_LIOで作成したマップでのlocalizationパッケージ  
├── lidar_localization_ros2 ：lidar_slam_ros2で作成したマップでのlocalizationパッケージ
├── lidar_slam_ros2         ：3D SLAMパッケージ
├── livox_ros_driver2       ：MID360のROSドライバー  
├── khepri_description      ：ロボットのurdfパッケージ  
├── khepri_driver           ：ロボットのドライバー  
├── slam_launch             ：起動launchパッケージ  
└── slam_support            ：MappingとNavigationを補助するパッケージ  
 ```

---

## 6. SLAM、Navigationサンプルの実行方法
**※ 以降は全てリモートデスクトップ上で行う操作になります。**  
リモートデスクトップの接続方法については[こちら](./02InstructionManual.md#ロボットへのリモート接続)を参照してください。  
また、ターミナルを開いた際に「khepri\_env」というpythonのvenv環境が自動でアクティベートされるように設定しているため、以降のコマンドは全てこの環境下で実行することを想定しています。

---
### 6.1 :red_car: RTAB-Map
#### Mapping
1. ターミナルを開き、以下のコマンドでrtabmapを起動する。  
**※コマンド起動時のロボット位置はナビゲーション開始時にも使用するため、覚えておく。（床に養生テープを貼る等）**  
```
rmap
```
2. 別ターミナルを開き、以下のコマンドでrviz2を起動する。  
```
rmapviz
```
![rviz画面](img/rtabmap_mapping_rviz.png)
コントローラでロボットを動かし、マップを作成する。  

3. 「1.」の手順で実行したターミナルをCtrl+Cで終了すると「/home/khepri/khepri_slams/rtabmap.db」としてマップ情報が保存される。  

![mapping終了画面](img/rtabmap_save.drawio.png)

完了後、起動しているターミナル上でCtrl+Cを入力し終了する。

#### Navigation
1. ターミナルを開き、以下のコマンドでrtabmapの自己位置推定を開始する。  
**※開始前にマップ作成時の初期位置へロボットを移動してから起動する。**  
```
rlocal
```
2. 別ターミナルを開き、以下のコマンドでnav2を起動する。  
```
rnav
```
3. 別ターミナルを開き、以下のコマンドでrviz2を起動する。
```
rnavviz
```
4. 「2D GoalPose」をクリックし、マップ内の白い箇所を指定すると指定箇所へロボットが移動する。  
![rviz画面](img/rtabmap_navigation_rviz.png)


5. 完了後、起動しているターミナル上でCtrl+Cを入力し終了する。

---
### 6.2 :red_car: lidar_slam_ros2
#### Mapping
1. ターミナルを開き、以下のコマンドでlidar_slam_ros2を起動する。
```
lmap
```
2. 別ターミナルを開き、以下のコマンドでrviz2を起動する。
```
lmapviz
```
起動時、rviz2にはTFしか表示されない。  
![rviz画面](img/lidarslam_mapping_rviz.png)

3. コントローラでロボットを動かしマップを作成する。1、2mほど動かすと点群マップが生成され、rvizに表示される。  
![rviz画面](img/lidarslam_mapping_moved_rviz.png)  

4. 別ターミナルを開き、以下のコマンドでマップを保存する。
```
lmapsave
```
※「1.」の手順実行箇所に「map.pcd」と「pose_graph.g2o」が作成される。  
※ ここでは~/khepri_slams以下で起動したものとして記載する。  

完了後、起動しているターミナル上でCtrl+Cを入力し終了する。  

#### 2D Mapの作成
上記[Mapping](#mapping-1)で作成した「map.pcd」から2D Mapを作成する。
1. 以下のコマンドで2D Map作成Nodeを起動する。
```
lpc2map
```
2. 別ターミナルを開き、以下のコマンドで2D Mapを作成する。
```
lpc2load
```
3. 以下のコマンドで作成した2D Mapを保存する。
``` 
lpc2save
```
khepri_slams以下に「map.pgm」と「map.yaml」が作成される。  
![2Dマップの保存完了画面](img/lidarslam_2dsave.png)

4. 起動しているターミナル上でCtrl+Cを入力し終了する。  

#### Navigation
自己位置推定には「[Mapping](#mapping-1)」で作成した3D Mapを使用し、ナビゲーションには上記「[2Dmapの作成](#2d-mapの作成)」で作成したマップファイルを使用する。  

1. ターミナルを開き、以下のコマンドで自己位置推定を起動する。  
**※開始前にマップ作成時の初期位置へロボットを移動してから起動する。**  
```
llocal
```
2. 別ターミナルを開き、以下のコマンドでnav2を起動する。
```
lnav
```
3. 別ターミナルを開き、以下のコマンドでrviz2を起動する。
```
lnavviz
```
4. 「2D GoalPose」をクリックし、マップ内の白い箇所を指定すると指定箇所へロボットが移動する。  
![rviz画面](img/lidarslam_navigation_rviz.png)

5. 完了後、起動しているターミナル上でCtrl+Cを入力し終了する。  

---
### 6.3 :red_car: FAST_LIO
#### Mapping
1. ターミナルを開き、以下のコマンドでfastlioを起動する。
```
fmap
```
2. 別ターミナルを開き、以下のコマンドでrviz2を起動する。
```
fmapviz
```
![rviz画面](img/fastlio_mapping_rviz.png)

3. コントローラでロボットを動かし、マップを作成する
4. 以下のコマンドで実行でマップを保存する  
```
fmapsave
```
「1.」の手順実行箇所に「test.pcd」が作成される。(このデータの原点位置は初期起動時のMID360位置)。  
※ ここでは~/khepri_slams以下で起動したものとして記載する。  

5. 完了後、起動しているターミナル上でCtrl+Cを入力し終了する。

#### 2D Mapの作成
上記[Mapping](#mapping-2)で作成した「test.pcd」から2D Mapを作成する。

1. ターミナルを開き、以下のコマンドで2D Map作成Nodeを起動する。
```
fpc2map
```
2. 別ターミナルを開き、以下のコマンドで2D Mapを作成する。
```
fpc2load
```
3. 別ターミナルを開き、以下のコマンドで2D Mapを保存する。
```
fpc2save
```
上記コマンドでkhepri_slams以下にtest.pgmとtest.yamlが作成される。  
![2Dマップの保存完了画面](img/fastlio_2dsave.jpeg)

4. 完了後、起動しているターミナル上でCtrl+Cを入力し終了する。

#### Navigation
自己位置推定には「[Mapping](#mapping-2)」で作成した3D Mapを使用し、ナビゲーションには上記「[2Dmapの作成](#2d-mapの作成-1)」で作成したマップファイルを使用する。  

1. ターミナルを開き、以下のコマンドで自己位置推定を起動する。  
「The 'rgb' field is not present in the input dictionary. The 'rgb' field will be set to zero.」「The 'intensity' field is not present in the input dictionary. The 'intensity' field will be set to zero.」というようなメッセージが流れるが問題なく動作する。  
**※開始前にマップ作成時の初期位置へロボットを移動してから起動する。**  
```
flocal
```
2. 別ターミナルを開き、以下のコマンドでnav2を起動する。
```
fnav
```
3. 別ターミナルを開き、以下のコマンドでrviz2を起動する。
```
fnavviz
```
4. 「2D GoalPose」をクリックし、マップ内の白い箇所を指定すると指定箇所へロボットが移動する
![rviz画面](img/fastlio_navigation_rviz.png)

5. 完了後、起動しているターミナル上でCtrl+Cを入力し終了する。
---
## 7. その他

### 注意事項
  - 最低旋回速度: 約0.4[rad/s]  ※ 路面：屋内カーペット（短毛）

### ライセンス
Khepri独自のコードおよびドキュメントは [MIT License](../LICENSE.md) で公開しています。リポジトリ内に含まれる第三者由来のファイルは、各ファイルおよび [NOTICE](../src/slam_launch/NOTICE) に記載されたライセンスに従います。
本リポジトリを利用する際は、下記のいずれかのリポジトリをあわせてクローンしてください。
また、下記リポジトリの利用にあたっては、それぞれのライセンスに従ってください。
- [FAST_LIO](https://github.com/hku-mars/FAST_LIO)
- [FAST_LIO_LOCALIZATION2](https://github.com/Smart-Wheelchair-RRC/FAST_LIO_LOCALIZATION2)
- [lidar_slam_ros2](https://github.com/rsasaki0109/lidar_slam_ros2)
- [lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2)
- [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)
- [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)

### aliasリスト
以下のaliasは、インストール時に `scripts/add_alias.sh` により `~/.bashrc` へ追加されます。  
aliasを追加・変更した直後は、既に開いているターミナルには反映されません。新しいターミナルを開くか、以下のコマンドで `~/.bashrc` を読み込み直してください。

```
source ~/.bashrc
```

|alias|コマンド
|:--:|:--
|ktlop| ros2 run teleop_twist_keyboard teleop_twist_keyboard
|rmap| ros2 launch slam_launch rtabmap_mapping_launch.py map_save_dir:=/home/khepri/khepri_slams/rtabmap.db<br>※ 「map_save_dir」以下のファイルパスはマップデータベースの保存場所を指定している。
|rmapviz| rviz2 -d ~/khepri_slams/src/slam_launch/rviz/rtabmap_mapping.rviz
|rlocal| ros2 launch slam_launch rtabmap_localization_launch.py map_save_dir:=/home/khepri/khepri_slams/rtabmap.db<br>※ 「map_save_dir」で起動するマップデータベースを指定する。
|rnav| ros2 launch slam_launch bringup_nav2_launch.py params_file:=/home/khepri/khepri_slams/src/slam_launch/config/navigation_only_rtabmap.yaml
|rnavviz| rviz2 -d ~/khepri_slams/src/slam_launch/rviz/rtabmap_navigation.rviz
|lmap| cd ~/khepri_slams && ros2 launch slam_launch lidarslam_mapping_launch.py
|lmapviz| rviz2 -d ~/khepri_slams/src/slam_launch/rviz/lidarslam_mapping.rviz
|lmapsave| ros2 service call /map_save std_srvs/Empty
|lpc2map| ros2 launch control_pointcloud pc2map.launch.xml
|lpc2load| ros2 service call /pc2map/cmd pc2map_msgs/srv/SaveMap "filepath: ~/khepri_slams/map.pcd"<br>※ 「filepath」以下で元となる3D Mapを指定している。
|lpc2save| ros2 run nav2_map_server map_saver_cli -f ~/khepri_slams/map --ros-args -p save_map_timeout:=5000.0<br>※ 「-f」以下で保存する場所を指定している。
|llocal| ros2 launch slam_launch lidarslam_localization_launch.py map_pcd_file:=/home/khepri/khepri_slams/map.pcd<br>※ map_pcd_fileで3D Mapを指定する。
|lnav| ros2 launch slam_launch bringup_nav2_launch.py map:=/home/khepri/khepri_slams/map.yaml params_file:=/home/khepri/khepri_slams/src/slam_launch/config/navigation_only_lidarslam.yaml<br>※ 「map:=」以下で2D Mapを指定する。
|lnavviz| rviz2 -d ~/khepri_slams/src/slam_launch/rviz/lidarslam_navigation.rviz
|fmap| cd ~/khepri_slams && ros2 launch slam_launch fastlio_mapping_launch.py
|fmapviz| rviz2 -d ~/khepri_slams/src/slam_launch/rviz/fastlio_mapping.rviz
|fmapsave| ros2 service call /map_save std_srvs/srv/Trigger
|fpc2map| ros2 launch control_pointcloud pc2map.launch.xml map_min_z:=-0.1 map_max_z:=0.1
|fpc2load| ros2 service call /pc2map/cmd pc2map_msgs/srv/SaveMap "filepath: ~/khepri_slams/test.pcd" <br>※ 「filepath」以下で元となる3D Mapを指定している。
|fpc2save| ros2 run nav2_map_server map_saver_cli -f ~/khepri_slams/test --ros-args -p save_map_timeout:=5000.0<br>※ 「-f」以下で保存する場所を指定している。
|flocal| ros2 launch slam_launch fastlio_localization_launch.py map_pcd_file:=/home/khepri/khepri_slams/test.pcd <br>※ map_pcd_fileで3D Mapを指定する。
|fnav| ros2 launch slam_launch bringup_nav2_launch.py map:=/home/khepri/khepri_slams/test.yaml params_file:=/home/khepri/khepri_slams/src/slam_launch/config/navigation_only_fastlio.yaml<br>※ 「map:=」以下で2D Mapを指定する。
|fnavviz| rviz2 -d ~/khepri_slams/src/slam_launch/rviz/fastlio_navigation2.rviz
|ca| colcon build --symlink-install --cmake-args -DROS_EDITION=\"ROS2\" -DDISTRO_ROS=\"jazzy\"


### お問い合わせ先
 [お問い合わせフォーム](https://techno-road.com/mail.html)
