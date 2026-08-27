# パッケージ概要
KhepriのROS 2ドライバーパッケージです。

# セットアップ方法
scripts/install.sh　でセットアップされます


# 1. khepri_driver_node
  khepriに搭載したテクノロード製制御マイコンとの通信Node

## 1.1 Subscribed Topics
* cmd_vel (geometry_msgs/Twist) - 速度指令
  - linear.x - 前進[m/s]
  - angular.z - 旋回[rad/s]

## 1.2 Published Topics
* odom (nav_msgs/Odometry) - エンコーダ値からのオドメトリ
* khepri_driver_node/mpu_error (std_msgs/UInt8) - 制御マイコン関連のエラーフラグ  
  - 0bit : 値の範囲外エラー
  - 1bit : 該当するコマンドなし
  - 2bit : フラッシュメモリの書き込み失敗エラー（設定値の保存コマンドのみ）
  - 3bit : ウォッチドッグタイマによる再起動が実行された
* khepri_driver_node/emergency (std_msgs/UInt8) - 緊急停止スイッチ 1の時ON
* khepri_driver_node/battery_soc (std_msgs/UInt8) - 充電残量
* khepri_driver_node/battery_volt (std_msgs/UInt16) - バッテリ電圧[mV]
* khepri_driver_node/left_front/target_speed (std_msgs/Int16) - 左前タイヤ目標速度[rpm] * 10
* khepri_driver_node/left_rear/target_speed (std_msgs/Int16) - 左後タイヤ目標速度[rpm] * 10
* khepri_driver_node/right_front/target_speed (std_msgs/Int16) - 右前タイヤ目標速度[rpm] * 10
* khepri_driver_node/right_rear/target_speed (std_msgs/Int16) - 右後タイヤ目標速度[rpm] * 10
* khepri_driver_node/left_front/current_speed (std_msgs/Int16) - 左前タイヤ現在速度[rpm] * 10
* khepri_driver_node/left_rear/current_speed (std_msgs/Int16) - 左後タイヤ現在速度[rpm] * 10
* khepri_driver_node/right_front/current_speed (std_msgs/Int16) - 右前タイヤ現在速度[rpm] * 10
* khepri_driver_node/right_rear/current_speed (std_msgs/Int16) - 右後タイヤ現在速度[rpm] * 10
* khepri_driver_node/counter (std_msgs/UInt32) - 電源投入から制御マイコンが送信したデータの数
* khepri_driver_node/firmware_version (std_msgs/String) - ファームウェアバージョン
* khepri_driver_node/left_front/kp (std_msgs/UInt16) - 左前モータ比例制御ゲイン
* khepri_driver_node/left_front/ki (std_msgs/UInt16) - 左前モータ積分制御ゲイン
* khepri_driver_node/left_rear/kp (std_msgs/UInt16) - 左後モータ比例制御ゲイン
* khepri_driver_node/left_rear/ki (std_msgs/UInt16) - 左後モータ積分制御ゲイン
* khepri_driver_node/right_front/kp (std_msgs/UInt16) - 右前モータ比例制御ゲイン
* khepri_driver_node/right_front/ki (std_msgs/UInt16) - 右前モータ積分制御ゲイン
* khepri_driver_node/right_rear/kp (std_msgs/UInt16) - 右後モータ比例制御ゲイン
* khepri_driver_node/right_rear/ki (std_msgs/UInt16) - 右後モータ積分制御ゲイン
* khepri_driver_node/left_front/encoder_value (std_msgs/Int32) - 左前モータエンコーダ値
* khepri_driver_node/left_rear/encoder_value (std_msgs/Int32) - 左後モータエンコーダ値
* khepri_driver_node/right_front/encoder_value (std_msgs/Int32) - 右前モータエンコーダ値
* khepri_driver_node/right_rear/encoder_value (std_msgs/Int32) - 右後モータエンコーダ値
* khepri_driver_node/left_front/integral_value (std_msgs/UInt16) - 左前モータ積分項
* khepri_driver_node/left_rear/integral_value (std_msgs/UInt16) - 左後モータ積分項
* khepri_driver_node/right_front/integral_value (std_msgs/UInt16) - 右前モータ積分項
* khepri_driver_node/right_rear/integral_value (std_msgs/UInt16) - 右後モータ積分項
* khepri_driver_node/max_integral (std_msgs/UInt16) - 積分項最大値
* khepri_driver_node/input_smooth (std_msgs/UInt16) - 入力値のスムージング * 1000

## 1.3 Service
- khepri_driver_node/cmd (common_srvs/OneCmd) - 制御マイコンへのコマンド送信用サービス
  - エンコーダのリセット
    ```
    ros2 service call /khepri_driver_node/cmd common_srvs/srv/OneCmd "cmd: 'ResetEnc'" 
    ```
  - 設定の保存
    ```
    ros2 service call /khepri_driver_node/cmd common_srvs/srv/OneCmd "cmd: 'SaveSetting'"
    ```
  - 設定の初期化
    ```
    ros2 service call /khepri_driver_node/cmd common_srvs/srv/OneCmd "cmd: 'InitSetting'"
    ```
## 1.4 Parameters
readonlyのパラメータはlaunchファイルなど起動時にしか設定できない。
* dev_id (string, default: /dev/ttyACM0, readonly) - 制御マイコンのデバイスID
* odom_frame (string, default: odom, readonly) - odometryフレーム
* base_frame (string, default: base_footprint, readonly) - robot baseフレーム
* publish_tf (bool, default: True) - 制御マイコンのデバイスID
* debug (bool, default: False) - odometryフレーム
* pose_covariance (double array, default: [0.1, 0.1, 1e6, 1e6, 1e6, 0.1], readonly) - pose covariance [x,y,z,roll,pitch,yaw]
* twist_covariance (double array, default: [0.001, 0.01, 1e6, 1e6, 1e6, 0.1], readonly) -twist covariance vx,vy,vz,vroll,vpitch,vyaw
* driver.left_front_kp (int, default: 1000)   - 左前モータ比例制御ゲイン '入力値/1000'の値で使用される
* driver.left_front_ki (int, default: 100)    - 左前モータ積分制御ゲイン '入力値/1000'の値で使用される
* driver.left_rear_kp (int, default: 1000)    - 左後モータ比例制御ゲイン '入力値/1000'の値で使用される
* driver.left_rear_ki (int, default: 100)     - 左後モータ積分制御ゲイン '入力値/1000'の値で使用される
* driver.right_front_kp (int, default: 1000)  - 右前モータ比例制御ゲイン '入力値/1000'の値で使用される
* driver.right_front_ki (int, default: 100)   - 右前モータ積分制御ゲイン '入力値/1000'の値で使用される
* driver.right_rear_kp (int, default: 1000)   - 右後モータ比例制御ゲイン '入力値/1000'の値で使用される
* driver.right_rear_ki (int, default: 100)    - 右後モータ積分制御ゲイン '入力値/1000'の値で使用される
* driver.input_smooth (int, default: 50)      - 入力値のスムージング '入力値/1000'の値で使用される
* driver.max_integral (int, default: 2000, min: 0, max: 32000)  - 積分項の最大値

driver.left_front_kpを100に設定する場合は以下のように設定する。
```
ros2 param set /khepri_driver_node driver.left_front_kp 100
```
rqt_reconfigureでパラメータを変更することもできます。未導入の場合は、次のコマンドでインストールしてください。
```bash
sudo apt install ros-jazzy-rqt-reconfigure
ros2 run rqt_reconfigure rqt_reconfigure
```

 
## 1.5 起動方法
```
$ ros2 run khepri_driver khepri_driver_node --ros-args --param dev_id:=/dev/ttyUSB0
$ ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## 1.6 その他
- オドメトリ確認済みファームウェアバージョン : 539232294
- 最大直進速度 : 0.97[m/s] (120[rpm])
