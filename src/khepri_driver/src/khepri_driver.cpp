#include "khepri_driver/khepri_driver.hpp"

#include <iostream>

namespace ruc = rclcpp_utils::converts;
namespace khepri_driver {

khepriDriver::khepriDriver(std::string node_name) : Node(node_name) { Initialize(); }

khepriDriver::~khepriDriver() {}

/**
 * @brief 初期化、パブリッシャーや変数などの初期化
 *
 */
void khepriDriver::Initialize() {
  std::string node_name = this->get_name();
  rclcpp::QoS setting_qos(1);
  setting_qos.transient_local();
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 1);
  mpu_err_pub_ = create_publisher<std_msgs::msg::UInt8>(node_name + "/mpu_error", 1);
  emergency_pub_ = create_publisher<std_msgs::msg::UInt8>(node_name + "/emergency", 1);
  bat_soc_pub_ = create_publisher<std_msgs::msg::UInt8>(node_name + "/battery_soc", 1);
  battery_volt_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/battery_volt", 1);
  counter_pub_ = create_publisher<std_msgs::msg::UInt32>(node_name + "/counter", 1);
  target_left_front_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/left_front/target_speed", 1);
  target_left_rear_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/left_rear/target_speed", 1);
  target_right_front_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/right_front/target_speed", 1);
  target_right_rear_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/right_rear/target_speed", 1);
  current_left_front_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/left_front/current_speed", 1);
  current_left_rear_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/left_rear/current_speed", 1);
  current_right_front_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/right_front/current_speed", 1);
  current_right_rear_spd_pub_ = create_publisher<std_msgs::msg::Int16>(node_name + "/right_rear/current_speed", 1);
  firmware_ver_pub_ = create_publisher<std_msgs::msg::String>(node_name + "/firmware_version", setting_qos);
  left_front_kp_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_front/kp", setting_qos);
  left_front_ki_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_front/ki", setting_qos);
  left_rear_kp_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_rear/kp", setting_qos);
  left_rear_ki_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_rear/ki", setting_qos);
  right_front_kp_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_front/kp", setting_qos);
  right_front_ki_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_front/ki", setting_qos);
  right_rear_kp_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_rear/kp", setting_qos);
  right_rear_ki_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_rear/ki", setting_qos);

  bno_update_cnt_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/bno_update_cnt", 1);
  smoothing_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/input_smooth", setting_qos);
  user_pressed_pub_ = create_publisher<std_msgs::msg::UInt8>(node_name + "/user_pressed", 1);
  lf_mot_current_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_front/motor_current", 1);
  lr_mot_current_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_rear/motor_current", 1);
  rf_mot_current_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_front/motor_current", 1);
  rr_mot_current_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_rear/motor_current", 1);
  max_integral_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/max_integral", setting_qos);
  rf_integral_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_front/integral_value", 1);
  rr_integral_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/right_rear/integral_value", 1);
  lf_integral_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_front/integral_value", 1);
  lr_integral_pub_ = create_publisher<std_msgs::msg::UInt16>(node_name + "/left_rear/integral_value", 1);
  left_front_enc_pub_ = create_publisher<std_msgs::msg::Int32>(node_name + "/left_front/encoder_value", 1);
  left_rear_enc_pub_ = create_publisher<std_msgs::msg::Int32>(node_name + "/left_rear/encoder_value", 1);
  right_front_enc_pub_ = create_publisher<std_msgs::msg::Int32>(node_name + "/right_front/encoder_value", 1);
  right_rear_enc_pub_ = create_publisher<std_msgs::msg::Int32>(node_name + "/right_rear/encoder_value", 1);
  rpm2twist_pub_ = create_publisher<geometry_msgs::msg::Twist>(node_name + "/rpm_to_twist", 1);
  bno_imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(node_name + "/imu", 1);
  bno_mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>(node_name + "/magnetic_field", 1);
  twist_sub_ = create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 1, std::bind(&khepriDriver::TwistCb, this, std::placeholders::_1));

  cmd_srv_ = create_service<common_srvs::srv::OneCmd>(node_name + "/cmd",
                                                      std::bind(&khepriDriver::CmdSrv, this, std::placeholders::_1, std::placeholders::_2));

  write_ptr_ = 0;
  read_ptr_ = 0;
  enc_reset_ = true;
  odom_pose_ = {0, 0, 0};
  odom_vel_ = {0, 0, 0};
  emergency_flag_ = 0;

  // 車輪直径
  wheel_diameter_ = 0.155;
  // 対角車輪間の距離
  wheel_diagonal_distance_ = 0.44;

  double quad_count_enable = 0;
  double quad_count = 3 * quad_count_enable + 1;
  gear_ratio_ = 51;
  pulse_per_revolution_ = 12;

  wheel_around_ = wheel_diameter_ * M_PI;

  // エンコーダ1パルスあたりの距離[m]
  coef_puls2dist_ = wheel_around_ / (pulse_per_revolution_ * gear_ratio_ * quad_count);

  // タイヤ速度[m/s]からrpmへ変換する係数
  coef_vel2rmp_ = 60 / wheel_around_;
  pre_publish_time_ = get_clock()->now().seconds();

  param_handler_ = this->add_on_set_parameters_callback(std::bind(&khepriDriver::parameter_callback, this, std::placeholders::_1));
  SettingParam();
#if !defined(TEST)
  if (!ser_.Open(dev_id_.c_str(), 115200)) {
    RCLCPP_ERROR(this->get_logger(), "serial open is failed.");
    return;
  };
  ser_.BufClear();
  SetSendCmdQueue(CreateEncResetCmd());
#endif

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  rpm_cb_time_ = this->get_clock()->now();
  timer_ = this->create_wall_timer(std::chrono::milliseconds(1000 / 20), std::bind(&khepriDriver::MainProcess, this));
}

void khepriDriver::SettingParam() {
  auto descriptor_int_range = [](int from, int to, int step, const std::string description) {
    rcl_interfaces::msg::IntegerRange int_range;
    int_range.from_value = from;
    int_range.to_value = to;
    int_range.step = step;

    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.integer_range.push_back(int_range);

    return descriptor;
  };

  auto descriptor_read_only = [](const std::string description) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "[readonly] " + description;
    descriptor.read_only = true;

    return descriptor;
  };
  dev_id_ = this->declare_parameter<std::string>("dev_id", "/dev/ttyACM0", descriptor_read_only("driver device ID "));
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom", descriptor_read_only("odometry frame in TF"));
  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint", descriptor_read_only("robot base frame in TF"));

  publish_tf_ = this->declare_parameter<bool>("publish_tf", false);
  debug_ = this->declare_parameter<bool>("debug", false);

  auto pos_cov = this->declare_parameter<std::vector<double>>("pose_covariance", {0.1, 0.1, 1e6, 1e6, 1e6, 0.1},
                                                              descriptor_read_only("pose covariance in odom topic"));
  if (pos_cov.size() != pose_covariance_.size()) {
    RCLCPP_ERROR(this->get_logger(), "pose_covariance size is 6.[x,y,z,r,p,w]");
    return;
  }
  std::copy(pos_cov.begin(), pos_cov.end(), pose_covariance_.begin());
  auto tw_cov = this->declare_parameter<std::vector<double>>("twist_covariance", {0.001, 0.01, 1e6, 1e6, 1e6, 0.1},
                                                             descriptor_read_only("twist covariance in odom topic"));
  if (tw_cov.size() != twist_covariance_.size()) {
    RCLCPP_ERROR(this->get_logger(), "twist_covariance size is 6.[vx,vy,vz,vr,vp,vw]");
    return;
  }
  std::copy(tw_cov.begin(), tw_cov.end(), twist_covariance_.begin());
  for (size_t i = 0; i < motor_param_pi_.size(); i++) motor_param_pi_[i] = MotorParamPI(false, 1000, 100);
  this->declare_parameter<int>("driver.left_front_kp", 1000,
                               descriptor_int_range(0, UINT16_MAX, 1, "左前モータの比例制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.left_front_ki", 100,
                               descriptor_int_range(0, UINT16_MAX, 1, "左前モータの積分制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.left_rear_kp", 1000,
                               descriptor_int_range(0, UINT16_MAX, 1, "左後モータの比例制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.left_rear_ki", 100,
                               descriptor_int_range(0, UINT16_MAX, 1, "左後モータの積分制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.right_front_kp", 1000,
                               descriptor_int_range(0, UINT16_MAX, 1, "右前モータの比例制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.right_front_ki", 100,
                               descriptor_int_range(0, UINT16_MAX, 1, "右前モータの積分制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.right_rear_kp", 1000,
                               descriptor_int_range(0, UINT16_MAX, 1, "右後モータの比例制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.right_rear_ki", 100,
                               descriptor_int_range(0, UINT16_MAX, 1, "右後モータの積分制御ゲイン '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.input_smooth", 50,
                               descriptor_int_range(0, UINT16_MAX, 1, "入力値のスムージング '入力値/1000'の値で使用される"));
  this->declare_parameter<int>("driver.max_integral", 2000, descriptor_int_range(0, 32000, 1, "積分項の最大値"));
}

rcl_interfaces::msg::SetParametersResult khepriDriver::parameter_callback(const std::vector<rclcpp::Parameter> &parameters) {
  auto result = rcl_interfaces::msg::SetParametersResult();
  result.successful = true;
  for (auto p : parameters) {
    if (p.get_name() == "debug") {
      debug_ = p.get_value<bool>();
    } else if (p.get_name() == "publish_tf") {
      publish_tf_ = p.get_value<bool>();
    } else if (p.get_type() == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
      if (p.get_name() == "driver.input_smooth") {
        SetSendCmdQueue(CreateSetSmoothingCmd(p.get_value<int>()));
      } else if (p.get_name() == "driver.max_integral") {
        SetSendCmdQueue(CreateSetMaxIntegralCmd(p.get_value<int>()));
      } else if (p.get_name().find("right_front") != std::string::npos) {
        motor_param_pi_[MotorIndex::RIGHT_FRONT].changed = true;
        if (p.get_name().back() == 'p') motor_param_pi_[MotorIndex::RIGHT_FRONT].kp = p.get_value<int>();
        if (p.get_name().back() == 'i') motor_param_pi_[MotorIndex::RIGHT_FRONT].ki = p.get_value<int>();
      } else if (p.get_name().find("right_rear") != std::string::npos) {
        motor_param_pi_[MotorIndex::RIGHT_REAR].changed = true;
        if (p.get_name().back() == 'p') motor_param_pi_[MotorIndex::RIGHT_REAR].kp = p.get_value<int>();
        if (p.get_name().back() == 'i') motor_param_pi_[MotorIndex::RIGHT_REAR].ki = p.get_value<int>();
      } else if (p.get_name().find("left_front") != std::string::npos) {
        motor_param_pi_[MotorIndex::LEFT_FRONT].changed = true;
        if (p.get_name().back() == 'p') motor_param_pi_[MotorIndex::LEFT_FRONT].kp = p.get_value<int>();
        if (p.get_name().back() == 'i') motor_param_pi_[MotorIndex::LEFT_FRONT].ki = p.get_value<int>();
      } else if (p.get_name().find("left_rear") != std::string::npos) {
        motor_param_pi_[MotorIndex::LEFT_REAR].changed = true;
        if (p.get_name().back() == 'p') motor_param_pi_[MotorIndex::LEFT_REAR].kp = p.get_value<int>();
        if (p.get_name().back() == 'i') motor_param_pi_[MotorIndex::LEFT_REAR].ki = p.get_value<int>();
      }
      if (debug_) RCLCPP_INFO(this->get_logger(), "update param %s : %ld", p.get_name().c_str(), p.get_value<int>());
    }
  }

  for (size_t i = 0; i < motor_param_pi_.size(); i++) {
    if (motor_param_pi_[i].changed) {
      motor_param_pi_[i].changed = false;
      SetSendCmdQueue(CreateSetGainCmd(i, motor_param_pi_[i].kp, motor_param_pi_[i].ki));
      if (debug_) RCLCPP_INFO(this->get_logger(), "set gain index : %zu, kp : %d, ki : %d", i, motor_param_pi_[i].kp, motor_param_pi_[i].ki);
    }
  }

  return result;
}

/**
 * @brief メインループ
 *
 */
void khepriDriver::MainProcess() {
  if (!ser_.IsOpen()) {
    static bool warning_msg = true;
    ser_.Close(false);
    if (warning_msg) RCLCPP_WARN(this->get_logger(), "serial port is disconnect.");
    warning_msg = false;
    if (!ser_.Open(dev_id_.c_str(), kBaudRate)) {
      return;
    }
    RCLCPP_INFO(this->get_logger(), "serial port is reconnect.");
    enc_reset_ = true;
    warning_msg = true;
  }
  static std::array<uint8_t, kRecvBuffSize> r_data;
  int recv_cnt = ser_.Receive(r_data.data(), r_data.size());

  // 受信データの解析
  auto packets = GetRvDataFromBuff(r_data, recv_cnt);
  for (auto packet : packets) {
    if ((packet[kHeaderLength] & kSettingCmd) == kSettingCmd) {
      SettingPublish(packet);
    } else if ((packet[kHeaderLength] & kTelemetryCmd) == kTelemetryCmd) {
      TelemetryPublish(packet);
    }
  }

  // 送信
  auto send_data = CreateACKCmd();
  if (!send_queue_.empty()) {
    send_data = send_queue_.front();
    send_queue_.pop();
  } else {
    auto diff_time = (this->get_clock()->now() - rpm_cb_time_);
    if (diff_time.seconds() > 1.0) rpm_cmd_ = CreateSetRPMCmd(0, 0, 0, 0);
    if (rpm_cmd_[0] == 0xAA) send_data = rpm_cmd_;
    if (debug_) {
      RCLCPP_INFO(this->get_logger(), "send rpm left : %d , right : %d", static_cast<int16_t>(rpm_cmd_[4] | rpm_cmd_[5] << 8) / 10,
                  static_cast<int16_t>(rpm_cmd_[6] | rpm_cmd_[7] << 8) / 10);
      std::string data_str = "[";
      for (auto d : rpm_cmd_) data_str += std::to_string(d) + " ,";
      data_str.back() = ']';
      RCLCPP_INFO(this->get_logger(), "data : %s", data_str.c_str());
    }
  }
#if !defined(TEST)
  ser_.Send2(send_data.data(), send_data.size());
#endif
}

/**
 * @brief Headerの格納箇所を探査する関数
 *
 * @return int 格納箇所の先頭インデックス、未発見の場合は-1を返す
 */
int khepriDriver::FindHeader() {
  // リクエスト・レスポンス型通信なのでbufferの頭から確認する
  int start = read_ptr_;
  for (int i = start; i != write_ptr_; i--) {
    if (i < 0) i = (int)recv_buff_.size() - 1;

    for (int c = 0; c < kHeaderLength; c++) {
      int t = ((i + c) >= (int)recv_buff_.size()) ? (i + c) - recv_buff_.size() : i + c;
      if (recv_buff_[t] != kHeader) break;
      if (c == kHeaderLength - 1) return i;
    }
  }

  return -1;
}

/**
 * @brief 受信バッファから受信コマンドを抜き出す
 *
 * @param recv_data 受信コマンド
 * @return true 受信コマンドあり
 * @return false 受信コマンドなし
 */
std::vector<std::vector<uint8_t>> khepriDriver::GetRvDataFromBuff(std::array<uint8_t, kRecvBuffSize> &recv_data, int recv_cnt) {
  std::vector<std::vector<uint8_t>> packets;
  // ヘッダーを探す
  for (int i = 0; i < recv_cnt; i++) {
    auto c = recv_data[i];
    if (state_holder_.check_state(ReceiveState::HEADER1) && c == kHeader) {
      state_holder_.reset();
      state_holder_.set_state_and_val(ReceiveState::HEADER2, c);
    } else if (state_holder_.check_state(ReceiveState::HEADER2) && c == kHeader) {
      state_holder_.set_state_and_val(ReceiveState::COMMAND, c);
    } else if (state_holder_.check_state(ReceiveState::COMMAND)) {
      state_holder_.set_state_and_val(ReceiveState::LENGTH, c);
    } else if (state_holder_.check_state(ReceiveState::LENGTH)) {
      state_holder_.set_state_and_val(ReceiveState::DATA, c);
      state_holder_.data_length_ = c;
    } else if (state_holder_.check_state(ReceiveState::DATA)) {
      state_holder_.packet_buf_.push_back(c);
      state_holder_.data_counter_++;
      if (state_holder_.data_length_ == state_holder_.data_counter_) {
        state_holder_.set_state(ReceiveState::CHECKSUM);
      } else if (state_holder_.data_length_ < state_holder_.data_counter_) {
        state_holder_.set_state(ReceiveState::HEADER1);
        printf("LENGTHエラー\n");
      }
    } else if (state_holder_.check_state(ReceiveState::CHECKSUM)) {
      state_holder_.add_val(c);
      state_holder_.checksum_counter_++;

      if (state_holder_.checksum_counter_ == kChecksumLength) {
        if (CheckChecksum(state_holder_.packet_buf_)) {
          packets.push_back(state_holder_.packet_buf_);
        } else {
          printf("checksumエラー\n");
        }
        state_holder_.set_state(ReceiveState::HEADER1);
      }
    }
  }
  return packets;
}

/**
 * @brief チェックサムの確認
 *
 * @param data 受信コマンド
 * @return true チェックサム正
 * @return false チェックサム否
 */
bool khepriDriver::CheckChecksum(const std::vector<uint8_t> &data) {
  uint16_t sum = 0;
  for (int i = kHeaderLength; i < ((int)data.size() - kChecksumLength); i++) sum += data[i];

  uint16_t checksum = static_cast<uint16_t>(data[data.size() - 1] << 8) | data[data.size() - 2];
  return (sum + checksum) == 0xFFFF;
}

/**
 * @brief チェックサムの作成
 *
 * @param data コマンド
 * @return std::array<uint8_t, kChecksumLength> チェックサム
 */
std::array<uint8_t, kChecksumLength> khepriDriver::CreateChecksumRFC1071(const std::vector<uint8_t> &data) {
  uint16_t sum = 0;
  for (int i = kHeaderLength; i < ((int)data.size() - kChecksumLength); i++) {
    sum += data[i];
  }

  uint16_t checksum = ~sum;
  std::array<uint8_t, kChecksumLength> r_data = {0, 0};
  r_data[0] = checksum & 0x00FF;
  r_data[1] = (checksum & 0xFF00) >> 8;
  return r_data;
}

/**
 * @brief エンコーダの比較。最大値から最小値への変化処理を行う
 *
 * @param pre 前回データ
 * @param now 今回データ
 * @return int32_t 差分
 */
int32_t CalcEncDiff(int32_t pre, int32_t now) {
  int32_t ret = 0;
  const int32_t OVERFLOW_BUFFER = 10000;

  // 符号が変わる所で特殊処理を入れる
  // -21億から21億へ入ってくるパターン 小さくなる

  if (pre < INT32_MIN + OVERFLOW_BUFFER && now > INT32_MAX - OVERFLOW_BUFFER) {
    ret = INT32_MIN - pre;
    ret += now - INT32_MAX;

    // 21億から-21億へ入ってくるパターン 大きくなる
  } else if (pre > INT32_MAX - OVERFLOW_BUFFER && now < INT32_MIN + OVERFLOW_BUFFER) {
    ret = INT32_MAX - pre;
    ret += now - INT32_MIN;
    // 符号が同じなのでそのまま差分を取る
  } else {
    ret = now - pre;
  }
  return ret;
}

/**
 * @brief　オドメトリの作成
 *
 * @param dt 前回作成からの差分時間
 * @param left_enc 左エンコーダ値
 * @param right_enc 右エンコーダ値
 * @return nav_msgs::msg::Odometry オドメトリメッセージ
 */
nav_msgs::msg::Odometry khepriDriver::CreateOdometry(double dt, int32_t left_enc, int32_t right_enc) {
  nav_msgs::msg::Odometry r_msg;

  r_msg.header.stamp = this->get_clock()->now();
  r_msg.header.frame_id = odom_frame_;
  r_msg.child_frame_id = base_frame_;

  if (enc_reset_) {
    // エンコーダ値がリセットされるまで待機する
    if (left_enc == 0 && right_enc == 0) {
      enc_reset_ = false;
      pre_left_enc_ = left_enc;
      pre_right_enc_ = right_enc;
    }
    return r_msg;
  }

  int32_t left_diff = CalcEncDiff(pre_left_enc_, left_enc);
  int32_t right_diff = CalcEncDiff(pre_right_enc_, right_enc);

  pre_left_enc_ = left_enc;
  pre_right_enc_ = right_enc;

  double left_dist = left_diff * coef_puls2dist_;
  double right_dist = right_diff * coef_puls2dist_;

  double left_vel = left_dist / dt;
  double right_vel = right_dist / dt;

  double base_vel = (left_vel + right_vel) / 2;
  double base_omg = (right_vel - left_vel) / wheel_diagonal_distance_;

  double delta_theta = base_omg * dt;
  double half_theta = delta_theta / 2.0;

  odom_pose_[0] += base_vel * dt * cos(odom_pose_[2] + half_theta);
  odom_pose_[1] += base_vel * dt * sin(odom_pose_[2] + half_theta);
  odom_pose_[2] += delta_theta;

  odom_vel_[0] = base_vel;
  odom_vel_[1] = 0.0;
  odom_vel_[2] = base_omg;

  r_msg.pose.pose.position.x = odom_pose_[0];
  r_msg.pose.pose.position.y = odom_pose_[1];
  r_msg.pose.pose.position.z = 0;

  r_msg.pose.pose.orientation = ruc::ToQuaternion(odom_pose_[2]);

  r_msg.pose.covariance[0] = pose_covariance_[0];
  r_msg.pose.covariance[7] = pose_covariance_[1];
  r_msg.pose.covariance[35] = pose_covariance_[2];
  r_msg.pose.covariance[14] = pose_covariance_[3];
  r_msg.pose.covariance[21] = pose_covariance_[4];
  r_msg.pose.covariance[28] = pose_covariance_[5];

  r_msg.twist.twist.linear.x = odom_vel_[0];
  r_msg.twist.twist.linear.y = 0;
  r_msg.twist.twist.linear.z = 0;
  r_msg.twist.twist.angular.x = 0;
  r_msg.twist.twist.angular.y = 0;
  r_msg.twist.twist.angular.z = odom_vel_[2];

  r_msg.twist.covariance[0] = twist_covariance_[0];
  r_msg.twist.covariance[7] = twist_covariance_[1];
  r_msg.twist.covariance[14] = twist_covariance_[2];
  r_msg.twist.covariance[21] = twist_covariance_[3];
  r_msg.twist.covariance[28] = twist_covariance_[4];
  r_msg.twist.covariance[35] = twist_covariance_[5];

  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped odom_tf;
    odom_tf.header = r_msg.header;
    odom_tf.child_frame_id = r_msg.child_frame_id;
    odom_tf.transform.translation.x = r_msg.pose.pose.position.x;
    odom_tf.transform.translation.y = r_msg.pose.pose.position.y;
    odom_tf.transform.translation.z = r_msg.pose.pose.position.z;
    odom_tf.transform.rotation = r_msg.pose.pose.orientation;
    tf_broadcaster_->sendTransform(odom_tf);
  }
  return r_msg;
}

std_msgs::msg::UInt8 MakeUInt8Msg(uint8_t data) {
  std_msgs::msg::UInt8 msg;
  msg.data = data;
  return msg;
};

std_msgs::msg::UInt16 MakeUInt16Msg(uint16_t data) {
  std_msgs::msg::UInt16 msg;
  msg.data = data;
  return msg;
};

std_msgs::msg::UInt32 MakeUInt32Msg(uint32_t data) {
  std_msgs::msg::UInt32 msg;
  msg.data = data;
  return msg;
};

std_msgs::msg::Int8 MakeInt8Msg(uint8_t data) {
  std_msgs::msg::Int8 msg;
  msg.data = data;
  return msg;
};

std_msgs::msg::Int16 MakeInt16Msg(uint16_t data) {
  std_msgs::msg::Int16 msg;
  msg.data = data;
  return msg;
};

std_msgs::msg::Int32 MakeInt32Msg(uint32_t data) {
  std_msgs::msg::Int32 msg;
  msg.data = data;
  return msg;
};

std_msgs::msg::String MakeStrMsg(const std::string data) {
  std_msgs::msg::String msg;
  msg.data = data;
  return msg;
};

uint32_t UCast(const std::array<uint8_t, 4> &data) { return static_cast<uint32_t>(data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24)); }
uint16_t UCast(const std::array<uint8_t, 2> &data) { return static_cast<uint16_t>(data[0] | ((data[1] << 8) & 0xFF00)); }
int32_t Cast(const std::array<uint8_t, 4> &data) { return static_cast<int32_t>(data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24)); }
int16_t Cast(const std::array<uint8_t, 2> &data) { return static_cast<int16_t>(data[0] | ((data[1] << 8) & 0xFF00)); }

std::array<uint8_t, 2> GetArray16(const std::vector<uint8_t> &data, int &cnt) {
  std::array<uint8_t, 2> r;
  for (int i = 0; i < (int)r.size(); i++, cnt++) {
    r[i] = data[cnt];
  }
  return r;
}
std::array<uint8_t, 4> GetArray32(const std::vector<uint8_t> &data, int &cnt) {
  std::array<uint8_t, 4> r;
  for (int i = 0; i < (int)r.size(); i++, cnt++) {
    r[i] = data[cnt];
  }
  return r;
}

bool KeyFind(std::map<std::string, std::string> dict, std::string key) { return dict.find(key) != dict.end(); }
/**
 * @brief
 *
 * @param request
 * @param response
 */
void khepriDriver::CmdSrv(const std::shared_ptr<common_srvs::srv::OneCmd::Request> request,
                          std::shared_ptr<common_srvs::srv::OneCmd::Response> response) {
  response->success = true;
  response->message = "set '" + request->cmd + "' command.";
  if (request->cmd == "ResetEnc") {
    SetSendCmdQueue(CreateEncResetCmd());
  } else if (request->cmd == "SaveSetting") {
    SetSendCmdQueue(CreateSaveSettingCmd());
  } else if (request->cmd == "InitSetting") {
    SetSendCmdQueue(CreateInitSettingCmd());
  } else {
    response->success = false;
    response->message = "No such command : " + request->cmd;
  }
}
/**
 * @brief 速度指令コールバック
 *
 * @param msg 速度指令
 */
void khepriDriver::TwistCb(const geometry_msgs::msg::Twist::SharedPtr msg) {
  if (emergency_flag_ && (abs(msg->linear.x) > 0 || abs(msg->angular.z) > 0)) {
    RCLCPP_ERROR(this->get_logger(), "Emergency stop button is pressed. Please release emergency stop button.");
    return;
  }
  double left_vel = msg->linear.x;
  double right_vel = msg->linear.x;
  double diff_left_right = msg->angular.z * wheel_diagonal_distance_;

  left_vel -= diff_left_right / 2;
  right_vel += diff_left_right / 2;

  int16_t left_rpm = static_cast<int16_t>(-left_vel * coef_vel2rmp_ * 10);
  int16_t right_rpm = static_cast<int16_t>(right_vel * coef_vel2rmp_ * 10);
  rpm_cb_time_ = this->get_clock()->now();
  rpm_cmd_ = CreateSetRPMCmd(right_rpm, right_rpm, left_rpm, left_rpm);
}

/**
 * @brief
 *
 * @param data
 */
void khepriDriver::SettingPublish(std::vector<uint8_t> &data) {
  if (data.size() != kSettingAllDataLength) return;
  int cnt = kHeaderLength + kCommandLength + kLengthDataLength;

  auto mpu_error_flag = data[cnt++];
  // 0bit : 値の範囲外エラー
  // 1bit : 該当するコマンドなし
  // 2bit : フラッシュメモリの書き込み失敗エラー（設定値の保存コマンドのみ）
  // 3bit : ウォッチドッグタイマによる再起動が実行された
  if (mpu_error_flag & 0x01) RCLCPP_ERROR(this->get_logger(), "Value out of range error : 0x%02X", data[kHeaderLength]);
  if (mpu_error_flag & 0x02) RCLCPP_ERROR(this->get_logger(), "No applicable command : 0x%02X", data[kHeaderLength]);
  if (mpu_error_flag & 0x04) RCLCPP_ERROR(this->get_logger(), "Flash memory write failure error (only for the command to save settings)");
  if (mpu_error_flag & 0x08) RCLCPP_ERROR(this->get_logger(), "A reboot was triggered by the watchdog timer.");
  mpu_err_pub_->publish(MakeUInt8Msg(mpu_error_flag));

  auto counter = UCast(GetArray32({data.begin(), data.end()}, cnt));
  counter_pub_->publish(MakeUInt32Msg(counter));

  auto firmware_version = UCast(GetArray32({data.begin(), data.end()}, cnt));
  std::stringstream ss;
  ss << std::hex << firmware_version;
  firmware_ver_pub_->publish(MakeStrMsg(ss.str()));

  auto rf_kp = UCast(GetArray16({data.begin(), data.end()}, cnt));
  auto rf_ki = UCast(GetArray16({data.begin(), data.end()}, cnt));
  auto rr_kp = UCast(GetArray16({data.begin(), data.end()}, cnt));
  auto rr_ki = UCast(GetArray16({data.begin(), data.end()}, cnt));
  auto lf_kp = UCast(GetArray16({data.begin(), data.end()}, cnt));
  auto lf_ki = UCast(GetArray16({data.begin(), data.end()}, cnt));
  auto lr_kp = UCast(GetArray16({data.begin(), data.end()}, cnt));
  auto lr_ki = UCast(GetArray16({data.begin(), data.end()}, cnt));
  right_front_kp_pub_->publish(MakeUInt16Msg(rf_kp));
  right_front_ki_pub_->publish(MakeUInt16Msg(rf_ki));
  right_rear_kp_pub_->publish(MakeUInt16Msg(rr_kp));
  right_rear_ki_pub_->publish(MakeUInt16Msg(rr_ki));
  left_front_kp_pub_->publish(MakeUInt16Msg(lf_kp));
  left_front_ki_pub_->publish(MakeUInt16Msg(lf_ki));
  left_rear_kp_pub_->publish(MakeUInt16Msg(lr_kp));
  left_rear_ki_pub_->publish(MakeUInt16Msg(lr_ki));

  auto smoothing = UCast(GetArray16({data.begin(), data.end()}, cnt));
  smoothing_pub_->publish(MakeUInt16Msg(smoothing));

  auto max_integral = UCast(GetArray16({data.begin(), data.end()}, cnt));
  max_integral_pub_->publish(MakeUInt16Msg(max_integral));
}

/**
 * @brief Telemetry出力処理
 *
 * @param data　受信コマンド
 */
void khepriDriver::TelemetryPublish(std::vector<uint8_t> &data) {
  if (data.size() != kTelemetryAllDataLength) return;
  auto now_clock = get_clock()->now();
  double now_time = now_clock.seconds();

  int cnt = kHeaderLength + kCommandLength + kLengthDataLength;
  auto mpu_error_flag = data[cnt++];
  // 0bit : 値の範囲外エラー
  // 1bit : 該当するコマンドなし
  // 2bit : フラッシュメモリの書き込み失敗エラー（設定値の保存コマンドのみ）
  // 3bit : ウォッチドッグタイマによる再起動が実行された
  if (mpu_error_flag & 0x01) RCLCPP_ERROR(this->get_logger(), "Value out of range error : 0x%02X", data[kHeaderLength]);
  if (mpu_error_flag & 0x02) RCLCPP_ERROR(this->get_logger(), "No applicable command : 0x%02X", data[kHeaderLength]);
  if (mpu_error_flag & 0x04) RCLCPP_ERROR(this->get_logger(), "Flash memory write failure error (only for the command to save settings)");
  if (mpu_error_flag & 0x08) RCLCPP_ERROR(this->get_logger(), "A reboot was triggered by the watchdog timer.");
  mpu_err_pub_->publish(MakeUInt8Msg(mpu_error_flag));

  auto counter = UCast(GetArray32({data.begin(), data.end()}, cnt));
  counter_pub_->publish(MakeUInt32Msg(counter));

  emergency_flag_ = data[cnt++];
  emergency_pub_->publish(MakeUInt8Msg(emergency_flag_));

  user_pressed_pub_->publish(MakeUInt8Msg(data[cnt++]));

  auto bat_volt = UCast(GetArray16({data.begin(), data.end()}, cnt));
  battery_volt_pub_->publish(MakeUInt16Msg(bat_volt));
  bat_soc_pub_->publish(MakeUInt8Msg(data[cnt++]));

  auto target_right_front_speed = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto target_right_rear_speed = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto target_left_front_speed = -Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto target_left_rear_speed = -Cast(GetArray16({data.begin(), data.end()}, cnt));
  target_right_front_spd_pub_->publish(MakeInt16Msg(target_right_front_speed));
  target_right_rear_spd_pub_->publish(MakeInt16Msg(target_right_rear_speed));
  target_left_front_spd_pub_->publish(MakeInt16Msg(target_left_front_speed));
  target_left_rear_spd_pub_->publish(MakeInt16Msg(target_left_rear_speed));

  auto right_front_current_velocity = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto right_rear_current_velocity = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto left_front_current_velocity = -Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto left_rear_current_velocity = -Cast(GetArray16({data.begin(), data.end()}, cnt));
  current_right_front_spd_pub_->publish(MakeInt16Msg(right_front_current_velocity));
  current_right_rear_spd_pub_->publish(MakeInt16Msg(right_rear_current_velocity));
  current_left_front_spd_pub_->publish(MakeInt16Msg(left_front_current_velocity));
  current_left_rear_spd_pub_->publish(MakeInt16Msg(left_rear_current_velocity));

  auto right_front_enc = Cast(GetArray32({data.begin(), data.end()}, cnt));
  auto right_rear_enc = Cast(GetArray32({data.begin(), data.end()}, cnt));
  auto left_front_enc = Cast(GetArray32({data.begin(), data.end()}, cnt));
  auto left_rear_enc = Cast(GetArray32({data.begin(), data.end()}, cnt));
  right_front_enc_pub_->publish(MakeInt32Msg(right_front_enc));
  right_rear_enc_pub_->publish(MakeInt32Msg(right_rear_enc));
  left_front_enc_pub_->publish(MakeInt32Msg(left_front_enc));
  left_rear_enc_pub_->publish(MakeInt32Msg(left_rear_enc));
  auto odom_msg = CreateOdometry(now_time - pre_publish_time_, -(left_front_enc + left_rear_enc) / 2, (right_front_enc + right_rear_enc) / 2);
  odom_pub_->publish(odom_msg);

  auto rf_mot_current = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto rr_mot_current = Cast(GetArray16({data.begin(), data.end()}, cnt));
  rf_mot_current_pub_->publish(MakeUInt16Msg(rf_mot_current));
  rr_mot_current_pub_->publish(MakeUInt16Msg(rr_mot_current));
  auto lf_mot_current = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto lr_mot_current = Cast(GetArray16({data.begin(), data.end()}, cnt));
  lf_mot_current_pub_->publish(MakeUInt16Msg(lf_mot_current));
  lr_mot_current_pub_->publish(MakeUInt16Msg(lr_mot_current));

  auto rf_integral = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto rr_integral = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto lf_integral = Cast(GetArray16({data.begin(), data.end()}, cnt));
  auto lr_integral = Cast(GetArray16({data.begin(), data.end()}, cnt));
  rf_integral_pub_->publish(MakeUInt16Msg(rf_integral));
  rr_integral_pub_->publish(MakeUInt16Msg(rr_integral));
  lf_integral_pub_->publish(MakeUInt16Msg(lf_integral));
  lr_integral_pub_->publish(MakeUInt16Msg(lr_integral));

  auto imu_msg = sensor_msgs::msg::Imu();
  imu_msg.header.frame_id = "base_footprint";
  imu_msg.header.stamp = now_clock;
  imu_msg.orientation.w = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / kQuaternionCoeff;
  imu_msg.orientation.x = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / kQuaternionCoeff;
  imu_msg.orientation.y = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / kQuaternionCoeff;
  imu_msg.orientation.z = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / kQuaternionCoeff;

  tf2::Quaternion q;
  tf2::fromMsg(imu_msg.orientation, q);
  q.normalize();
  imu_msg.orientation = tf2::toMsg(q);

  imu_msg.linear_acceleration.x = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 100;
  imu_msg.linear_acceleration.y = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 100;
  imu_msg.linear_acceleration.z = -static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 100;

  imu_msg.angular_velocity.x = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 16 * M_PI / 180;
  imu_msg.angular_velocity.y = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 16 * M_PI / 180;
  imu_msg.angular_velocity.z = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 16 * M_PI / 180;
  bno_imu_pub_->publish(imu_msg);

  auto mag_msg = sensor_msgs::msg::MagneticField();
  mag_msg.header = imu_msg.header;
  mag_msg.magnetic_field.x = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 16;
  mag_msg.magnetic_field.y = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 16;
  mag_msg.magnetic_field.z = static_cast<double>(Cast(GetArray16({data.begin(), data.end()}, cnt))) / 16;
  bno_mag_pub_->publish(mag_msg);

  auto bno_update_cnt = Cast(GetArray16({data.begin(), data.end()}, cnt));
  bno_update_cnt_pub_->publish(MakeUInt16Msg(bno_update_cnt));

  // 現在速度
  double left_vel = (left_front_current_velocity + left_rear_current_velocity) / 2 / coef_vel2rmp_;
  double right_vel = (right_front_current_velocity + right_rear_current_velocity) / 2 / coef_vel2rmp_;
  double base_vel = (left_vel + right_vel) / 2;
  double base_omg = (right_vel - left_vel) / wheel_diagonal_distance_;
  geometry_msgs::msg::Twist twist_msg;
  twist_msg.linear.x = base_vel;
  twist_msg.angular.z = base_omg;
  rpm2twist_pub_->publish(twist_msg);

  pre_publish_time_ = now_time;
  if (debug_) RCLCPP_INFO(this->get_logger(), "published recv data");
}

}  // namespace khepri_driver
