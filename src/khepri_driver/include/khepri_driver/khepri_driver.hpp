#ifndef khepri_DRIVER__khepri_DRIVER_HPP_
#define khepri_DRIVER__khepri_DRIVER_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <array>
#include <common_srvs/srv/one_cmd.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_utils/converts.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <vector>

#include "khepri_driver/serial.h"
#include "khepri_driver/state_holder.hpp"
#include "khepri_driver/visibility_control.h"

namespace khepri_driver {

constexpr int8_t kRecvDataLength = 90;
constexpr int8_t kRecvSettingDataLength = 40;
constexpr int8_t kSendDataLength = 8;
constexpr int8_t kHeaderLength = 2;
constexpr int8_t kCommandLength = 1;
constexpr int8_t kLengthDataLength = 1;
constexpr int8_t kChecksumLength = 2;
constexpr int16_t kTelemetryAllDataLength = kHeaderLength + kCommandLength + kLengthDataLength + kRecvDataLength + kChecksumLength;
constexpr int16_t kSettingAllDataLength = kHeaderLength + kCommandLength + kLengthDataLength + kRecvSettingDataLength + kChecksumLength;
constexpr int16_t kSendAllDataLength = kHeaderLength + kCommandLength + kLengthDataLength + kSendDataLength + kChecksumLength;
constexpr int16_t kBuffSize = kTelemetryAllDataLength * 3;
constexpr uint8_t kHeader = 0xAA;
constexpr uint8_t kTelemetryCmd = 0x30;
constexpr uint8_t kSettingCmd = 0x70;
constexpr double kQuaternionCoeff = 16384;
constexpr uint16_t kRecvBuffSize = kTelemetryAllDataLength * 3;
constexpr int64_t kBaudRate = 115200;

class khepriDriver : public rclcpp::Node {
 public:
  khepriDriver(std::string node_name);
  virtual ~khepriDriver();

  void Initialize();
  std::vector<std::vector<uint8_t>> GetRvDataFromBuff(std::array<uint8_t, kRecvBuffSize> &recv_data, int recv_cnt);
  int FindHeader();
  bool CheckChecksum(const std::vector<uint8_t> &data);
  std::array<uint8_t, kChecksumLength> CreateChecksumRFC1071(const std::vector<uint8_t> &data);
  nav_msgs::msg::Odometry CreateOdometry(double dt, int32_t left_enc, int32_t right_enc);

  std::array<uint8_t, kSendAllDataLength> CreateSendCmd(const std::array<uint8_t, kCommandLength> &cmd,
                                                        const std::array<uint8_t, kSendDataLength> &data);
  std::array<uint8_t, kSendAllDataLength> CreateACKCmd();
  std::array<uint8_t, kSendAllDataLength> CreateSetRPMCmd(int16_t right_front, int16_t right_rear, int16_t left_front, int16_t left_rear);
  std::array<uint8_t, kSendAllDataLength> CreateEncResetCmd();
  std::array<uint8_t, kSendAllDataLength> CreateSaveSettingCmd();
  std::array<uint8_t, kSendAllDataLength> CreateInitSettingCmd();
  std::array<uint8_t, kSendAllDataLength> CreateSetGainCmd(uint8_t motor_index, uint16_t kp, uint16_t ki);
  std::array<uint8_t, kSendAllDataLength> CreateSetSmoothingCmd(uint16_t smooth);
  std::array<uint8_t, kSendAllDataLength> CreateSetMaxIntegralCmd(uint16_t max_integral);
  std::array<uint8_t, kSendAllDataLength> CreateSettingACKCmd();
  void SetSendCmdQueue(std::array<uint8_t, kSendAllDataLength> cmd);

  void TwistCb(const geometry_msgs::msg::Twist::SharedPtr msg);
  void CmdSrv(const std::shared_ptr<common_srvs::srv::OneCmd::Request> request, std::shared_ptr<common_srvs::srv::OneCmd::Response> response);

  void TelemetryPublish(std::vector<uint8_t> &data);
  void SettingPublish(std::vector<uint8_t> &data);
  void MainProcess();

  void SettingParam();

 private:
  enum MotorIndex { RIGHT_FRONT = 0, RIGHT_REAR, LEFT_FRONT, LEFT_REAR };
  struct MotorParamPI {
    bool changed;
    int kp;
    int ki;
    MotorParamPI() {}
    MotorParamPI(bool _changed, int _kp, int _ki) {
      changed = _changed;
      kp = _kp;
      ki = _ki;
    }
  };

  rclcpp::TimerBase::SharedPtr timer_;
  std::array<uint8_t, kBuffSize> recv_buff_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mpu_err_pub_, emergency_pub_, bat_soc_pub_, user_pressed_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr battery_volt_pub_, bno_update_cnt_pub_, smoothing_pub_, max_integral_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr rf_integral_pub_, rr_integral_pub_, lf_integral_pub_, lr_integral_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr lf_mot_current_pub_, lr_mot_current_pub_, rf_mot_current_pub_, rr_mot_current_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr counter_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr target_right_front_spd_pub_, target_right_rear_spd_pub_, target_left_front_spd_pub_,
      target_left_rear_spd_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr current_right_front_spd_pub_, current_right_rear_spd_pub_, current_left_front_spd_pub_,
      current_left_rear_spd_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr right_front_kp_pub_, right_front_ki_pub_, right_rear_kp_pub_, right_rear_ki_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr left_front_kp_pub_, left_front_ki_pub_, left_rear_kp_pub_, left_rear_ki_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr right_front_enc_pub_, right_rear_enc_pub_, left_front_enc_pub_, left_rear_enc_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr firmware_ver_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr bno_imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr bno_mag_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr rpm2twist_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rcl_interfaces::msg::SetParametersResult parameter_callback(const std::vector<rclcpp::Parameter> &parameters);
  OnSetParametersCallbackHandle::SharedPtr param_handler_;
  rclcpp::Service<common_srvs::srv::OneCmd>::SharedPtr cmd_srv_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_handle_;

  Serial ser_;
  StateHolder state_holder_;

  std::queue<std::array<uint8_t, kSendAllDataLength>> send_queue_;
  geometry_msgs::msg::Twist pre_twist_;

  int write_ptr_, read_ptr_;
  uint8_t emergency_flag_;
  bool enc_reset_, twist_first_, publish_tf_, debug_;
  uint32_t pre_left_enc_, pre_right_enc_;
  double wheel_diameter_, wheel_diagonal_distance_;
  double gear_ratio_, pulse_per_revolution_, wheel_around_;
  double coef_puls2dist_, coef_vel2rmp_;
  std::string odom_frame_, base_frame_, dev_id_;
  //  @brief まとめて設定するため。右前, 右後, 左前, 左後
  std::array<MotorParamPI, 4> motor_param_pi_;
  rclcpp::Time rpm_cb_time_;

  double pre_publish_time_;
  std::array<double, 6> pose_covariance_;
  std::array<double, 6> twist_covariance_;

  std::array<double, 3> odom_pose_;
  std::array<double, 3> odom_vel_;
  std::array<uint8_t, 14UL> rpm_cmd_;
};

}  // namespace khepri_driver

#endif  // khepri_DRIVER__khepri_DRIVER_HPP_
