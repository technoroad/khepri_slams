#include "khepri_driver/khepri_driver.hpp"

namespace khepri_driver {

/**
 * @brief 何もしないがACKが欲しい時に送るコマンド
 *
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateACKCmd() { return CreateSendCmd({0x30}, {}); }

/**
 * @brief モータの目標速度設定[RPM]
 *
 * @param right_front  右前モータの速度 * 10[rpm]
 * @param right_back   右後モータの速度 * 10[rpm]
 * @param left_front 　左前モータの速度 * 10[rpm]
 * @param left_back　　左後モータの速度 * 10[rpm]
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateSetRPMCmd(int16_t right_front, int16_t right_rear, int16_t left_front, int16_t left_rear) {
  std::array<uint8_t, kSendDataLength> d;
  d[0] = static_cast<uint8_t>(right_front & 0x00FF);
  d[1] = static_cast<uint8_t>((right_front >> 8) & 0x00FF);
  d[2] = static_cast<uint8_t>(right_rear & 0x00FF);
  d[3] = static_cast<uint8_t>((right_rear >> 8) & 0x00FF);
  d[4] = static_cast<uint8_t>(left_front & 0x00FF);
  d[5] = static_cast<uint8_t>((left_front >> 8) & 0x00FF);
  d[6] = static_cast<uint8_t>(left_rear & 0x00FF);
  d[7] = static_cast<uint8_t>((left_rear >> 8) & 0x00FF);
  return CreateSendCmd({0x31}, d);
}

/**
 * @brief エンコーダのカウントリセットコマンド
 *
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateEncResetCmd() { return CreateSendCmd({0x32}, {}); }

/**
 * @brief 設定値読み込みコマンド
 *
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateSettingACKCmd() { return CreateSendCmd({0x70}, {}); }

/**
 * @brief 設定値の保存
 *
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateSaveSettingCmd() {
  std::array<uint8_t, kSendDataLength> d;
  d[0] = 0x12;
  d[1] = 0x34;
  return CreateSendCmd({0x71}, d);
}

/**
 * @brief 設定値の初期化
 *
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateInitSettingCmd() { return CreateSendCmd({0x72}, {}); }

/**
 * @brief 左モータのゲイン設定。SaveSettingCmd時に不揮発領域に保存される。
 *
 * @param motor_index モータ番号(0:右前, 1:右後, 2:左前, 3:左後)
 * @param kp 比例制御ゲイン * 1000
 * @param ki 積分制御ゲイン * 1000
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateSetGainCmd(uint8_t motor_index, uint16_t kp, uint16_t ki) {
  std::array<uint8_t, kSendDataLength> d;
  d[0] = static_cast<uint8_t>(motor_index);
  d[1] = static_cast<uint8_t>(kp & 0x00FF);
  d[2] = static_cast<uint8_t>((kp & 0xFF00) >> 8);
  d[3] = static_cast<uint8_t>(ki & 0x00FF);
  d[4] = static_cast<uint8_t>((ki & 0xFF00) >> 8);
  return CreateSendCmd({0x73}, d);
}

/**
 * @brief 入力値のスムージングの設定
 *
 * @param smooth スムージング * 1000
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateSetSmoothingCmd(uint16_t smooth) {
  std::array<uint8_t, kSendDataLength> d;
  d[0] = static_cast<uint8_t>(smooth & 0x00FF);
  d[1] = static_cast<uint8_t>((smooth & 0xFF00) >> 8);
  return CreateSendCmd({0x74}, d);
}

/**
 * @brief 積分項の最大値の設定
 *
 * @param max_integral 積分項の最大値
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateSetMaxIntegralCmd(uint16_t max_integral) {
  std::array<uint8_t, kSendDataLength> d;
  d[0] = static_cast<uint8_t>(max_integral & 0x00FF);
  d[1] = static_cast<uint8_t>((max_integral & 0xFF00) >> 8);
  return CreateSendCmd({0x75}, d);
}

/**
 * @brief 送信コマンドの作成
 *
 * @param cmd
 * @param data
 * @return std::array<uint8_t, kSendAllDataLength>
 */
std::array<uint8_t, kSendAllDataLength> khepriDriver::CreateSendCmd(const std::array<uint8_t, kCommandLength> &cmd,
                                                                  const std::array<uint8_t, kSendDataLength> &data) {
  std::array<uint8_t, kSendAllDataLength> r;
  int index = 0;
  for (; index < kHeaderLength; index++) r[index] = kHeader;
  for (int i = 0; i < kCommandLength; index++, i++) r[index] = cmd[i];
  r[index] = kSendDataLength;
  index++;
  for (int i = 0; i < kSendDataLength; index++, i++) r[index] = data[i];
  auto c = CreateChecksumRFC1071({r.begin(), r.end()});
  for (int i = 0; i < kChecksumLength; index++, i++) r[index] = c[i];
  return r;
}

/**
 * @brief コマンドを送信用queueへ格納する
 *
 * @param cmd
 */
void khepriDriver::SetSendCmdQueue(std::array<uint8_t, kSendAllDataLength> cmd) { send_queue_.push(cmd); }

}  // namespace khepri_driver
