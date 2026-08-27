#ifndef STATE_HOLDER_HPP_
#define STATE_HOLDER_HPP_

#include <cstdint>
#include <vector>

enum class ReceiveState {
  HEADER1 = 0,
  HEADER2 = 1,
  COMMAND = 2,
  LENGTH = 3,
  DATA = 4,
  CHECKSUM = 5,
};

class StateHolder {
 public:
  StateHolder() { reset(); }

  void reset() {
    state_ = ReceiveState::HEADER1;
    data_counter_ = 0;
    checksum_counter_ = 0;
    data_length_ = 0;
    packet_buf_ = std::vector<uint8_t>();
  }

  void set_state(const ReceiveState &state) { state_ = state; }
  void set_state_and_val(const ReceiveState &state, const uint8_t val) {
    set_state(state);
    add_val(val);
  }
  void add_val(const uint8_t val) { packet_buf_.push_back(val); }
  bool check_state(const ReceiveState &state) { return state_ == state; }

  int data_counter_;
  int checksum_counter_;
  int data_length_;
  std::vector<uint8_t> packet_buf_;

 private:
  ReceiveState state_;
};
#endif