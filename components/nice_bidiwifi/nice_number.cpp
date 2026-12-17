#include "nice_number.h"
#include "esphome/core/log.h"

namespace esphome {
namespace nice_bidiwifi {

static const char *const TAG = "nice_bidiwifi.number";

void NiceNumber::setup() {
  if (this->type_ == NICE_NUM_LEAF_CLOSE_DELAY) {
    ESP_LOGCONFIG(TAG, "Setting up Nice Number (Leaf Close Delay)...");
    float seconds = static_cast<float>(this->hub_->get_leaf_close_delay_ms()) / 1000.0f;
    this->publish_state(seconds);
    return;
  }
  ESP_LOGCONFIG(TAG, "Setting up Nice Number (register 0x%02X)...", this->register_id_);
  this->hub_->register_number(this);
  // Hub queries all registered numbers once device discovery completes (init_device_).
}

void NiceNumber::dump_config() {
  LOG_NUMBER("", "Nice BiDi-WiFi Number", this);
  if (this->type_ == NICE_NUM_LEAF_CLOSE_DELAY) {
    ESP_LOGCONFIG(TAG, "  Type: Leaf Close Delay (software)");
  } else {
    ESP_LOGCONFIG(TAG, "  Register: 0x%02X", this->register_id_);
  }
}

void NiceNumber::control(float value) {
  if (this->type_ == NICE_NUM_LEAF_CLOSE_DELAY) {
    if (value < 0.0f)
      value = 0.0f;
    uint32_t delay_ms = static_cast<uint32_t>(value * 1000.0f + 0.5f);
    this->hub_->set_leaf_close_delay_ms(delay_ms);
    this->publish_state(static_cast<float>(this->hub_->get_leaf_close_delay_ms()) / 1000.0f);
    return;
  }
  if (!this->hub_->is_device_found()) {
    ESP_LOGW(TAG, "Cannot write register 0x%02X: controller not yet discovered", this->register_id_);
    return;
  }
  ESP_LOGD(TAG, "Setting register 0x%02X to %.0f", this->register_id_, value);
  uint32_t int_val = value < 0.0f ? 0 : static_cast<uint32_t>(value + 0.5f);
  std::vector<uint8_t> data;
  if (int_val > 0xFF) {
    data.push_back(static_cast<uint8_t>((int_val >> 8) & 0xFF));
    data.push_back(static_cast<uint8_t>(int_val & 0xFF));
  } else {
    data.push_back(static_cast<uint8_t>(int_val));
  }
  this->hub_->send_inf_cmd(DEV_CONTROLLER, this->register_id_, RUN_SET, 0x00, data);
  // Request current value to confirm
  this->hub_->send_get_register(this->register_id_);
}

}  // namespace nice_bidiwifi
}  // namespace esphome
