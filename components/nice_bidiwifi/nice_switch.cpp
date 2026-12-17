#include "nice_switch.h"
#include "esphome/core/log.h"

namespace esphome {
namespace nice_bidiwifi {

static const char *const TAG = "nice_bidiwifi.switch";

void NiceSwitch::setup() {
  ESP_LOGCONFIG(TAG, "Setting up Nice Switch (register 0x%02X)...", this->register_id_);
  this->hub_->register_switch(this);
}

void NiceSwitch::dump_config() {
  LOG_SWITCH("", "Nice BiDi-WiFi Switch", this);
  ESP_LOGCONFIG(TAG, "  Register: 0x%02X", this->register_id_);
}

void NiceSwitch::write_state(bool state) {
  if (!this->hub_->is_device_found()) {
    ESP_LOGW(TAG, "Cannot write register 0x%02X: controller not yet discovered", this->register_id_);
    return;
  }
  ESP_LOGD(TAG, "Setting register 0x%02X to %s", this->register_id_, state ? "ON" : "OFF");
  std::vector<uint8_t> data = {state ? static_cast<uint8_t>(0x01) : static_cast<uint8_t>(0x00)};
  this->hub_->send_inf_cmd(DEV_CONTROLLER, this->register_id_, RUN_SET, 0x00, data);
  // Request current value to confirm (hub calls publish_value() when GET arrives)
  this->hub_->send_get_register(this->register_id_);
  // Optimistic UI until GET confirmation arrives
  this->publish_state(state);
}

}  // namespace nice_bidiwifi
}  // namespace esphome
