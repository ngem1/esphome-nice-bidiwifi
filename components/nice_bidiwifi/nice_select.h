#pragma once

#include "esphome/core/defines.h"
#ifdef USE_SELECT

#include "esphome/core/component.h"
#include "esphome/components/select/select.h"
#include "nice_bidiwifi.h"

namespace esphome {
namespace nice_bidiwifi {

enum NiceSelectType : uint8_t {
  SELECT_LEAF_CLOSE_MODE = 0,
  SELECT_FIRST_CLOSING_LEAF = 1,
};

class NiceSelect : public select::Select, public Component {
 public:
  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }

  void set_hub(NiceBidiWiFi *hub) { this->hub_ = hub; }
  void set_select_type(NiceSelectType type) { this->type_ = type; }

 protected:
  void control(const std::string &value) override;
  void sync_from_hub_();

  NiceBidiWiFi *hub_{nullptr};
  NiceSelectType type_{SELECT_LEAF_CLOSE_MODE};
  uint8_t last_published_{0xFF};
};

}  // namespace nice_bidiwifi
}  // namespace esphome

#endif  // USE_SELECT
