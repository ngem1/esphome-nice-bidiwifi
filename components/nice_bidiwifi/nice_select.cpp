#include "nice_select.h"
#ifdef USE_SELECT

#include "esphome/core/log.h"

namespace esphome {
namespace nice_bidiwifi {

static const char *const TAG = "nice_bidiwifi.select";

static const char *leaf_close_mode_to_option(LeafCloseMode mode) {
  switch (mode) {
    case LEAF_CLOSE_DELAYED: return "Delayed";
    case LEAF_CLOSE_SEQUENTIAL: return "Sequential";
    case LEAF_CLOSE_CONTROLLER_DEFAULT:
    default: return "Controller Default";
  }
}

static const char *first_leaf_to_option(FirstClosingLeaf leaf) {
  switch (leaf) {
    case FIRST_LEAF_SLAVE: return "Slave";
    case FIRST_LEAF_MASTER:
    default: return "Master";
  }
}

void NiceSelect::setup() {
  ESP_LOGCONFIG(TAG, "Setting up Nice Select (type %u)...", static_cast<unsigned>(this->type_));
  this->sync_from_hub_();
  this->hub_->add_on_state_callback([this]() { this->sync_from_hub_(); });
}

void NiceSelect::dump_config() {
  LOG_SELECT("", "Nice BiDi-WiFi Select", this);
  ESP_LOGCONFIG(TAG, "  Type: %s",
                this->type_ == SELECT_LEAF_CLOSE_MODE ? "Leaf Close Mode" : "First Closing Leaf");
}

void NiceSelect::control(const std::string &value) {
  if (this->type_ == SELECT_LEAF_CLOSE_MODE) {
    LeafCloseMode mode = LEAF_CLOSE_CONTROLLER_DEFAULT;
    if (value == "Delayed") {
      mode = LEAF_CLOSE_DELAYED;
    } else if (value == "Sequential") {
      mode = LEAF_CLOSE_SEQUENTIAL;
    } else if (value == "Controller Default") {
      mode = LEAF_CLOSE_CONTROLLER_DEFAULT;
    } else {
      ESP_LOGW(TAG, "Unknown leaf close mode option: %s", value.c_str());
      return;
    }
    this->hub_->set_leaf_close_mode(mode);
  } else if (this->type_ == SELECT_FIRST_CLOSING_LEAF) {
    FirstClosingLeaf leaf = FIRST_LEAF_MASTER;
    if (value == "Slave") {
      leaf = FIRST_LEAF_SLAVE;
    } else if (value == "Master") {
      leaf = FIRST_LEAF_MASTER;
    } else {
      ESP_LOGW(TAG, "Unknown first closing leaf option: %s", value.c_str());
      return;
    }
    this->hub_->set_first_closing_leaf(leaf);
  }
  this->sync_from_hub_();
}

void NiceSelect::sync_from_hub_() {
  if (this->type_ == SELECT_LEAF_CLOSE_MODE) {
    uint8_t cur = static_cast<uint8_t>(this->hub_->get_leaf_close_mode());
    if (cur != this->last_published_) {
      this->last_published_ = cur;
      this->publish_state(leaf_close_mode_to_option(this->hub_->get_leaf_close_mode()));
    }
  } else if (this->type_ == SELECT_FIRST_CLOSING_LEAF) {
    uint8_t cur = static_cast<uint8_t>(this->hub_->get_first_closing_leaf());
    if (cur != this->last_published_) {
      this->last_published_ = cur;
      this->publish_state(first_leaf_to_option(this->hub_->get_first_closing_leaf()));
    }
  }
}

}  // namespace nice_bidiwifi
}  // namespace esphome

#endif  // USE_SELECT
