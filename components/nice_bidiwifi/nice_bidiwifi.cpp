#include "nice_bidiwifi.h"
#include "nice_cover.h"
#include "nice_number.h"
#include "nice_switch.h"
#include "esphome/core/helpers.h"
#include "esphome/core/version.h"
#include <algorithm>
#include <cmath>
#include <cinttypes>
#include "driver/gpio.h"

namespace esphome {
namespace nice_bidiwifi {

static const char *const TAG = "nice_bidiwifi";

namespace {

uint32_t clamp_learned_duration_ms(uint32_t ms) {
  if (ms == 0)
    return 0;
  if (ms < T4_MIN_LEARNED_DURATION)
    return T4_MIN_LEARNED_DURATION;
  if (ms > T4_MAX_LEARNED_DURATION)
    return T4_MAX_LEARNED_DURATION;
  return ms;
}

[[maybe_unused]] const char *leaf_close_mode_name(LeafCloseMode mode) {
  switch (mode) {
    case LEAF_CLOSE_DELAYED: return "Delayed";
    case LEAF_CLOSE_SEQUENTIAL: return "Sequential";
    case LEAF_CLOSE_CONTROLLER_DEFAULT:
    default: return "Controller Default";
  }
}

[[maybe_unused]] const char *first_leaf_name(FirstClosingLeaf leaf) {
  return leaf == FIRST_LEAF_SLAVE ? "Slave" : "Master";
}

bool is_partial_open_state(uint8_t st) {
  return st == STA_PART_OPENED || st == STA_PART_OPENED_2 || st == STA_PART_OPENED_3;
}

}  // namespace

void NiceBidiWiFi::setup() {
  ESP_LOGI(TAG, "Setting up Nice BiDi-WiFi hub...");
  this->operation_state_ = 0x00;  // Unknown until first status from controller
  this->bus_.setup(this->rx_pin_, this->tx_pin_);
  this->setup_leds_();
  this->load_learned_timings_();
  this->load_leaf_close_settings_();
}

void NiceBidiWiFi::dump_config() {
  ESP_LOGCONFIG(TAG, "Nice BiDi-WiFi Hub:");
  ESP_LOGCONFIG(TAG, "  UART RX Pin: %d", this->rx_pin_);
  ESP_LOGCONFIG(TAG, "  UART TX Pin: %d", this->tx_pin_);
  ESP_LOGCONFIG(TAG, "  Hub Address: 0x%02X%02X", this->hub_address_.row, this->hub_address_.address);
  ESP_LOGCONFIG(TAG, "  LED1: R=%d G=%d  LED2: R=%d G=%d  LED3: %d",
                this->led1_red_pin_, this->led1_green_pin_,
                this->led2_red_pin_, this->led2_green_pin_, this->led3_pin_);
  ESP_LOGCONFIG(TAG, "  Leaf Close Mode: %s (First: %s, Delay: %.1fs)",
                leaf_close_mode_name(this->leaf_close_mode_),
                first_leaf_name(this->first_closing_leaf_),
                static_cast<float>(this->leaf_close_delay_ms_) / 1000.0f);
  if (this->device_found_) {
    ESP_LOGCONFIG(TAG, "  Device Address: 0x%02X%02X", this->device_address_.row, this->device_address_.address);
    ESP_LOGCONFIG(TAG, "  Motor Type: %s", t4_motor_type_name(this->motor_type_));
    ESP_LOGCONFIG(TAG, "  Product: %s", this->product_.c_str());
    ESP_LOGCONFIG(TAG, "  Manufacturer: %s", this->manufacturer_.c_str());
    ESP_LOGCONFIG(TAG, "  Hardware: %s", this->hardware_ver_.c_str());
    ESP_LOGCONFIG(TAG, "  Firmware: %s", this->firmware_ver_.c_str());
  }
}

void NiceBidiWiFi::loop() {
  uint32_t now = millis();

  // 1. Receive packets from bus
  T4RxPacket packet;
  while (this->bus_.receive(packet)) {
    if (packet.valid) {
      this->last_bus_activity_time_ = now;
      this->parse_packet_(packet);
    }
  }

  // 2. Process TX queue
  if (this->bus_.ready_to_send() && !this->tx_queue_.empty()) {
    this->bus_.send(this->tx_queue_.front());
    this->tx_queue_.pop();
    this->last_bus_activity_time_ = now;
  }

  // 3. Discovery with exponential backoff (delay 5s to let API/logs connect first)
  if (!this->device_found_ && now > 5000 && (now - this->last_discovery_time_ >= this->get_discovery_interval_())) {
    this->discover_devices_();
    this->last_discovery_time_ = now;
    this->discovery_attempts_++;
  }

  // 4. Initialization after discovery
  if (this->device_found_ && !this->init_complete_) {
    this->init_device_(this->device_address_.row, this->device_address_.address, DEV_CONTROLLER);
    this->init_complete_ = true;
  }

  // 5. Software leaf-closing state machine (Delayed / Sequential modes)
  if (this->device_found_ && this->init_complete_) {
    this->process_leaf_close_sequence_(now);
  }

  // 6. Position polling during movement (skip for Robus — breaks if polled while moving)
  if (this->device_found_ && this->init_complete_ && !this->is_robus_ &&
      (this->operation_state_ == STA_OPENING || this->operation_state_ == STA_CLOSING) &&
      (now - this->last_position_poll_time_ >= this->effective_position_poll_ms_())) {
    this->request_position_();
    this->last_position_poll_time_ = now;
  }

  // 7. Periodic status refresh (recovers from missed packets)
  if (this->device_found_ && this->init_complete_ &&
      (now - this->last_status_refresh_time_ >= T4_STATUS_REFRESH_MS)) {
    this->request_status_refresh_();
    this->last_status_refresh_time_ = now;
  }

  // 8. Periodic I/O & BlueBus polling (limit switches, live inputs, BlueBus photocells)
  if (this->device_found_ && this->init_complete_ &&
      (now - this->last_io_poll_time_ >= T4_IO_POLL_MS)) {
    this->request_io_state_();
    if (this->photocell_sensor_ != nullptr || this->is_leaf_close_active()) {
      this->request_bluebus_state_();
    }
    this->last_io_poll_time_ = now;
  }

  // 9. Time-based position estimation during movement (fallback when no encoder or encoder stale)
  if (this->device_found_ && this->init_complete_ &&
      (this->operation_state_ == STA_OPENING || this->operation_state_ == STA_CLOSING)) {
    bool encoder_fresh = this->encoder_valid_ && this->last_encoder_update_time_ != 0 &&
                         (now - this->last_encoder_update_time_ <= T4_ENCODER_FRESH_MS);
    if (!encoder_fresh && (now - this->last_time_estimate_publish_ms_ >= T4_TIME_ESTIMATE_INTERVAL_MS)) {
      this->estimate_time_based_position_();
      this->last_time_estimate_publish_ms_ = now;
    }
  }

  // 10. Update status LEDs (~20Hz for smooth blink patterns)
  if (now - this->last_led_update_time_ >= 50) {
    this->update_leds_();
    this->last_led_update_time_ = now;
  }
}

// --- Command API ---

void NiceBidiWiFi::send_control_cmd_internal_(uint8_t cmd) {
  ESP_LOGI(TAG, "Sending control command: %s (0x%02X)", t4_control_cmd_name(cmd), cmd);
  this->note_command_leaf_mask_(cmd);
  auto pkt = t4_build_cmd(this->device_address_, this->hub_address_, cmd);
  this->tx_queue_.push(std::move(pkt));
}

void NiceBidiWiFi::note_command_leaf_mask_(uint8_t cmd) {
  uint8_t mask = 0;
  switch (cmd) {
    case CMD_HOST_OPN:
    case CMD_HOST_CLS:
    case CMD_HOST_SBS:
    case CMD_P_OPN1:
      mask = 0x01;  // Master / Leaf 1
      break;
    case CMD_SLAVE_OPN:
    case CMD_SLAVE_CLS:
    case CMD_SLAVE_SBS:
      mask = 0x02;  // Slave / Leaf 2
      break;
    case CMD_OPEN:
    case CMD_CLOSE:
    case CMD_SBS:
    case CMD_CLS_LOCK:
    case CMD_UNLK_OPN:
    case CMD_UNLK_CLS:
    case CMD_P_OPN2:
    case CMD_P_OPN3:
      mask = 0x03;  // Both leaves
      break;
    default:
      return;
  }
  this->pending_leaf_mask_ = mask;
  this->pending_leaf_mask_ms_ = millis();
}

void NiceBidiWiFi::send_control_cmd(uint8_t cmd) {
  if (this->is_leaf_close_active()) {
    this->cancel_leaf_close_sequence("manual command");
  }
  this->send_control_cmd_internal_(cmd);
}

void NiceBidiWiFi::close_gate(bool invert_direction) {
  if (this->is_leaf_close_active()) {
    this->cancel_leaf_close_sequence("restarted");
  }

  if (this->leaf_close_mode_ == LEAF_CLOSE_CONTROLLER_DEFAULT) {
    uint8_t cmd = invert_direction ? CMD_OPEN : CMD_CLOSE;
    this->send_control_cmd_internal_(cmd);
    return;
  }

  if (this->photocell_active_) {
    ESP_LOGW(TAG, "Leaf close blocked: photocell beam is currently interrupted");
    return;
  }

  uint8_t master_cmd = invert_direction ? CMD_HOST_OPN : CMD_HOST_CLS;
  uint8_t slave_cmd = invert_direction ? CMD_SLAVE_OPN : CMD_SLAVE_CLS;
  uint8_t first_cmd = (this->first_closing_leaf_ == FIRST_LEAF_MASTER) ? master_cmd : slave_cmd;
  uint8_t second_cmd = (this->first_closing_leaf_ == FIRST_LEAF_MASTER) ? slave_cmd : master_cmd;

  this->leaf_seq_second_cmd_ = second_cmd;
  this->leaf_seq_moving_state_ = invert_direction ? STA_OPENING : STA_CLOSING;
  this->leaf_seq_reverse_state_ = invert_direction ? STA_CLOSING : STA_OPENING;
  this->leaf_seq_target_end_state_ = invert_direction ? STA_OPENED : STA_CLOSED;
  this->leaf_seq_opposite_end_state_ = invert_direction ? STA_CLOSED : STA_OPENED;

  uint32_t now = millis();
  this->leaf_seq_start_ms_ = now;
  this->leaf_seq_phase_start_ms_ = now;
  this->last_leaf_seq_poll_ms_ = now;

  // Start first leaf immediately
  this->send_control_cmd_internal_(first_cmd);

  if (this->leaf_close_mode_ == LEAF_CLOSE_DELAYED) {
    if (this->leaf_close_delay_ms_ == 0) {
      ESP_LOGI(TAG, "Leaf close [Delayed]: 0s delay — sending %s immediately after %s",
               t4_control_cmd_name(second_cmd), t4_control_cmd_name(first_cmd));
      this->send_control_cmd_internal_(second_cmd);
      this->leaf_seq_phase_ = LEAF_SEQ_IDLE;
      return;
    }
    this->leaf_seq_phase_ = LEAF_SEQ_DELAY_WAIT;
    ESP_LOGI(TAG, "Leaf close [Delayed]: sent %s, scheduling %s in %.1fs",
             t4_control_cmd_name(first_cmd), t4_control_cmd_name(second_cmd),
             static_cast<float>(this->leaf_close_delay_ms_) / 1000.0f);
  } else {
    this->leaf_seq_phase_ = LEAF_SEQ_WAIT_FIRST_START;
    ESP_LOGI(TAG, "Leaf close [Sequential]: sent %s, waiting for completion before %s",
             t4_control_cmd_name(first_cmd), t4_control_cmd_name(second_cmd));
  }

  // Poll status promptly so state transitions are caught quickly
  this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                    DEV_CONTROLLER, REG_STATUS, RUN_GET));
  this->notify_state_change_();
}

void NiceBidiWiFi::cancel_leaf_close_sequence(const char *reason) {
  if (this->leaf_seq_phase_ == LEAF_SEQ_IDLE) {
    return;
  }
  ESP_LOGI(TAG, "Leaf close sequence cancelled%s%s",
           reason != nullptr ? ": " : "",
           reason != nullptr ? reason : "");
  this->leaf_seq_phase_ = LEAF_SEQ_IDLE;
  this->notify_state_change_();
}

void NiceBidiWiFi::set_leaf_close_mode(LeafCloseMode mode) {
  if (mode > LEAF_CLOSE_SEQUENTIAL) {
    mode = LEAF_CLOSE_CONTROLLER_DEFAULT;
  }
  if (this->leaf_close_mode_ != mode) {
    if (this->is_leaf_close_active()) {
      this->cancel_leaf_close_sequence("mode changed");
    }
    this->leaf_close_mode_ = mode;
    ESP_LOGI(TAG, "Leaf close mode set to: %s", leaf_close_mode_name(mode));
    this->save_leaf_close_settings_();
    this->notify_state_change_();
  }
}

void NiceBidiWiFi::set_first_closing_leaf(FirstClosingLeaf leaf) {
  if (leaf > FIRST_LEAF_SLAVE) {
    leaf = FIRST_LEAF_MASTER;
  }
  if (this->first_closing_leaf_ != leaf) {
    if (this->is_leaf_close_active()) {
      this->cancel_leaf_close_sequence("first leaf changed");
    }
    this->first_closing_leaf_ = leaf;
    ESP_LOGI(TAG, "First closing leaf set to: %s", first_leaf_name(leaf));
    this->save_leaf_close_settings_();
    this->notify_state_change_();
  }
}

void NiceBidiWiFi::set_leaf_close_delay_ms(uint32_t delay_ms) {
  if (delay_ms > T4_LEAF_CLOSE_MAX_DELAY_MS) {
    delay_ms = T4_LEAF_CLOSE_MAX_DELAY_MS;
  }
  if (this->leaf_close_delay_ms_ != delay_ms) {
    this->leaf_close_delay_ms_ = delay_ms;
    ESP_LOGI(TAG, "Leaf close delay set to: %.1fs (%" PRIu32 " ms)",
             static_cast<float>(delay_ms) / 1000.0f, delay_ms);
    this->save_leaf_close_settings_();
    this->notify_state_change_();
  }
}

uint32_t NiceBidiWiFi::get_leaf_seq_max_wait_ms_() const {
  uint32_t close_dur = this->get_effective_duration_ms_(false);
  uint32_t limit = std::max<uint32_t>(T4_LEAF_CLOSE_MAX_WAIT_MS, close_dur * 2);
  if (limit > T4_MAX_LEARNED_DURATION) {
    limit = T4_MAX_LEARNED_DURATION;
  }
  return limit;
}

void NiceBidiWiFi::process_leaf_close_sequence_(uint32_t now) {
  if (this->leaf_seq_phase_ == LEAF_SEQ_IDLE) {
    return;
  }

  // Safety checks on every tick
  if (this->photocell_active_) {
    this->cancel_leaf_close_sequence("photocell active");
    return;
  }
  if (this->operation_state_ == this->leaf_seq_reverse_state_) {
    this->cancel_leaf_close_sequence("reverse movement detected");
    return;
  }

  // Poll status frequently during active sequence so transitions are never missed
  if (now - this->last_leaf_seq_poll_ms_ >= T4_LEAF_CLOSE_STATUS_POLL_MS) {
    this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                      DEV_CONTROLLER, REG_STATUS, RUN_GET));
    this->last_leaf_seq_poll_ms_ = now;
  }

  switch (this->leaf_seq_phase_) {
    case LEAF_SEQ_DELAY_WAIT:
      if (now - this->leaf_seq_phase_start_ms_ >= this->leaf_close_delay_ms_) {
        ESP_LOGI(TAG, "Leaf close [Delayed]: delay elapsed — sending %s",
                 t4_control_cmd_name(this->leaf_seq_second_cmd_));
        this->leaf_seq_phase_ = LEAF_SEQ_IDLE;
        this->send_control_cmd_internal_(this->leaf_seq_second_cmd_);
        // If the gate is already moving (first leaf in progress), begin tracking the second leaf now
        uint8_t second_idx = (this->first_closing_leaf_ == FIRST_LEAF_MASTER) ? 1 : 0;
        this->active_leaf_mask_ |= static_cast<uint8_t>(1U << second_idx);
        this->leaf_[second_idx].state =
            (this->leaf_seq_moving_state_ == STA_OPENING) ? LEAF_OPENING : LEAF_CLOSING;
        this->leaf_[second_idx].moving = true;
        this->leaf_[second_idx].known = true;
        this->leaf_[second_idx].move_start_ms = now;
        this->leaf_[second_idx].pos_at_move_start = this->leaf_[second_idx].position;
        this->notify_state_change_();
      }
      break;

    case LEAF_SEQ_WAIT_FIRST_START:
      if (this->operation_state_ == this->leaf_seq_moving_state_) {
        ESP_LOGI(TAG, "Leaf close [Sequential]: first leaf moving, waiting for completion");
        this->leaf_seq_phase_ = LEAF_SEQ_WAIT_FIRST_FINISH;
        this->leaf_seq_phase_start_ms_ = now;
      } else if (this->operation_state_ == STA_PREFLASH) {
        if (now - this->leaf_seq_start_ms_ >= T4_LEAF_CLOSE_PREFLASH_TIMEOUT_MS) {
          this->cancel_leaf_close_sequence("pre-flash timeout");
        }
      } else if (now - this->leaf_seq_phase_start_ms_ >= T4_LEAF_CLOSE_START_TIMEOUT_MS) {
        if (this->operation_state_ == this->leaf_seq_target_end_state_) {
          ESP_LOGI(TAG, "Leaf close [Sequential]: gate already at closed limit — done");
          this->leaf_seq_phase_ = LEAF_SEQ_IDLE;
          this->notify_state_change_();
        } else {
          ESP_LOGI(TAG, "Leaf close [Sequential]: first leaf did not start (may already be closed) — sending %s",
                   t4_control_cmd_name(this->leaf_seq_second_cmd_));
          this->leaf_seq_phase_ = LEAF_SEQ_IDLE;
          this->send_control_cmd_internal_(this->leaf_seq_second_cmd_);
          this->notify_state_change_();
        }
      }
      break;

    case LEAF_SEQ_WAIT_FIRST_FINISH:
      if (this->operation_state_ != this->leaf_seq_moving_state_ &&
          this->operation_state_ != STA_PREFLASH) {
        if (this->operation_state_ == this->leaf_seq_opposite_end_state_) {
          this->cancel_leaf_close_sequence("gate reversed to open");
          return;
        }
        ESP_LOGI(TAG, "Leaf close [Sequential]: first leaf finished (%s), verifying safety before %s",
                 t4_auto_status_name(this->operation_state_),
                 t4_control_cmd_name(this->leaf_seq_second_cmd_));
        this->leaf_seq_phase_ = LEAF_SEQ_WAIT_SECOND_SETTLE;
        this->leaf_seq_phase_start_ms_ = now;
        // Request fresh status + BlueBus photocell + I/O state before closing second leaf
        this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                          DEV_CONTROLLER, REG_STATUS, RUN_GET));
        this->request_io_state_();
        this->request_bluebus_state_();
      } else if (now - this->leaf_seq_phase_start_ms_ >= this->get_leaf_seq_max_wait_ms_()) {
        this->cancel_leaf_close_sequence("timeout waiting for first leaf");
      }
      break;

    case LEAF_SEQ_WAIT_SECOND_SETTLE:
      if (now - this->leaf_seq_phase_start_ms_ >= T4_LEAF_CLOSE_SETTLE_MS) {
        if (this->photocell_active_) {
          this->cancel_leaf_close_sequence("photocell active during settle");
          return;
        }
        if (this->last_fault_code_ != FAULT_NONE) {
          this->cancel_leaf_close_sequence(t4_fault_code_name(this->last_fault_code_));
          return;
        }
        ESP_LOGI(TAG, "Leaf close [Sequential]: safety verified — sending %s",
                 t4_control_cmd_name(this->leaf_seq_second_cmd_));
        this->leaf_seq_phase_ = LEAF_SEQ_IDLE;
        this->send_control_cmd_internal_(this->leaf_seq_second_cmd_);
        this->notify_state_change_();
      }
      break;

    case LEAF_SEQ_IDLE:
    default:
      break;
  }
}

void NiceBidiWiFi::save_leaf_close_settings_() {
  LeafCloseSettings data{};
  data.mode = static_cast<uint8_t>(this->leaf_close_mode_);
  data.first_leaf = static_cast<uint8_t>(this->first_closing_leaf_);
  data.delay_ms = this->leaf_close_delay_ms_;
  data.valid = true;
  if (this->leaf_close_pref_.save(&data)) {
    ESP_LOGD(TAG, "Saved leaf close settings (mode=%u, first=%u, delay=%" PRIu32 "ms)",
             data.mode, data.first_leaf, data.delay_ms);
  }
}

void NiceBidiWiFi::load_leaf_close_settings_() {
  this->leaf_close_pref_ =
      global_preferences->make_preference<LeafCloseSettings>(fnv1_hash("nice_bidiwifi_leaf_close"));
  LeafCloseSettings data{};
  if (this->leaf_close_pref_.load(&data) && data.valid) {
    if (data.mode <= LEAF_CLOSE_SEQUENTIAL) {
      this->leaf_close_mode_ = static_cast<LeafCloseMode>(data.mode);
    }
    if (data.first_leaf <= FIRST_LEAF_SLAVE) {
      this->first_closing_leaf_ = static_cast<FirstClosingLeaf>(data.first_leaf);
    }
    if (data.delay_ms <= T4_LEAF_CLOSE_MAX_DELAY_MS) {
      this->leaf_close_delay_ms_ = data.delay_ms;
    }
    ESP_LOGI(TAG, "Loaded leaf close settings: mode=%s, first=%s, delay=%.1fs",
             leaf_close_mode_name(this->leaf_close_mode_),
             first_leaf_name(this->first_closing_leaf_),
             static_cast<float>(this->leaf_close_delay_ms_) / 1000.0f);
  }
}

void NiceBidiWiFi::send_inf_cmd(uint8_t device_type, uint8_t register_id, uint8_t run_cmd,
                                 uint8_t next_data, const std::vector<uint8_t> &data) {
  auto pkt = t4_build_inf(this->device_address_, this->hub_address_,
                           device_type, register_id, run_cmd, next_data, data);
  this->tx_queue_.push(std::move(pkt));
}

void NiceBidiWiFi::send_set_register(uint8_t register_id, const std::vector<uint8_t> &data) {
  this->send_inf_cmd(DEV_CONTROLLER, register_id, RUN_SET, 0x00, data);
}

void NiceBidiWiFi::send_get_register(uint8_t register_id) {
  this->send_inf_cmd(DEV_CONTROLLER, register_id, RUN_GET);
}

void NiceBidiWiFi::send_raw(const std::vector<uint8_t> &data) {
  this->tx_queue_.push(data);
}

void NiceBidiWiFi::send_raw_cmd(const std::string &hex_input) {
  std::string hex;
  hex.reserve(hex_input.size());
  for (char c : hex_input) {
    if (c == ' ' || c == '.' || c == ':' || c == '\t' || c == '\r' || c == '\n')
      continue;
    hex.push_back(c);
  }
  if (hex.empty()) {
    ESP_LOGW(TAG, "send_raw_cmd: empty after stripping separators");
    return;
  }
  if (hex.size() % 2 != 0) {
    ESP_LOGW(TAG, "send_raw_cmd: odd number of hex digits (%u)", unsigned(hex.size()));
    return;
  }
  auto nybble = [](char ch) -> int {
    if (ch >= '0' && ch <= '9')
      return ch - '0';
    if (ch >= 'A' && ch <= 'F')
      return ch - 'A' + 10;
    if (ch >= 'a' && ch <= 'f')
      return ch - 'a' + 10;
    return -1;
  };
  std::vector<uint8_t> data;
  data.reserve(hex.size() / 2);
  for (size_t i = 0; i + 1 < hex.size(); i += 2) {
    int hi = nybble(hex[i]);
    int lo = nybble(hex[i + 1]);
    if (hi < 0 || lo < 0) {
      ESP_LOGW(TAG, "send_raw_cmd: non-hex character");
      return;
    }
    data.push_back(static_cast<uint8_t>((hi << 4) | lo));
  }
  ESP_LOGD(TAG, "send_raw_cmd: queuing %u bytes", unsigned(data.size()));
  this->send_raw(std::move(data));
}

// --- Discovery & Initialization ---

void NiceBidiWiFi::discover_devices_() {
  ESP_LOGI(TAG, "Discovering devices on bus...");
  // Query WHO on broadcast (all device types)
  auto who = t4_build_inf(T4_BROADCAST, this->hub_address_, DEV_ALL, REG_WHO, RUN_GET);
  this->tx_queue_.push(std::move(who));
  // Query WHO specifically for OXI/radio devices (profile 0x0A)
  auto who_radio = t4_build_inf(T4_BROADCAST, this->hub_address_, DEV_RADIO, REG_WHO, RUN_GET);
  this->tx_queue_.push(std::move(who_radio));
  // Query PRODUCT on broadcast
  auto prod = t4_build_inf(T4_BROADCAST, this->hub_address_, DEV_ALL, REG_PRODUCT, RUN_GET);
  this->tx_queue_.push(std::move(prod));
}

void NiceBidiWiFi::init_device_(uint8_t addr1, uint8_t addr2, uint8_t device_type) {
  T4Address addr{addr1, addr2};
  ESP_LOGI(TAG, "Initializing device at 0x%02X%02X (type 0x%02X)", addr1, addr2, device_type);

  if (device_type == DEV_CONTROLLER) {
    // Query all controller info
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_TYPE_M, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_MANUFACTURER, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_FIRMWARE, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_PRODUCT, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_HARDWARE, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_DESCRIPTION, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_POS_MAX, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_POS_MIN, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_MAX_OPN, RUN_GET));
    this->request_position_();
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_STATUS, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_AUTOCLS, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_PH_CLS_ON, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_ALW_CLS_ON, RUN_GET));
    if (this->maneuver_count_sensor_ != nullptr) {
      this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_TOTAL_COUNT, RUN_GET));
      this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_NUM_MOVEMENTS, RUN_GET));
    }
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_MAINT_COUNT, RUN_GET));
    if (this->maintenance_threshold_sensor_ != nullptr)
      this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_MAINT_THRESHOLD, RUN_GET));
    this->request_io_state_();
    this->request_bluebus_state_();
    this->request_maneuver_log_();
    if (this->diag_par_text_sensor_ != nullptr)
      this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_DIAG_PAR, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_STANDBY_ACT, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_BLINK_ON, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, REG_KEY_LOCK, RUN_GET));
    // Query all registered BusT4-backed number registers at init
    for (auto *num : this->numbers_) {
      if (!num->is_register_backed())
        continue;
      ESP_LOGI(TAG, "Querying number register 0x%02X (%s) at init",
               num->get_register_id(), t4_register_name(num->get_register_id()));
      this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_CONTROLLER, num->get_register_id(), RUN_GET));
    }
  } else if (device_type == DEV_RADIO) {
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_PRODUCT, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_HARDWARE, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_FIRMWARE, RUN_GET));
    this->tx_queue_.push(t4_build_inf(addr, this->hub_address_, DEV_ALL, REG_DESCRIPTION, RUN_GET));
  }
}

void NiceBidiWiFi::request_position_() {
  auto pkt = t4_build_inf(this->device_address_, this->hub_address_,
                           DEV_CONTROLLER, REG_CUR_POS, RUN_GET);
  this->tx_queue_.push(std::move(pkt));
}

void NiceBidiWiFi::request_status_refresh_() {
  this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                     DEV_CONTROLLER, REG_STATUS, RUN_GET));
  if (this->maneuver_count_sensor_ != nullptr) {
    if (this->maneuver_total_count_unsupported_ && this->maneuver_num_movements_unsupported_) {
      // Neither B3 nor D4 supported on this controller — skip polling
    } else {
      uint8_t reg = this->maneuver_total_count_unsupported_ ? REG_NUM_MOVEMENTS : REG_TOTAL_COUNT;
      this->tx_queue_.push(
          t4_build_inf(this->device_address_, this->hub_address_, DEV_CONTROLLER, reg, RUN_GET));
    }
  }
  if (this->maintenance_count_sensor_ != nullptr) {
    this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                      DEV_CONTROLLER, REG_MAINT_COUNT, RUN_GET));
  }
}

void NiceBidiWiFi::request_io_state_() {
  if (this->diag_io_unsupported_)
    return;
  this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                     DEV_CONTROLLER, REG_DIAG_IO, RUN_GET));
}

void NiceBidiWiFi::request_bluebus_state_() {
  if (this->bluebus_unsupported_)
    return;
  this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                     DEV_CONTROLLER, REG_DIAG_BB, RUN_GET));
}

void NiceBidiWiFi::request_maneuver_log_() {
  if (this->maneuver_log_unsupported_)
    return;
  this->tx_queue_.push(t4_build_inf(this->device_address_, this->hub_address_,
                                     DEV_CONTROLLER, REG_MANEUVER_LOG, RUN_GET));
}

void NiceBidiWiFi::detect_device_type_() {
  if (this->product_.find("WLA") != std::string::npos) {
    this->is_walky_ = true;
    ESP_LOGI(TAG, "Detected Walky — using 1-byte position values");
  }
  if (this->product_.find("ROB") != std::string::npos) {
    this->is_robus_ = true;
    ESP_LOGI(TAG, "Detected Robus — position polling disabled during movement");
  }
}

uint32_t NiceBidiWiFi::get_discovery_interval_() const {
  uint8_t idx = this->discovery_attempts_;
  if (idx >= T4_DISCOVERY_BACKOFF_COUNT) {
    idx = T4_DISCOVERY_BACKOFF_COUNT - 1;
  }
  return T4_DISCOVERY_BACKOFF[idx];
}

void NiceBidiWiFi::request_status_confirmation_() {
  ESP_LOGD(TAG, "Requesting status confirmation (I/O + BlueBus + status)");
  this->awaiting_confirmation_ = true;
  this->request_io_state_();
  this->request_bluebus_state_();
  this->request_maneuver_log_();
  this->request_status_refresh_();
}

void NiceBidiWiFi::request_continuation_(uint8_t device_type, uint8_t register_id, uint8_t next_offset) {
  ESP_LOGD(TAG, "Requesting continuation for dev=0x%02X reg=0x%02X at offset 0x%02X",
           device_type, register_id, next_offset);
  this->send_inf_cmd(device_type, register_id, RUN_GET, next_offset);
}

void NiceBidiWiFi::save_learned_timings_() {
  LearnedTimings data{};
  data.open_duration = this->last_open_duration_ms_;
  data.close_duration = this->last_close_duration_ms_;
  data.valid = (data.open_duration > 0 || data.close_duration > 0);
  if (this->timing_pref_.save(&data)) {
    ESP_LOGI(TAG, "Saved learned timings (open=%" PRIu32 "ms, close=%" PRIu32 "ms)",
             data.open_duration, data.close_duration);
  }
}

void NiceBidiWiFi::load_learned_timings_() {
  this->timing_pref_ = global_preferences->make_preference<LearnedTimings>(fnv1_hash("nice_bidiwifi_timing"));
  LearnedTimings data{};
  const bool auto_learn = (this->cover_ == nullptr || this->cover_->get_auto_learn_timing());
  if (auto_learn && this->timing_pref_.load(&data) && data.valid) {
    if (data.open_duration >= T4_MIN_LEARNED_DURATION && data.open_duration <= T4_MAX_LEARNED_DURATION) {
      this->last_open_duration_ms_ = data.open_duration;
    }
    if (data.close_duration >= T4_MIN_LEARNED_DURATION && data.close_duration <= T4_MAX_LEARNED_DURATION) {
      this->last_close_duration_ms_ = data.close_duration;
    }
    ESP_LOGI(TAG, "Loaded learned timings (open=%" PRIu32 "ms, close=%" PRIu32 "ms)",
             this->last_open_duration_ms_, this->last_close_duration_ms_);
  }
  this->apply_cover_timing_fallbacks_();
}

void NiceBidiWiFi::apply_cover_timing_fallbacks_() {
  if (this->cover_ == nullptr)
    return;
  uint32_t def_o = clamp_learned_duration_ms(this->cover_->get_default_open_duration_ms());
  uint32_t def_c = clamp_learned_duration_ms(this->cover_->get_default_close_duration_ms());
  if (!this->cover_->get_auto_learn_timing()) {
    this->last_open_duration_ms_ = def_o;
    this->last_close_duration_ms_ = def_c;
    return;
  }
  if (this->last_open_duration_ms_ == 0 && def_o != 0)
    this->last_open_duration_ms_ = def_o;
  if (this->last_close_duration_ms_ == 0 && def_c != 0)
    this->last_close_duration_ms_ = def_c;
}

uint32_t NiceBidiWiFi::effective_position_poll_ms_() const {
  if (this->cover_ == nullptr)
    return T4_POSITION_POLL_MS;
  uint32_t ms = this->cover_->get_position_poll_interval_ms();
  if (ms == 0)
    return T4_POSITION_POLL_MS;
  if (ms < 50)
    ms = 50;
  if (ms > 60000)
    ms = 60000;
  return ms;
}

uint32_t NiceBidiWiFi::get_effective_duration_ms_(bool opening) const {
  if (opening) {
    if (this->last_open_duration_ms_ > 0)
      return this->last_open_duration_ms_;
    if (this->cover_ != nullptr)
      return clamp_learned_duration_ms(this->cover_->get_default_open_duration_ms());
    return 20000;
  } else {
    if (this->last_close_duration_ms_ > 0)
      return this->last_close_duration_ms_;
    if (this->cover_ != nullptr)
      return clamp_learned_duration_ms(this->cover_->get_default_close_duration_ms());
    return 20000;
  }
}

void NiceBidiWiFi::confirm_position_from_io_(uint8_t limits_byte) {
  // Per BusT4 04/D1 byte 2: b0=M1 open, b1=M1 close, b2=M2 open, b3=M2 close
  bool m1_open = (limits_byte & 0x01) != 0;
  bool m1_close = (limits_byte & 0x02) != 0;
  bool m2_open = (limits_byte & 0x04) != 0;
  bool m2_close = (limits_byte & 0x08) != 0;

  bool leaf_changed = false;
  if (m1_open && !m1_close) {
    if (this->leaf_[0].state != LEAF_OPEN || !this->leaf_[0].known) {
      this->leaf_[0].state = LEAF_OPEN;
      this->leaf_[0].position = 1.0f;
      this->leaf_[0].moving = false;
      this->leaf_[0].known = true;
      leaf_changed = true;
    }
  } else if (m1_close && !m1_open) {
    if (this->leaf_[0].state != LEAF_CLOSED || !this->leaf_[0].known) {
      this->leaf_[0].state = LEAF_CLOSED;
      this->leaf_[0].position = 0.0f;
      this->leaf_[0].moving = false;
      this->leaf_[0].known = true;
      leaf_changed = true;
    }
  }

  if (m2_open && !m2_close) {
    if (this->leaf_[1].state != LEAF_OPEN || !this->leaf_[1].known) {
      this->leaf_[1].state = LEAF_OPEN;
      this->leaf_[1].position = 1.0f;
      this->leaf_[1].moving = false;
      this->leaf_[1].known = true;
      leaf_changed = true;
    }
  } else if (m2_close && !m2_open) {
    if (this->leaf_[1].state != LEAF_CLOSED || !this->leaf_[1].known) {
      this->leaf_[1].state = LEAF_CLOSED;
      this->leaf_[1].position = 0.0f;
      this->leaf_[1].moving = false;
      this->leaf_[1].known = true;
      leaf_changed = true;
    }
  }

  bool any_close = m1_close || m2_close;
  bool any_open = m1_open || m2_open;

  if (any_close && this->operation_state_ == STA_CLOSED) {
    this->estimated_position_ = 0.0f;
    this->has_position_ = true;
    if (this->encoder_valid_) {
      this->pos_current_ = this->pos_close_;
    }
    ESP_LOGD(TAG, "Position confirmed: CLOSED via limit switch");
    this->notify_state_change_();
  } else if (any_open && this->operation_state_ == STA_OPENED) {
    this->estimated_position_ = 1.0f;
    this->has_position_ = true;
    if (this->encoder_valid_) {
      uint16_t open_limit = this->pos_max_ != 0 ? this->pos_max_ : this->pos_open_;
      this->pos_current_ = open_limit;
    }
    ESP_LOGD(TAG, "Position confirmed: OPEN via limit switch");
    this->notify_state_change_();
  } else if (leaf_changed) {
    this->sync_overall_position_from_leaves_();
    this->notify_state_change_();
  }
  this->awaiting_confirmation_ = false;
}

void NiceBidiWiFi::update_leaves_on_transition_(uint8_t old_state, uint8_t new_state, uint32_t now_ms) {
  if (new_state == STA_OPENING || new_state == STA_CLOSING) {
    // Use recently issued command leaf mask (within 5s); otherwise assume both leaves (e.g. remote)
    if (this->pending_leaf_mask_ms_ != 0 && (now_ms - this->pending_leaf_mask_ms_) <= 5000) {
      this->active_leaf_mask_ = this->pending_leaf_mask_;
    } else {
      this->active_leaf_mask_ = 0x03;
    }
    LeafState moving_st = (new_state == STA_OPENING) ? LEAF_OPENING : LEAF_CLOSING;
    for (uint8_t i = 0; i < 2; i++) {
      if ((this->active_leaf_mask_ & (1U << i)) != 0) {
        this->leaf_[i].state = moving_st;
        this->leaf_[i].moving = true;
        this->leaf_[i].known = true;
        this->leaf_[i].move_start_ms = now_ms;
        this->leaf_[i].pos_at_move_start = this->leaf_[i].position;
      }
    }
    return;
  }

  // Movement ended or authoritative idle state received
  if (new_state == STA_OPENED) {
    bool single_leaf_move = (old_state == STA_OPENING) && (this->active_leaf_mask_ != 0x03);
    for (uint8_t i = 0; i < 2; i++) {
      if (!single_leaf_move || (this->active_leaf_mask_ & (1U << i)) != 0) {
        this->leaf_[i].state = LEAF_OPEN;
        this->leaf_[i].position = 1.0f;
        this->leaf_[i].moving = false;
        this->leaf_[i].known = true;
      }
    }
    this->active_leaf_mask_ = 0x03;
    return;
  }

  if (new_state == STA_CLOSED) {
    bool single_leaf_move = (old_state == STA_CLOSING) && (this->active_leaf_mask_ != 0x03) &&
                            this->is_leaf_close_active();
    for (uint8_t i = 0; i < 2; i++) {
      if (!single_leaf_move || (this->active_leaf_mask_ & (1U << i)) != 0) {
        this->leaf_[i].state = LEAF_CLOSED;
        this->leaf_[i].position = 0.0f;
        this->leaf_[i].moving = false;
        this->leaf_[i].known = true;
      }
    }
    this->active_leaf_mask_ = 0x03;
    return;
  }

  if (is_partial_open_state(new_state)) {
    // Pedestrian / partial open: Leaf 1 (Master) open, Leaf 2 (Slave) remains closed if not already open
    this->leaf_[0].state = LEAF_OPEN;
    this->leaf_[0].position = 1.0f;
    this->leaf_[0].moving = false;
    this->leaf_[0].known = true;
    if (!this->leaf_[1].known || this->leaf_[1].state == LEAF_CLOSING) {
      this->leaf_[1].state = LEAF_CLOSED;
      this->leaf_[1].position = 0.0f;
      this->leaf_[1].moving = false;
      this->leaf_[1].known = true;
    } else {
      this->leaf_[1].moving = false;
    }
    this->active_leaf_mask_ = 0x03;
    return;
  }

  if (new_state == STA_STOPPED && (old_state == STA_OPENING || old_state == STA_CLOSING)) {
    // Update positions of whichever leaves were moving, and snap if they reached an end stop
    // (on Nice boards, a completed single-leaf or partial maneuver often reports STA_STOPPED).
    this->update_leaves_time_estimate_(now_ms);
    bool was_opening = (old_state == STA_OPENING);
    bool single_leaf = (this->active_leaf_mask_ != 0x03);
    for (uint8_t i = 0; i < 2; i++) {
      if (!this->leaf_[i].moving)
        continue;
      this->leaf_[i].moving = false;
      if (was_opening && (this->leaf_[i].position >= 0.90f || (single_leaf && this->last_fault_code_ == FAULT_NONE && this->leaf_[i].position >= 0.70f))) {
        this->leaf_[i].state = LEAF_OPEN;
        this->leaf_[i].position = 1.0f;
      } else if (!was_opening && (this->leaf_[i].position <= 0.10f || (single_leaf && this->last_fault_code_ == FAULT_NONE && this->leaf_[i].position <= 0.30f))) {
        this->leaf_[i].state = LEAF_CLOSED;
        this->leaf_[i].position = 0.0f;
      } else {
        this->leaf_[i].state = LEAF_STOPPED;
      }
      this->leaf_[i].known = true;
    }
    this->active_leaf_mask_ = 0x03;
  }
}

void NiceBidiWiFi::update_leaves_time_estimate_(uint32_t now_ms) {
  for (uint8_t i = 0; i < 2; i++) {
    if (!this->leaf_[i].moving)
      continue;
    bool opening = (this->leaf_[i].state == LEAF_OPENING);
    uint32_t dur_ms = this->get_effective_duration_ms_(opening);
    if (dur_ms == 0)
      continue;
    float elapsed = static_cast<float>(now_ms - this->leaf_[i].move_start_ms);
    float delta = elapsed / static_cast<float>(dur_ms);
    if (delta > 1.0f)
      delta = 1.0f;
    float pos = opening ? (this->leaf_[i].pos_at_move_start + delta)
                        : (this->leaf_[i].pos_at_move_start - delta);
    if (pos < 0.0f) pos = 0.0f;
    if (pos > 1.0f) pos = 1.0f;
    this->leaf_[i].position = pos;
  }
}

void NiceBidiWiFi::sync_overall_position_from_leaves_() {
  if (this->leaf_[0].known && this->leaf_[1].known) {
    this->estimated_position_ = 0.5f * (this->leaf_[0].position + this->leaf_[1].position);
    this->has_position_ = true;
  } else if (this->leaf_[0].known) {
    this->estimated_position_ = this->leaf_[0].position;
    this->has_position_ = true;
  } else if (this->leaf_[1].known) {
    this->estimated_position_ = this->leaf_[1].position;
    this->has_position_ = true;
  }
}

void NiceBidiWiFi::publish_leaf_sensors_() {
  if (this->leaf_1_status_text_sensor_ != nullptr) {
    this->leaf_1_status_text_sensor_->publish_state(leaf_state_name(this->leaf_[0].state));
  }
  if (this->leaf_2_status_text_sensor_ != nullptr) {
    this->leaf_2_status_text_sensor_->publish_state(leaf_state_name(this->leaf_[1].state));
  }
  if (this->leaf_1_open_sensor_ != nullptr && this->leaf_[0].known) {
    this->leaf_1_open_sensor_->publish_state(this->leaf_[0].state != LEAF_CLOSED);
  }
  if (this->leaf_2_open_sensor_ != nullptr && this->leaf_[1].known) {
    this->leaf_2_open_sensor_->publish_state(this->leaf_[1].state != LEAF_CLOSED);
  }
  if (this->leaf_1_position_sensor_ != nullptr && this->leaf_[0].known) {
    this->leaf_1_position_sensor_->publish_state(this->leaf_[0].position * 100.0f);
  }
  if (this->leaf_2_position_sensor_ != nullptr && this->leaf_[1].known) {
    this->leaf_2_position_sensor_->publish_state(this->leaf_[1].position * 100.0f);
  }
}

void NiceBidiWiFi::handle_movement_transition_(uint8_t old_state, uint8_t new_state) {
  uint32_t now_ms = millis();
  uint8_t prev_leaf_mask = this->active_leaf_mask_;

  // Update per-leaf states first
  this->update_leaves_on_transition_(old_state, new_state, now_ms);

  // Track movement start
  if ((new_state == STA_OPENING || new_state == STA_CLOSING) &&
      old_state != STA_OPENING && old_state != STA_CLOSING) {
    this->movement_start_time_ = now_ms;
    this->position_at_movement_start_ = this->get_position_percent();
    this->last_time_estimate_publish_ms_ = 0;  // publish immediately on first tick
  }

  // Snap overall estimated position on authoritative endpoint states
  if (new_state == STA_OPENED) {
    this->estimated_position_ = 1.0f;
    this->has_position_ = true;
    if (this->encoder_valid_) {
      uint16_t eff_open, eff_close;
      this->get_effective_pos_limits_(&eff_open, &eff_close);
      this->pos_current_ = eff_open;
    }
  } else if (new_state == STA_CLOSED) {
    if (!this->is_leaf_close_active()) {
      this->estimated_position_ = 0.0f;
      this->has_position_ = true;
      if (this->encoder_valid_) {
        this->pos_current_ = this->pos_close_;
      }
    } else {
      this->sync_overall_position_from_leaves_();
    }
  } else if (is_partial_open_state(new_state) || new_state == STA_STOPPED) {
    this->sync_overall_position_from_leaves_();
  }

  // Learn full-gate duration when a full two-leaf movement completes
  if ((old_state == STA_OPENING || old_state == STA_CLOSING) &&
      new_state != STA_OPENING && new_state != STA_CLOSING &&
      this->movement_start_time_ > 0) {
    uint32_t duration = now_ms - this->movement_start_time_;
    bool full_move = !this->is_leaf_close_active() && (prev_leaf_mask == 0x03);

    if (full_move && (this->cover_ == nullptr || this->cover_->get_auto_learn_timing()) &&
        duration >= T4_MIN_LEARNED_DURATION && duration <= T4_MAX_LEARNED_DURATION) {
      if (old_state == STA_OPENING && new_state == STA_OPENED) {
        if (this->last_open_duration_ms_ == 0 ||
            std::abs(static_cast<float>(duration) - static_cast<float>(this->last_open_duration_ms_)) /
                static_cast<float>(this->last_open_duration_ms_) <= T4_LEARNING_DEVIATION) {
          this->last_open_duration_ms_ = duration;
          ESP_LOGI(TAG, "Learned open duration: %" PRIu32 " ms", duration);
          this->save_learned_timings_();
        }
      } else if (old_state == STA_CLOSING && new_state == STA_CLOSED) {
        if (this->last_close_duration_ms_ == 0 ||
            std::abs(static_cast<float>(duration) - static_cast<float>(this->last_close_duration_ms_)) /
                static_cast<float>(this->last_close_duration_ms_) <= T4_LEARNING_DEVIATION) {
          this->last_close_duration_ms_ = duration;
          ESP_LOGI(TAG, "Learned close duration: %" PRIu32 " ms", duration);
          this->save_learned_timings_();
        }
      }
    }
    this->movement_start_time_ = 0;
  }

  // Status confirmation when movement stops unexpectedly
  if (new_state == STA_STOPPED && (old_state == STA_OPENING || old_state == STA_CLOSING)) {
    ESP_LOGD(TAG, "Stop during movement — requesting confirmation");
    this->movement_start_time_ = 0;
    this->request_status_confirmation_();
  }

  // Query limit switches and maneuver log when movement ends
  if (new_state == STA_OPENED || new_state == STA_CLOSED ||
      new_state == STA_STOPPED || is_partial_open_state(new_state)) {
    this->request_io_state_();
    this->request_maneuver_log_();
  }
}

void NiceBidiWiFi::get_effective_pos_limits_(uint16_t *out_open, uint16_t *out_close) const {
  // Position % uses REG_POS_MAX (0x18) for the open endpoint; REG_MAX_OPN (0x12) is partial-open reference.
  uint16_t open_limit = this->pos_max_ != 0 ? this->pos_max_ : this->pos_open_;
  if (open_limit != this->pos_close_) {
    *out_open = open_limit;
    *out_close = this->pos_close_;
  } else {
    *out_open = 2048;
    *out_close = 0;
  }
}

void NiceBidiWiFi::estimate_time_based_position_() {
  uint32_t now = millis();
  bool opening = (this->operation_state_ == STA_OPENING);
  uint32_t duration_ms = this->get_effective_duration_ms_(opening);

  // Update moving leaves first
  this->update_leaves_time_estimate_(now);

  if (this->leaf_[0].known && this->leaf_[1].known) {
    this->estimated_position_ = 0.5f * (this->leaf_[0].position + this->leaf_[1].position);
    this->has_position_ = true;
  } else if (duration_ms > 0 && this->movement_start_time_ != 0) {
    float elapsed = static_cast<float>(now - this->movement_start_time_);
    float progress = elapsed / static_cast<float>(duration_ms);
    if (progress > 1.0f) progress = 1.0f;

    float est = opening
                    ? (this->position_at_movement_start_ + progress * (1.0f - this->position_at_movement_start_))
                    : (this->position_at_movement_start_ - progress * this->position_at_movement_start_);
    if (est < 0.0f) est = 0.0f;
    if (est > 1.0f) est = 1.0f;
    this->estimated_position_ = est;
    this->has_position_ = true;
  }

  this->notify_state_change_();
}

// --- Packet Parsing ---

uint32_t NiceBidiWiFi::read_big_endian_uint_(const std::vector<uint8_t> &buf, size_t offset, size_t len) {
  if (len == 0 || offset >= buf.size())
    return 0;
  size_t avail = std::min(len, buf.size() - offset);
  if (avail >= 4) {
    return (uint32_t{buf[offset]} << 24) | (uint32_t{buf[offset + 1]} << 16) |
           (uint32_t{buf[offset + 2]} << 8) | buf[offset + 3];
  } else if (avail == 3) {
    return (uint32_t{buf[offset]} << 16) | (uint32_t{buf[offset + 1]} << 8) | buf[offset + 2];
  } else if (avail == 2) {
    return (uint32_t{buf[offset]} << 8) | buf[offset + 1];
  }
  return buf[offset];
}

void NiceBidiWiFi::notify_switch_register_(uint8_t register_id, bool value) {
  for (auto *sw : this->switches_) {
    if (sw->get_register_id() == register_id) {
      sw->publish_value(value);
    }
  }
}

void NiceBidiWiFi::publish_fault_state_(uint8_t fault_code, uint8_t adv_diag) {
  this->last_fault_code_ = fault_code;
  this->last_adv_diag_ = adv_diag;

  bool obstacle = t4_is_obstacle_fault(fault_code) || t4_is_obstacle_adv_diag(adv_diag);

  if (this->last_stop_reason_text_sensor_ != nullptr) {
    const char *reason = t4_fault_code_name(fault_code);
    if (fault_code == FAULT_NONE) {
      if (t4_is_obstacle_adv_diag(adv_diag)) {
        reason = "Obstacle detected";
      } else if (t4_is_photo_adv_diag(adv_diag)) {
        reason = "Photocell intervention";
      }
    }
    this->last_stop_reason_text_sensor_->publish_state(reason);
  }

  if (this->obstacle_sensor_ != nullptr) {
    this->obstacle_sensor_->publish_state(obstacle);
  }

  if (this->is_leaf_close_active()) {
    if (fault_code != FAULT_NONE) {
      this->cancel_leaf_close_sequence(t4_fault_code_name(fault_code));
    } else if (t4_is_photo_adv_diag(adv_diag)) {
      this->cancel_leaf_close_sequence("photocell active (diagnostic)");
    } else if (obstacle) {
      this->cancel_leaf_close_sequence("obstacle detected");
    }
  }
}

void NiceBidiWiFi::parse_bluebus_diag_(const std::vector<uint8_t> &payload) {
  // Per BusT4 spec §8.3: 04/D0 is 27 bytes of BlueBus device status.
  // Byte 2: installed photos (bits 0-6), Byte 11: photo support mask (bits 0-6),
  // Byte 19: photo beam clear (bits 0-6, 1 = clear, 0 = interrupted).
  ESP_LOGD(TAG, "BlueBus diag (04/D0): %u bytes", unsigned(payload.size()));
  if (payload.size() >= 20) {
    uint8_t installed = payload[2] & 0x7F;
    uint8_t support = payload[11] & 0x7F;
    uint8_t beam_clear = payload[19] & 0x7F;
    uint8_t valid_photos = installed & support;

    bool interrupted = false;
    if (valid_photos != 0) {
      interrupted = (valid_photos & static_cast<uint8_t>(~beam_clear)) != 0;
    } else if (installed != 0) {
      // Fallback if board leaves support mask 0 while reporting installed & beam_clear
      interrupted = (installed & static_cast<uint8_t>(~beam_clear)) != 0;
    }

    ESP_LOGV(TAG, "BlueBus photos: installed=0x%02X support=0x%02X clear=0x%02X -> interrupted=%s",
             installed, support, beam_clear, interrupted ? "YES" : "NO");

    this->photocell_active_ = interrupted;
    if (this->photocell_sensor_ != nullptr) {
      this->photocell_sensor_->publish_state(interrupted);
    }
    if (interrupted && this->is_leaf_close_active()) {
      this->cancel_leaf_close_sequence("photocell interrupted");
    }
  }
}

void NiceBidiWiFi::parse_io_diag_(const std::vector<uint8_t> &payload) {
  // Per BusT4 spec §8.4: 04/D1 is 14-16 bytes of live I/O bitmap:
  //   Byte 0: b0 halt (set=OK), b1 input 1, b2 input 2, b3 input 3, b4 loop 1, b5 loop 2
  //   Byte 2: b0 M1 open limit, b1 M1 close limit, b2 M2 open limit, b3 M2 close limit
  //   Byte 4: outputs (b0 M1, b1 M2, ...)
  //   Byte 14: inputs 4-6
  ESP_LOGV(TAG, "Diagnostic I/O (04/D1): %u bytes", unsigned(payload.size()));
  if (payload.empty())
    return;

  // Byte 0: live logical inputs 1..3
  uint8_t in_byte = payload[0];
  if (this->input_1_sensor_ != nullptr)
    this->input_1_sensor_->publish_state((in_byte & 0x02) != 0);
  if (this->input_2_sensor_ != nullptr)
    this->input_2_sensor_->publish_state((in_byte & 0x04) != 0);
  if (this->input_3_sensor_ != nullptr)
    this->input_3_sensor_->publish_state((in_byte & 0x08) != 0);

  // Byte 14: live logical input 4 (if present on controller)
  if (payload.size() >= 15 && this->input_4_sensor_ != nullptr) {
    this->input_4_sensor_->publish_state((payload[14] & 0x01) != 0);
  }

  // Byte 2: M1 & M2 open/close limit switches (when >=3 bytes; fallback byte 0 only for 1-byte boards)
  if (payload.size() >= 3) {
    uint8_t lim = payload[2];
    bool m1_open = (lim & 0x01) != 0;
    bool m1_close = (lim & 0x02) != 0;
    bool m2_open = (lim & 0x04) != 0;
    bool m2_close = (lim & 0x08) != 0;

    if (this->limit_open_m1_sensor_ != nullptr)
      this->limit_open_m1_sensor_->publish_state(m1_open);
    if (this->limit_close_m1_sensor_ != nullptr)
      this->limit_close_m1_sensor_->publish_state(m1_close);
    if (this->limit_open_m2_sensor_ != nullptr)
      this->limit_open_m2_sensor_->publish_state(m2_open);
    if (this->limit_close_m2_sensor_ != nullptr)
      this->limit_close_m2_sensor_->publish_state(m2_close);

    if (this->limit_open_sensor_ != nullptr)
      this->limit_open_sensor_->publish_state(m1_open || m2_open);
    if (this->limit_close_sensor_ != nullptr)
      this->limit_close_sensor_->publish_state(m1_close || m2_close);

    this->confirm_position_from_io_(lim);
  }
}

void NiceBidiWiFi::parse_packet_(const T4RxPacket &packet) {
  const auto &d = packet.data;

  // Minimum packet size check
  if (d.size() < 10) {
    return;
  }

  // Packet layout:
  //   d[0] = start_code (0x55)
  //   d[1] = body_size
  //   d[2] = to_row, d[3] = to_addr
  //   d[4] = from_row, d[5] = from_addr
  //   d[6] = msg_type, d[7] = msg_size
  //   d[8] = crc1
  //   d[9..] = message body
  //   d[size-2] = crc2, d[size-1] = body_size

  // Filter TX echoes — ignore packets originating from our own hub address
  if (d[4] == this->hub_address_.row && d[5] == this->hub_address_.address) {
    return;
  }

  uint8_t body_size = d[1];
  uint8_t msg_type = d[6];

  if (msg_type == MSG_INF) {
    // DMP response header: d[9]=dev, d[10]=reg, d[11]=run, d[12]=next_offset(end), d[13]=status
    if (d.size() < 16) {
      return;
    }

    uint8_t device_type = d[9];
    uint8_t register_id = d[10];
    uint8_t response_type = d[11];
    uint8_t next_offset = d[12];
    uint8_t dmp_status = d[13];

    // Check DMP status byte (0x00 = OK; 0xF0..0xFE = error)
    if ((response_type == 0x19 || response_type == 0x18 || response_type == 0x29 || response_type == 0x09) &&
        dmp_status != DMP_OK) {
      if (this->pending_device_type_ == device_type && this->pending_register_ == register_id) {
        this->pending_payload_.clear();
        this->pending_register_ = 0;
        this->pending_device_type_ = 0;
      }

      if (response_type == 0x29 && dmp_status == DMP_NO_SET) {
        ESP_LOGW(TAG, "SET refused (0xF2) for dev=0x%02X reg=0x%02X (%s) — reading back actual value",
                 device_type, register_id, t4_register_name(register_id));
        this->send_inf_cmd(device_type, register_id, RUN_GET);
        return;
      }

      if (dmp_status == DMP_UNSUPPORTED || dmp_status == DMP_NO_GET) {
        if (register_id == REG_TOTAL_COUNT) {
          this->maneuver_total_count_unsupported_ = true;
          ESP_LOGI(TAG, "Register 0xB3 (Total Count) not supported — trying 0xD4");
        } else if (register_id == REG_NUM_MOVEMENTS) {
          this->maneuver_num_movements_unsupported_ = true;
          ESP_LOGI(TAG, "Register 0xD4 (Number of Movements) not supported — use Maintenance Counter (0xB2)");
        } else if (register_id == REG_DIAG_BB) {
          this->bluebus_unsupported_ = true;
          ESP_LOGD(TAG, "Register 0xD0 (BlueBus Devices) not supported — stopping polls");
        } else if (register_id == REG_DIAG_IO) {
          this->diag_io_unsupported_ = true;
          ESP_LOGD(TAG, "Register 0xD1 (Diagnostics I/O) not supported — stopping polls");
        } else if (register_id == REG_MANEUVER_LOG) {
          this->maneuver_log_unsupported_ = true;
          ESP_LOGD(TAG, "Register 0xDA (Maneuver Log) not supported — using 04/01 fault byte");
        } else if (register_id == REG_PH_CLS_MODE) {
          ESP_LOGD(TAG, "Register 0x86 (Photo Close Mode) not supported on this controller");
        } else {
          ESP_LOGW(TAG, "DMP error: dev=0x%02X reg=0x%02X (%s) status=0x%02X (%s)",
                   device_type, register_id, t4_register_name(register_id),
                   dmp_status, t4_dmp_status_name(dmp_status));
        }
      } else {
        ESP_LOGW(TAG, "DMP error: dev=0x%02X reg=0x%02X (%s) status=0x%02X (%s)",
                 device_type, register_id, t4_register_name(register_id),
                 dmp_status, t4_dmp_status_name(dmp_status));
      }
      return;
    }

    if (response_type == 0x19 || response_type == 0x18) {
      this->parse_evt_packet_(d);
      if (response_type == 0x18 && next_offset != 0x00 && this->pending_payload_.size() < 256) {
        this->request_continuation_(device_type, register_id, next_offset);
      }
    } else if (response_type == 0x29) {
      ESP_LOGD(TAG, "SET acknowledged for dev=0x%02X reg=0x%02X (%s)",
               device_type, register_id, t4_register_name(register_id));
    } else if (body_size > 0x0D) {
      this->parse_rsp_packet_(d);
    }
  } else if (msg_type == MSG_CMD) {
    // DEP command / event packet
    if (d.size() >= 12) {
      uint8_t cmd_menu = d[9];
      if (cmd_menu == DEV_CONTROLLER || cmd_menu == MENU_CUR_MAN) {
        this->parse_cmd_status_(d);
      }
    }
  }

  // OXI packet sniffing — detect remote control commands on the bus
  if (d.size() >= 14 && d[9] == DEV_RADIO) {
    this->parse_oxi_packet_(d);
  }
}

void NiceBidiWiFi::parse_evt_packet_(const std::vector<uint8_t> &d) {
  if (d.size() < 16) {
    return;
  }

  uint8_t device_type = d[9];
  uint8_t register_id = d[10];
  uint8_t response_type = d[11];

  // Actual payload bytes in this frame: d[14 .. d.size()-3] (excludes crc2 and trailing size)
  size_t chunk_len = (d.size() > 16) ? (d.size() - 16) : 0;

  // Handle multi-page DMP responses (0x18 = more pages, 0x19 = final page)
  std::vector<uint8_t> payload;
  bool continuing = (this->pending_device_type_ == device_type &&
                     this->pending_register_ == register_id &&
                     !this->pending_payload_.empty());

  if (response_type == 0x18) {
    if (!continuing) {
      this->pending_payload_.clear();
      this->pending_device_type_ = device_type;
      this->pending_register_ = register_id;
    }
    if (chunk_len > 0) {
      this->pending_payload_.insert(this->pending_payload_.end(),
                                    d.begin() + 14, d.begin() + 14 + chunk_len);
    }
    return;  // Wait for final 0x19 page before dispatching complete payload
  }

  if (continuing) {
    if (chunk_len > 0) {
      this->pending_payload_.insert(this->pending_payload_.end(),
                                    d.begin() + 14, d.begin() + 14 + chunk_len);
    }
    payload = std::move(this->pending_payload_);
    this->pending_payload_.clear();
    this->pending_register_ = 0;
    this->pending_device_type_ = 0;
  } else if (chunk_len > 0) {
    payload.assign(d.begin() + 14, d.begin() + 14 + chunk_len);
  }

  // Helper to build a trimmed ASCII string for DEV_ALL info registers
  auto to_ascii_string = [](const std::vector<uint8_t> &buf) -> std::string {
    size_t len = buf.size();
    while (len > 0 && buf[len - 1] == 0x00) {
      len--;
    }
    return std::string(reinterpret_cast<const char *>(buf.data()), len);
  };

  if (device_type == DEV_CONTROLLER) {
    switch (register_id) {
      case REG_TYPE_M:
        if (!payload.empty()) {
          this->motor_type_ = payload[0];
          ESP_LOGI(TAG, "Motor type: %s (0x%02X)", t4_motor_type_name(this->motor_type_), this->motor_type_);
        }
        break;

      case REG_STATUS:
        if (!payload.empty()) {
          uint8_t old_state = this->operation_state_;
          uint8_t new_state = payload[0];
          this->operation_state_ = new_state;

          // Parse fault code (byte 2) and advanced diagnostic (byte 3) when present
          if (payload.size() >= 3) {
            uint8_t fault_code = payload[2];
            uint8_t adv_diag = payload.size() >= 4 ? payload[3] : 0;
            this->publish_fault_state_(fault_code, adv_diag);
          }

          if (old_state != this->operation_state_) {
            ESP_LOGI(TAG, "Status: %s (0x%02X)", t4_auto_status_name(this->operation_state_), this->operation_state_);
            this->handle_movement_transition_(old_state, this->operation_state_);
            this->notify_state_change_();
          }
        }
        break;

      case REG_MANEUVER_LOG:
        if (!payload.empty()) {
          ESP_LOGD(TAG, "Maneuver log (04/DA): latest fault=%u (%s)",
                   payload[0], t4_fault_code_name(payload[0]));
          this->publish_fault_state_(payload[0], this->last_adv_diag_);
        }
        break;

      case REG_STANDBY_ACT:
        if (!payload.empty()) {
          this->standby_ = (payload[0] != 0);
          ESP_LOGI(TAG, "Standby: %s", this->standby_ ? "ON" : "OFF");
          this->notify_switch_register_(REG_STANDBY_ACT, this->standby_);
          this->notify_state_change_();
        }
        break;

      case REG_BLINK_ON:
        if (!payload.empty()) {
          this->preflash_ = (payload[0] != 0);
          ESP_LOGI(TAG, "Pre-flash: %s", this->preflash_ ? "ON" : "OFF");
          this->notify_switch_register_(REG_BLINK_ON, this->preflash_);
          this->notify_state_change_();
        }
        break;

      case REG_MAX_OPN:
      case REG_POS_MAX:
      case REG_POS_MIN:
      case REG_CUR_POS: {
        // Position registers: extract value based on response format
        // payload.size()==1: 1-byte position (Walky)
        // payload.size()==2: 2-byte big-endian position
        // payload.size()==3: [prefix][position][fine] (MC800 format)
        uint16_t pos_val = 0;
        bool valid = false;
        if (payload.size() == 1) {
          pos_val = payload[0];
          valid = true;
        } else if (payload.size() == 3) {
          pos_val = payload[1];
          valid = true;
        } else if (payload.size() >= 2) {
          pos_val = static_cast<uint16_t>((payload[0] << 8) | payload[1]);
          valid = true;
        }
        if (valid) {
          switch (register_id) {
            case REG_MAX_OPN:
              this->pos_open_ = pos_val;
              ESP_LOGI(TAG, "Position open: %u (len=%u)", this->pos_open_, unsigned(payload.size()));
              break;
            case REG_POS_MAX:
              this->pos_max_ = pos_val;
              if (pos_val > this->pos_close_) {
                this->encoder_valid_ = true;
              }
              ESP_LOGI(TAG, "Position max: %u (len=%u, encoder_valid=%s)",
                       this->pos_max_, unsigned(payload.size()), this->encoder_valid_ ? "YES" : "NO");
              break;
            case REG_POS_MIN:
              this->pos_close_ = pos_val;
              if (this->pos_max_ > this->pos_close_) {
                this->encoder_valid_ = true;
              }
              ESP_LOGI(TAG, "Position close (min): %u (len=%u)", this->pos_close_, unsigned(payload.size()));
              break;
            case REG_CUR_POS:
              this->update_position_(pos_val);
              break;
          }
        }
        break;
      }

      case REG_AUTOCLS:
        if (!payload.empty()) {
          this->auto_close_ = (payload[0] != 0);
          ESP_LOGI(TAG, "Auto close: %s", this->auto_close_ ? "ON" : "OFF");
          this->notify_switch_register_(REG_AUTOCLS, this->auto_close_);
          this->notify_state_change_();
        }
        break;

      case REG_PH_CLS_ON:
        if (!payload.empty()) {
          this->photo_close_ = (payload[0] != 0);
          ESP_LOGI(TAG, "Photo close: %s", this->photo_close_ ? "ON" : "OFF");
          this->notify_switch_register_(REG_PH_CLS_ON, this->photo_close_);
          this->notify_state_change_();
        }
        break;

      case REG_ALW_CLS_ON:
        if (!payload.empty()) {
          this->always_close_ = (payload[0] != 0);
          ESP_LOGI(TAG, "Always close: %s", this->always_close_ ? "ON" : "OFF");
          this->notify_switch_register_(REG_ALW_CLS_ON, this->always_close_);
          this->notify_state_change_();
        }
        break;

      case REG_TOTAL_COUNT:
      case REG_NUM_MOVEMENTS:
        this->update_maneuver_count_from_bytes_(payload.size(), 0, payload);
        break;

      case REG_MAINT_COUNT:
        if (!payload.empty()) {
          this->maintenance_count_ = read_big_endian_uint_(payload, 0, payload.size());
          ESP_LOGI(TAG, "Maintenance count: %" PRIu32 " (%u bytes)",
                   this->maintenance_count_, unsigned(payload.size()));
          if (this->maintenance_count_sensor_ != nullptr)
            this->maintenance_count_sensor_->publish_state(static_cast<float>(this->maintenance_count_));
        }
        break;

      case REG_MAINT_THRESHOLD:
        if (this->maintenance_threshold_sensor_ != nullptr && !payload.empty()) {
          uint32_t thr = read_big_endian_uint_(payload, 0, payload.size());
          ESP_LOGI(TAG, "Maintenance threshold: %" PRIu32 " (%u bytes)", thr, unsigned(payload.size()));
          this->maintenance_threshold_sensor_->publish_state(static_cast<float>(thr));
        }
        break;

      case REG_DIAG_PAR:
        if (this->diag_par_text_sensor_ != nullptr && !payload.empty()) {
          size_t n = std::min<size_t>(payload.size(), 128);
#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 1, 0)
          char hex_buf[3 * 128];
          this->diag_par_text_sensor_->publish_state(
              format_hex_pretty_to(hex_buf, sizeof(hex_buf), payload.data(), n));
#else
          std::vector<uint8_t> sub(payload.begin(), payload.begin() + n);
          this->diag_par_text_sensor_->publish_state(format_hex_pretty(sub));
#endif
        }
        break;

      case REG_DIAG_IO:
        this->parse_io_diag_(payload);
        break;

      case REG_DIAG_BB:
        this->parse_bluebus_diag_(payload);
        break;

      case REG_KEY_LOCK:
        if (!payload.empty()) {
          this->lock_state_ = (payload[0] != 0);
          ESP_LOGI(TAG, "Key lock: %s", this->lock_state_ ? "LOCKED" : "UNLOCKED");
          if (this->locked_sensor_ != nullptr)
            this->locked_sensor_->publish_state(this->lock_state_);
          this->notify_switch_register_(REG_KEY_LOCK, this->lock_state_);
          this->notify_state_change_();
        }
        break;

      case REG_OP_BLOCK:
        if (!payload.empty()) {
          ESP_LOGI(TAG, "Operator block: %s", (payload[0] != 0) ? "BLOCKED" : "FREE");
        }
        break;

      default:
        ESP_LOGD(TAG, "Register 0x%02X (%s): %u bytes",
                 register_id, t4_register_name(register_id), unsigned(payload.size()));
        if (!payload.empty()) {
          uint32_t val = read_big_endian_uint_(payload, 0, payload.size());
          for (auto *num : this->numbers_) {
            if (num->is_register_backed() && num->get_register_id() == register_id) {
              num->publish_value(static_cast<float>(val));
            }
          }
        }
        break;
    }
  } else if (device_type == DEV_ALL) {
    std::string str_data = to_ascii_string(payload);
    switch (register_id) {
      case REG_WHO: {
        // WHO response: discover device addresses
        // d[4],d[5] = from address (the device responding)
        if (d.size() >= 6 && !payload.empty()) {
          uint8_t from_row = d[4];
          uint8_t from_addr = d[5];
          uint8_t dev_type = payload[0];
          ESP_LOGD(TAG, "WHO response from 0x%02X%02X: type=0x%02X", from_row, from_addr, dev_type);
          if (dev_type == DEV_CONTROLLER) {
            this->device_address_ = {from_row, from_addr};
            this->device_found_ = true;
            this->discovery_attempts_ = 0;
            ESP_LOGI(TAG, "Discovered controller at 0x%02X%02X", from_row, from_addr);
          } else if (dev_type == DEV_RADIO) {
            this->oxi_address_ = {from_row, from_addr};
            ESP_LOGI(TAG, "Discovered receiver (OXI) at 0x%02X%02X", from_row, from_addr);
            this->init_device_(from_row, from_addr, DEV_RADIO);
          }
        }
        break;
      }

      case REG_MANUFACTURER:
        if (!str_data.empty()) {
          uint8_t from_row = d[4];
          uint8_t from_addr = d[5];
          if (this->device_address_.row == from_row && this->device_address_.address == from_addr) {
            this->manufacturer_ = str_data;
            ESP_LOGI(TAG, "Manufacturer: %s", this->manufacturer_.c_str());
            if (this->manufacturer_text_sensor_ != nullptr)
              this->manufacturer_text_sensor_->publish_state(this->manufacturer_);
          } else {
            this->oxi_manufacturer_ = str_data;
            ESP_LOGI(TAG, "OXI Manufacturer: %s", this->oxi_manufacturer_.c_str());
          }
        }
        break;

      case REG_PRODUCT:
        if (!str_data.empty()) {
          uint8_t from_row = d[4];
          uint8_t from_addr = d[5];
          if (this->device_address_.row == from_row && this->device_address_.address == from_addr) {
            this->product_ = str_data;
            ESP_LOGI(TAG, "Product: %s", this->product_.c_str());
            if (this->product_text_sensor_ != nullptr)
              this->product_text_sensor_->publish_state(this->product_);
            this->detect_device_type_();
          } else {
            this->oxi_product_ = str_data;
            ESP_LOGI(TAG, "OXI Product: %s", this->oxi_product_.c_str());
          }
        }
        break;

      case REG_HARDWARE:
        if (!str_data.empty()) {
          uint8_t from_row = d[4];
          uint8_t from_addr = d[5];
          if (this->device_address_.row == from_row && this->device_address_.address == from_addr) {
            this->hardware_ver_ = str_data;
            ESP_LOGI(TAG, "Hardware: %s", this->hardware_ver_.c_str());
            if (this->hardware_version_text_sensor_ != nullptr)
              this->hardware_version_text_sensor_->publish_state(this->hardware_ver_);
          } else {
            this->oxi_hardware_ver_ = str_data;
            ESP_LOGI(TAG, "OXI Hardware: %s", this->oxi_hardware_ver_.c_str());
          }
        }
        break;

      case REG_FIRMWARE:
        if (!str_data.empty()) {
          uint8_t from_row = d[4];
          uint8_t from_addr = d[5];
          if (this->device_address_.row == from_row && this->device_address_.address == from_addr) {
            this->firmware_ver_ = str_data;
            ESP_LOGI(TAG, "Firmware: %s", this->firmware_ver_.c_str());
            if (this->firmware_version_text_sensor_ != nullptr)
              this->firmware_version_text_sensor_->publish_state(this->firmware_ver_);
          } else {
            this->oxi_firmware_ver_ = str_data;
            ESP_LOGI(TAG, "OXI Firmware: %s", this->oxi_firmware_ver_.c_str());
          }
        }
        break;

      case REG_DESCRIPTION:
        if (!str_data.empty()) {
          uint8_t from_row = d[4];
          uint8_t from_addr = d[5];
          if (this->device_address_.row == from_row && this->device_address_.address == from_addr) {
            this->description_ = str_data;
            ESP_LOGI(TAG, "Description: %s", this->description_.c_str());
          } else {
            this->oxi_description_ = str_data;
            ESP_LOGI(TAG, "OXI Description: %s", this->oxi_description_.c_str());
          }
        }
        break;

      default:
        ESP_LOGD(TAG, "DEV_ALL register 0x%02X: %u bytes", register_id, unsigned(payload.size()));
        break;
    }
  }
}

void NiceBidiWiFi::parse_rsp_packet_(const std::vector<uint8_t> &d) {
  if (d.size() < 12) {
    return;
  }

  uint8_t cmd_menu = d[9];
  if (cmd_menu != DEV_CONTROLLER) {
    return;
  }

  uint8_t sub_cmd = d[10];
  uint8_t status_byte = d[11];

  if (sub_cmd == MENU_RUN) {
    if (status_byte >= 0x80) {
      ESP_LOGD(TAG, "Command ACK received (0x%02X)", status_byte);
    } else {
      uint8_t old_state = this->operation_state_;
      switch (status_byte) {
        case STA_OPENING:
        case STA_CLOSING:
        case STA_OPENED:
        case STA_CLOSED:
        case STA_STOPPED:
        case STA_PREFLASH:
        case STA_PAUSE:
        case STA_PART_OPENED:
        case STA_PART_OPENED_2:
        case STA_PART_OPENED_3:
          this->operation_state_ = status_byte;
          ESP_LOGI(TAG, "RSP status: %s", t4_auto_status_name(status_byte));
          break;
        default:
          ESP_LOGD(TAG, "RSP status byte: 0x%02X", status_byte);
          break;
      }
      if (old_state != this->operation_state_) {
        this->handle_movement_transition_(old_state, this->operation_state_);
        this->notify_state_change_();
      }
    }
  } else if (sub_cmd == MENU_STA) {
    uint8_t old_state = this->operation_state_;

    // Road 400 compatibility: 0x83=opening, 0x84=closing
    if (status_byte == 0x83) {
      this->operation_state_ = STA_OPENING;
    } else if (status_byte == 0x84) {
      this->operation_state_ = STA_CLOSING;
    } else {
      switch (status_byte) {
        case STA_OPENING:
        case STA_CLOSING:
        case STA_OPENED:
        case STA_CLOSED:
        case STA_STOPPED:
        case STA_PREFLASH:
        case STA_PAUSE:
        case STA_PART_OPENED:
        case STA_PART_OPENED_2:
        case STA_PART_OPENED_3:
          this->operation_state_ = status_byte;
          break;
        default:
          break;
      }
    }

    // Position in bytes 12-13
    if (d.size() > 13) {
      uint16_t raw_pos = static_cast<uint16_t>((d[12] << 8) | d[13]);
      this->update_position_(raw_pos);
    }

    if (old_state != this->operation_state_) {
      ESP_LOGI(TAG, "Movement: %s", t4_auto_status_name(this->operation_state_));
      this->handle_movement_transition_(old_state, this->operation_state_);
      this->notify_state_change_();
    }
  }
}

void NiceBidiWiFi::parse_cmd_status_(const std::vector<uint8_t> &d) {
  if (d.size() < 12) {
    return;
  }

  // Per BusT4 DEP spec §3.4: State event is [0x04, 0x02, <state>, <cause>, 0x00, 0x00, <flash>, 0x00]
  // Ignore non-state DEP frames (e.g. 0x04 0x82 commands or 0x04 0x40 movement events)
  if (d[9] == DEV_CONTROLLER && d[10] != MENU_CUR_MAN) {
    return;
  }

  uint8_t status_byte = d[11];
  uint8_t old_state = this->operation_state_;

  switch (status_byte) {
    case STA_OPENING:
    case STA_CLOSING:
    case STA_OPENED:
    case STA_CLOSED:
    case STA_STOPPED:
    case STA_PREFLASH:
    case STA_PAUSE:
    case STA_PART_OPENED:
    case STA_PART_OPENED_2:
    case STA_PART_OPENED_3:
      this->operation_state_ = status_byte;
      ESP_LOGI(TAG, "DEP state event: %s (0x%02X)", t4_auto_status_name(status_byte), status_byte);
      break;
    default:
      ESP_LOGD(TAG, "DEP state event byte: 0x%02X", status_byte);
      break;
  }

  // Optional flash fault byte in 8-byte state events (d[15])
  if (d.size() >= 18 && d[9] == DEV_CONTROLLER && d[10] == MENU_CUR_MAN) {
    uint8_t flash_fault = d[15];
    if (flash_fault != FAULT_NONE) {
      ESP_LOGW(TAG, "DEP state event fault: %u (%s)", flash_fault, t4_fault_code_name(flash_fault));
      this->publish_fault_state_(flash_fault, this->last_adv_diag_);
    }
  }

  if (old_state != this->operation_state_) {
    this->handle_movement_transition_(old_state, this->operation_state_);
    this->notify_state_change_();
  }
}

// --- OXI (Remote Control) Sniffing ---

void NiceBidiWiFi::parse_oxi_packet_(const std::vector<uint8_t> &d) {
  if (d.size() < 15) {
    return;
  }

  uint8_t command = d[10];
  uint8_t subcommand = d[11];
  uint8_t sequence = d[12];

  if (command == OXI_REMOTE_LIST && subcommand == 0x01 && sequence == 0x0A && d.size() >= 23) {
    uint32_t remote_serial = (uint32_t{d[19]} << 24) | (uint32_t{d[18]} << 16) | (uint32_t{d[17]} << 8) | d[16];
    uint8_t remote_button = d[19] >> 4;
    uint8_t remote_command = d[22] >> 4;
    uint8_t remote_mode = d[21] + 1;
    uint8_t press_count = d[20];

    ESP_LOGI(TAG, "OXI remote: serial=%08" PRIX32 " button=%u cmd=%u mode=%u presses=%u",
             remote_serial, remote_button, remote_command, remote_mode, press_count);

    if (this->oxi_event_text_sensor_ != nullptr) {
      char buf[64];
      snprintf(buf, sizeof(buf), "remote:%08" PRIX32 " btn:%u cmd:%u", remote_serial, remote_button, remote_command);
      this->oxi_event_text_sensor_->publish_state(buf);
    }
  } else if (command == OXI_BUTTON_READ && subcommand == 0x41 && sequence == 0x08 && d.size() >= 18) {
    uint8_t button = d[14] >> 4;
    uint32_t remote_serial = (d[14] & 0x0F) | (uint32_t{d[15]} << 4) | (uint32_t{d[16]} << 12) | (uint32_t{d[17]} << 20);

    ESP_LOGI(TAG, "OXI button press: serial=%08" PRIX32 " button=%u", remote_serial, button);

    if (this->oxi_event_text_sensor_ != nullptr) {
      char buf[48];
      snprintf(buf, sizeof(buf), "button:%08" PRIX32 " btn:%u", remote_serial, button);
      this->oxi_event_text_sensor_->publish_state(buf);
    }
  } else {
    ESP_LOGD(TAG, "OXI packet: cmd=0x%02X sub=0x%02X seq=0x%02X", command, subcommand, sequence);
  }
}

// --- Position & Callbacks ---

void NiceBidiWiFi::update_position_(uint16_t raw_pos) {
  this->pos_current_ = raw_pos;
  if (raw_pos > 0) {
    this->encoder_valid_ = true;
  }

  // On encoder-less controllers (e.g. Nice Home Aria 400 / CL201), REG_CUR_POS continually
  // replies with 0 while REG_POS_MAX is also 0. Do NOT mark the encoder as fresh in that case,
  // otherwise time-based position estimation will be blocked and Gate Position stays stuck at 0%.
  if (!this->encoder_valid_) {
    if (this->encoder_sensor_ != nullptr) {
      this->encoder_sensor_->publish_state(raw_pos);
    }
    return;
  }

  this->last_encoder_update_time_ = millis();
  this->has_position_ = true;
  ESP_LOGV(TAG, "Position: %u (%.1f%%)", raw_pos, this->get_position_percent() * 100.0f);
  this->notify_state_change_();
}

void NiceBidiWiFi::update_maneuver_count_from_bytes_(size_t data_len, size_t offset,
                                                     const std::vector<uint8_t> &d) {
  if (this->maneuver_count_sensor_ == nullptr || data_len < 1 || d.size() < offset + 1) {
    return;
  }
  uint32_t mc = read_big_endian_uint_(d, offset, data_len);
  if (mc != this->maneuver_count_) {
    ESP_LOGI(TAG, "Maneuver count: %" PRIu32, mc);
    this->maneuver_count_ = mc;
  }
  this->maneuver_count_sensor_->publish_state(static_cast<float>(mc));
}

float NiceBidiWiFi::get_position_percent() const {
  if (this->encoder_valid_) {
    uint16_t eff_open, eff_close;
    this->get_effective_pos_limits_(&eff_open, &eff_close);
    float span = static_cast<float>(eff_open - eff_close);
    if (span <= 0.0f)
      return 0.0f;
    float percent = static_cast<float>(this->pos_current_ - eff_close) / span;
    if (percent < 0.0f) percent = 0.0f;
    if (percent > 1.0f) percent = 1.0f;
    return percent;
  }

  float est = this->estimated_position_;
  if (est < 0.0f) est = 0.0f;
  if (est > 1.0f) est = 1.0f;
  return est;
}

void NiceBidiWiFi::notify_state_change_() {
  // Publish position & encoder sensors
  if (this->position_sensor_ != nullptr && (this->has_position_ || this->encoder_valid_))
    this->position_sensor_->publish_state(this->get_position_percent() * 100.0f);
  if (this->encoder_sensor_ != nullptr)
    this->encoder_sensor_->publish_state(this->pos_current_);

  // Publish gate status text sensor
  if (this->gate_status_text_sensor_ != nullptr && this->operation_state_ != 0x00)
    this->gate_status_text_sensor_->publish_state(t4_auto_status_name(this->operation_state_));

  // Publish per-leaf state & position sensors
  this->publish_leaf_sensors_();

  for (auto &callback : this->state_callbacks_) {
    callback();
  }
}

// --- Status LEDs ---
// All LEDs are active-low (GPIO LOW = ON, GPIO HIGH = OFF)

void NiceBidiWiFi::set_led_(int pin, bool on) {
  gpio_set_level(static_cast<gpio_num_t>(pin), on ? 0 : 1);
}

void NiceBidiWiFi::setup_leds_() {
  const int pins[] = {led1_red_pin_, led1_green_pin_, led2_red_pin_, led2_green_pin_, led3_pin_};
  for (int pin : pins) {
    gpio_reset_pin(static_cast<gpio_num_t>(pin));
    gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_OUTPUT);
    gpio_set_level(static_cast<gpio_num_t>(pin), 1);  // OFF (active-low)
  }
}

void NiceBidiWiFi::update_leds_() {
  uint32_t now = millis();
  bool blink_fast = (now / 150) % 2;   // ~3.3 Hz
  bool blink_slow = (now / 500) % 2;   // 1 Hz

  // --- LED1: Gate Status ---
  // Green=open, Red=closed, Yellow(both)=moving, Blink red=obstacle/error, Off=unknown
  bool led1r = false, led1g = false;

  if (!this->device_found_) {
    led1r = blink_slow;
  } else if (this->is_leaf_close_active()) {
    led1r = true;
    led1g = true;
  } else {
    switch (this->operation_state_) {
      case STA_OPENED:
        led1g = true;
        break;
      case STA_CLOSED:
        led1r = true;
        break;
      case STA_OPENING:
      case STA_CLOSING:
        led1r = true;
        led1g = true;
        break;
      case STA_STOPPED:
        led1r = blink_fast;
        break;
      default:
        led1r = blink_slow;
        break;
    }
  }

  // Override: obstacle detected — fast blink red only
  if (this->obstacle_sensor_ != nullptr && this->obstacle_sensor_->state) {
    led1r = blink_fast;
    led1g = false;
  }

  this->set_led_(this->led1_red_pin_, led1r);
  this->set_led_(this->led1_green_pin_, led1g);

  // --- LED2: Connectivity ---
  bool led2r = false, led2g = false;
  bool bus_active = (now - this->last_bus_activity_time_) < 100;

  if (!this->device_found_) {
    led2r = !bus_active;
    led2g = bus_active;
  } else if (!this->init_complete_) {
    led2r = true;
    led2g = true;
  } else {
    led2g = !bus_active;
    if (bus_active) {
      led2r = true;
      led2g = true;
    }
  }

  this->set_led_(this->led2_red_pin_, led2r);
  this->set_led_(this->led2_green_pin_, led2g);

  // --- LED3: WiFi / general status ---
  bool led3 = false;
  if (this->device_found_ && this->init_complete_) {
    led3 = true;
  } else if (this->device_found_) {
    led3 = blink_slow;
  } else {
    led3 = blink_fast;
  }
  this->set_led_(this->led3_pin_, led3);
}

}  // namespace nice_bidiwifi
}  // namespace esphome
