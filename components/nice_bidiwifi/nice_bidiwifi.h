#pragma once

#include <queue>
#include <vector>
#include <string>
#include <functional>
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "t4_protocol.h"
#include "t4_bus.h"

namespace esphome {
namespace nice_bidiwifi {

// Forward declarations
class NiceCover;
class NiceNumber;
class NiceSwitch;

enum LeafCloseMode : uint8_t {
  LEAF_CLOSE_CONTROLLER_DEFAULT = 0,  // Send standard CMD_CLOSE (controller handles leaf offset)
  LEAF_CLOSE_DELAYED = 1,             // Close first leaf, wait configured delay, then close second leaf
  LEAF_CLOSE_SEQUENTIAL = 2,          // Close first leaf fully, then close second leaf
};

enum FirstClosingLeaf : uint8_t {
  FIRST_LEAF_MASTER = 0,  // Master (CMD_HOST_CLS) closes first, then Slave (CMD_SLAVE_CLS)
  FIRST_LEAF_SLAVE = 1,   // Slave (CMD_SLAVE_CLS) closes first, then Master (CMD_HOST_CLS)
};

enum LeafState : uint8_t {
  LEAF_UNKNOWN = 0,
  LEAF_CLOSED = 1,
  LEAF_OPENING = 2,
  LEAF_OPEN = 3,
  LEAF_CLOSING = 4,
  LEAF_STOPPED = 5,
};

inline const char *leaf_state_name(LeafState state) {
  switch (state) {
    case LEAF_CLOSED: return "Closed";
    case LEAF_OPENING: return "Opening";
    case LEAF_OPEN: return "Open";
    case LEAF_CLOSING: return "Closing";
    case LEAF_STOPPED: return "Stopped";
    case LEAF_UNKNOWN:
    default: return "Unknown";
  }
}

class NiceBidiWiFi : public Component {
 public:
  // ESPHome Component interface
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // Config setters
  void set_uart_rx_pin(int pin) { this->rx_pin_ = pin; }
  void set_uart_tx_pin(int pin) { this->tx_pin_ = pin; }
  void set_led1_red_pin(int pin) { this->led1_red_pin_ = pin; }
  void set_led1_green_pin(int pin) { this->led1_green_pin_ = pin; }
  void set_led2_red_pin(int pin) { this->led2_red_pin_ = pin; }
  void set_led2_green_pin(int pin) { this->led2_green_pin_ = pin; }
  void set_led3_pin(int pin) { this->led3_pin_ = pin; }
  void set_hub_address(uint16_t address) {
    this->hub_address_.row = (address >> 8) & 0xFF;
    this->hub_address_.address = address & 0xFF;
  }

  // Entity registration
  void register_cover(NiceCover *cover) { this->cover_ = cover; }
  void register_number(NiceNumber *num) { this->numbers_.push_back(num); }
  void register_switch(NiceSwitch *sw) { this->switches_.push_back(sw); }

  // Sensor setters
  void set_position_sensor(sensor::Sensor *s) { this->position_sensor_ = s; }
  void set_encoder_sensor(sensor::Sensor *s) { this->encoder_sensor_ = s; }
  void set_maneuver_count_sensor(sensor::Sensor *s) { this->maneuver_count_sensor_ = s; }
  void set_maintenance_count_sensor(sensor::Sensor *s) { this->maintenance_count_sensor_ = s; }
  void set_maintenance_threshold_sensor(sensor::Sensor *s) { this->maintenance_threshold_sensor_ = s; }
  void set_leaf_1_position_sensor(sensor::Sensor *s) { this->leaf_1_position_sensor_ = s; }
  void set_leaf_2_position_sensor(sensor::Sensor *s) { this->leaf_2_position_sensor_ = s; }

  // Text sensor setters
  void set_product_text_sensor(text_sensor::TextSensor *s) { this->product_text_sensor_ = s; }
  void set_firmware_version_text_sensor(text_sensor::TextSensor *s) { this->firmware_version_text_sensor_ = s; }
  void set_hardware_version_text_sensor(text_sensor::TextSensor *s) { this->hardware_version_text_sensor_ = s; }
  void set_gate_status_text_sensor(text_sensor::TextSensor *s) { this->gate_status_text_sensor_ = s; }
  void set_manufacturer_text_sensor(text_sensor::TextSensor *s) { this->manufacturer_text_sensor_ = s; }
  void set_leaf_1_status_text_sensor(text_sensor::TextSensor *s) { this->leaf_1_status_text_sensor_ = s; }
  void set_leaf_2_status_text_sensor(text_sensor::TextSensor *s) { this->leaf_2_status_text_sensor_ = s; }

  // Binary sensor setters
  void set_photocell_sensor(binary_sensor::BinarySensor *s) { this->photocell_sensor_ = s; }
  void set_limit_open_sensor(binary_sensor::BinarySensor *s) { this->limit_open_sensor_ = s; }
  void set_limit_close_sensor(binary_sensor::BinarySensor *s) { this->limit_close_sensor_ = s; }
  void set_limit_open_m1_sensor(binary_sensor::BinarySensor *s) { this->limit_open_m1_sensor_ = s; }
  void set_limit_close_m1_sensor(binary_sensor::BinarySensor *s) { this->limit_close_m1_sensor_ = s; }
  void set_limit_open_m2_sensor(binary_sensor::BinarySensor *s) { this->limit_open_m2_sensor_ = s; }
  void set_limit_close_m2_sensor(binary_sensor::BinarySensor *s) { this->limit_close_m2_sensor_ = s; }
  void set_leaf_1_open_sensor(binary_sensor::BinarySensor *s) { this->leaf_1_open_sensor_ = s; }
  void set_leaf_2_open_sensor(binary_sensor::BinarySensor *s) { this->leaf_2_open_sensor_ = s; }

  // Command API
  void send_control_cmd(uint8_t cmd);
  void close_gate(bool invert_direction = false);
  void cancel_leaf_close_sequence(const char *reason = nullptr);
  void send_inf_cmd(uint8_t device_type, uint8_t register_id, uint8_t run_cmd,
                    uint8_t next_data = 0x00, const std::vector<uint8_t> &data = {});
  void send_set_register(uint8_t register_id, const std::vector<uint8_t> &data);
  void send_get_register(uint8_t register_id);
  void send_raw(const std::vector<uint8_t> &data);
  /// Parse hex (ignore spaces/dots) and queue raw frame bytes, e.g. "55.0C..." or "550C00FF".
  void send_raw_cmd(const std::string &hex_input);

  // Leaf closing sequencing settings (persisted to flash)
  void set_leaf_close_mode(LeafCloseMode mode);
  LeafCloseMode get_leaf_close_mode() const { return this->leaf_close_mode_; }
  void set_first_closing_leaf(FirstClosingLeaf leaf);
  FirstClosingLeaf get_first_closing_leaf() const { return this->first_closing_leaf_; }
  void set_leaf_close_delay_ms(uint32_t delay_ms);
  uint32_t get_leaf_close_delay_ms() const { return this->leaf_close_delay_ms_; }
  bool is_leaf_close_active() const { return this->leaf_seq_phase_ != LEAF_SEQ_IDLE; }

  // Per-leaf state accessors (0 = Leaf 1 / Master, 1 = Leaf 2 / Slave)
  LeafState get_leaf_state(uint8_t idx) const { return idx < 2 ? this->leaf_[idx].state : LEAF_UNKNOWN; }
  float get_leaf_position(uint8_t idx) const { return idx < 2 ? this->leaf_[idx].position : 0.0f; }
  bool is_leaf_known(uint8_t idx) const { return idx < 2 ? this->leaf_[idx].known : false; }

  // State accessors
  bool is_device_found() const { return this->device_found_; }
  uint8_t get_motor_type() const { return this->motor_type_; }

  const std::string &get_product() const { return this->product_; }
  const std::string &get_manufacturer() const { return this->manufacturer_; }
  const std::string &get_hardware_version() const { return this->hardware_ver_; }
  const std::string &get_firmware_version() const { return this->firmware_ver_; }
  const std::string &get_description() const { return this->description_; }

  uint16_t get_current_position() const { return this->pos_current_; }
  uint16_t get_position_open() const { return this->pos_open_; }
  uint16_t get_position_close() const { return this->pos_close_; }
  uint16_t get_position_max() const { return this->pos_max_; }
  float get_position_percent() const;
  bool is_encoder_valid() const { return this->encoder_valid_; }

  uint8_t get_operation_state() const { return this->operation_state_; }

  bool is_auto_close() const { return this->auto_close_; }
  bool is_photo_close() const { return this->photo_close_; }
  bool is_always_close() const { return this->always_close_; }
  bool is_standby() const { return this->standby_; }
  bool is_preflash() const { return this->preflash_; }
  bool is_locked() const { return this->lock_state_; }

  // Additional binary sensor setters
  void set_obstacle_sensor(binary_sensor::BinarySensor *s) { this->obstacle_sensor_ = s; }
  void set_locked_sensor(binary_sensor::BinarySensor *s) { this->locked_sensor_ = s; }
  void set_input_1_sensor(binary_sensor::BinarySensor *s) { this->input_1_sensor_ = s; }
  void set_input_2_sensor(binary_sensor::BinarySensor *s) { this->input_2_sensor_ = s; }
  void set_input_3_sensor(binary_sensor::BinarySensor *s) { this->input_3_sensor_ = s; }
  void set_input_4_sensor(binary_sensor::BinarySensor *s) { this->input_4_sensor_ = s; }

  // Additional text sensor setters
  void set_oxi_event_text_sensor(text_sensor::TextSensor *s) { this->oxi_event_text_sensor_ = s; }
  void set_last_stop_reason_text_sensor(text_sensor::TextSensor *s) { this->last_stop_reason_text_sensor_ = s; }
  void set_diag_par_text_sensor(text_sensor::TextSensor *s) { this->diag_par_text_sensor_ = s; }

  // Callback
  void add_on_state_callback(std::function<void()> &&callback) {
    this->state_callbacks_.push_back(std::move(callback));
  }

 protected:
  // Config
  int rx_pin_{18};
  int tx_pin_{21};
  int led1_red_pin_{25};
  int led1_green_pin_{2};
  int led2_red_pin_{27};
  int led2_green_pin_{26};
  int led3_pin_{22};
  T4Address hub_address_{0x50, 0x90};

  // Bus driver
  T4Bus bus_;

  // Device state
  bool device_found_{false};
  T4Address device_address_{0x00, 0x00};
  T4Address oxi_address_{0x00, 0x00};
  uint8_t motor_type_{0};

  // Info strings (controller)
  std::string manufacturer_;
  std::string product_;
  std::string hardware_ver_;
  std::string firmware_ver_;
  std::string description_;

  // Info strings (OXI/receiver)
  std::string oxi_manufacturer_;
  std::string oxi_product_;
  std::string oxi_hardware_ver_;
  std::string oxi_firmware_ver_;
  std::string oxi_description_;

  // Position
  uint16_t pos_max_{0};
  uint16_t pos_open_{2048};
  uint16_t pos_close_{0};
  uint16_t pos_current_{0};
  bool encoder_valid_{false};
  float estimated_position_{0.0f};
  bool has_position_{false};
  uint32_t last_time_estimate_publish_ms_{0};

  // Per-leaf tracking (index 0 = Leaf 1 / Master, index 1 = Leaf 2 / Slave)
  struct LeafTracker {
    LeafState state{LEAF_UNKNOWN};
    float position{0.0f};
    bool moving{false};
    bool known{false};
    uint32_t move_start_ms{0};
    float pos_at_move_start{0.0f};
  };
  LeafTracker leaf_[2];
  uint8_t active_leaf_mask_{0x03};
  uint8_t pending_leaf_mask_{0x03};
  uint32_t pending_leaf_mask_ms_{0};

  // Operation state
  uint8_t operation_state_{STA_STOPPED};
  bool auto_close_{false};
  bool photo_close_{false};
  bool always_close_{false};
  bool standby_{false};
  bool preflash_{false};
  bool lock_state_{false};

  // Device type flags (auto-detected from product name)
  bool is_walky_{false};
  bool is_robus_{false};

  // Time-based position estimation
  uint32_t movement_start_time_{0};
  float position_at_movement_start_{0.0f};
  uint32_t last_open_duration_ms_{0};
  uint32_t last_close_duration_ms_{0};
  uint32_t last_encoder_update_time_{0};

  // Status confirmation
  bool awaiting_confirmation_{false};

  // Multi-part response accumulation (supports both ASCII strings and binary pages like 04/D0)
  uint8_t pending_device_type_{0};
  uint8_t pending_register_{0};
  std::vector<uint8_t> pending_payload_;

  // Counters & unsupported register flags
  uint32_t maneuver_count_{0};
  uint32_t maintenance_count_{0};
  /// Set when REG_TOTAL_COUNT (0xB3) returns 0xFD — refresh uses REG_NUM_MOVEMENTS (0xD4) instead.
  bool maneuver_total_count_unsupported_{false};
  /// Set when REG_NUM_MOVEMENTS (0xD4) also returns 0xFD — skip maneuver refresh GETs.
  bool maneuver_num_movements_unsupported_{false};
  bool bluebus_unsupported_{false};
  bool maneuver_log_unsupported_{false};
  bool diag_io_unsupported_{false};

  // Timing
  uint32_t last_discovery_time_{0};
  uint32_t last_position_poll_time_{0};
  uint32_t last_status_refresh_time_{0};
  uint32_t last_io_poll_time_{0};
  bool init_complete_{false};
  uint8_t discovery_attempts_{0};
  uint32_t last_led_update_time_{0};
  uint32_t last_bus_activity_time_{0};

  // Persistence for learned durations and leaf close settings
  ESPPreferenceObject timing_pref_;
  ESPPreferenceObject leaf_close_pref_;

  // Software leaf-closing sequencing state
  enum LeafClosePhase : uint8_t {
    LEAF_SEQ_IDLE = 0,
    LEAF_SEQ_DELAY_WAIT = 1,          // Delayed mode: waiting leaf_close_delay_ms_ before 2nd leaf
    LEAF_SEQ_WAIT_FIRST_START = 2,    // Sequential mode: waiting for 1st leaf to begin moving
    LEAF_SEQ_WAIT_FIRST_FINISH = 3,   // Sequential mode: 1st leaf moving; waiting for completion
    LEAF_SEQ_WAIT_SECOND_SETTLE = 4,  // Sequential mode: 1st leaf stopped; verifying safety before 2nd leaf
  };

  LeafCloseMode leaf_close_mode_{LEAF_CLOSE_CONTROLLER_DEFAULT};
  FirstClosingLeaf first_closing_leaf_{FIRST_LEAF_MASTER};
  uint32_t leaf_close_delay_ms_{3000};
  LeafClosePhase leaf_seq_phase_{LEAF_SEQ_IDLE};
  uint8_t leaf_seq_second_cmd_{CMD_SLAVE_CLS};
  uint8_t leaf_seq_moving_state_{STA_CLOSING};
  uint8_t leaf_seq_reverse_state_{STA_OPENING};
  uint8_t leaf_seq_target_end_state_{STA_CLOSED};
  uint8_t leaf_seq_opposite_end_state_{STA_OPENED};
  uint32_t leaf_seq_start_ms_{0};
  uint32_t leaf_seq_phase_start_ms_{0};
  uint32_t last_leaf_seq_poll_ms_{0};
  bool photocell_active_{false};
  uint8_t last_fault_code_{FAULT_NONE};
  uint8_t last_adv_diag_{0};

  // TX queue
  std::queue<std::vector<uint8_t>> tx_queue_;

  // Entity pointers
  NiceCover *cover_{nullptr};
  std::vector<NiceNumber *> numbers_;
  std::vector<NiceSwitch *> switches_;

  // Sensor pointers
  sensor::Sensor *position_sensor_{nullptr};
  sensor::Sensor *encoder_sensor_{nullptr};
  sensor::Sensor *maneuver_count_sensor_{nullptr};
  sensor::Sensor *maintenance_count_sensor_{nullptr};
  sensor::Sensor *maintenance_threshold_sensor_{nullptr};
  sensor::Sensor *leaf_1_position_sensor_{nullptr};
  sensor::Sensor *leaf_2_position_sensor_{nullptr};

  // Text sensor pointers
  text_sensor::TextSensor *product_text_sensor_{nullptr};
  text_sensor::TextSensor *firmware_version_text_sensor_{nullptr};
  text_sensor::TextSensor *hardware_version_text_sensor_{nullptr};
  text_sensor::TextSensor *gate_status_text_sensor_{nullptr};
  text_sensor::TextSensor *manufacturer_text_sensor_{nullptr};
  text_sensor::TextSensor *oxi_event_text_sensor_{nullptr};
  text_sensor::TextSensor *leaf_1_status_text_sensor_{nullptr};
  text_sensor::TextSensor *leaf_2_status_text_sensor_{nullptr};

  // Binary sensor pointers
  binary_sensor::BinarySensor *photocell_sensor_{nullptr};
  binary_sensor::BinarySensor *limit_open_sensor_{nullptr};
  binary_sensor::BinarySensor *limit_close_sensor_{nullptr};
  binary_sensor::BinarySensor *limit_open_m1_sensor_{nullptr};
  binary_sensor::BinarySensor *limit_close_m1_sensor_{nullptr};
  binary_sensor::BinarySensor *limit_open_m2_sensor_{nullptr};
  binary_sensor::BinarySensor *limit_close_m2_sensor_{nullptr};
  binary_sensor::BinarySensor *leaf_1_open_sensor_{nullptr};
  binary_sensor::BinarySensor *leaf_2_open_sensor_{nullptr};
  binary_sensor::BinarySensor *obstacle_sensor_{nullptr};
  binary_sensor::BinarySensor *locked_sensor_{nullptr};
  binary_sensor::BinarySensor *input_1_sensor_{nullptr};
  binary_sensor::BinarySensor *input_2_sensor_{nullptr};
  binary_sensor::BinarySensor *input_3_sensor_{nullptr};
  binary_sensor::BinarySensor *input_4_sensor_{nullptr};

  // Additional text sensor pointers
  text_sensor::TextSensor *last_stop_reason_text_sensor_{nullptr};
  text_sensor::TextSensor *diag_par_text_sensor_{nullptr};

  // Callbacks
  std::vector<std::function<void()>> state_callbacks_;

  // Persistence structs
  struct LearnedTimings {
    uint32_t open_duration;
    uint32_t close_duration;
    bool valid;
  };

  struct LeafCloseSettings {
    uint8_t mode;
    uint8_t first_leaf;
    uint32_t delay_ms;
    bool valid;
  };

  // Internal methods
  void send_control_cmd_internal_(uint8_t cmd);
  void note_command_leaf_mask_(uint8_t cmd);
  void process_leaf_close_sequence_(uint32_t now);
  uint32_t get_leaf_seq_max_wait_ms_() const;
  void save_leaf_close_settings_();
  void load_leaf_close_settings_();
  void discover_devices_();
  uint32_t get_discovery_interval_() const;
  void init_device_(uint8_t addr1, uint8_t addr2, uint8_t device_type);
  void request_position_();
  void request_status_refresh_();
  void request_io_state_();
  void request_bluebus_state_();
  void request_maneuver_log_();
  void request_status_confirmation_();
  void detect_device_type_();
  void estimate_time_based_position_();
  uint32_t get_effective_duration_ms_(bool opening) const;
  void update_leaves_on_transition_(uint8_t old_state, uint8_t new_state, uint32_t now_ms);
  void update_leaves_time_estimate_(uint32_t now_ms);
  void sync_overall_position_from_leaves_();
  void publish_leaf_sensors_();
  void publish_fault_state_(uint8_t fault_code, uint8_t adv_diag);
  void notify_switch_register_(uint8_t register_id, bool value);
  void parse_bluebus_diag_(const std::vector<uint8_t> &payload);
  void parse_io_diag_(const std::vector<uint8_t> &payload);
  void save_learned_timings_();
  void load_learned_timings_();
  void apply_cover_timing_fallbacks_();
  uint32_t effective_position_poll_ms_() const;
  /// When limits are unknown (NACK), use 2048/0 so % and time-estimate still work.
  /// Open endpoint uses REG_POS_MAX (0x18); REG_MAX_OPN (0x12) is partial-open reference only.
  void get_effective_pos_limits_(uint16_t *out_open, uint16_t *out_close) const;
  void handle_movement_transition_(uint8_t old_state, uint8_t new_state);
  void confirm_position_from_io_(uint8_t limits_byte);
  void parse_packet_(const T4RxPacket &packet);
  void parse_evt_packet_(const std::vector<uint8_t> &data);
  void parse_rsp_packet_(const std::vector<uint8_t> &data);
  void parse_cmd_status_(const std::vector<uint8_t> &data);
  void parse_oxi_packet_(const std::vector<uint8_t> &data);
  void request_continuation_(uint8_t device_type, uint8_t register_id, uint8_t next_offset);
  void update_position_(uint16_t raw_pos);
  static uint32_t read_big_endian_uint_(const std::vector<uint8_t> &buf, size_t offset, size_t len);
  void update_maneuver_count_from_bytes_(size_t data_len, size_t offset, const std::vector<uint8_t> &d);
  void notify_state_change_();
  void setup_leds_();
  void update_leds_();
  void set_led_(int pin, bool on);
};

}  // namespace nice_bidiwifi
}  // namespace esphome
