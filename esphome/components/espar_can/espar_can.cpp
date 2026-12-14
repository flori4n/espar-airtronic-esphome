// =============================================================================
//  Espar Airtronic S3 CAN Controller — ESPHome External Component
//  Trooper camper project.  WeAct CAN485 V1.0  (ESP32 TWAI)
// =============================================================================

#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#include "espar_can.h"
#include "esphome/core/defines.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>
#include <string>

namespace esphome {
namespace espar_can {

static const char *const TAG = "espar_can";

// =============================================================================
// SETUP
// =============================================================================

void EsparCanComponent::setup() {
  ESP_LOGCONFIG(TAG, "Initialising Espar CAN controller...");

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(can_tx_pin_, can_rx_pin_, TWAI_MODE_NORMAL);
  // The default RX queue (5 frames) overflows on an EasyStart Pro init burst
  // (18 frames ~4 ms apart): "CAN RX queue full" seen on a D2 24 V.
  g.rx_queue_len = 64;
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) {
    ESP_LOGE(TAG, "TWAI driver install failed — check CAN TX GPIO%d / RX GPIO%d wiring", can_tx_pin_, can_rx_pin_);
    this->mark_failed();
    return;
  }
  if (twai_start() != ESP_OK) {
    ESP_LOGE(TAG, "TWAI start failed");
    this->mark_failed();
    return;
  }

  uint32_t alerts = TWAI_ALERT_RX_DATA    | TWAI_ALERT_ERR_PASS |
                    TWAI_ALERT_BUS_ERROR  | TWAI_ALERT_RX_QUEUE_FULL |
                    TWAI_ALERT_BUS_OFF    | TWAI_ALERT_RECOVERY_IN_PROGRESS;
  twai_reconfigure_alerts(alerts, nullptr);

  driver_installed_ = true;

#ifdef USE_OTA_STATE_LISTENER
  if (ota_safe_stop_) ota::get_global_ota_callback()->add_global_state_listener(this);
#endif

  // Send init burst immediately — heater expects this before responding
  send_init_burst_();
  init_done_   = true;
  t_init_last_ = millis();

  // Publish safe default climate state
  this->mode               = climate::CLIMATE_MODE_OFF;
  this->action             = climate::CLIMATE_ACTION_OFF;
  this->target_temperature = 21.0f;  // 21°C / 70°F default
  this->current_temperature = NAN;
  this->publish_state();
  if (auto_standby_) publish_control_status_(control_enabled_ ? "Listening" : "Disabled");

  ESP_LOGCONFIG(TAG, "Espar CAN controller ready.  Waiting for heater heartbeat...");
}

// =============================================================================
// LOOP  — runs every ESPHome main loop tick
// =============================================================================

void EsparCanComponent::loop() {
  if (!driver_installed_) return;
  // OTA keep-alive task owns TX until the reboot (or until the OTA fails)
  if (ota_keepalive_active_) return;

  // ── RX: process incoming heater frames ──────────────────────────────
  handle_rx_();

  // Capture 'now' AFTER handle_rx_(): note_heater_alive_() sets
  // heater_last_seen_ = millis() while draining RX, so sampling 'now' before
  // that lets (now - heater_last_seen_) underflow (uint32) and spuriously trip
  // the heartbeat timeout — the cause of connect/disconnect flapping.
  uint32_t now = millis();

  // ── Wake heartbeat (0x60E), also in CAN standby ──────────────────────
  if (wake_hb_on_ && (now - wake_hb_since_) > WAKE_HB_MAX_MS) {
    wake_hb_on_ = false;
    ESP_LOGI(TAG, "Wake heartbeat switched off after %lu s", (unsigned long) (WAKE_HB_MAX_MS / 1000));
  }
  const bool announcing = auto_announce_ && (int32_t) (announce_until_ - now) > 0;
  if (refresh_on_ && (now - refresh_since_) > REFRESH_MAX_MS) refresh_end_("time out");
  if (!coh_enabled_ && (wake_hb_on_ || refresh_on_ || pro_check_active_ || announcing || cand_on_) && (now - t_wake_hb_last_) >= INTERVAL_HEARTBEAT_MS) {
    send_wake_heartbeat_();
    t_wake_hb_last_ = now;
  }
  if (node_scan_on_) handle_node_scan_(now);
  if (cand_on_) handle_cand_test_(now);
  if (force_test_ && (now - force_test_since_) > FORCE_TEST_MAX_MS) {
    ESP_LOGW(TAG, "Forced FAN test: %lu s elapsed — ending it", (unsigned long) (FORCE_TEST_MAX_MS / 1000));
    set_force_fan_test(false);
  }
  if (unit2_test_ && force_test_ && (now - unit2_since_) > UNIT2_TEST_MAX_MS) {
    ESP_LOGW(TAG, "Unit-2 FAN test: %lu s elapsed — ending it", (unsigned long) (UNIT2_TEST_MAX_MS / 1000));
    set_unit2_fan_test(false);
  }
  if (unit2_test_ && !force_test_ && (tx_standby_ || (now - unit2_end_) > 3000)) {
    // Off sent for up to 3 s as node 0x0E, then back to listening (never 0x60D)
    set_tx_standby(true);
    twai_clear_transmit_queue();
    unit2_test_ = false;
    ESP_LOGW(TAG, "Unit-2 FAN test: back to listening");
  }
  if (nm_unit2_ && !clone_test_ && !force_test_ && (tx_standby_ || (now - nm_unit2_end_) > 3000)) {
    set_tx_standby(true);           // never fall back to the 0x60D heartbeat
    twai_clear_transmit_queue();
    nm_unit2_ = false;
    set_clone_same_id(false);
    ESP_LOGW(TAG, "Unit-2 clone test: back to listening");
  }
  if (clone_test_ && (now - clone_since_) > CLONE_TEST_MAX_MS) {
    ESP_LOGW(TAG, "Clone test: %lu s elapsed — ending it", (unsigned long) (CLONE_TEST_MAX_MS / 1000));
    set_clone_test(false);
  }

  // ── Cohabitation (unit 2 next to the Pro): everything is sent from there ─
  if (coh_enabled_) coh_loop_(now);

  // ── Auto standby: check before taking control, back to standby when idle ─
  if (auto_standby_ && !coh_enabled_) handle_auto_standby_(now);

  // ── Init burst retry until heater acks ──────────────────────────────
  if (!heater_connected_ && (now - t_init_last_) >= INIT_RESEND_MS) {
    send_init_burst_();
    t_init_last_ = now;
    settings_dirty_ = false;
  }

  // ── Room sensor selection changed at run time: tell the heater once ─
  if (settings_dirty_ && heater_connected_) {
    settings_dirty_ = false;
    send_init_burst_();
  }

  // ── Heartbeat 0x60D @ 100ms ─────────────────────────────────────────
  if ((now - t_heartbeat_last_) >= INTERVAL_HEARTBEAT_MS) {
    send_heartbeat_();
    t_heartbeat_last_ = now;
  }

  // ── Command group 0x54/55/56/57 @ 200ms ─────────────────────────────
  if ((now - t_cmd_last_) >= INTERVAL_CMD_MS) {
    send_command_group_();
    t_cmd_last_ = now;
  }

  // ── 0x65 status burst @ 10s ─────────────────────────────────────────
  handle_status_burst_(now);

  // ── IDLE lock release (D3≠0 in IDLE after power interruption) ───────
  handle_idle_lock_(now);

  // ── Other controller gone? ───────────────────────────────────────────
  if (foreign_ctrl_present_ && (now - foreign_ctrl_last_ms_) > FOREIGN_CTRL_TIMEOUT_MS) {
    foreign_ctrl_present_ = false;
    ESP_LOGI(TAG, "Other controller no longer seen on bus");
    if (foreign_fault_published_) { foreign_fault_published_ = false; publish_fault_("OK"); }
  }

  // ── Cabin temperature lost or stale → the heater's own sensor ────────
  check_cabin_temperature_(now);

  // ── UDS diagnostics (only with a `diagnostics:` block) ───────────────
  if (did_scan_on_) handle_did_scan_(now);
  handle_diagnostics_(now);

  // ── Heartbeat timeout: heater went offline ────────────────────────────
  update_bus_status_(now);

  if (heater_connected_ && (now - heater_last_seen_) > HEARTBEAT_TIMEOUT_MS) {
    heater_connected_ = false;
    ESP_LOGW(TAG, "Heater heartbeat lost — waiting for reconnect");
    if (connected_sensor_) connected_sensor_->publish_state(false);
    // In CAN standby the bus simply goes to sleep when the Pro does: not a fault
    if (!tx_standby_) publish_fault_("Heartbeat lost");
  }

  // ── Behavioral: stuck in STARTUP too long → failed start ─────────────
  if (heater_d1_state_ == HEATER_STATE_STARTUP && startup_enter_ms_ != 0) {
    if ((now - startup_enter_ms_) > STARTUP_TIMEOUT_MS) {
      startup_enter_ms_ = 0;
      failed_start_count_++;
      ESP_LOGW(TAG, "Startup timeout — failed start #%u", failed_start_count_);
      if (failed_start_count_ >= MAX_FAILED_STARTS) {
        locked_out_  = true;
        cmd_heating_ = false;
        cmd_fan_     = false;
        publish_fault_("LOCKOUT: max failed starts — power-cycle heater to reset");
        ESP_LOGE(TAG, "Heater locked out.  Power-cycle to reset.");
      } else {
        publish_fault_("Failed start #" + std::to_string(failed_start_count_));
      }
    }
  }

  // ── Max run time: HEAT / FAN ONLY end after max_run_time ─────────────
  // (in cohabitation the Pro runs the duration it was given)
  if (!coh_enabled_) check_max_run_time_(now);

  // ── Keep climate action in sync with actual heater state ──────────────
  update_climate_action_();
}

// =============================================================================
// CLIMATE INTERFACE
// =============================================================================

climate::ClimateTraits EsparCanComponent::traits() {
  auto traits = climate::ClimateTraits();
  // ESPHome 2026.x replaced the set_supports_* booleans with feature flags.
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE |
                           climate::CLIMATE_SUPPORTS_ACTION);
  traits.set_supported_modes({
      climate::CLIMATE_MODE_OFF,
      climate::CLIMATE_MODE_HEAT,
      climate::CLIMATE_MODE_FAN_ONLY,
  });
  traits.set_visual_min_temperature(10.0f);   // 50°F — heater's own setpoint floor (Airtronic 3 TD §4.4)
  traits.set_visual_max_temperature(30.0f);   // 86°F
  traits.set_visual_temperature_step(0.5f);
  return traits;
}

// Called when HA user changes mode or setpoint on the climate entity.
void EsparCanComponent::control(const climate::ClimateCall &call) {
  if (locked_out_) {
    ESP_LOGW(TAG, "Ignoring climate control — heater is locked out");
    return;
  }
  if (coh_enabled_) {
    // Cohabitation: HA asks the Pro (unit 1), which runs the heater and shows it.
    if (call.get_mode().has_value()) this->mode = *call.get_mode();
    if (call.get_target_temperature().has_value()) this->target_temperature = *call.get_target_temperature();
    coh_control_();
    this->publish_state();
    return;
  }
  if (force_test_ || clone_test_) {
    // During a test only OFF is taken, and it ends the test(s).
    if (call.get_mode().has_value() && *call.get_mode() == climate::CLIMATE_MODE_OFF) {
      set_force_fan_test(false);
      set_clone_test(false);
    } else {
      ESP_LOGW(TAG, "Test running — only OFF is accepted");
      this->publish_state();
    }
    return;
  }

  bool changed = false;

  if (call.get_mode().has_value()) {
    this->mode = *call.get_mode();
    changed = true;
    ESP_LOGI(TAG, "Climate mode → %s",
      this->mode == climate::CLIMATE_MODE_HEAT     ? "HEAT" :
      this->mode == climate::CLIMATE_MODE_FAN_ONLY ? "FAN_ONLY" : "OFF");
  }

  if (call.get_target_temperature().has_value()) {
    this->target_temperature = *call.get_target_temperature();
    changed = true;
    ESP_LOGD(TAG, "Target temperature → %.1f°C (%.1f°F)",
      this->target_temperature,
      this->target_temperature * 9.0f / 5.0f + 32.0f);
  }

  if (changed) {
    if (auto_standby_ && !control_enabled_ && this->mode != climate::CLIMATE_MODE_OFF) {
      ESP_LOGW(TAG, "HA control is disabled — request refused, nothing sent");
      this->mode = climate::CLIMATE_MODE_OFF;
      this->publish_state();
      return;
    }
    if (auto_standby_ && tx_standby_) {
      // Not in control yet: first make sure no other controller is on the bus
      // (handle_auto_standby_()), the command follows once that is clear.
      if (this->mode != climate::CLIMATE_MODE_OFF && !pro_check_active_) {
        pro_check_active_ = true;
        pro_check_start_  = millis();
        t_wake_hb_last_   = pro_check_start_ - INTERVAL_HEARTBEAT_MS;  // first wake frame now
        ESP_LOGI(TAG, "HA control requested — checking for another controller first");
        publish_control_status_("Checking");
      }
      this->publish_state();
      return;
    }
    apply_climate_mode_();
    this->publish_state();
  }
}

// Register a callback for the cabin temperature (typically an HA API sensor). It is
// sent to the heater as the room temperature when room_sensor is "controller".
void EsparCanComponent::set_current_temperature_sensor(sensor::Sensor *s) {
  current_temp_sensor_ = s;
  s->add_on_state_callback([this](float val) {
    // ESPHome climate always uses °C internally.
    // cabin_temp_fahrenheit_ is set true when cabin_temp_unit: fahrenheit in YAML.
    if (!std::isnan(val) && cabin_temp_fahrenheit_)
      val = (val - 32.0f) * 5.0f / 9.0f;
    // NAN (e.g. the HA entity is unavailable) is kept too: the old value must not
    // stay in use — check_cabin_temperature_() switches to the heater's sensor.
    ext_temp_c_ = val;
    t_ext_temp_ = millis();
    // On the heater's own sensor, the climate entity shows the heater's value
    // instead (publish_room_temperature_()).
    if (std::isnan(val) || needs_intake_()) return;
    this->current_temperature = val;
    this->publish_state();
  });
}

// Climate mode → command. The heater has the real setpoint and decides by itself
// when to burn, modulate or pause, so HEAT keeps the heat request up.
void EsparCanComponent::apply_climate_mode_() {
  if (locked_out_) return;
  switch (this->mode) {
    case climate::CLIMATE_MODE_HEAT:     apply_mode_(true, false);  break;
    case climate::CLIMATE_MODE_FAN_ONLY: apply_mode_(false, true);  break;
    default:                             apply_mode_(false, false); break;
  }
}

// Apply a desired command state.  Mutual exclusion is enforced: setting heat
// clears fan and vice versa.  Redundant calls (no state change) are skipped.
void EsparCanComponent::apply_mode_(bool heat, bool fan) {
  // Mutual exclusion
  if (heat) fan = false;
  if (fan)  heat = false;

  if (heat == cmd_heating_ && fan == cmd_fan_) return;  // no change

  cmd_heating_ = heat;
  cmd_fan_     = fan;

  if (heat) {
    cmd_temp_c_x10_      = setpoint_word_();
    waiting_heat_confirm_ = true;
    ESP_LOGI(TAG, "Commanding HEAT, heater regulates to %.1f°C (CAN word 0x%04X)", cmd_temp_c_x10_ / 10.0f, cmd_temp_c_x10_);
  } else if (fan) {
    waiting_heat_confirm_ = false;
    ESP_LOGI(TAG, "Commanding FAN");
  } else {
    waiting_heat_confirm_ = false;
    ESP_LOGI(TAG, "Commanding IDLE");
  }
}

// Keep the HA climate action indicator in sync with what the heater is actually doing.
void EsparCanComponent::update_climate_action_() {
  climate::ClimateAction new_action;

  if (cooldown_) {
    // After-run: blower purging the heat exchanger, whatever the mode is
    new_action = climate::CLIMATE_ACTION_FAN;
  } else if (this->mode == climate::CLIMATE_MODE_OFF) {
    new_action = climate::CLIMATE_ACTION_OFF;
  } else if (this->mode == climate::CLIMATE_MODE_FAN_ONLY) {
    new_action = climate::CLIMATE_ACTION_FAN;
  } else if (cmd_heating_ || coh_enabled_) {   // cohabitation: the Pro commands, same display
    // Report actual heater state so HA can show whether combustion is active.
    // In its own control pause the heater still reports D1=0x09; only FD10 shows it.
    bool pause = diag_phase_ == PHASE_CONTROL_PAUSE &&
                 (millis() - t_diag_phase_) < 3 * diag_interval_ms_;
    new_action = (heater_d1_state_ == HEATER_STATE_HEATING && !pause)
        ? climate::CLIMATE_ACTION_HEATING
        : climate::CLIMATE_ACTION_IDLE;
  } else {
    new_action = climate::CLIMATE_ACTION_IDLE;
  }

  if (new_action != this->action) {
    this->action = new_action;
    this->publish_state();
  }
}

// =============================================================================
// RX — RECEIVE HEATER FRAMES
// =============================================================================

void EsparCanComponent::handle_rx_() {
  uint32_t alerts = 0;
  twai_read_alerts(&alerts, 0);  // non-blocking

  if (alerts & TWAI_ALERT_ERR_PASS) {
    twai_status_info_t st;
    twai_get_status_info(&st);
    ESP_LOGW(TAG, "CAN error-passive — bus error count: %lu", (unsigned long)st.bus_error_count);
  }
  if (alerts & TWAI_ALERT_BUS_ERROR) {
    // Rate-limited: with the heater unpowered nothing ACKs our frames and the
    // controller retries endlessly (thousands of errors/s). Logging each one
    // stalls the main loop, so emit one summary per BUS_ERR_LOG_MS instead.
    static constexpr uint32_t BUS_ERR_LOG_MS = 5000;
    uint32_t now = millis();
    if (bus_err_log_ms_ == 0 || (now - bus_err_log_ms_) >= BUS_ERR_LOG_MS) {
      twai_status_info_t st;
      twai_get_status_info(&st);
      uint32_t delta = st.bus_error_count - bus_err_logged_count_;
      ESP_LOGW(TAG, "CAN bus errors: +%lu in last %lus (total %lu)%s",
               (unsigned long) delta, (unsigned long)(BUS_ERR_LOG_MS / 1000),
               (unsigned long) st.bus_error_count,
               heater_connected_ ? "" : " — heater not responding (unpowered?)");
      bus_err_logged_count_ = st.bus_error_count;
      bus_err_log_ms_ = now;
    }
  }
  if (alerts & TWAI_ALERT_BUS_OFF) {
    // TWAI entered bus-off after 256 un-ACKed TX errors.
    // Initiate recovery so we can resume transmitting once the bus clears.
    // Recovery completes after 128 recessive bits; TWAI auto-restarts.
    ESP_LOGW(TAG, "TWAI bus-off — initiating recovery");
    twai_initiate_recovery();
  }
  if (alerts & TWAI_ALERT_RX_QUEUE_FULL) {
    ESP_LOGW(TAG, "CAN RX queue full — frames dropped");
  }

  // Always drain the RX queue regardless of alert flags.
  // In bus-error-heavy environments the TWAI_ALERT_RX_DATA alert can be
  // consumed by an error interrupt before we read it, causing us to miss
  // frames even though they're sitting in the queue.
  {
    twai_message_t msg;
    while (twai_receive(&msg, 0) == ESP_OK) {

      if (!msg.rtr) note_bus_rx_();

      ESP_LOGVV(TAG, "RX 0x%03lX [%u]: %02X %02X %02X %02X %02X %02X %02X %02X",
        (unsigned long)msg.identifier, msg.data_length_code,
        msg.data[0], msg.data[1], msg.data[2], msg.data[3],
        msg.data[4], msg.data[5], msg.data[6], msg.data[7]);

      frame_callback_.call(msg.identifier, msg.extd != 0, msg.data,
                           msg.rtr ? 0 : (msg.data_length_code > 8 ? 8 : msg.data_length_code));

      if (cand_on_) cand_check_rx_(msg);
      coh_rx_(msg);   // cohabitation bookkeeping (also when off: the Pro's last order, clock, timers)
      // Roll call by the Pro (power-up or regroup): answer as unit 0x0E while it lasts
      if (auto_announce_ && msg.identifier == 0x60D && msg.data_length_code >= 3 &&
          ((msg.data[1] & 0x01) || !(msg.data[2] & 0x01))) {
        if ((int32_t) (announce_until_ - millis()) <= 0)
          ESP_LOGI(TAG, "Pro roll call (0x60D %02X %02X) — answering as unit 0E", msg.data[1], msg.data[2]);
        announce_until_ = millis() + 3000;
      }
      // Node scan safety: the heater answering as heater 2 (NM 0x626, status 0x2CE–0x2D0)
      // means a scanned number moved it. Stop at once, before the Pro reports "No heater".
      if (node_scan_on_ && (msg.identifier == 0x626 || (msg.identifier >= 0x2CE && msg.identifier <= 0x2D0))) {
        ESP_LOGW(TAG, "Node scan: heater answers as heater 2 (0x%03lX) — scan stopped", (unsigned long) msg.identifier);
        set_node_scan(false);
      }

      switch (msg.identifier) {
        case 0x2C4:
          if (!msg.rtr && msg.data_length_code >= 6) {
            note_heater_alive_();   // status frame counts as liveness (variant-robust)
            parse_0x2C4_(msg);
          }
          break;

        case 0x625:
          // Heater heartbeat — also treated as liveness. Kept as an explicit case
          // so the heartbeat alone keeps the connection alive when 0x2C4 is idle.
          note_heater_alive_();
          break;

        case 0x2C5:
        case 0x2C6:
          // Known IDs with no actionable content observed — suppress verbose log
          break;

        case 0x60D:
          if (unit2_test_ && force_test_ && msg.data_length_code >= 3 && !(msg.data[2] & 0x01)) {
            ESP_LOGW(TAG, "Unit-2 FAN test: the Pro is restarting (0x60D %02X %02X %02X) — test stopped",
                     msg.data[0], msg.data[1], msg.data[2]);
            set_unit2_fan_test(false);
          }
          [[fallthrough]];
        case 0x54:
        case 0x55:
        case 0x56:
        case 0x57:
          // Another controller's heartbeat or commands (we never receive our own
          // frames). An EasyStart Pro stops 0x60D ~3–4 min after its last button
          // press but keeps 0x54–0x57 going, so both count as presence.
          note_foreign_controller_(msg);
          [[fallthrough]];
        case 0x65:
        // Init burst sent by a controller at power-up / handshake
        case 0x5C: case 0x5D: case 0x5E: case 0x5F: case 0x60: case 0x61:
        case 0x62: case 0x63: case 0x64: case 0x66: case 0x67: case 0x68:
        case 0x69: case 0x6A: case 0x6B: case 0x6C: case 0x6D: case 0x10A:
          // OEM controller command frames (e.g. a real EasyStart Pro sharing the
          // bus). The WeAct emulates these same IDs, so observing them is expected,
          // not a fault. Log at verbose for RE only (~20 frames/s with a Pro on the
          // bus) — do NOT publish a fault or drive the status LED red.
          ESP_LOGV(TAG,
            "OEM controller frame 0x%03lX [%u]: %02X %02X %02X %02X %02X %02X %02X %02X",
            (unsigned long)msg.identifier, msg.data_length_code,
            msg.data[0], msg.data[1], msg.data[2], msg.data[3],
            msg.data[4], msg.data[5], msg.data[6], msg.data[7]);
          break;

        case DIAG_RESPONSE_ID:
          // Diagnostic answer (ours, or another tester's while the WeAct is quiet)
          if (did_scan_on_) { if (!msg.rtr && msg.data_length_code >= 2) handle_did_scan_frame_(msg); break; }
          if (diag_active_() && !msg.rtr && msg.data_length_code >= 2) handle_diag_frame_(msg);
          break;

        case DIAG_REQUEST_ID:
          // An ISO-TP flow control (30 xx xx) from another node is not a request: an
          // EasyStart Pro sends one whenever the heater starts a multi-frame answer,
          // also to OUR requests (seen 2026-12-06). Ignore it, or every long answer
          // would pause our own diagnostics for DIAG_OTHER_TESTER_MS.
          if (msg.data_length_code >= 1 && (msg.data[0] & 0xF0) == 0x30) break;
          // Another tester's diagnostic request (EasyScan, an EasyStart Pro's workshop
          // menu; our own frames are not received back). Give way: drop our pending
          // request so its answer is not taken for ours, and stay quiet for a while.
          if (!other_tester_seen_)
            ESP_LOGI(TAG, "Another tester on 0x%03lX — diagnostics paused", (unsigned long) DIAG_REQUEST_ID);
          other_tester_seen_ = true;
          t_other_tester_    = millis();
          if (did_scan_on_) { ESP_LOGW("didscan", "another tester is talking — scan stopped"); set_did_scan(false); }
          if (diag_waiting_) {
            diag_waiting_ = false;
            t_diag_done_  = t_other_tester_;
          }
          break;

        default:
          // Any unknown ID may be a fault-reporting frame from the heater.
          // Log it verbosely so we can RE it later.
          on_unexpected_id_(msg);
          break;
      }
    }
  }
}  // handle_rx_

void EsparCanComponent::parse_0x2C4_(const twai_message_t &msg) {
  uint8_t  new_state      = msg.data[0];
  uint8_t  new_sub        = msg.data[1];
  uint8_t  new_fault_code = msg.data[2];  // D3: fault bits (0x00 = normal)
  // "Flame" follows the heating state (D1=0x09). D2 bit5 (0x20) was used
  // previously, but a second B2L (near sea level) never sets it, even under the
  // OEM EasyStart Pro, while ours (~2,100 m) sets it ~45 s into each burn.
  // Meaning of 0x20 is unconfirmed (altitude compensation is the leading
  // theory), so it's exposed separately as a diagnostic flag.
  bool     new_flame      = (new_state == HEATER_STATE_HEATING);
  bool     new_flag_0x20  = (new_sub & 0x20) != 0;
  uint16_t new_ctr        = static_cast<uint16_t>(msg.data[4]) |
                            (static_cast<uint16_t>(msg.data[5]) << 8);

  // Log every change of the D3 fault byte (diagnostic; low rate)
  if (new_fault_code != heater_fault_code_) {
    ESP_LOGW(TAG, "D3 fault byte 0x%02X -> 0x%02X (D1=0x%02X D2=0x%02X)",
             heater_fault_code_, new_fault_code, new_state, new_sub);
  }

  // Cooldown / after-run: IDLE with D2 bit3 (0x08) set and no fault code.
  // Seen for ~4 min after heating while the blower purges, then D2 -> 0x00.
  // D1=0x01 is a one-frame transition at the start/end of the after-run; it
  // counts as cooldown so the state doesn't blink UNKNOWN.
  bool new_cooldown = ((new_state == HEATER_STATE_IDLE && (new_sub & 0x08)) ||
                       new_state == HEATER_STATE_STOPPING)
                      && (new_fault_code == HEATER_FAULT_NONE);

  // While the heater idles and nothing is commanded, D5/D6 is its own room
  // temperature ((°C + 50) × 10). Once it runs it mirrors what the control unit
  // sends, so the value is only taken here (fallback for own_room_temperature_()).
  if (new_state == HEATER_STATE_IDLE && (new_sub & 0x08) == 0 && !cmd_heating_ && !cmd_fan_ &&
      new_ctr != 0xFFFE && new_ctr != 500) {
    own_room_word_ = new_ctr;
  }

  bool state_changed = (new_cooldown != cooldown_) || (new_state != heater_d1_state_) || (new_flame != flame_active_)
                     || (new_fault_code != heater_fault_code_)
                     || (new_flag_0x20 != flag_0x20_);

  // ── Active fault detection ─────────────────────────────────────────────
  if (new_state == HEATER_STATE_FAULT && heater_d1_state_ != HEATER_STATE_FAULT) {
    // First frame of fault state — command idle and report immediately
    ESP_LOGE(TAG, "HEATER FAULT detected! D1=0x0B D2=0x%02X FaultCode=0x%02X", new_sub, new_fault_code);
    post_fault_window_ = true;
    read_fault_memory();  // fetch the P-code behind it (diagnostics only)
    cmd_heating_ = false;
    cmd_fan_     = false;

    std::string fault_msg = "FAULT";
    if (new_fault_code & HEATER_FAULT_FLAME) {
      fault_msg += ":FLAME_LOSS";
      ESP_LOGE(TAG, "  Fault type: FLAME LOSS / FUEL STARVATION (D3 bit5=0x20)");
      ESP_LOGE(TAG, "  → Check: fuel line not kinked, fuel tank not empty");
    }
    if (new_fault_code & HEATER_FAULT_OVERTEMP) {
      fault_msg += ":OVERTEMP";
      ESP_LOGE(TAG, "  Fault type: OVERTEMPERATURE / EXHAUST BLOCKED (D3 bit6=0x40)");
      ESP_LOGE(TAG, "  → Check: exhaust outlet is clear");
    }
    if (new_fault_code == HEATER_FAULT_NONE) {
      fault_msg += ":UNKNOWN";
      ESP_LOGE(TAG, "  Fault type: unknown (D3=0x00, fault code not populated)");
    }
    publish_fault_(fault_msg);
  }

  // ── Post-fault code still clearing (D1=IDLE but D3 non-zero, ~26 s window) ──
  if (new_state == HEATER_STATE_IDLE && new_fault_code != HEATER_FAULT_NONE
      && heater_fault_code_ != HEATER_FAULT_NONE && post_fault_window_) {
    ESP_LOGD(TAG, "Fault code 0x%02X still clearing in IDLE (~26 s window)", new_fault_code);
  }

  // ── IDLE lock: D3≠0 in IDLE without a preceding 0x0B fault ──────────
  // Seen after every heater power interruption (D3=0x04). The heater ignores
  // HEAT/FAN until 0x54 goes non-idle → IDLE. Report it; handle_idle_lock_()
  // releases it.
  if (new_state == HEATER_STATE_IDLE && new_fault_code != HEATER_FAULT_NONE
      && !post_fault_window_ && !idle_lock_) {
    idle_lock_          = true;
    idle_lock_phase_    = 0;
    idle_lock_attempts_ = 0;
    idle_lock_gave_up_  = false;
    idle_lock_next_try_ = millis() + IDLE_LOCK_FIRST_DELAY_MS;
    char buf[64];
    snprintf(buf, sizeof(buf), "IDLE LOCK: D3=0x%02X (heater ignoring commands)", new_fault_code);
    ESP_LOGW(TAG, "%s%s", buf, auto_clear_idle_lock_ ? " — auto-clearing" : "");
    publish_fault_(buf);
  }

  if (new_state == HEATER_STATE_IDLE && new_fault_code == HEATER_FAULT_NONE
      && heater_fault_code_ != HEATER_FAULT_NONE) {
    if (idle_lock_) {
      ESP_LOGI(TAG, "IDLE lock released after %u attempt(s)", (unsigned) idle_lock_attempts_);
    } else {
      ESP_LOGI(TAG, "Fault code cleared — heater returned to normal IDLE");
    }
    idle_lock_         = false;
    idle_lock_phase_   = 0;
    post_fault_window_ = false;
    publish_fault_("OK");
  }

  heater_fault_code_ = new_fault_code;

  // ── Error tracking: startup state transitions ──────────────────────
  if (new_state == HEATER_STATE_STARTUP && heater_d1_state_ != HEATER_STATE_STARTUP) {
    // Just entered startup — start the watchdog
    startup_enter_ms_ = millis();
    ESP_LOGD(TAG, "Heater entering STARTUP state");
  }

  if (heater_d1_state_ == HEATER_STATE_STARTUP && new_state != HEATER_STATE_STARTUP) {
    // Left startup
    startup_enter_ms_ = 0;
    if (new_state == HEATER_STATE_IDLE && cmd_heating_) {
      // Went STARTUP → IDLE while we wanted HEAT → failed start
      failed_start_count_++;
      ESP_LOGW(TAG, "STARTUP → IDLE without HEATING — failed start #%u", failed_start_count_);
      if (failed_start_count_ >= MAX_FAILED_STARTS) {
        locked_out_  = true;
        cmd_heating_ = false;
        cmd_fan_     = false;
        publish_fault_("LOCKOUT: max failed starts — power-cycle heater to reset");
        ESP_LOGE(TAG, "Heater locked out after %u consecutive failed starts", failed_start_count_);
      } else {
        publish_fault_("Failed start #" + std::to_string(failed_start_count_));
      }
    }
  }

  // ── Confirm heating started ────────────────────────────────────────
  if (new_state == HEATER_STATE_HEATING && waiting_heat_confirm_) {
    waiting_heat_confirm_ = false;
    failed_start_count_   = 0;  // successful start resets the counter
    ESP_LOGI(TAG, "Heating confirmed (D1=0x09) — flag 0x20: %s", new_flag_0x20 ? "set" : "clear");
  }

  bool was_active = heater_active_();

  heater_d1_state_ = new_state;
  flame_active_    = new_flame;
  flag_0x20_       = new_flag_0x20;
  cooldown_        = new_cooldown;

  // Read the diagnostics once more right after a run, so the entities end on their
  // resting values instead of the last cooldown sample, and check the fault memory.
  if (was_active && !heater_active_()) read_fault_memory();

  // ── Publish to sensors on state change ────────────────────────────
  if (state_changed) {
    const char *state_str =
      (new_state == HEATER_STATE_HEATING) ? "HEATING" :
      (new_state == HEATER_STATE_FAN)     ? "FAN"     :
      new_cooldown                        ? "COOLDOWN" :
      (new_state == HEATER_STATE_IDLE)    ? "IDLE"    :
      (new_state == HEATER_STATE_STARTUP) ? "STARTUP" :
      (new_state == HEATER_STATE_FAULT)   ? "FAULT"   :
      (new_state == HEATER_STATE_INIT)    ? "INIT"    : "UNKNOWN";

    ESP_LOGI(TAG, "Heater state: %s | Burning: %s | Flag0x20: %s | Echo: %u",
      state_str, new_flame ? "ON" : "off", new_flag_0x20 ? "set" : "clear", new_ctr);
    if (strcmp(state_str, "UNKNOWN") == 0) {
      ESP_LOGW(TAG, "Unmapped 0x2C4 state — raw D1-D4: %02X %02X %02X %02X",
               msg.data[0], msg.data[1], msg.data[2], msg.data[3]);
    }

    if (heater_state_sensor_) heater_state_sensor_->publish_state(state_str);
    if (flame_sensor_)         flame_sensor_->publish_state(new_flame);
    if (flag_0x20_sensor_)     flag_0x20_sensor_->publish_state(new_flag_0x20);
  }
}

// Mark the heater as alive. Called for both the 0x625 heartbeat and 0x2C4 status
// frames, so connection detection survives on variants (e.g. diesel D2L) where the
// 0x625 heartbeat ID or cadence differs from the B2L this was originally built on.
void EsparCanComponent::note_heater_alive_() {
  // Update timestamp FIRST so the timeout check in loop() never sees a stale value
  // even if publish_state() callbacks re-enter loop logic synchronously.
  { uint32_t t = millis(); if ((t - heater_last_seen_) > DIAG_BUS_AWAKE_MS) bus_awake_since_ = t; heater_last_seen_ = t; }
  if (!heater_connected_) {
    heater_connected_   = true;
    failed_start_count_ = 0;   // fresh connection resets failure counter
    locked_out_         = false;
    ESP_LOGI(TAG, "Heater alive (heartbeat/status) — connected");
    if (connected_sensor_) connected_sensor_->publish_state(true);
    if (fault_sensor_)     fault_sensor_->publish_state("OK");
  }
}

// Log unexpected CAN IDs for future RE analysis.
// Note: fault states are encoded in 0x2C4 D1=0x0B + D3 (not a separate frame ID).
void EsparCanComponent::on_unexpected_id_(const twai_message_t &msg) {
  ESP_LOGD(TAG,
    "Unexpected CAN ID 0x%03lX [%u]: %02X %02X %02X %02X %02X %02X %02X %02X",
    (unsigned long)msg.identifier, msg.data_length_code,
    msg.data[0], msg.data[1], msg.data[2], msg.data[3],
    msg.data[4], msg.data[5], msg.data[6], msg.data[7]);

  // Publish to fault sensor so HA can capture the raw info
  if (fault_sensor_) {
    char buf[64];
    snprintf(buf, sizeof(buf), "Unknown ID 0x%03lX: %02X %02X %02X %02X",
      (unsigned long)msg.identifier,
      msg.data[0], msg.data[1], msg.data[2], msg.data[3]);
    fault_sensor_->publish_state(buf);
  }
}

// =============================================================================
// UDS DIAGNOSTICS — read-only, ReadDataByIdentifier (0x22) and
// ReadDTCInformation (0x19) on 0x7A0, answers on 0x73C (ISO-TP)
// =============================================================================
// The heater answers standard UDS requests in every state (idle, fan, heating,
// cooldown). One sweep reads each identifier a configured entity needs, one
// request at a time. Sweeps run every diagnostics update_interval while the
// heater is active and once a minute while it idles. Nothing is sent while the
// heater is not connected. In CAN standby nothing is sent either, unless
// diagnostics in_standby is set: then the requests (on 0x7A0, an ID no controller
// uses) go out only while the heater's frames keep coming, so they never wake a
// sleeping bus. After another tester's request (EasyScan, a Pro's workshop menu)
// the component stays quiet for a while. Nothing is written, reset or cleared.
// Identifiers and scalings: docs/uds-diagnostics.md.

// Whether this item should be requested in the current sweep.
bool EsparCanComponent::diag_wanted_(uint8_t item, uint32_t now) const {
  if (diag_unsupported_ & (1u << item)) return false;
  switch (item) {
    case DIAG_FLAME:        return flame_detected_sensor_ || combustion_state_sensor_;
    case DIAG_TEMPERATURES: return flame_temperature_sensor_ || intake_temperature_sensor_ || needs_intake_();
    case DIAG_VOLTAGE:      return supply_voltage_sensor_ != nullptr;
    case DIAG_FUEL_PUMP:    return fuel_pump_frequency_sensor_ != nullptr;
    case DIAG_GLOW_PLUG:    return glow_plug_sensor_ || glow_plug_power_sensor_;
    case DIAG_PHASE:        return true;  // also shows the control pause in the climate action
    case DIAG_BLOWER:       return blower_level_sensor_ != nullptr;
    case DIAG_FUEL:         return fuel_rate_sensor_ || fuel_total_sensor_;
    case DIAG_POWER_DEMAND: return power_demand_sensor_ != nullptr;
    case DIAG_BURN_TIME:    return burn_time_sensor_ != nullptr;
    case DIAG_REGULATION:   return heater_setpoint_sensor_ || heater_temperature_sensor_;
    case DIAG_ECU_TEMP:     return control_unit_temperature_sensor_ != nullptr;
    case DIAG_PRESSURE:     return air_pressure_sensor_ != nullptr;
    case DIAG_COUNTERS: {
      bool any = operating_hours_sensor_ != nullptr;
      for (const auto *s : band_hours_sensor_) any = any || s != nullptr;
      return any && (!diag_hours_read_ || (now - t_diag_hours_last_) >= DIAG_HOURS_INTERVAL_MS);
    }
    case DIAG_STARTS:       return start_stop_count_sensor_ != nullptr;
    case DIAG_PUMP_STROKES: return fuel_pump_strokes_sensor_ != nullptr;
    case DIAG_SW_VERSION:   return software_version_sensor_ && !(diag_read_once_ & (1u << item));
    case DIAG_HW_VERSION:   return hardware_version_sensor_ && !(diag_read_once_ & (1u << item));
    case DIAG_PART_NUMBER:  return part_number_sensor_ && !(diag_read_once_ & (1u << item));
    case DIAG_FAULT_MEMORY: return fault_memory_sensor_ && diag_fault_read_requested_;
    default:                return false;
  }
}

void EsparCanComponent::handle_diagnostics_(uint32_t now) {
  if (!diag_active_()) return;

  if (other_tester_seen_ && (now - t_other_tester_) >= DIAG_OTHER_TESTER_MS) {
    other_tester_seen_ = false;
    ESP_LOGI(TAG, "Other tester gone — diagnostics resume");
  }

  if (!diag_may_send_(now)) {
    // Nothing to ask; start with a full sweep once the heater is back
    diag_waiting_              = false;
    diag_sweep_active_         = false;
    diag_sweep_requested_      = true;
    diag_fault_read_requested_ = true;
    return;
  }

  if (diag_waiting_) {
    if ((now - t_diag_request_) < DIAG_TIMEOUT_MS) return;
    diag_waiting_ = false;
    t_diag_done_  = now;
    ESP_LOGD(TAG, "Diagnostics: no answer to %02X %04X",
             diag_pending_ == DIAG_FAULT_MEMORY ? UDS_READ_DTC : UDS_READ_DATA, DIAG_DIDS[diag_pending_]);
    if (diag_timeouts_ < DIAG_MAX_TIMEOUTS && ++diag_timeouts_ == DIAG_MAX_TIMEOUTS)
      ESP_LOGW(TAG, "Diagnostics: heater does not answer on 0x%03lX — retrying once a minute",
               (unsigned long) DIAG_RESPONSE_ID);
  }

  if (!diag_sweep_active_) {
    bool fast = heater_active_() && diag_timeouts_ < DIAG_MAX_TIMEOUTS;
    uint32_t interval = fast ? diag_interval_ms_ : DIAG_IDLE_INTERVAL_MS;
    if (!diag_sweep_requested_ && (now - t_diag_sweep_last_) < interval) return;
    diag_sweep_requested_ = false;
    diag_sweep_active_    = true;
    diag_sweep_pos_       = 0;
    if (refresh_on_) refresh_started_ = true;
    t_diag_sweep_last_    = now;
  }

  if ((now - t_diag_done_) < DIAG_GAP_MS) return;

  while (diag_sweep_pos_ < DIAG_ITEM_COUNT && !diag_wanted_(diag_sweep_pos_, now))
    diag_sweep_pos_++;
  if (diag_sweep_pos_ >= DIAG_ITEM_COUNT) {
    diag_sweep_active_ = false;
    if (refresh_on_ && refresh_started_) refresh_end_("done");
    return;
  }
  diag_send_request_(diag_sweep_pos_++);
}

// Whether diagnostic requests may go out now.
bool EsparCanComponent::diag_may_send_(uint32_t now) const {
  if (!heater_connected_) return false;
  if (node_scan_on_ || cand_on_ || clone_test_ || force_test_ || did_scan_on_) return false;  // never talk to the heater during a test
  if (other_tester_seen_ && (now - t_other_tester_) < DIAG_OTHER_TESTER_MS) return false;
  if (!tx_standby_) return true;
  // Standby: another controller (or nobody) is in charge. Only ask while the bus is
  // awake — a request on a sleeping bus would wake the heater and the controller.
  if (!diag_in_standby_ || (now - heater_last_seen_) >= DIAG_BUS_AWAKE_MS) return false;
  // A Pro that wakes the bus for its error menu asks within the same second, and the
  // heater serves one tester at a time: our sweep right after a wake-up made the Pro
  // show "CAN communication error" (2026-12-06). So wait after a wake-up, and only
  // read when we woke the bus ourselves or the heater is running.
  if (refresh_on_) return true;   // we woke the bus for this read: no need to wait
  if ((now - bus_awake_since_) < DIAG_WAKE_SETTLE_MS) return false;
  return wake_hb_on_ || heater_active_();
}

// Diagnostic frames on 0x7A0. In CAN standby send_frame_() is muted, so with
// in_standby they are sent here directly (only 0x7A0, never a controller ID).
void EsparCanComponent::send_diag_frame_(const uint8_t *d) {
  if (!tx_standby_) {
    send_frame_(DIAG_REQUEST_ID, d, 8);
    return;
  }
  if (!diag_in_standby_) return;
  twai_message_t msg = {};
  msg.identifier       = DIAG_REQUEST_ID;
  msg.data_length_code = 8;
  for (int i = 0; i < 8; i++) msg.data[i] = d[i];
  twai_transmit(&msg, pdMS_TO_TICKS(5));
}

// ISO-TP single frame: [03][22][DID hi][DID lo]  or  [03][19][02][08], padded with AA
void EsparCanComponent::diag_send_request_(uint8_t item) {
  uint16_t did = DIAG_DIDS[item];
  uint8_t  sid = (item == DIAG_FAULT_MEMORY) ? UDS_READ_DTC : UDS_READ_DATA;
  const uint8_t d[8] = {0x03, sid, static_cast<uint8_t>(did >> 8), static_cast<uint8_t>(did & 0xFF),
                        DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD};
  send_diag_frame_(d);
  diag_pending_   = item;
  diag_waiting_   = true;
  diag_expected_  = 0;
  diag_len_       = 0;
  t_diag_request_ = millis();
}

// Reassemble the ISO-TP answer (single frame, or first frame + consecutive frames).
void EsparCanComponent::handle_diag_frame_(const twai_message_t &msg) {
  if (!diag_waiting_) return;  // late or unsolicited — e.g. another tester on the bus

  const uint8_t *b   = msg.data;
  uint8_t        dlc = msg.data_length_code;

  switch (b[0] >> 4) {
    case 0x0: {  // single frame
      uint8_t len = b[0] & 0x0F;
      if (len == 0 || len > dlc - 1) return;
      diag_process_response_(b + 1, len);
      break;
    }

    case 0x1: {  // first frame — ask for the rest
      diag_expected_ = (static_cast<uint16_t>(b[0] & 0x0F) << 8) | b[1];
      if (diag_expected_ > DIAG_BUF_SIZE || dlc < 8) {
        ESP_LOGW(TAG, "Diagnostics: answer to %04X too long (%u bytes)", DIAG_DIDS[diag_pending_], diag_expected_);
        diag_waiting_ = false;
        t_diag_done_  = millis();
        return;
      }
      diag_len_ = 6;
      for (int i = 0; i < 6; i++) diag_buf_[i] = b[2 + i];
      diag_next_seq_ = 1;
      // Flow control: send all remaining frames, 20 ms apart
      const uint8_t fc[8] = {0x30, 0x00, 0x14, DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD};
      send_diag_frame_(fc);
      break;
    }

    case 0x2: {  // consecutive frame
      if (diag_expected_ == 0 || (b[0] & 0x0F) != diag_next_seq_) return;
      diag_next_seq_ = (diag_next_seq_ + 1) & 0x0F;
      for (int i = 1; i < dlc && diag_len_ < diag_expected_; i++) diag_buf_[diag_len_++] = b[i];
      if (diag_len_ >= diag_expected_) diag_process_response_(diag_buf_, diag_expected_);
      break;
    }

    default:
      break;
  }
}

// data = UDS payload: [62][DID hi][DID lo][values...]  or  [59][02][mask][DTCs...]  or  [7F][SID][NRC]
// Bytes after the length announced by ISO-TP are leftovers from the heater's buffer.
void EsparCanComponent::diag_process_response_(const uint8_t *data, uint16_t len) {
  uint16_t did = DIAG_DIDS[diag_pending_];
  uint8_t  sid = (diag_pending_ == DIAG_FAULT_MEMORY) ? UDS_READ_DTC : UDS_READ_DATA;

  if (len >= 3 && data[0] == 0x7F && data[1] == sid) {
    if (data[2] == 0x78) return;  // response pending — keep waiting
    ESP_LOGW(TAG, "Diagnostics: heater rejects %02X %04X (NRC 0x%02X) — not asking again", sid, did, data[2]);
    diag_unsupported_ |= (1u << diag_pending_);
    diag_waiting_  = false;
    diag_timeouts_ = 0;
    t_diag_done_   = millis();
    return;
  }

  // Positive answer = service id + 0x40. A DTC answer echoes the sub-function,
  // then the heater's status availability mask, so only byte 1 is comparable.
  if (len < 3 || data[0] != (sid | 0x40) || data[1] != (did >> 8)) return;
  if (sid == UDS_READ_DATA && (len < 4 || data[2] != (did & 0xFF))) return;

  diag_waiting_  = false;
  diag_timeouts_ = 0;
  t_diag_done_   = millis();

  const uint8_t *v = data + 3;
  uint16_t       n = len - 3;
  auto u16be = [v](uint16_t i) -> uint16_t { return (static_cast<uint16_t>(v[i]) << 8) | v[i + 1]; };
  auto u32be = [v](uint16_t i) -> uint32_t {
    return (static_cast<uint32_t>(v[i]) << 24) | (static_cast<uint32_t>(v[i + 1]) << 16) |
           (static_cast<uint32_t>(v[i + 2]) << 8) | v[i + 3];
  };

  switch (diag_pending_) {
    case DIAG_FLAME:
      // Byte 0: 00 = no flame, 01 = flame (~70 s after the heat command, off 4 s after stop).
      if (flame_detected_sensor_) flame_detected_sensor_->publish_state(v[0] != 0);
      // Byte 1: 01 = no fuel, 02 = fuel pump running (ignition and burning on the Airtronic;
      // the Hydronic S3 also reports 03 while burning).
      if (combustion_state_sensor_ && n >= 2) {
        const char *state = (v[1] == 0x01) ? "No fuel" : (v[1] == 0x02) ? "Fuel on" :
                            (v[1] == 0x03) ? "Burning" : nullptr;
        if (state) {
          combustion_state_sensor_->publish_state(state);
        } else {
          char buf[8];
          snprintf(buf, sizeof(buf), "0x%02X", v[1]);
          combustion_state_sensor_->publish_state(buf);
        }
      }
      break;

    case DIAG_TEMPERATURES:
      // uint16 words, °C = v/100 − 50, FFFF = not fitted.
      // Word 1 = flame sensor, word 2 = intake air.
      if (n >= 2 && flame_temperature_sensor_) {
        uint16_t raw = u16be(0);
        flame_temperature_sensor_->publish_state(raw == 0xFFFF ? NAN : raw / 100.0f - 50.0f);
      }
      if (n >= 4) {
        uint16_t raw = u16be(2);
        intake_temp_c_ = (raw == 0xFFFF) ? NAN : raw / 100.0f - 50.0f;
        t_intake_      = millis();
        if (intake_temperature_sensor_) intake_temperature_sensor_->publish_state(intake_temp_c_);
        if (needs_intake_()) publish_room_temperature_();
      }
      break;

    case DIAG_VOLTAGE:
      if (n >= 2 && supply_voltage_sensor_) supply_voltage_sensor_->publish_state(u16be(0) / 10.0f);
      break;

    case DIAG_FUEL_PUMP:
      // × 0.1 Hz: 1.4 Hz at ignition, 3–4 Hz while burning
      if (fuel_pump_frequency_sensor_) fuel_pump_frequency_sensor_->publish_state(v[0] / 10.0f);
      break;

    case DIAG_GLOW_PLUG:
      // uint16, likely 0.1 W (unit as on the Hydronic S3): 0 = off, ~105–116 W during ignition
      if (n >= 2 && glow_plug_sensor_) glow_plug_sensor_->publish_state(u16be(0) != 0);
      if (n >= 2 && glow_plug_power_sensor_) glow_plug_power_sensor_->publish_state(u16be(0) / 10.0f);
      break;

    case DIAG_PHASE: {
      if (n >= 2) {
        diag_phase_   = v[1];
        t_diag_phase_ = millis();
      }
      // Bytes 2–4 (while starting) or 5–7 (in cooldown): step number and the
      // seconds spent in it × 100. Both groups are zero while burning steadily.
      if (n >= 8) {
        bool in_cooldown = v[5] != 0 || v[6] != 0 || v[7] != 0;
        if (phase_step_sensor_) phase_step_sensor_->publish_state(in_cooldown ? v[5] : v[2]);
        if (phase_time_sensor_) phase_time_sensor_->publish_state(u16be(in_cooldown ? 6 : 3) / 100.0f);
      }
      // Byte 1 = phase. 0x14, 0x1E and 0x28 match the Hydronic S3; the start-up and
      // ignition steps are named after what the other values did while they were active.
      if (n < 2 || !combustion_phase_sensor_) break;
      const char *name =
        (v[1] == 0x00) ? "Off" :
        (v[1] == 0x04 || v[1] == 0x0F || v[1] == 0x10) ? "Startup" :  // ~5 s each, before the glow plug
        (v[1] == 0x07) ? "Pre-glow" :       // glow plug on, fuel pump still off
        (v[1] == 0x08) ? "Ignition" :       // fuel pump starts
        (v[1] == 0x09) ? "Flame ramp-up" :  // flame detected, glow plug turns off
        (v[1] == 0x14) ? "Burning" :
        (v[1] == 0x1E) ? "Cooldown" :
        (v[1] == 0x28) ? "Control pause" :  // heat requested, setpoint reached: no flame (0x2C4 still says HEATING)
        (v[1] == 0xD2) ? "Ventilation" : nullptr;
      if (name) {
        combustion_phase_sensor_->publish_state(name);
      } else {
        char buf[8];
        snprintf(buf, sizeof(buf), "0x%02X", v[1]);
        combustion_phase_sensor_->publish_state(buf);
      }
      break;
    }

    case DIAG_BLOWER:
      // uint16 with an offset of 20000, unit unknown: 0 = stopped, ~1100 fan only, up to ~4560 heating
      if (n >= 2 && blower_level_sensor_) {
        uint16_t raw = u16be(0);
        blower_level_sensor_->publish_state(raw > BLOWER_LEVEL_OFFSET ? raw - BLOWER_LEVEL_OFFSET : 0);
      }
      break;

    case DIAG_FUEL:
      // Byte 1 = fuel rate in µl/s (72 at 4.0 Hz = 0.26 l/h, the B2L's rated maximum).
      // Bytes 2–5 = total fuel in whole litres, bytes 6–9 = nanolitres of the current litre.
      if (fuel_rate_sensor_ && n >= 2) fuel_rate_sensor_->publish_state(v[1] * 3.6f / 1000.0f);
      if (fuel_total_sensor_ && n >= 10) fuel_total_sensor_->publish_state(u32be(2) + u32be(6) / 1.0e9f);
      break;

    case DIAG_POWER_DEMAND:
      // uint16 × 0.01 %: 0 outside steady burning, 10000 at full power
      if (n >= 2 && power_demand_sensor_) power_demand_sensor_->publish_state(u16be(0) / 100.0f);
      break;

    case DIAG_BURN_TIME:
      // uint16 × 0.01 s since the flame was detected; keeps its last value after the stop
      if (n >= 2 && burn_time_sensor_) burn_time_sensor_->publish_state(u16be(0) / 100.0f);
      break;

    case DIAG_REGULATION:
      // Two uint16, both (°C + 50) × 10: the setpoint the heater works with (500 = none)
      // and the temperature it regulates on (the same value as 0x2C4 D5/D6).
      if (n >= 4) {
        uint16_t set = u16be(0);
        if (heater_setpoint_sensor_) heater_setpoint_sensor_->publish_state(set == 500 ? NAN : set / 10.0f - 50.0f);
        if (heater_temperature_sensor_) heater_temperature_sensor_->publish_state(u16be(2) / 10.0f - 50.0f);
      }
      break;

    case DIAG_ECU_TEMP:
      // Same scaling as FD01. Likely the control unit's temperature (unconfirmed).
      if (n >= 2 && control_unit_temperature_sensor_)
        control_unit_temperature_sensor_->publish_state(u16be(0) / 100.0f - 50.0f);
      break;

    case DIAG_PRESSURE:
      // uint16 × 0.1 hPa. Likely the sensor used for altitude compensation (unconfirmed).
      if (n >= 2 && air_pressure_sensor_) air_pressure_sensor_->publish_state(u16be(0) / 10.0f);
      break;

    case DIAG_COUNTERS:
      // Seven uint32, all in minutes. Word 1 counts while the heater is running (fan,
      // heating, cooldown). Words 2–7: time at 0–25 / 25–50 / 50–75 / 75–100 % power,
      // in control pause and in altitude mode.
      if (n >= 4) {
        if (operating_hours_sensor_) operating_hours_sensor_->publish_state(u32be(0) / 60.0f);
        for (uint8_t band = 0; band < 6; band++) {
          if (band_hours_sensor_[band] && n >= 8 + band * 4)
            band_hours_sensor_[band]->publish_state(u32be(4 + band * 4) / 60.0f);
        }
        diag_hours_read_   = true;
        t_diag_hours_last_ = millis();
      }
      break;

    case DIAG_STARTS:
      // uint16, +1 at every start and every burner stop
      if (n >= 2 && start_stop_count_sensor_) start_stop_count_sensor_->publish_state(u16be(0));
      break;

    case DIAG_PUMP_STROKES:
      // uint32, lifetime fuel pump strokes (~18 µl each on the B2L)
      if (n >= 4 && fuel_pump_strokes_sensor_) fuel_pump_strokes_sensor_->publish_state(u32be(0));
      break;

    case DIAG_SW_VERSION:
      if (software_version_sensor_) {
        software_version_sensor_->publish_state(std::string(reinterpret_cast<const char *>(v), n));
        diag_read_once_ |= (1u << diag_pending_);
      }
      break;

    case DIAG_HW_VERSION:
      if (hardware_version_sensor_) {
        hardware_version_sensor_->publish_state(std::string(reinterpret_cast<const char *>(v), n));
        diag_read_once_ |= (1u << diag_pending_);
      }
      break;

    case DIAG_PART_NUMBER:
      // Six BCD bytes (20 20 29 01 50 01 → 20.2029.01.5001) and a two-character index
      if (n >= 6 && part_number_sensor_) {
        char buf[24];
        int pos = snprintf(buf, sizeof(buf), "%02X.%02X%02X.%02X.%02X%02X", v[0], v[1], v[2], v[3], v[4], v[5]);
        if (n >= 8) snprintf(buf + pos, sizeof(buf) - pos, " %c%c", v[6], v[7]);
        part_number_sensor_->publish_state(buf);
        diag_read_once_ |= (1u << diag_pending_);
      }
      break;

    case DIAG_FAULT_MEMORY: {
      // 4 bytes per entry: 3 bytes code (00 01 15 → P000115), 1 byte status (bit0 = active now)
      diag_fault_read_requested_ = false;
      if (!fault_memory_sensor_) break;
      std::string list;
      for (uint16_t i = 0; i + 4 <= n; i += 4) {
        char buf[20];
        snprintf(buf, sizeof(buf), "P%02X%02X%02X%s", v[i], v[i + 1], v[i + 2], (v[i + 3] & 0x01) ? " (active)" : "");
        if (!list.empty()) list += ", ";
        list += buf;
      }
      ESP_LOGI(TAG, "Fault memory: %s", list.empty() ? "empty" : list.c_str());
      fault_memory_sensor_->publish_state(list.empty() ? "None" : list);
      break;
    }

    default:
      break;
  }
}

// =============================================================================
// TX — TRANSMIT CONTROLLER FRAMES
// =============================================================================

void EsparCanComponent::send_frame_(uint32_t id, const uint8_t *data, uint8_t len, bool ext) {
  if (tx_standby_) return;  // CAN TX suspended — OEM tool may be connected
  if (unit2_ids_ && !ext) {     // control unit 2: own ID block
    if (id >= 0x54 && id <= 0x6D) id += 0x9C;
    else if (id == 0x10A) id = 0x10B;
  }
  twai_message_t msg = {};
  msg.identifier       = id;
  msg.extd             = ext ? 1 : 0;
  msg.data_length_code = len;
  for (int i = 0; i < len && i < 8; i++) msg.data[i] = data[i];
  twai_transmit(&msg, pdMS_TO_TICKS(5));
}

// Called from YAML switch lambda (Espar CAN Standby).
// Suspending TX lets a real EasyStart Pro / EasyScan share the bus: the WeAct
// emulates the Pro (same CAN IDs); both transmitting has been seen to trigger
// fault P000342 ("invalid configuration — check ADR coding").
// Resuming triggers a fresh init burst to re-establish the handshake.
void EsparCanComponent::set_tx_standby(bool s) {
  if (s == tx_standby_) return;
  tx_standby_ = s;
  if (s) {
    ESP_LOGI(TAG, "CAN TX standby ON — all outbound frames suspended");
    if (foreign_fault_published_) { foreign_fault_published_ = false; publish_fault_("OK"); }
    // Drop command state so we re-sync cleanly on resume
    cmd_heating_      = false;
    cmd_fan_          = false;
  } else {
    ESP_LOGI(TAG, "CAN TX standby OFF — re-running init burst");
    // Re-arm other-controller detection: if a controller was seen during
    // standby and is still talking, its next frame raises the fault now that
    // the WeAct is transmitting again.
    foreign_ctrl_present_ = false;
    restart_handshake_();
  }
}

// Re-establish connection with the heater (fresh init burst on next loop).
void EsparCanComponent::restart_handshake_() {
  heater_connected_ = false;
  init_done_        = false;
  t_init_last_      = millis() - INIT_RESEND_MS;  // fire immediately next loop
}

// Controller identity. See docs/protocol-reference.md (0x60D).
void EsparCanComponent::set_controller_id(uint32_t id24) {
  uint8_t a = (id24 >> 16) & 0xFF, b = (id24 >> 8) & 0xFF, c = id24 & 0xFF;
  if (a == ctrl_id_[0] && b == ctrl_id_[1] && c == ctrl_id_[2]) return;
  ctrl_id_[0] = a; ctrl_id_[1] = b; ctrl_id_[2] = c;
  ESP_LOGW(TAG, "Controller ID (0x60D D3-D5) now %02X %02X %02X — re-running init", a, b, c);
  if (driver_installed_ && !tx_standby_) restart_handshake_();
}

void EsparCanComponent::set_init_0x62_byte(uint8_t v) {
  if (v == init_62_last_) return;
  init_62_last_ = v;
  ESP_LOGW(TAG, "Init frame 0x62 D8 now 0x%02X — re-running init", v);
  if (driver_installed_ && !tx_standby_) restart_handshake_();
}

// Init burst — sent at startup and repeated every 150ms until heater responds.
// Sequence and payloads confirmed from Phase 1B RE capture.
void EsparCanComponent::send_init_burst_() {
  if (unit2_test_) return;       // unit-2 test: the Pro's settings stay the Pro's
  static const uint8_t d5C[] = {0x1E,0x00,0x1E,0x00,0x00,0x00,0x00,0x00};
  static const uint8_t d5D[] = {0x00,0x00,0x00,0x00,0x00,0x00,0xFE,0xFF};
  static const uint8_t d5E[] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
  const uint8_t d62[] = {0x12,0x00,0x00,0x00,0x00,0x00,0x00,init_62_last_};
  // 0x63: D1 = temperature offset ((raw − 50) / 10 °C), D2 = sensor selection
  // (01 = sensor in the control unit), D4 = change counter, as the OEM control unit
  // sends it when a setting changes. D2 stays 01: the room value always comes from
  // the control unit, also when it is the heater's own intake sensor handed back —
  // "no value" (FE FF) with D2 = 00 made the heater regulate on 0 °C.
  // D3: 01 on every burst of ours; the OEM unit sends 00 while its room value is
  // still unknown (FE FF in 0x54) and 01 once it has one. 00 here is a test only.
  const uint8_t d63[] = {clone_0x63_d1_(), 0x01, static_cast<uint8_t>(d63_d3_zero_ ? 0x00 : 0x01),
                         settings_change_ctr_, 0x00, 0x00, 0x00, 0x00};
  if (d63_d3_zero_) ESP_LOGW(TAG, "Init burst: 0x63 D3 = 00 (test)");
  static const uint8_t d64[] = {0x3C,0x00,0x05,0x00,0xC8,0x00,0xFF,0x03};
  static const uint8_t d66[] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
  static const uint8_t d67[] = {0xBE,0x3E,0x27,0x00,0x01,0x1E,0x00,0x00};
  static const uint8_t d6D[] = {0x12,0x00,0x00,0x00,0x00,0x00,0x00,0xF0};
  static const uint8_t d10A[]= {0x10,0x00,0x01,0x20,0x10,0x01,0x00,0x00};

  send_frame_(0x5C, d5C, 8);
  send_frame_(0x5F, d5C, 8);   // 0x5F = same payload as 0x5C
  send_frame_(0x62, d62, 8);
  send_frame_(0x63, d63, 8);
  send_frame_(0x66, d66, 8);
  send_frame_(0x6D, d6D, 8);
  send_frame_(0x10A,d10A, 6);  // DLC=6 confirmed from capture
  send_frame_(0x5D, d5D, 8);
  send_frame_(0x5E, d5E, 8);
  send_frame_(0x60, d5D, 8);   // 0x60 = same payload as 0x5D
  send_frame_(0x61, d5E, 8);   // 0x61 = same payload as 0x5E
  send_frame_(0x64, d64, 8);
  send_frame_(0x67, d67, 8);
  send_frame_(0x68, d67, 8);
  send_frame_(0x69, d67, 8);
  send_frame_(0x6A, d67, 8);
  send_frame_(0x6B, d67, 8);
  send_frame_(0x6C, d67, 8);
}

// Controller alive heartbeat — sent every 100ms
void EsparCanComponent::send_heartbeat_() {
  if (unit2_test_ || nm_unit2_) { // unit-2 tests: we are node 0x0E, never 0x60D
    if (!tx_standby_) send_wake_heartbeat_();
    return;
  }
  uint8_t d2 = 0x10, d3 = ctrl_id_[0];
  if (pro1_test_ && clone_test_) {
    d3 |= 0x01;                                   // "running", like an awake Pro (45 / 83)
    if (rollcall_on_) {
      const int32_t left = (int32_t) (rollcall_until_ - millis());
      if (left > 0) {
        d2 = 0x11;                                // roll call
        if (left > 2000) d3 &= 0xFE;              // as the real Pro: D3 bit 0 = 0 until the last 2 s
      } else {
        rollcall_on_ = false;
        if (rollcall_settings_) settings_dirty_ = true;   // settings again at the end, like the Pro at power-up
        ESP_LOGW(TAG, "Pro n°1 test: roll call END");
      }
    }
  }
  const uint8_t d[] = {0x0D,d2,d3,ctrl_id_[1],ctrl_id_[2],0x20,0x70,0x00};
  send_frame_(0x60D, d, 8);
}

// Primary command group — sent every 200ms
// 0x54 payload encodes mode and setpoint; 0x55/56/57 are static config
void EsparCanComponent::send_command_group_() {
  uint16_t room  = room_word_();
  uint8_t ctr_lo = static_cast<uint8_t>(room & 0xFF);
  uint8_t ctr_hi = static_cast<uint8_t>((room >> 8) & 0xFF);
  // A new target on the climate entity reaches the heater with the next frame
  if (cmd_heating_) cmd_temp_c_x10_ = setpoint_word_();

  uint8_t d54[8] = {};

  if (idle_lock_phase_ == 1) {
    // IDLE-lock release pulse: FAN (heater ignores it while locked)
    d54[0] = 0x01; d54[1] = 0x02; d54[2] = 0xFE; d54[3] = 0xFF;
  } else if (idle_lock_phase_ == 2) {
    // …then back to IDLE — the non-idle → IDLE edge releases the lock
    d54[0] = 0x00; d54[1] = 0x00; d54[2] = 0xFE; d54[3] = 0xFF;
  } else if (cmd_heating_ && !locked_out_) {
    // HEAT mode — D2=0x05 (heating), D3/D4 = temperature word LE
    d54[0] = 0x01;
    d54[1] = 0x05;
    d54[2] = static_cast<uint8_t>(cmd_temp_c_x10_ & 0xFF);
    d54[3] = static_cast<uint8_t>((cmd_temp_c_x10_ >> 8) & 0xFF);
  } else if (cmd_fan_ && !locked_out_) {
    // FAN mode — D2=0x02, temp bytes fixed at 0xFE 0xFF
    d54[0] = 0x01;
    d54[1] = 0x02;
    d54[2] = 0xFE;
    d54[3] = 0xFF;
  } else {
    // IDLE — D1=0x00 D2=0x00
    d54[0] = 0x00;
    d54[1] = 0x00;
    d54[2] = 0xFE;
    d54[3] = 0xFF;
  }
  d54[4] = ctr_lo;
  d54[5] = ctr_hi;
  if (unit2_ids_) { d54[4] = 0xFF; d54[5] = 0xFF; }   // as the real unit 2 (no room value of its own)
  d54[6] = 0x00;
  d54[7] = 0x00;
  send_frame_(0x54, d54, 8);

  static const uint8_t d55[] = {0x10,0x27,0x00,0x00,0x00,0x00,0x00,0x00};
  static const uint8_t d56[] = {0x10,0x27,0x00,0x00,0x00,0x00,0x00,0x00};
  static const uint8_t d57[] = {0x00,0x00,0xFE,0xFF,0xFE,0xFF,0x00,0x00};
  send_frame_(0x55, d55, 8);
  send_frame_(0x56, d56, 8);
  send_frame_(0x57, d57, 8);
}

// ── Regulation (the heater regulates) ────────────────────────────────────
void EsparCanComponent::set_room_sensor_controller(bool f) {
  if (f == room_sensor_controller_) return;
  room_sensor_controller_ = f;
  if (!driver_installed_) return;
  if (f && current_temp_sensor_ == nullptr)
    ESP_LOGW(TAG, "Room sensor → controller requested, but no current_temperature_sensor: staying on the heater's sensor");
  else if (f && !ext_temp_ok_)
    ESP_LOGW(TAG, "Room sensor → controller, but no current cabin temperature: on the heater's sensor until one arrives");
  else
    ESP_LOGI(TAG, "Room sensor → %s", f ? "controller" : "heater");
  if (!f && ext_temp_fault_published_) { ext_temp_fault_published_ = false; publish_fault_("OK"); }
  settings_change_ctr_ = settings_change_ctr_ % 3 + 1;
  settings_dirty_      = true;
  diag_sweep_requested_ = true;
  if (needs_intake_()) {
    publish_room_temperature_();
  } else {
    this->current_temperature = ext_temp_c_;
    this->publish_state();
  }
}

// current_temperature_sensor is used while it has a value that is either recent or
// confirmed by a live HA connection (an HA sensor only sends changes, so a steady
// cabin temperature is not stale while HA is connected). If HA or WiFi drops, or the
// HA entity becomes unavailable, the heater's own sensor takes over: an old, cold
// value must not keep the heater at full output.
void EsparCanComponent::check_cabin_temperature_(uint32_t now) {
  if (current_temp_sensor_ == nullptr) return;
#ifdef USE_API
  if (!std::isnan(ext_temp_c_) && api::global_api_server != nullptr &&
      api::global_api_server->is_connected_with_state_subscription())
    t_ext_temp_ = now;
#endif
  bool ok = !std::isnan(ext_temp_c_) && (now - t_ext_temp_) < CABIN_TEMP_MAX_AGE_MS;
  if (ok == ext_temp_ok_) return;
  ext_temp_ok_ = ok;
  if (!room_sensor_controller_) return;  // not in use; only remembered for a later switch

  if (ok) {
    ESP_LOGI(TAG, "Cabin temperature available (%.1f °C) — regulating on it", ext_temp_c_);
    if (ext_temp_fault_published_) { ext_temp_fault_published_ = false; publish_fault_("OK"); }
    this->current_temperature = ext_temp_c_;
    this->publish_state();
  } else {
    if (std::isnan(ext_temp_c_))
      ESP_LOGW(TAG, "Cabin temperature unavailable — regulating on the heater's own sensor");
    else
      ESP_LOGW(TAG, "Cabin temperature stale (no update and no HA connection for %lu min) — regulating on the heater's own sensor",
               (unsigned long) (CABIN_TEMP_MAX_AGE_MS / 60000));
    publish_fault_("CABIN TEMP LOST — using the heater's own sensor");
    ext_temp_fault_published_ = true;
    diag_sweep_requested_     = true;  // read the intake sensor now
    publish_room_temperature_();
  }
}

// ── Max run time ─────────────────────────────────────────────────────────
void EsparCanComponent::set_max_run_time_minutes(float minutes) {
  if (std::isnan(minutes) || minutes < 0.0f) return;
  uint32_t ms = static_cast<uint32_t>(minutes * 60000.0f + 0.5f);
  if (ms == max_run_time_ms_) return;
  max_run_time_ms_ = ms;
  if (!driver_installed_) return;  // set from the config; dump_config() shows it
  if (ms == 0)
    ESP_LOGW(TAG, "Max run time → no limit");
  else
    ESP_LOGI(TAG, "Max run time → %.0f min", minutes);
  // Cohabitation: a run is on → ask the Pro for the same run with the new duration
  // (it takes the duration of a request: seen with a setpoint change, 2026-12-13).
  if (coh_enabled_ && this->mode != climate::CLIMATE_MODE_OFF) coh_control_();
}

// The heater has no run-time limit of its own: HEAT or FAN ONLY is switched off
// after max_run_time, however it was started (HA, automation, timer, lambda). The
// time counts from leaving OFF; switching between HEAT and FAN ONLY doesn't reset it.
void EsparCanComponent::check_max_run_time_(uint32_t now) {
  if (this->mode == climate::CLIMATE_MODE_OFF) {
    run_active_ = false;
    return;
  }
  if (!run_active_) {
    run_active_     = true;
    run_started_ms_ = now;
    return;
  }
  if (max_run_time_ms_ == 0 || (now - run_started_ms_) < max_run_time_ms_) return;
  ESP_LOGW(TAG, "Max run time (%lu min) reached — switching off", (unsigned long) (max_run_time_ms_ / 60000));
  run_active_ = false;
  this->mode  = climate::CLIMATE_MODE_OFF;
  apply_climate_mode_();
  this->publish_state();
}

// Setpoint sent with a HEAT command: the climate target.
uint16_t EsparCanComponent::setpoint_word_() const {
  float t = std::isnan(this->target_temperature) ? 21.0f : this->target_temperature;
  if (t < 5.0f) t = 5.0f;
  if (t > 35.0f) t = 35.0f;
  return static_cast<uint16_t>(t * 10.0f + 0.5f);
}

// The heater's own room temperature. It can't simply be told to use it — FE FF in the
// room value makes it regulate on 0 °C — so the intake sensor is read over UDS and
// handed back with the heater's own 3 K correction. Fallback: the value it reported
// itself while idle.
float EsparCanComponent::own_room_temperature_() const {
  if (!std::isnan(intake_temp_c_) && (millis() - t_intake_) < INTAKE_MAX_AGE_MS)
    return intake_temp_c_ - INTAKE_TO_ROOM_OFFSET_K;
  if (own_room_word_ != 0xFFFE) return own_room_word_ / 10.0f - 50.0f;
  return NAN;
}

// On the heater's own sensor, the climate entity shows that value.
void EsparCanComponent::publish_room_temperature_() {
  float t = own_room_temperature_();
  if (std::isnan(t)) return;
  if (std::isnan(this->current_temperature) || std::fabs(t - this->current_temperature) >= 0.1f) {
    this->current_temperature = t;
    this->publish_state();
  }
}

// Room temperature the control unit reports in 0x54 D5/D6 and 0x65 D1/D2, (°C + 50) × 10:
// current_temperature_sensor, or the heater's own sensor.
uint16_t EsparCanComponent::room_word_() const {
  if (clone_test_ && pro_room_valid_) return pro_room_word_;   // same bytes as the real Pro
  float t = room_from_controller_() ? ext_temp_c_ : own_room_temperature_();
  // Without any reading, report the setpoint itself: no heat demand rather than 0 °C
  if (std::isnan(t)) t = std::isnan(this->target_temperature) ? 21.0f : this->target_temperature;
  if (t < -40.0f) t = -40.0f;
  if (t > 80.0f) t = 80.0f;
  return static_cast<uint16_t>((t + 50.0f) * 10.0f + 0.5f);
}

// IDLE-lock release state machine. Pulses FAN for IDLE_LOCK_PULSE_MS, forces
// IDLE for IDLE_LOCK_SETTLE_MS, and retries up to IDLE_LOCK_MAX_TRIES times.
// The user's HEAT/FAN command resumes automatically once the lock clears.
void EsparCanComponent::handle_idle_lock_(uint32_t now) {
  if (!idle_lock_ || !auto_clear_idle_lock_ || tx_standby_ || !heater_connected_) {
    idle_lock_phase_ = 0;
    return;
  }
  switch (idle_lock_phase_) {
    case 0:
      if (idle_lock_attempts_ >= IDLE_LOCK_MAX_TRIES) {
        if (!idle_lock_gave_up_) {
          idle_lock_gave_up_ = true;
          ESP_LOGE(TAG, "IDLE lock not released after %u attempts — set mode Off then On, or power-cycle the heater",
                   (unsigned) idle_lock_attempts_);
          publish_fault_("IDLE LOCK: auto-clear failed — toggle Off/On or power-cycle heater");
        }
        return;
      }
      if (static_cast<int32_t>(now - idle_lock_next_try_) >= 0) {
        idle_lock_attempts_++;
        idle_lock_phase_ = 1;
        idle_lock_t_     = now;
        ESP_LOGW(TAG, "IDLE lock: release attempt %u/%u (FAN pulse → IDLE)",
                 (unsigned) idle_lock_attempts_, (unsigned) IDLE_LOCK_MAX_TRIES);
      }
      break;
    case 1:
      if (now - idle_lock_t_ >= IDLE_LOCK_PULSE_MS) { idle_lock_phase_ = 2; idle_lock_t_ = now; }
      break;
    case 2:
      if (now - idle_lock_t_ >= IDLE_LOCK_SETTLE_MS) {
        idle_lock_phase_    = 0;
        idle_lock_next_try_ = now + IDLE_LOCK_RETRY_MS;
      }
      break;
  }
}

// Another controller's frames (0x60D / 0x54–0x57) seen on the bus.
void EsparCanComponent::note_foreign_controller_(const twai_message_t &msg) {
  foreign_ctrl_last_ms_ = millis();
  // ID only comes from 0x60D. D3 bit 0 toggles on OEM controllers; mask it so the logged ID is stable
  if (msg.identifier == 0x60D) {
    foreign_ctrl_id_[0] = msg.data[2] & 0xFE; foreign_ctrl_id_[1] = msg.data[3]; foreign_ctrl_id_[2] = msg.data[4];
  }
  // Its room value (0x54 D5–D6), for the clone test
  if (msg.identifier == 0x54 && msg.data_length_code >= 6) {
    pro_room_word_  = static_cast<uint16_t>(msg.data[4] | (msg.data[5] << 8));
    pro_room_valid_ = true;
  }
  // Clone test: when the Pro powers up it asks every node to show itself (0x60D D2 bit 0,
  // NM Repeat Message Request). Answer once with our init burst, like a second unit would.
  if (clone_test_ && !clone_reannounced_ && msg.identifier == 0x60D && (msg.data[1] & 0x01)) {
    clone_reannounced_ = true;
    settings_dirty_ = true;
    ESP_LOGW(TAG, "Clone test: Pro asks nodes to show themselves (0x60D %02X %02X) — sending our init burst again",
             msg.data[0], msg.data[1]);
  }
  if (pro1_test_ && clone_test_ && !pro1_seen_other_ && msg.identifier == 0x60D && msg.data_length_code >= 5 &&
      ((msg.data[2] & 0xFE) != (ctrl_id_[0] & 0xFE) || msg.data[3] != ctrl_id_[1] || msg.data[4] != ctrl_id_[2])) {
    pro1_seen_other_ = true;
    ESP_LOGW(TAG, "Pro n°1 test: other Pro arrived (0x60D %02X %02X %02X %02X %02X) — roll call 30 s + our settings",
             msg.data[0], msg.data[1], msg.data[2], msg.data[3], msg.data[4]);
    start_roll_call(30000);
  }
  if (coh_enabled_) { foreign_ctrl_present_ = true; return; }   // the Pro is expected: unit 1
  if (foreign_ctrl_present_) return;
  foreign_ctrl_present_ = true;
  if (force_test_ || clone_test_) {
    ESP_LOGW(TAG, "%s test: other controller on bus (first frame 0x%03lX; 0x60D ID %02X %02X %02X if seen) — ignored, test goes on",
             clone_test_ ? "Clone" : "Forced FAN",
             (unsigned long) msg.identifier, foreign_ctrl_id_[0], foreign_ctrl_id_[1], foreign_ctrl_id_[2]);
    return;
  }
  if (auto_standby_) {
    // A Pro is on the bus: it is in charge. Go quiet at once (if transmitting, it
    // sends its own command, usually Off → normal cooldown) and stop trying.
    if (control_enabled_ || !tx_standby_ || pro_check_active_) {
      ESP_LOGW(TAG, "Other controller on bus (first frame 0x%03lX; 0x60D ID %02X %02X %02X if seen) — HA control disabled%s",
               (unsigned long) msg.identifier, foreign_ctrl_id_[0], foreign_ctrl_id_[1], foreign_ctrl_id_[2],
               tx_standby_ ? "" : ", handing over");
      disable_control_("Disabled - remote seen");
    } else {
      ESP_LOGI(TAG, "Other controller on bus (first frame 0x%03lX) — listening only", (unsigned long) msg.identifier);
    }
  } else if (tx_standby_) {
    ESP_LOGI(TAG, "Other controller on bus (first frame 0x%03lX; 0x60D ID %02X %02X %02X if seen) — WeAct in CAN standby", (unsigned long) msg.identifier,
             foreign_ctrl_id_[0], foreign_ctrl_id_[1], foreign_ctrl_id_[2]);
  } else {
    ESP_LOGW(TAG, "Other controller on bus (first frame 0x%03lX; 0x60D ID %02X %02X %02X if seen) while WeAct is transmitting — enable CAN Standby", (unsigned long) msg.identifier,
             foreign_ctrl_id_[0], foreign_ctrl_id_[1], foreign_ctrl_id_[2]);
    publish_fault_("OTHER CONTROLLER ON BUS — enable CAN Standby");
    foreign_fault_published_ = true;
  }
}

// ── Auto standby ─────────────────────────────────────────────────────────
void EsparCanComponent::handle_auto_standby_(uint32_t now) {
  if (pro_check_active_) {
    if (this->mode == climate::CLIMATE_MODE_OFF) {          // cancelled meanwhile
      pro_check_active_ = false;
      publish_control_status_(control_enabled_ ? "Listening" : "Disabled");
      return;
    }
    if (foreign_ctrl_present_) {                             // a Pro answered (or was already talking)
      pro_check_active_ = false;
      ESP_LOGW(TAG, "Another controller is on the bus (0x60D ID %02X %02X %02X) — HA control refused and disabled",
               foreign_ctrl_id_[0], foreign_ctrl_id_[1], foreign_ctrl_id_[2]);
      disable_control_("Disabled - remote seen");
      return;
    }
    if ((now - pro_check_start_) < PRO_CHECK_MS) return;
    pro_check_active_ = false;
    ESP_LOGI(TAG, "No other controller answered — taking control");
    set_tx_standby(false);
    apply_climate_mode_();
    auto_idle_since_ = now;
    publish_control_status_("In control");
    return;
  }
  if (tx_standby_) return;
  if (clone_test_) { auto_idle_since_ = now; return; }   // the clone stays awake
  bool busy = this->mode != climate::CLIMATE_MODE_OFF || cmd_heating_ || cmd_fan_ ||
              idle_lock_phase_ != 0 || diag_waiting_ || (heater_connected_ && heater_active_());
  if (busy) {
    auto_idle_since_ = now;
    return;
  }
  if ((now - auto_idle_since_) < AUTO_STANDBY_IDLE_MS) return;
  ESP_LOGI(TAG, "Heater idle, nothing commanded — back to CAN standby (the bus can sleep)");
  set_tx_standby(true);
  publish_control_status_(control_enabled_ ? "Listening" : "Disabled");
}

void EsparCanComponent::set_control_enabled(bool on) {
  if (!auto_standby_) return;
  if (on == control_enabled_) return;
  if (on && foreign_ctrl_present_) {
    ESP_LOGW(TAG, "HA control not enabled: another controller is talking on the bus");
    publish_control_status_("Disabled - remote seen");
    return;
  }
  if (!on) {
    disable_control_("Disabled");
    return;
  }
  control_enabled_ = true;
  ESP_LOGI(TAG, "HA control enabled");
  publish_control_status_(tx_standby_ ? "Listening" : "In control");
}

// Stop trying: no check, no command. If the node was in control, it goes quiet
// at once (a Pro on the bus takes over; without one the heater stops by itself).
void EsparCanComponent::disable_control_(const char *status) {
  control_enabled_  = false;
  pro_check_active_ = false;
  if (!tx_standby_) {
    if (foreign_ctrl_present_) {
      set_tx_standby(true);
      twai_clear_transmit_queue();
    }
    // else: switched off by hand while in control — command OFF and let the
    // normal path stop the heater (cooldown) and return to standby when idle.
  }
  if (this->mode != climate::CLIMATE_MODE_OFF) {
    this->mode = climate::CLIMATE_MODE_OFF;
    if (!tx_standby_) apply_climate_mode_();
    this->publish_state();
  }
  ESP_LOGI(TAG, "HA control disabled (%s)", status);
  publish_control_status_(status);
}

// TEST ONLY: FAN even with another controller on the bus (to watch the Pro).
void EsparCanComponent::set_force_fan_test(bool on) {
  if (on == force_test_) return;
  if (on && coh_enabled_) { ESP_LOGW(TAG, "Test refused: cohabitation is on"); return; }
  if (on) {
    if (!auto_standby_ || locked_out_) {
      ESP_LOGW(TAG, "Forced FAN test refused (%s)", locked_out_ ? "heater locked out" : "needs auto_standby");
      return;
    }
    // heater_d1_state_ == 0: no status seen since boot (bus asleep) — taken as idle
    if (heater_d1_state_ != 0 && heater_active_()) {
      ESP_LOGW(TAG, "Forced FAN test refused: heater not idle (D1=%02X%s)", heater_d1_state_, cooldown_ ? ", cooldown" : "");
      return;
    }
    force_test_       = true;
    force_test_since_ = millis();
    pro_check_active_ = false;
    ESP_LOGW(TAG, "Forced FAN test START — FAN even if another controller talks, ends after %lu s",
             (unsigned long) (FORCE_TEST_MAX_MS / 1000));
    this->mode = climate::CLIMATE_MODE_FAN_ONLY;
    set_tx_standby(false);   // clears foreign_ctrl_present_: the Pro's next frame is logged
    apply_climate_mode_();
    auto_idle_since_ = millis();
    this->publish_state();
    publish_control_status_(clone_test_ ? "Test: clone + FAN" : "Test: forced FAN");
    return;
  }
  force_test_ = false;
  this->mode  = climate::CLIMATE_MODE_OFF;
  if (clone_test_) {
    // The clone goes on, awake and commanding Off like a Pro that was switched off
    if (!tx_standby_) apply_climate_mode_();
    ESP_LOGW(TAG, "Forced FAN test END — clone goes on, commanding Off");
    this->publish_state();
    publish_control_status_("Test: clone");
    return;
  }
  if (!tx_standby_) {
    if (foreign_ctrl_present_) {
      // The Pro is there and sends its own command: go quiet, it is in charge.
      set_tx_standby(true);
      twai_clear_transmit_queue();
    } else {
      apply_climate_mode_();   // no other controller: normal OFF, standby once idle
    }
  }
  ESP_LOGW(TAG, "Forced FAN test END — %s", tx_standby_ ? "back to listening" : "OFF commanded, standby once idle");
  this->publish_state();
  publish_control_status_(tx_standby_ ? (control_enabled_ ? "Listening" : "Disabled") : "In control");
}

// TEST ONLY: forced FAN as "unit 2" (node 0x0E), see the header.
void EsparCanComponent::set_unit2_fan_test(bool on) {
  if (on) {
    if (unit2_test_) return;
    if (force_test_ || clone_test_ || node_scan_on_ || cand_on_) {
      ESP_LOGW(TAG, "Unit-2 FAN test refused: another test is running");
      return;
    }
    unit2_test_  = true;           // set first: no 0x60D / init burst from here on
    unit2_since_ = millis();
    set_force_fan_test(true);
    if (!force_test_) {            // refused (heater not idle, locked out...)
      unit2_test_ = false;
      return;
    }
    ESP_LOGW(TAG, "Unit-2 FAN test START — node 0x0E (0x60E), FAN on 0x54–0x57, no init burst, ends after %lu s",
             (unsigned long) (UNIT2_TEST_MAX_MS / 1000));
    publish_control_status_("Test: unit 2 FAN");
    return;
  }
  if (!unit2_test_ || !force_test_) return;
  unit2_end_ = millis();
  set_force_fan_test(false);       // Off (or standby if the Pro talks); unit2_test_ stays on until the loop ends it
  ESP_LOGW(TAG, "Unit-2 FAN test END — Off as node 0x0E, then listening");
}

void EsparCanComponent::send_unit2_request(const std::vector<uint8_t> &d) {
  if (!(nm_unit2_ && clone_test_ && unit2_ids_) || tx_standby_) {
    ESP_LOGW(TAG, "Unit-2 request refused: needs the unit-2 clone test with the unit-2 IDs");
    return;
  }
  if (d.size() != 8 || (d[0] != 0x09 && d[0] != 0x0C && d[0] != 0x05 && d[0] != 0x08)) { ESP_LOGW(TAG, "Unit-2 request refused: unknown code"); return; }
  tx_raw_(0xF9, d.data(), 8);
  ESP_LOGW(TAG, "Unit-2 request sent: 0xF9 %02X %02X %02X %02X", d[0], d[1], d[2], d[3]);
}

void EsparCanComponent::send_unit2_timer(uint8_t idx, uint8_t setpoint_x10, uint8_t day_mask, uint8_t h, uint8_t mi,
                                         uint8_t mode, uint8_t dur_min, bool active, uint8_t counter) {
  if (!(nm_unit2_ && clone_test_ && unit2_ids_) || tx_standby_) { ESP_LOGW(TAG, "Unit-2 timer refused: not unit 2"); return; }
  if (idx < 1 || idx > 3 || h > 23 || mi > 59 || (mode != 1 && mode != 2) || dur_min < 10 || dur_min > 120) {
    ESP_LOGW(TAG, "Unit-2 timer refused: bad value");
    return;
  }
  const uint8_t d[8] = {setpoint_x10, (uint8_t) (day_mask & 0xFE), (uint8_t) (0x20 | h), mi, mode,
                        (uint8_t) ((active ? 0x80 : 0x00) | dur_min), (uint8_t) (counter & 0x03), 0x00};
  tx_raw_(0x102 + idx, d, 8);
  ESP_LOGW(TAG, "Unit-2 timer %u: 0x%03X %02X %02X %02X %02X %02X %02X %02X %02X", idx, 0x102 + idx,
           d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
}

void EsparCanComponent::set_unit2_heat_test(bool on) {
  if (!(nm_unit2_ && clone_test_ && unit2_ids_) || tx_standby_) {
    ESP_LOGW(TAG, "Unit-2 HEAT test refused: needs the unit-2 clone test with the unit-2 IDs");
    return;
  }
  if (on) {
    this->mode = climate::CLIMATE_MODE_HEAT;
    this->target_temperature = 19.0f;   // the frame builder recomputes the word from it
    apply_mode_(true, false);
    cmd_temp_c_x10_ = 190;          // BE 00 = 19.0 degC, exactly as heard
    ESP_LOGW(TAG, "Unit-2 HEAT test: 0xF0 01 05 BE 00 (19.0 degC)");
  } else {
    this->mode = climate::CLIMATE_MODE_OFF;
    apply_mode_(false, false);
    ESP_LOGW(TAG, "Unit-2 HEAT test: back to Off");
  }
  this->publish_state();
}

void EsparCanComponent::send_pro1_raw(uint32_t id, const std::vector<uint8_t> &d) {
  if (!(pro1_test_ && clone_test_) || tx_standby_) return;
  if (!((id >= 0x5C && id <= 0x6D) || id == 0x10A) || d.empty() || d.size() > 8) return;
  tx_raw_(id, d.data(), d.size());
}

void EsparCanComponent::start_roll_call(uint32_t ms, bool with_settings) {
  if (!(pro1_test_ && clone_test_)) { ESP_LOGW(TAG, "Roll call: only during the Pro n°1 test"); return; }
  rollcall_on_    = true;
  rollcall_until_ = millis() + ms;
  rollcall_settings_ = with_settings;
  settings_dirty_ = with_settings;
  ESP_LOGW(TAG, "Pro n°1 test: roll call START (0x60D D2 = 11) for %lu s", (unsigned long) (ms / 1000));
}

// TEST ONLY (roles swapped): the board is "Pro n°1", see the header.
void EsparCanComponent::set_pro1_test(bool on) {
  if (on) {
    if (coh_enabled_) { ESP_LOGW(TAG, "Test refused: cohabitation is on"); return; }
    if (pro1_test_) return;
    if (force_test_ || clone_test_ || unit2_test_ || nm_unit2_ || node_scan_on_ || cand_on_) {
      ESP_LOGW(TAG, "Pro n°1 test refused: another test is running");
      return;
    }
    pro1_test_ = true; pro1_seen_other_ = false; rollcall_on_ = false;
    unit2_ids_ = false;             // unit 1 speaks on the unit-1 IDs
    set_clone_same_id(false);       // another Pro's identity (82 B6 09), not the real one's
    set_clone_test(true);
    if (!clone_test_) { pro1_test_ = false; return; }
    ESP_LOGW(TAG, "Pro n°1 test START — 0x60D %02X %02X %02X (running), Off + settings; roll call when another Pro shows up",
             ctrl_id_[0] | 0x01, ctrl_id_[1], ctrl_id_[2]);
    publish_control_status_("Test: Pro 1");
    return;
  }
  if (!pro1_test_) return;
  rollcall_on_ = false;
  set_clone_test(false);
  pro1_test_ = false;
  ESP_LOGW(TAG, "Pro n°1 test END");
}

// TEST ONLY: clone of the Pro's start-up, present as node 0x0E (see the header).
void EsparCanComponent::set_unit2_clone_test(bool on) {
  if (on) {
    if (nm_unit2_) return;
    if (force_test_ || clone_test_ || unit2_test_ || node_scan_on_ || cand_on_) {
      ESP_LOGW(TAG, "Unit-2 clone test refused: another test is running");
      return;
    }
    nm_unit2_ = true;               // first: no 0x60D from the very first frame
    set_clone_same_id(true);        // the Pro's settings (0x62 F0, −2 °C offset)
    set_clone_test(true);
    if (!clone_test_) { nm_unit2_ = false; set_clone_same_id(false); return; }
    ESP_LOGW(TAG, "Unit-2 clone test START — node 0x0E (0x60E), Off + 0x65 + init burst copied from the Pro, again at its roll call");
    publish_control_status_("Test: unit 2 clone");
    return;
  }
  if (!nm_unit2_ || !clone_test_) return;
  nm_unit2_end_ = millis();
  set_clone_test(false);            // nm_unit2_ stays on until the loop puts us back to listening
  ESP_LOGW(TAG, "Unit-2 clone test END");
}

// TEST ONLY: act as an awake clone of the Pro (identity, settings, room value).
void EsparCanComponent::set_clone_test(bool on) {
  if (on == clone_test_) return;
  if (on && coh_enabled_) { ESP_LOGW(TAG, "Test refused: cohabitation is on"); return; }
  if (on) {
    if (!auto_standby_ || locked_out_) {
      ESP_LOGW(TAG, "Clone test refused (%s)", locked_out_ ? "heater locked out" : "needs auto_standby");
      return;
    }
    for (int i = 0; i < 3; i++) saved_ctrl_id_[i] = ctrl_id_[i];
    saved_62_ = init_62_last_;
    clone_copy_active_ = clone_same_id_;
    if (clone_copy_active_) {
      ctrl_id_[0] = (CLONE_CTRL_ID >> 16) & 0xFF;
      ctrl_id_[1] = (CLONE_CTRL_ID >> 8) & 0xFF;
      ctrl_id_[2] = CLONE_CTRL_ID & 0xFF;
      init_62_last_ = CLONE_INIT_0X62;
    }
    clone_test_   = true;
    clone_reannounced_ = false;
    clone_since_  = millis();
    pro_check_active_ = false;
    if (pro_room_valid_) {
      ESP_LOGW(TAG, "Clone test START (%s) — 0x60D %02X %02X %02X, 0x62 D8 %02X, 0x63 D1 %02X, room word %04X (from the Pro), ends after %lu s",
               clone_copy_active_ ? "exact copy" : "other Pro", ctrl_id_[0], ctrl_id_[1], ctrl_id_[2], init_62_last_, clone_0x63_d1_(), pro_room_word_,
               (unsigned long) (CLONE_TEST_MAX_MS / 1000));
    } else {
      ESP_LOGW(TAG, "Clone test START (%s) — 0x60D %02X %02X %02X, 0x62 D8 %02X, 0x63 D1 %02X, room value NOT seen from the Pro since boot (own value used), ends after %lu s",
               clone_copy_active_ ? "exact copy" : "other Pro", ctrl_id_[0], ctrl_id_[1], ctrl_id_[2], init_62_last_, clone_0x63_d1_(),
               (unsigned long) (CLONE_TEST_MAX_MS / 1000));
    }
    if (!force_test_) this->mode = climate::CLIMATE_MODE_OFF;
    if (tx_standby_) set_tx_standby(false);   // fresh init burst with the clone identity
    else { foreign_ctrl_present_ = false; restart_handshake_(); }
    apply_climate_mode_();
    auto_idle_since_ = millis();
    this->publish_state();
    publish_control_status_(force_test_ ? "Test: clone + FAN" : "Test: clone");
    return;
  }
  clone_test_ = false;
  clone_copy_active_ = false;
  for (int i = 0; i < 3; i++) ctrl_id_[i] = saved_ctrl_id_[i];
  init_62_last_ = saved_62_;
  if (force_test_) {
    // The forced FAN test goes on, with the node's own identity again
    ESP_LOGW(TAG, "Clone test END — forced FAN goes on with the own identity");
    if (!tx_standby_) restart_handshake_();
    publish_control_status_("Test: forced FAN");
    return;
  }
  this->mode = climate::CLIMATE_MODE_OFF;
  if (!tx_standby_) {
    if (foreign_ctrl_present_) {
      set_tx_standby(true);
      twai_clear_transmit_queue();
    } else {
      apply_climate_mode_();
    }
  }
  ESP_LOGW(TAG, "Clone test END — %s", tx_standby_ ? "back to listening" : "OFF commanded, standby once idle");
  this->publish_state();
  publish_control_status_(tx_standby_ ? (control_enabled_ ? "Listening" : "Disabled") : "In control");
}

void EsparCanComponent::set_wake_node(uint8_t n) {
  if (n < 0x01 || n > 0x1F || n == 0x0D) {
    ESP_LOGW(TAG, "Presence number %02X refused (allowed 01–1F except 0D)", n);
    return;
  }
  wake_node_ = n;
  ESP_LOGW(TAG, "Presence number now %02X (0x%03X)", n, 0x600 + n);
}

void EsparCanComponent::refresh_once() {
  if (refresh_on_) return;
  refresh_on_                = true;
  refresh_started_           = false;
  refresh_since_             = millis();
  diag_sweep_requested_      = true;   // a full sweep, the fault memory included
  diag_fault_read_requested_ = true;
  diag_hours_read_           = false;
  ESP_LOGI(TAG, "Refresh: waking the bus for one read of everything");
}

void EsparCanComponent::refresh_end_(const char *why) {
  refresh_on_      = false;
  refresh_started_ = false;
  ESP_LOGI(TAG, "Refresh %s after %lu ms — the bus may sleep", why, (unsigned long) (millis() - refresh_since_));
}

void EsparCanComponent::set_wake_heartbeat(bool on) {
  if (on == wake_hb_on_) {
    if (on) wake_hb_since_ = millis();  // extend
    return;
  }
  wake_hb_on_ = on;
  if (on) {
    wake_hb_since_  = millis();
    t_wake_hb_last_ = wake_hb_since_ - INTERVAL_HEARTBEAT_MS;
  }
  ESP_LOGI(TAG, "Wake heartbeat (0x%03X) %s", 0x600 + wake_node_, on ? "ON" : "OFF");
}

void EsparCanComponent::set_node_scan(bool on) {
  if (on == node_scan_on_) return;
  if (on && coh_enabled_) { ESP_LOGW(TAG, "Test refused: cohabitation is on"); return; }
  node_scan_on_ = on;
  if (on) {
    if (node_scan_lo_ < 1) node_scan_lo_ = 1;
    if (node_scan_hi_ < node_scan_lo_) node_scan_hi_ = node_scan_lo_;
    node_scan_next_  = node_scan_lo_;
    node_scan_since_ = millis();
    node_scan_sent_  = 0;
    ESP_LOGW(TAG, "Node scan START — NM on 0x%03X..0x%03X (D1 %02X..%02X, not 0D/25), D3-D8 %s, ends after %lu s",
             0x600 + node_scan_lo_, 0x600 + node_scan_hi_, node_scan_lo_, node_scan_hi_,
             node_scan_pro_data_ ? "44 73 05 20 70 00" : "00", (unsigned long) (NODE_SCAN_MAX_MS / 1000));
  } else {
    ESP_LOGW(TAG, "Node scan END — %lu frames sent", (unsigned long) node_scan_sent_);
  }
}

// IDs the candidate test must never send on: the Pro's command and settings frames,
// the heater's frames, network management and diagnostics.
static bool cand_forbidden_(uint32_t id) {
  return id == 0 || (id >= 0x54 && id <= 0x57) || (id >= 0x5C && id <= 0x6D) || id == 0x10A ||
         (id >= 0x2C4 && id <= 0x2C6) || (id >= 0x2CE && id <= 0x2D0) || id >= 0x600;
}
static constexpr uint32_t CAND_FAN_MS  = 6000;
static constexpr uint32_t CAND_OFF_MS  = 1000;
static constexpr uint32_t CAND_GAP_MS  = 2000;
static constexpr uint32_t CAND_ERR_MAX = 20;

void EsparCanComponent::send_clock_test(uint8_t wd, uint8_t h, uint8_t mi, uint8_t se, uint8_t flags, uint8_t counter,
                                        uint8_t b5) {
  // Same layout as the Pro's 0x10A (10 00 01 20 10 01 = Mon 00:00:01, never set)
  const uint8_t d[6] = {(uint8_t) (0x10 | (wd & 0x07)), (uint8_t) (((mi & 0x3F) << 2) | (flags & 0x03)),
                        (uint8_t) ((se & 0x3F) | ((counter & 0x03) << 6)),
                        (uint8_t) (0x20 | (h & 0x1F)), 0x10, b5};
  tx_raw_(unit2_ids_ ? 0x10B : 0x10A, d, 6);   // unit 2 has its own clock ID
  ESP_LOGW(TAG, "Clock test: 0x10A/0x10B %02X %02X %02X %02X %02X %02X sent (day %u %02u:%02u:%02u)",
           d[0], d[1], d[2], d[3], d[4], d[5], wd, h, mi, se);
}

void EsparCanComponent::send_timer_test(uint8_t day_mask, uint8_t h, uint8_t mi, uint8_t dur_min, bool active,
                                        uint8_t counter) {
  // Pro layout (0x67 = timer 1): BE, weekdays, 0x20|hour, minute, mode, 0x80 active | minutes, counter, 00.
  // Factory value seen on the D2's Pro: BE 3E 27 00 01 1E 00 00 (Mo-Fr 07:00 heat 30 min, inactive).
  if (dur_min < 1 || dur_min > 30) dur_min = 10;   // test: short runs only
  const uint8_t d[8] = {0xBE, (uint8_t) (day_mask & 0xFE), (uint8_t) (0x20 | (h & 0x1F)), (uint8_t) (mi & 0x3F),
                        0x02 /* fan, never heat */, (uint8_t) ((active ? 0x80 : 0x00) | (dur_min & 0x7F)),
                        (uint8_t) (counter & 0x03), 0x00};
  tx_raw_(0x67, d, 8);
  ESP_LOGW(TAG, "Timer test: 0x67 %02X %02X %02X %02X %02X %02X %02X %02X sent (mask %02X %02u:%02u fan %u min %s)",
           d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[1], h, mi, dur_min, active ? "ACTIVE" : "inactive");
}

void EsparCanComponent::tx_raw_(uint32_t id, const uint8_t *d, uint8_t len) {
  twai_message_t msg = {};
  msg.identifier       = id;
  msg.data_length_code = len;
  memcpy(msg.data, d, len);
  twai_transmit(&msg, 0);
}

void EsparCanComponent::set_cand_fan_test(bool on) {
  if (on == cand_on_) return;
  if (on && coh_enabled_) { ESP_LOGW(TAG, "Test refused: cohabitation is on"); return; }
  if (!on) {
    cand_on_ = false;
    ESP_LOGW(TAG, "Candidate FAN test END%s", cand_success_ ? " (a candidate worked)" : "");
    return;
  }
  const uint32_t now = millis();
  if ((now - heater_last_seen_) > 1000 || heater_d1_state_ != HEATER_STATE_IDLE || node_scan_on_ ||
      force_test_ || clone_test_ || locked_out_) {
    ESP_LOGW(TAG, "Candidate FAN test refused (bus asleep, heater not Idle, or another test running)");
    return;
  }
  cand_count_ = 0;
  for (uint32_t id = cand_base_; id < 0x600 && cand_count_ < 4; id++)
    if (!cand_forbidden_(id)) cand_ids_[cand_count_++] = id;
  if (cand_count_ == 0) {
    ESP_LOGW(TAG, "Candidate FAN test refused (no allowed ID from 0x%03lX)", (unsigned long) cand_base_);
    return;
  }
  twai_status_info_t st;
  cand_err_base_ = (twai_get_status_info(&st) == ESP_OK) ? st.bus_error_count : 0;
  cand_on_ = true;
  cand_success_ = false;
  cand_idx_ = 0;
  cand_phase_ = 0;
  cand_phase_since_ = now;
  cand_t_last_ = now - 200;
  ESP_LOGW(TAG, "Candidate FAN test START — FAN on 0x%03lX (%lu s), then the next ID", (unsigned long) cand_ids_[0],
           (unsigned long) (CAND_FAN_MS / 1000));
}

void EsparCanComponent::cand_abort_(const char *why) {
  if (!cand_on_) return;
  cand_on_ = false;
  ESP_LOGE(TAG, "Candidate FAN test ABORTED on 0x%03lX: %s", (unsigned long) cand_ids_[cand_idx_], why);
}

// Every frame seen during the test: anything unexpected stops it at once.
void EsparCanComponent::cand_check_rx_(const twai_message_t &msg) {
  const uint32_t id = msg.identifier;
  const bool known = (id >= 0x54 && id <= 0x57) || (id >= 0x5C && id <= 0x6D) || id == 0x10A ||
                     (id >= 0x2C4 && id <= 0x2C6) || id == 0x60D || id == 0x625 || id == 0x73C || id == 0x7A0;
  if (!known) {
    char why[48];
    snprintf(why, sizeof(why), "unexpected frame 0x%03lX", (unsigned long) id);
    cand_abort_(why);
    return;
  }
  if (id == 0x60D && msg.data_length_code >= 3 && !(msg.data[2] & 0x01)) {
    cand_abort_("the Pro restarted");
    return;
  }
  if (id == 0x2C4 && msg.data_length_code >= 1) {
    const uint8_t d1 = msg.data[0];
    if (d1 == 0x21) {
      if (cand_phase_ == 0 && !cand_success_) {
        cand_success_ = true;
        ESP_LOGW(TAG, "Candidate FAN test: HEATER FANS with FAN on 0x%03lX — sending Off on it, then ending",
                 (unsigned long) cand_ids_[cand_idx_]);
        cand_phase_ = 1;
        cand_phase_since_ = millis();
      }
    } else if (d1 != 0x03 && d1 != 0x00) {
      char why[48];
      snprintf(why, sizeof(why), "heater state D1=%02X", d1);
      cand_abort_(why);
    }
  }
}

void EsparCanComponent::handle_cand_test_(uint32_t now) {
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && (st.bus_error_count - cand_err_base_) > CAND_ERR_MAX) {
    cand_abort_("bus errors");
    return;
  }
  const uint32_t in_phase = now - cand_phase_since_;
  const uint32_t id = cand_ids_[cand_idx_];
  if (cand_phase_ == 0 && in_phase >= CAND_FAN_MS) {
    cand_phase_ = 1; cand_phase_since_ = now;
    ESP_LOGI(TAG, "Candidate 0x%03lX: no reaction — Off on it", (unsigned long) id);
  } else if (cand_phase_ == 1 && in_phase >= CAND_OFF_MS) {
    if (cand_success_) { set_cand_fan_test(false); return; }
    cand_phase_ = 2; cand_phase_since_ = now;
  } else if (cand_phase_ == 2 && in_phase >= CAND_GAP_MS) {
    if (++cand_idx_ >= cand_count_) { set_cand_fan_test(false); return; }
    cand_phase_ = 0; cand_phase_since_ = now;
    ESP_LOGW(TAG, "Candidate FAN test: FAN on 0x%03lX", (unsigned long) cand_ids_[cand_idx_]);
  }
  if (cand_phase_ == 2 || (now - cand_t_last_) < 200) return;
  cand_t_last_ = now;
  const uint16_t room = room_word_();
  const uint8_t fan[8] = {0x01, 0x02, 0xFE, 0xFF, static_cast<uint8_t>(room & 0xFF), static_cast<uint8_t>(room >> 8), 0x00, 0x00};
  const uint8_t off[8] = {0x00, 0x00, 0xFE, 0xFF, static_cast<uint8_t>(room & 0xFF), static_cast<uint8_t>(room >> 8), 0x00, 0x00};
  tx_raw_(cand_ids_[cand_idx_], cand_phase_ == 0 ? fan : off, 8);
}

// Fills the TX queue (default 5) up to 4 frames each loop, so other frames still fit.

// ── TEST: read-only identifier scan (UDS 0x22) ─────────────────────────────
void EsparCanComponent::set_did_scan(bool on) {
  if (on == did_scan_on_) return;
  uint32_t now = millis();
  if (on) {
    if (other_tester_seen_ && (now - t_other_tester_) < 30000) {
      ESP_LOGW("didscan", "refused: another tester used 0x7A0 less than 30 s ago");
      return;
    }
    if (did_hi_ < did_lo_) did_hi_ = did_lo_;
    did_scan_on_ = true;
    did_next_ = did_lo_;
    did_waiting_ = false;
    did_exp_ = 0;
    did_hits_ = 0;
    did_timeouts_ = 0;
    t_did_done_ = t_did_wake_ = did_idle_since_ = now;
    set_wake_heartbeat(true);
    ESP_LOGW("didscan", "START %04X-%04X (read-only 0x22)", did_lo_, did_hi_);
  } else {
    did_scan_on_ = false;
    did_waiting_ = false;
    set_wake_heartbeat(false);
    ESP_LOGW("didscan", "END next=%04lX hits=%lu", (unsigned long) did_next_, (unsigned long) did_hits_);
  }
}

void EsparCanComponent::handle_did_scan_(uint32_t now) {
  if ((now - t_did_wake_) > 30000) { set_wake_heartbeat(true); t_did_wake_ = now; }
  if (!did_waiting_) {
    if ((now - heater_last_seen_) > 1000 || (now - bus_awake_since_) < 3000) {
      if ((now - did_idle_since_) > 15000) { ESP_LOGW("didscan", "bus not awake — scan stopped"); set_did_scan(false); }
      return;
    }
    did_idle_since_ = now;
    if (did_next_ > did_hi_) { set_did_scan(false); return; }
    if ((now - t_did_done_) < 4) return;
    did_cur_ = static_cast<uint16_t>(did_next_++);
    if ((did_cur_ & 0xFF) == 0) ESP_LOGI("didscan", "at %04X, hits so far %lu", did_cur_, (unsigned long) did_hits_);
    const uint8_t d[8] = {0x03, UDS_READ_DATA, static_cast<uint8_t>(did_cur_ >> 8), static_cast<uint8_t>(did_cur_ & 0xFF),
                          DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD};
    send_diag_frame_(d);
    did_waiting_ = true;
    did_exp_ = 0;
    did_len_ = 0;
    did_fc_retry_ = 0;
    t_did_req_ = t_did_rx_ = now;
    return;
  }
  if (did_exp_ > 0) {  // long answer in progress
    if ((now - t_did_rx_) > 150) {
      if (did_fc_retry_ < 30) {  // the heater may be waiting for the next flow control (a Pro's FC has block size 8)
        const uint8_t fc[8] = {0x30, 0x00, 0x02, DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD};
        send_diag_frame_(fc);
        did_fc_retry_++;
        t_did_rx_ = now;
      } else {
        ESP_LOGW("didscan", "%04X incomplete: %u of %u bytes", did_cur_, did_len_, did_exp_);
        did_waiting_ = false; did_exp_ = 0; t_did_done_ = now;
      }
    }
    return;
  }
  if ((now - t_did_req_) > 300) {
    ESP_LOGW("didscan", "%04X no answer", did_cur_);
    did_waiting_ = false; t_did_done_ = now;
    if (++did_timeouts_ >= 20) { ESP_LOGW("didscan", "20 requests without answer — scan stopped"); set_did_scan(false); }
  }
}

void EsparCanComponent::handle_did_scan_frame_(const twai_message_t &msg) {
  if (!did_waiting_) return;
  const uint8_t *b = msg.data;
  uint8_t dlc = msg.data_length_code;
  switch (b[0] >> 4) {
    case 0x0: {
      uint8_t len = b[0] & 0x0F;
      if (len == 0 || len > dlc - 1) return;
      did_scan_finish_(b + 1, len);
      break;
    }
    case 0x1: {
      if (dlc < 8) return;
      uint16_t exp = (static_cast<uint16_t>(b[0] & 0x0F) << 8) | b[1];
      if (exp > sizeof(did_buf_)) {
        ESP_LOGW("didscan", "%04X answer too long (%u bytes), first bytes %02X %02X %02X %02X %02X %02X",
                 did_cur_, exp, b[2], b[3], b[4], b[5], b[6], b[7]);
        did_waiting_ = false; t_did_done_ = millis();
        return;
      }
      did_exp_ = exp;
      did_len_ = 6;
      for (int i = 0; i < 6; i++) did_buf_[i] = b[2 + i];
      did_seq_ = 1;
      const uint8_t fc[8] = {0x30, 0x00, 0x02, DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD, DIAG_PAD};
      send_diag_frame_(fc);
      t_did_rx_ = millis();
      break;
    }
    case 0x2: {
      if (did_exp_ == 0 || (b[0] & 0x0F) != did_seq_) return;
      did_seq_ = (did_seq_ + 1) & 0x0F;
      for (int i = 1; i < dlc && did_len_ < did_exp_; i++) did_buf_[did_len_++] = b[i];
      t_did_rx_ = millis();
      did_fc_retry_ = 0;
      if (did_len_ >= did_exp_) did_scan_finish_(did_buf_, did_exp_);
      break;
    }
    default: break;
  }
}

void EsparCanComponent::did_scan_finish_(const uint8_t *data, uint16_t len) {
  if (len >= 3 && data[0] == 0x7F && data[1] == UDS_READ_DATA) {
    if (data[2] == 0x78) { t_did_req_ = millis(); return; }  // response pending
    if (data[2] != 0x31) ESP_LOGI("didscan", "%04X NRC %02X", did_cur_, data[2]);
  } else if (len >= 3 && data[0] == (UDS_READ_DATA | 0x40) && data[1] == (did_cur_ >> 8) && data[2] == (did_cur_ & 0xFF)) {
    did_hits_++;
    uint16_t n = len - 3;
    if (n == 0) ESP_LOGI("didscan", "%04X [0]", did_cur_);
    for (uint16_t off = 0; off < n; off += 24) {
      char hex[24 * 3 + 1];
      int p = 0;
      for (uint16_t i = off; i < n && i < off + 24; i++) p += snprintf(hex + p, sizeof(hex) - p, "%02X ", data[3 + i]);
      ESP_LOGI("didscan", "%04X [%u] +%u: %s", did_cur_, n, off, hex);
    }
  } else {
    return;  // not the answer to our request
  }
  did_waiting_ = false;
  did_exp_ = 0;
  did_timeouts_ = 0;
  t_did_done_ = millis();
}

void EsparCanComponent::handle_node_scan_(uint32_t now) {
  if ((now - node_scan_since_) > NODE_SCAN_MAX_MS) {
    set_node_scan(false);
    return;
  }
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK || st.state != TWAI_STATE_RUNNING) return;
  int room = 4 - static_cast<int>(st.msgs_to_tx);
  for (int guard = 0; room > 0 && guard < 16; guard++) {
    uint8_t n = node_scan_next_;
    node_scan_next_ = (n >= node_scan_hi_) ? node_scan_lo_ : static_cast<uint8_t>(n + 1);
    if (n == 0x0D || n == 0x25) continue;
    twai_message_t msg = {};
    msg.identifier       = 0x600 + n;
    msg.data_length_code = 8;
    msg.data[0] = n;
    msg.data[1] = 0x10;
    if (node_scan_pro_data_) {
      static const uint8_t ud[6] = {0x44, 0x73, 0x05, 0x20, 0x70, 0x00};
      memcpy(msg.data + 2, ud, 6);
    }
    if (twai_transmit(&msg, 0) != ESP_OK) break;
    node_scan_sent_++;
    room--;
  }
}

// Sent also in CAN standby: it controls nothing, it only keeps the bus awake.
void EsparCanComponent::send_wake_heartbeat_() {
  const uint8_t d[8] = {wake_node_, 0x10, (uint8_t) (unit2_ids_ ? 0x45 : 0x44), 0x73, 0x05, 0x20, 0x70, 0x00};
  twai_message_t msg = {};
  msg.identifier       = 0x600 + wake_node_;
  msg.data_length_code = 8;
  memcpy(msg.data, d, 8);
  twai_transmit(&msg, 0);
}

void EsparCanComponent::publish_control_status_(const char *s) {
  if (control_status_ == s) return;
  control_status_ = s;
  ESP_LOGI(TAG, "Control status: %s", s);
  if (control_status_sensor_) control_status_sensor_->publish_state(control_status_);
}

// 0x65 periodic status burst — 4 frames per group, D3 cycles 01→02→03
// Groups spaced 10s apart; frames within a group spaced 150ms apart
void EsparCanComponent::handle_status_burst_(uint32_t now) {
  if (unit2_test_) return;       // unit-2 test: 0x65 is the Pro's
  if (!burst_in_progress_) {
    if ((now - t_status_last_) >= INTERVAL_STATUS_MS) {
      burst_in_progress_ = true;
      status_burst_idx_  = 0;
      t_burst_frame_last_ = now;
    }
    return;
  }

  if ((now - t_burst_frame_last_) >= STATUS_BURST_INTV_MS || status_burst_idx_ == 0) {
    static const uint8_t d3_vals[] = {0x01, 0x02, 0x03};
    uint16_t room  = room_word_();
    uint8_t ctr_lo = static_cast<uint8_t>(room & 0xFF);
    uint8_t ctr_hi = static_cast<uint8_t>((room >> 8) & 0xFF);
    const uint8_t d65[8] = {ctr_lo, ctr_hi, d3_vals[status_seq_], 0x00, 0x00, 0x00, 0x00, 0x00};
    send_frame_(0x65, d65, 8);
    t_burst_frame_last_ = now;
    status_burst_idx_++;

    if (status_burst_idx_ >= STATUS_BURST_COUNT) {
      status_seq_        = (status_seq_ + 1) % 3;
      burst_in_progress_ = false;
      t_status_last_     = now;
    }
  }
}

// =============================================================================
// OTA SAFE STOP (#27)
// =============================================================================
// An OTA upload blocks the main loop for ~20–30 s. A heater that is busy
// (starting, heating, fan, cooldown) and loses its controller for more than
// ~15 s ends the run by itself and stores P000307 + P000440. So when an OTA
// starts with the heater busy: command IDLE (a normal stop, the heater runs
// its usual cooldown) and let a small task keep sending the heartbeat and the
// IDLE command group until the reboot. After the reboot the component starts
// in OFF anyway, so the heater is in the state the new image expects.
#ifdef USE_OTA_STATE_LISTENER
void EsparCanComponent::on_ota_global_state(ota::OTAState state, float progress, uint8_t error,
                                           ota::OTAComponent *comp) {
  if (state == ota::OTA_STARTED) {
    if (ota_keepalive_active_ || tx_standby_ || !heater_connected_) return;
    if (!cmd_heating_ && !cmd_fan_ && !heater_active_()) return;  // idle: silence is harmless
    if (foreign_ctrl_present_) return;  // another controller is in charge, don't talk over it
    ESP_LOGW(TAG, "OTA update started with the heater busy — stopping it and keeping the bus alive");
    this->mode = climate::CLIMATE_MODE_OFF;
    apply_climate_mode_();   // cmd_heating_ = cmd_fan_ = false → IDLE
    this->publish_state();
    uint16_t room = room_word_();
    ota_room_lo_ = static_cast<uint8_t>(room & 0xFF);
    ota_room_hi_ = static_cast<uint8_t>((room >> 8) & 0xFF);
    ota_keepalive_stop_   = false;
    ota_keepalive_active_ = true;
    if (xTaskCreate(ota_keepalive_task_, "espar_ota_ka", 2048, this, 5, nullptr) != pdPASS) {
      ota_keepalive_active_ = false;   // no task: fall back to the plain stop
      ESP_LOGE(TAG, "OTA keep-alive task could not be started");
    }
  } else if (state == ota::OTA_ERROR || state == ota::OTA_ABORT) {
    // Upload failed, no reboot: the main loop takes over again (still IDLE)
    if (ota_keepalive_active_) ota_keepalive_stop_ = true;
  }
}

// Heartbeat 0x60D every 100 ms, IDLE command group 0x54–0x57 every 200 ms —
// the same frames the main loop sends while OFF.
void EsparCanComponent::ota_keepalive_task_(void *arg) {
  auto *self = static_cast<EsparCanComponent *>(arg);
  const uint8_t d54[8] = {0x00, 0x00, 0xFE, 0xFF, self->ota_room_lo_, self->ota_room_hi_, 0x00, 0x00};
  static const uint8_t d55[] = {0x10,0x27,0x00,0x00,0x00,0x00,0x00,0x00};
  static const uint8_t d57[] = {0x00,0x00,0xFE,0xFF,0xFE,0xFF,0x00,0x00};
  for (uint32_t tick = 0; !self->ota_keepalive_stop_; tick++) {
    self->send_heartbeat_();
    if ((tick & 1) == 0) {
      self->send_frame_(0x54, d54, 8);
      self->send_frame_(0x55, d55, 8);
      self->send_frame_(0x56, d55, 8);   // 0x56 = same payload as 0x55
      self->send_frame_(0x57, d57, 8);
    }
    vTaskDelay(pdMS_TO_TICKS(INTERVAL_HEARTBEAT_MS));
  }
  // Drain what the heater sent meanwhile so the main loop resumes on fresh frames
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {}
  self->heater_last_seen_ = millis();
  self->ota_keepalive_active_ = false;
  vTaskDelete(nullptr);
}
#endif

// =============================================================================
// UTILITY
// =============================================================================

void EsparCanComponent::publish_fault_(const std::string &msg) {
  ESP_LOGW(TAG, "Fault: %s", msg.c_str());
  if (fault_sensor_) fault_sensor_->publish_state(msg);
}

void EsparCanComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Espar Airtronic S3 CAN Controller:");
  ESP_LOGCONFIG(TAG, "  CAN TX: GPIO%d  RX: GPIO%d  500 kbps", can_tx_pin_, can_rx_pin_);
  ESP_LOGCONFIG(TAG, "  Cabin temp unit: %s", cabin_temp_fahrenheit_ ? "fahrenheit (converting °F→°C)" : "celsius (passthrough)");
  ESP_LOGCONFIG(TAG, "  Controller ID (0x60D D3-D5): %02X %02X %02X | 0x62 D8: 0x%02X",
                ctrl_id_[0], ctrl_id_[1], ctrl_id_[2], init_62_last_);
  ESP_LOGCONFIG(TAG, "  Auto-clear IDLE lock: %s", auto_clear_idle_lock_ ? "yes" : "no");
  ESP_LOGCONFIG(TAG, "  Auto standby: %s", auto_standby_ ? "yes (listen while idle, check for another controller first)" : "no");
  ESP_LOGCONFIG(TAG, "  Regulation: heater, on %s",
                room_sensor_controller_ && current_temp_sensor_ != nullptr
                    ? "current_temperature_sensor (its own sensor while that is unavailable or stale)"
                    : "its own sensor");
  if (max_run_time_ms_ == 0)
    ESP_LOGCONFIG(TAG, "  Max run time: no limit");
  else
    ESP_LOGCONFIG(TAG, "  Max run time: %lu min", (unsigned long) (max_run_time_ms_ / 60000));
  LOG_TEXT_SENSOR("  ",    "Heater State",     heater_state_sensor_);
  LOG_BINARY_SENSOR("  ",  "Heating",          flame_sensor_);
  LOG_BINARY_SENSOR("  ",  "Status Flag 0x20", flag_0x20_sensor_);
  LOG_BINARY_SENSOR("  ",  "Heater Connected", connected_sensor_);
  LOG_TEXT_SENSOR("  ",    "Fault",            fault_sensor_);
  if (diag_enabled_) {
    ESP_LOGCONFIG(TAG, "  Diagnostics (UDS 0x%03lX → 0x%03lX, read-only): every %lus while active, %lus while idle",
                  (unsigned long) DIAG_REQUEST_ID, (unsigned long) DIAG_RESPONSE_ID,
                  (unsigned long)(diag_interval_ms_ / 1000), (unsigned long)(DIAG_IDLE_INTERVAL_MS / 1000));
    if (diag_in_standby_)
      ESP_LOGCONFIG(TAG, "  Diagnostics also in CAN standby, only while the bus is awake");
    LOG_BINARY_SENSOR("  ", "Flame Detected",      flame_detected_sensor_);
    LOG_TEXT_SENSOR("  ",   "Combustion Phase",    combustion_phase_sensor_);
    LOG_SENSOR("  ",        "Flame Temperature",   flame_temperature_sensor_);
    LOG_SENSOR("  ",        "Supply Voltage",      supply_voltage_sensor_);
    LOG_SENSOR("  ",        "Fuel Pump Frequency", fuel_pump_frequency_sensor_);
    LOG_TEXT_SENSOR("  ",   "Fault Memory",        fault_memory_sensor_);
  } else {
    ESP_LOGCONFIG(TAG, "  Diagnostics: off");
  }
}

}  // namespace espar_can
}  // namespace esphome
