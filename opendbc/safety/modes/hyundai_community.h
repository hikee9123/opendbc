#ifndef SAFETY_MODES_HYUNDAI_COMMUNITY_H
#define SAFETY_MODES_HYUNDAI_COMMUNITY_H

#include "opendbc/safety/modes/defaults.h"
#include "opendbc/safety/modes/hyundai.h"

// Classic CAN, stock longitudinal only. Preserve the platform's steering, relay,
// pedal and SCC12 checks. SCC11 provides independent MAIN and set-speed feedback.
#define COMMUNITY_MAIN_STEERING 0x4000U
#define COMMUNITY_GAP_RESUME 0x8000U
#define COMMUNITY_GAP_BUTTON 3U
#define COMMUNITY_GAP(param) (((param) >> 11) & 7U)
#define COMMUNITY_SCC(bus) HYUNDAI_SCC12_ADDR_CHECK(bus) \
  {.msg = {{0x420, (bus), 8, 50U, .ignore_checksum = true, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},

static safety_config hyundai_community_init(uint16_t param) {
  static const RxCheck radar[] = { HYUNDAI_COMMON_RX_CHECKS HYUNDAI_WHL_SPD_TCS_RX_CHECKS COMMUNITY_SCC(0) };
  static const RxCheck camera[] = { HYUNDAI_COMMON_RX_CHECKS HYUNDAI_WHL_SPD_TCS_RX_CHECKS COMMUNITY_SCC(2) };
  static const RxCheck legacy[] = { HYUNDAI_COMMON_RX_CHECKS HYUNDAI_LEGACY_WHL_SPD_TCS_RX_CHECKS COMMUNITY_SCC(0) };
  const bool is_legacy = GET_FLAG(param, 1024U);
  const bool is_camera = GET_FLAG(param, 8U);
  const unsigned int gap = COMMUNITY_GAP(param);
  if (((gap == 0U) && !GET_FLAG(param, COMMUNITY_MAIN_STEERING)) || (gap > 4U) || ((param & 0x1B4U) != 0U) ||
      (GET_FLAG(param, COMMUNITY_GAP_RESUME) && !GET_FLAG(param, COMMUNITY_MAIN_STEERING)) ||
      ((param & 3U) == 3U) || (is_legacy && is_camera)) {
    return nooutput_init(param);
  }
  safety_config ret = is_legacy ? hyundai_legacy_init(param) : hyundai_init(param);
  if (is_legacy) {
    SET_RX_CHECKS(legacy, ret);
  } else if (is_camera) {
    SET_RX_CHECKS(camera, ret);
  } else {
    SET_RX_CHECKS(radar, ret);
  }
  return ret;
}

static uint8_t hyundai_community_counter(const CANPacket_t *msg) {
  return (msg->addr == 0x420U) ? (msg->data[0] >> 4) : hyundai_get_counter(msg);
}

static bool hyundai_community_inputs_valid(bool strict_counters) {
  // The first common RX slot selects either EMS16 or E_EMS11. Require the expected pedal source.
  const bool electric = safety_setup.hyundai_ev_gas_signal || safety_setup.hyundai_hybrid_gas_signal;
  bool valid = (safety.rx_status[0].index == (electric ? 1U : 0U)) && !safety.safety_rx_checks_invalid;
  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    const RxStatus *r = &safety.rx_status[i];
    valid = valid && r->msg_seen && r->valid_checksum && r->valid_quality_flag && (!strict_counters || (r->wrong_counters == 0)) &&
            (safety_get_ts_elapsed(safety_ts, r->last_timestamp) <= 100000U);
  }
  return valid;
}

// A fresh idle -> GAP -> idle gesture can only resume a previously started MAIN session.
// Never count an interrupted press, or treat GAP as an ACC engagement button.
static void hyundai_community_gap_rx(const CANPacket_t *msg) {
  const bool buttons = msg_matches(msg, 0x4F1U, 0U);
  const uint32_t elapsed = safety_get_ts_elapsed(safety_ts, safety.community_gap_start);
  const bool recent = safety_get_ts_elapsed(safety_ts, safety.community_gap_last) <= 60000U;
  const bool eligible = safety.community_main_session && !safety.controls_allowed && !safety.community_main_active &&
                        !safety.cruise_engaged_prev && !safety.brake_pressed && !safety.gas_pressed && safety.vehicle_moving &&
                        !safety.relay_malfunction && hyundai_community_inputs_valid(false);
  if (!eligible || !recent || (safety.community_gap_held && (elapsed >= 3000000U))) {
    safety.community_gap_idle = false;
    safety.community_gap_held = false;
  }
  if (buttons) {
    safety.community_gap_last = safety_ts;
    const uint8_t switch_state = msg->data[0] & 0xFU;  // includes MAIN
    const bool idle = switch_state == 0U;
    const bool gap = switch_state == COMMUNITY_GAP_BUTTON;
    // CLU11 is the third common RX check. Reject a missing or repeated switch counter.
    const bool valid = eligible && (safety.rx_status[2].wrong_counters == 0);
    if (valid && idle && safety.community_gap_held && (elapsed >= 1000000U) && hyundai_community_inputs_valid(true)) {
      enter_controls();
      safety.community_main_active = true;
    }
    if (valid && gap && safety.community_gap_idle) {
      safety.community_gap_start = safety_ts;
      safety.community_gap_held = true;
    }
    safety.community_gap_held = safety.community_gap_held && valid && gap;
    safety.community_gap_idle = valid && idle && !safety.controls_allowed;
  }
}

static void hyundai_community_main_rx(const CANPacket_t *msg, unsigned int bus) {
  const bool buttons = msg_matches(msg, 0x4F1U, 0U);
  const bool cancel = buttons && ((msg->data[0] & 7U) == HYUNDAI_BTN_CANCEL);
  // Require clean counters at entry. During steering, rx_msg_safety_check enforces the stock
  // counter limit before this hook, including SCC12 variants that roll over at 14.
  const bool valid = !safety.brake_pressed && !cancel && !safety.relay_malfunction &&
                     hyundai_community_inputs_valid(!safety.community_main_active);
  if (!valid || safety.cruise_engaged_prev || (safety.community_main_active && !safety.controls_allowed)) {
    safety.community_main_pending = false;
    if (safety.community_main_active) {
      exit_controls();
      safety.community_main_active = false;
    }
  }
  if (safety_get_ts_elapsed(safety_ts, safety.community_main_press_ts) >= 160000U) {
    safety.community_main_pending = false;
  }
  if (buttons) {
    const bool pressed = GET_BIT(msg, 3U);
    if (pressed && safety.community_main_released && safety.community_main_off && valid &&
        !safety.cruise_engaged_prev && ((msg->data[0] & 7U) == 0U)) {
      safety.community_main_pending = true;
      safety.community_main_press_ts = safety_ts;
    }
    safety.community_main_released = !pressed;
  }
  if (msg_matches(msg, 0x420U, bus)) {
    const bool main_on = GET_BIT(msg, 0U);
    if (!main_on && safety.community_main_active) {
      exit_controls();
      safety.community_main_active = false;
    }
    if (main_on && safety.community_main_off && safety.community_main_pending && valid) {
      enter_controls();
      safety.community_main_active = true;
      safety.community_main_session = true;
    }
    if (!main_on) {
      safety.community_main_session = false;
    }
    if (main_on) {
      safety.community_main_pending = false;
    }
    safety.community_main_off = !main_on;
  }
  if (GET_FLAG(safety_setup.current_safety_param, COMMUNITY_GAP_RESUME)) {
    hyundai_community_gap_rx(msg);
  }
}

static void hyundai_community_rx(const CANPacket_t *msg) {
  const unsigned int bus = safety_setup.hyundai_camera_scc ? 2U : 0U;
  // MAIN grants lateral authority only. Keep cruise_engaged_prev tied to actual SCC12.
  // On takeover, stock ACC must qualify independently under the usual button checks.
  const bool scc12 = msg_matches(msg, 0x421U, bus);
  if (safety.community_main_active && scc12 && ((msg->data[1] & 0x60U) != 0U)) {
    safety.community_main_active = false;
    exit_controls();
  }
  if (!safety.community_main_active || !scc12) {
    hyundai_rx_hook(msg);
  }
  if (GET_FLAG(safety_setup.current_safety_param, COMMUNITY_MAIN_STEERING)) {
    hyundai_community_main_rx(msg, bus);
  }
  if (msg_matches(msg, 0x4F1U, 0U)) {
    const uint8_t physical_button = msg->data[0] & 7U;
    if ((physical_button == HYUNDAI_BTN_SET) || (physical_button == HYUNDAI_BTN_RESUME)) {
      safety.community_tracking = false;
      safety.community_fault = false;
      safety.community_expected = 0U;
    }
    safety.community_metric_idle = ((msg->data[0] & 0xFU) == 0U) && !GET_BIT(msg, 17U);
    if (((msg->data[0] & 7U) == HYUNDAI_BTN_CANCEL) && safety.cruise_engaged_prev) {
      safety.community_cancelled = true;
    }
  }
  if (msg_matches(msg, 0x386U, 0U)) {
    // Both sampled wheels must be travelling at least 30 km/h.
    safety.community_moving = ((GET_BYTES_LE(msg, 0, 2) & 0x3FFFU) >= 960U) && ((GET_BYTES_LE(msg, 6, 2) & 0x3FFFU) >= 960U);
  }
  if (msg_matches(msg, 0x421U, bus)) {
    safety.community_cruising = ((msg->data[1] >> 5) & 3U) == 1U;
    if (!safety.cruise_engaged_prev) {
      safety.community_cancelled = false;
      safety.community_tracking = false;
      safety.community_fault = false;
      safety.community_expected = 0U;
    }
  }
  const bool active = safety.community_cruising && !safety.community_cancelled && safety.controls_allowed &&
                      !safety.gas_pressed && !safety.brake_pressed && safety.community_metric_idle;
  if (!active) {
    safety.community_stable = 0U;
    safety.community_ceiling = 0U;
  }
  if (msg_matches(msg, 0x420U, bus)) {
    const uint8_t speed = msg->data[1];
    const unsigned int gap = (msg->data[2] >> 3) & 7U;
    safety.community_stopped = (msg->data[0] & 0xFU) == 9U;
    const bool usable = active && ((msg->data[0] & 0xFU) == 1U) && (gap > 0U) && (gap == COMMUNITY_GAP(safety_setup.current_safety_param)) &&
                        (speed >= 30U) && (speed <= 145U) && safety.community_moving;
    const bool changed = speed != safety.community_set_speed;
    const bool acknowledged = (safety.community_expected != 0U) && (speed == safety.community_expected);
    const bool expired = (safety.community_expected != 0U) && (safety_get_ts_elapsed(safety_ts, safety.community_last_tx) >= 1500000U);
    if (expired || (safety.community_tracking && changed && !acknowledged)) {
      safety.community_fault = true;
    }
    if (safety.community_fault || acknowledged) {
      safety.community_expected = 0U;
    }
    if (!usable || safety.community_fault || (changed && !acknowledged)) {
      safety.community_stable = 0U;
      safety.community_ceiling = 0U;
    } else if (safety.community_stable < 50U) {
      safety.community_stable++;
      if (safety.community_stable == 50U) {
        safety.community_tracking = true;
        safety.community_ceiling = speed;
      }
    }
    safety.community_set_speed = speed;
  }
}

static bool hyundai_community_tx(const CANPacket_t *msg) {
  if (safety.community_main_active && !hyundai_community_inputs_valid(false)) {
    safety.community_main_active = false;
    exit_controls();
  }
  if (msg->addr != 0x4F1U) {
    return hyundai_tx_hook(msg);
  }
  const uint8_t button = msg->data[0] & 7U;
  if (button == HYUNDAI_BTN_CANCEL) {
    const bool cancel = hyundai_tx_hook(msg);
    if (cancel) {
      safety.community_cancelled = true;
    }
    return cancel;
  }
  const bool resume = button == HYUNDAI_BTN_RESUME;
  bool valid = hyundai_community_inputs_valid(true) && !safety.community_cancelled &&
               safety.controls_allowed && safety.cruise_engaged_prev && safety.community_cruising &&
               !safety.brake_pressed && !safety.gas_pressed && safety.community_metric_idle && !GET_BIT(msg, 3U) && !GET_BIT(msg, 17U);
  if (safety.community_stopped && !safety.vehicle_moving) {
    return valid && resume && hyundai_tx_hook(msg);
  }

  // One discrete step. No second step without matching feedback from stock SCC.
  const uint8_t speed = safety.community_set_speed;
  const bool restore = resume && (speed < safety.community_ceiling) && hyundai_tx_hook(msg);
  const bool reduce = (button == HYUNDAI_BTN_SET) && (speed > 30U);
  valid = valid && !safety.community_fault && safety.community_moving && (safety.community_stable == 50U) && (safety.community_expected == 0U) &&
          (safety_get_ts_elapsed(safety_ts, safety.community_last_tx) >= 500000U) && (restore || reduce);
  if (valid) {
    safety.community_expected = resume ? (speed + 1U) : (speed - 1U);
    safety.community_last_tx = safety_ts;
  }
  return valid;
}

static const safety_hooks hyundai_community_hooks = {
  .init = hyundai_community_init,
  .rx = hyundai_community_rx,
  .tx = hyundai_community_tx,
  .get_counter = hyundai_community_counter,
  .get_checksum = hyundai_get_checksum,
  .compute_checksum = hyundai_compute_checksum,
};

#endif
