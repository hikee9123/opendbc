#ifndef SAFETY_MODES_HYUNDAI_COMMUNITY_H
#define SAFETY_MODES_HYUNDAI_COMMUNITY_H

#include "opendbc/safety/modes/defaults.h"
#include "opendbc/safety/modes/hyundai.h"

// Classic CAN, stock longitudinal only. Preserve the platform's steering, relay,
// pedal, engagement and SCC12 checks. SCC11 provides independent set-speed feedback.
#define COMMUNITY_SCC(bus) HYUNDAI_SCC12_ADDR_CHECK(bus) \
  {.msg = {{0x420, (bus), 8, 50U, .ignore_checksum = true, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},

static safety_config hyundai_community_init(uint16_t param) {
  static const RxCheck radar[] = { HYUNDAI_COMMON_RX_CHECKS HYUNDAI_WHL_SPD_TCS_RX_CHECKS COMMUNITY_SCC(0) };
  static const RxCheck camera[] = { HYUNDAI_COMMON_RX_CHECKS HYUNDAI_WHL_SPD_TCS_RX_CHECKS COMMUNITY_SCC(2) };
  static const RxCheck legacy[] = { HYUNDAI_COMMON_RX_CHECKS HYUNDAI_LEGACY_WHL_SPD_TCS_RX_CHECKS COMMUNITY_SCC(0) };
  const bool is_legacy = GET_FLAG(param, 1024U);
  const bool is_camera = GET_FLAG(param, 8U);
  const unsigned int gap = param >> 11;
  // Only the existing EV/hybrid, camera, steering limit and legacy flags are supported.
  if ((gap < 1U) || (gap > 4U) || ((param & 0x1B4U) != 0U) || ((param & 3U) == 3U) || (is_legacy && is_camera)) {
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

static void hyundai_community_rx(const CANPacket_t *msg) {
  hyundai_rx_hook(msg);
  const unsigned int bus = safety_setup.hyundai_camera_scc ? 2U : 0U;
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
    const bool usable = active && ((msg->data[0] & 0xFU) == 1U) && (gap == (safety_setup.current_safety_param >> 11)) &&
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
  // The first common RX slot selects either EMS16 or E_EMS11. Require the expected pedal source.
  const bool electric = safety_setup.hyundai_ev_gas_signal || safety_setup.hyundai_hybrid_gas_signal;
  bool valid = (safety.rx_status[0].index == (electric ? 1U : 0U)) && !safety.community_cancelled &&
               safety.controls_allowed && safety.cruise_engaged_prev && safety.community_cruising &&
               !safety.brake_pressed && !safety.gas_pressed && safety.community_metric_idle &&
               !safety.safety_rx_checks_invalid && !GET_BIT(msg, 3U) && !GET_BIT(msg, 17U);
  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    const RxStatus *r = &safety.rx_status[i];
    valid = valid && r->msg_seen && r->valid_checksum && r->valid_quality_flag && (r->wrong_counters == 0) &&
            (safety_get_ts_elapsed(safety_ts, r->last_timestamp) <= 100000U);
  }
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
