#ifndef SAFETY_MODES_SUBARU_STARTUP_H
#define SAFETY_MODES_SUBARU_STARTUP_H

#include "opendbc/safety/declarations.h"

// Experimental, opt-in startup preferences in Park or Drive. Does not replace factory
// traffic or grant general access to either multi-purpose settings message.
// Requests remain blocked in production builds without ALLOW_DEBUG.
#define SUBARU_STARTUP_AVH_ADDR 0x6BBU
#define SUBARU_STARTUP_START_STOP_ADDR 0x390U
#define SUBARU_STARTUP_ENGINE_ADDR 0x40U

static const uint32_t SUBARU_STARTUP_ADDRS[SUBARU_STARTUP_MSGS] = {
  SUBARU_STARTUP_AVH_ADDR, SUBARU_STARTUP_START_STOP_ADDR, 0x32BU, 0x174U, SUBARU_STARTUP_ENGINE_ADDR, 0x48U, 0x13AU,
};

static const uint32_t SUBARU_STARTUP_ENGINE_WINDOW_US = 120000000U;
static const uint32_t SUBARU_STARTUP_MIN_RPM = 400U;

static uint32_t subaru_startup_rpm(const uint8_t *engine_data) {
  return ((uint32_t)engine_data[2] | ((uint32_t)engine_data[3] << 8U)) & 0x1FFFU;
}

static void subaru_startup_rx(const CANPacket_t *msg) {
  SubaruStartupState *s = &safety.subaru_startup;
  if (safety_setup.subaru_startup_preferences && (msg->bus == SUBARU_ALT_BUS) && (GET_LEN(msg) == 8U)) {
    const uint32_t now = safety_ts;
    if ((msg->addr == SUBARU_STARTUP_ENGINE_ADDR) && !s->engine_seen && (subaru_startup_rpm(msg->data) >= SUBARU_STARTUP_MIN_RPM)) {
      s->engine_seen = true;
      s->engine_start = now;
    }
    if (s->engine_seen && (safety_get_ts_elapsed(now, s->engine_start) > SUBARU_STARTUP_ENGINE_WINDOW_US)) {
      s->aborted = true;
    }
    for (int i = 0; i < SUBARU_STARTUP_MSGS; i++) {
      if (msg->addr == SUBARU_STARTUP_ADDRS[i]) {
        const uint8_t old_counter = s->data[i][1] & 0xFU;
        const uint8_t new_counter = msg->data[1] & 0xFU;
        // Duplicates never refresh liveness, even before generic counter fault.
        if (!s->seen[i] || (new_counter != old_counter)) {
          s->sequential[i] = s->seen[i] && (new_counter == ((old_counter + 1U) & 0xFU));
          s->seen[i] = true;
          s->ts[i] = now;
          for (int j = 0; j < 8; j++) {
            s->data[i][j] = msg->data[j];
          }
        }
      }
    }
    if ((msg->addr == SUBARU_STARTUP_AVH_ADDR) && ((msg->data[2] & 3U) != 0U)) {
      s->done[0] = true;
    }
    if ((msg->addr == SUBARU_STARTUP_START_STOP_ADDR) && ((msg->data[6] & 0x40U) != 0U)) {
      s->done[1] = true;
    }
  }
}

static bool subaru_startup_tx(const CANPacket_t *msg) {
  SubaruStartupState *s = &safety.subaru_startup;
  const int index = (msg->addr == SUBARU_STARTUP_AVH_ADDR) ? 0 : 1;
  const uint32_t SUBARU_STARTUP_SETTLE_US = 10000000U;
  const uint32_t now = safety_ts;
  const bool avh_second = (index == 0) && (s->avh_count == 1U);
  bool allowed = safety_setup.subaru_startup_preferences && !s->aborted && !s->done[index] &&
                 (msg->bus == SUBARU_ALT_BUS) && (GET_LEN(msg) == 8U) &&
                 (safety_get_ts_elapsed(now, s->start) >= SUBARU_STARTUP_SETTLE_US) &&
                 s->engine_seen && (safety_get_ts_elapsed(now, s->engine_start) <= SUBARU_STARTUP_ENGINE_WINDOW_US) &&
                 !safety.safety_rx_checks_invalid;
  // A rejected RX frame does not invoke our RX hook. Consult the generic RX
  // status too, so a subsequent corrupt frame cannot leave a usable template.
  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    const RxStatus *status = &safety.rx_status[i];
    const CanMsgCheck *check = &safety_setup.current_safety_config.rx_checks[i].msg[status->index];
    for (int j = 0; j < SUBARU_STARTUP_MSGS; j++) {
      if (((uint32_t)check->addr == SUBARU_STARTUP_ADDRS[j]) && ((uint32_t)check->bus == SUBARU_ALT_BUS)) {
        allowed = allowed && status->valid_checksum && (status->wrong_counters == 0);
      }
    }
  }
  for (int i = 0; i < SUBARU_STARTUP_MSGS; i++) {
    const uint32_t max_age = (i == 0) ? 1500000U : 300000U;
    allowed = allowed && s->seen[i] && s->sequential[i] && (safety_get_ts_elapsed(now, s->ts[i]) <= max_age);
  }
  // Require a just-received factory template to bound counter races.
  if (avh_second) {
    const uint32_t spacing = safety_get_ts_elapsed(now, s->avh_sent);
    allowed = allowed && (spacing >= 45000U) && (spacing <= 80000U) && (s->ts[0] == s->avh_template_ts) &&
              (safety_get_ts_elapsed(now, s->ts[0]) <= 110000U);
  } else {
    allowed = allowed && (safety_get_ts_elapsed(now, s->ts[index]) <= 30000U);
  }
  const uint8_t gear = s->data[5][3];
  const bool parked = (gear == 4U) && !safety.vehicle_moving && (s->data[4][4] == 0U);
  // Only the factory preference bits are writable, never brake/steering commands.
  // Reverse/neutral/manual gears wait; forward motion does not cancel startup.
  const bool driving_away = gear == 121U;
  allowed = allowed && (parked || driving_away);
  allowed = allowed && (subaru_startup_rpm(s->data[4]) >= SUBARU_STARTUP_MIN_RPM) && ((s->data[3][2] & 8U) != 0U);
  allowed = allowed && ((s->data[0][2] & 3U) == 0U) && ((s->data[1][6] & 0x40U) == 0U);
  allowed = allowed && ((index == 0) ? ((s->data[2][5] & 0x20U) == 0U) : (s->data[3][4] == 0U));

  const int request_byte = (index == 0) ? 2 : 6;
  const uint8_t request_bit = (index == 0) ? 2U : 0x40U;
  uint8_t expected_checksum = (uint8_t)((msg->addr & 0xFFU) + (msg->addr >> 8U));
  for (int i = 1; i < 8; i++) {
    uint8_t expected = s->data[index][i];
    if (i == 1) {
      expected = (expected & 0xF0U) | ((expected + (avh_second ? 2U : 1U)) & 0xFU);
    } else if (i == request_byte) {
      expected |= request_bit;
    } else {
      // All unrelated bits must exactly match the most recent factory frame.
    }
    allowed = allowed && (msg->data[i] == expected);
    expected_checksum += expected;
  }
  allowed = allowed && (msg->data[0] == expected_checksum);
  if (allowed) {
    if ((index == 0) && !avh_second) {
      s->avh_count = 1U;
      s->avh_sent = now;
      s->avh_template_ts = s->ts[0];
    } else {
      s->done[index] = true;  // at most one press; never retry a toggle
    }
  }
  return allowed;
}

#endif  // SAFETY_MODES_SUBARU_STARTUP_H
