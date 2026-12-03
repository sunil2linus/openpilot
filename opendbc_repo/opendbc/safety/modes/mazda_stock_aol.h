#pragma once

static bool mazda_aol_enabled = false;
// Gen1 + MoreTorque Torque Interceptor AOL profile (mazda.h MAZDA_PARAM_TI_AOL, set by mazda_init). The same rules as
// the stock profile, except: neither the EPS's LKAS_BLOCK (0x241 bit 50) nor the factory camera's ERR_BIT_1 (0x243
// bus 2 bit 16) blocks or clears TI AOL (below ~45 km/h the EPS blocks stock LKAS and the Gen1 camera routinely raises
// ERR_BIT_1 on TI cars while the TI keeps steering, as in carstate.py and mazda-frogpilot-dev; both messages must still
// be fresh in mazda_aol_current()), and openpilot always owns CAM_LKAS / CAM_LKAS2 (no camera forwarding: the TI TX
// table keeps check_relay on).
static bool mazda_aol_ti = false;
static bool mazda_aol_startup_pending = true;
static bool mazda_aol_token = false;
static bool mazda_aol_neutral = false;
static bool mazda_aol_buttons_neutral = false;
static bool mazda_aol_cruise_neutral = false;
static bool mazda_aol_pending = false;
static bool mazda_aol_session = false;
static uint32_t mazda_aol_grant_ts = 0U;
static bool mazda_aol_requested = false;
static bool mazda_aol_owned = false;
static uint8_t mazda_aol_seen = 0U;
static uint8_t mazda_aol_sources = 0U;
static uint32_t mazda_aol_main_ts = 0U;
static uint32_t mazda_aol_gear_ts = 0U;
static uint32_t mazda_aol_eps_ts = 0U;
static uint32_t mazda_aol_cam_ts = 0U;
static uint32_t mazda_aol_accepted_ts = 0U;

static void mazda_aol_clear(void) {
  mazda_aol_token = false;
  mazda_aol_pending = false;
  mazda_aol_session = false;
  mazda_aol_neutral = false;
  mazda_aol_buttons_neutral = false;
  mazda_aol_cruise_neutral = false;
  mazda_aol_owned = false;
}

static void mazda_aol_reset(void) {
  mazda_aol_clear();
  mazda_aol_enabled = false;
  mazda_aol_ti = false;
  mazda_aol_startup_pending = true;
  mazda_aol_requested = false;
  mazda_aol_seen = 0U;
  mazda_aol_sources = 0U;
  mazda_aol_main_ts = 0U;
  mazda_aol_gear_ts = 0U;
  mazda_aol_eps_ts = 0U;
  mazda_aol_cam_ts = 0U;
  mazda_aol_accepted_ts = 0U;
  mazda_aol_grant_ts = 0U;
}

static bool mazda_aol_current(void) {
  const uint32_t now = microsecond_timer_get();
  return (mazda_aol_seen == 15U) &&
    (safety_get_ts_elapsed(now, mazda_aol_main_ts) <= 300000U) &&
    (safety_get_ts_elapsed(now, mazda_aol_gear_ts) <= 300000U) &&
    (safety_get_ts_elapsed(now, mazda_aol_eps_ts) <= 300000U) &&
    (safety_get_ts_elapsed(now, mazda_aol_cam_ts) <= 300000U);
}

// 1 = gear D (0x228), 2 = EPS LKAS_BLOCK (0x241 bit 50), 4 = camera ERR_BIT_1 (0x243 bus 2). Stock: only "gear D".
// TI: gear D only (both LKAS_BLOCK and camera ERR_BIT_1 are ignored; freshness is still checked in mazda_aol_current).
static bool mazda_aol_sources_ok(void) {
  const uint8_t considered = mazda_aol_ti ? 1U : 7U;
  return (mazda_aol_sources & considered) == 1U;
}

static void mazda_aol_request(uint8_t mask) {
  mazda_aol_requested |= mask != 0U;
}

// A physical grant may arrive before pandad's engaged heartbeat. It remains
// output-ineligible until a current host request from after this grant joins it.
static void mazda_aol_grant(void) {
  mazda_aol_startup_pending = false;
  mazda_aol_token = true;
  mazda_aol_pending = !heartbeat_engaged;
  mazda_aol_session = heartbeat_engaged;
  mazda_aol_grant_ts = microsecond_timer_get();
}

static uint8_t mazda_aol_request_mask(void) {
  uint8_t request = 0U;
  const uint32_t now = microsecond_timer_get();
  const uint32_t grant_age = safety_get_ts_elapsed(now, mazda_aol_grant_ts);
  const bool pending_expired = mazda_aol_pending && (grant_age > AOL_HOST_REQUEST_TIMEOUT_US);
  const bool expired = mazda_aol_requested &&
    (safety_get_ts_elapsed(now, aol_host_request_ts) > AOL_HOST_REQUEST_TIMEOUT_US);
  if (relay_malfunction || expired || pending_expired || safety_rx_checks_invalid ||
      (mazda_aol_session && !heartbeat_engaged) || !aol_rx_healthy() || !mazda_aol_current()) {
    mazda_aol_clear();
  } else if (!mazda_aol_startup_pending && heartbeat_engaged && aol_rx_healthy() && mazda_aol_current()) {
    // Equal microsecond stamps cannot prove request-after-grant ordering.
    // Wait for a strictly later request; the original grant deadline stays fixed.
    const bool pending_ack = !mazda_aol_pending || ((aol_host_axis_mask != 0U) &&
      (safety_get_ts_elapsed(now, aol_host_request_ts) < grant_age));
    if (pending_ack) {
      mazda_aol_pending = false;
      mazda_aol_session = true;
      request = aol_host_axis_mask;
    }
  } else {
  }
  return request;
}

static uint8_t mazda_aol_permission(void) {
  const uint8_t request = mazda_aol_request_mask();
  uint8_t permission = 0U;
  if (mazda_aol_ti) {
    // TI profile: gear D, acc_main_on, vehicle_moving, message freshness, and token or controls_allowed.
    // Both EPS LKAS_BLOCK and camera ERR_BIT_1 are ignored (the TI steers, matching carstate.py and mazda-frogpilot-dev).
    const bool drive = (mazda_aol_sources & 1U) != 0U;
    if (acc_main_on && vehicle_moving && drive && (controls_allowed || mazda_aol_token)) {
      permission = request & 1U;
    }
    if (acc_main_on && vehicle_moving && drive && controls_allowed) {
      permission |= request & 2U;
    }
  } else if (acc_main_on && vehicle_moving && (mazda_aol_sources == 1U)) {
    if (controls_allowed || mazda_aol_token) {
      permission = request & 1U;
    }
    if (controls_allowed) {
      permission |= request & 2U;
    }
  } else {
  }
  return permission;
}

static void mazda_aol_optional_rx(const CANPacket_t *msg) {
  if (mazda_aol_enabled) {
    const uint32_t now = microsecond_timer_get();
    if (msg_matches(msg, 0x228U, 0U, 8U)) {
      mazda_aol_seen |= 2U;
      mazda_aol_gear_ts = now;
      mazda_aol_sources = (mazda_aol_sources & 6U) | (((msg->data[0] & 7U) == 4U) ? 1U : 0U);
    } else if (msg_matches(msg, 0x241U, 0U, 8U)) {
      mazda_aol_seen |= 4U;
      mazda_aol_eps_ts = now;
      mazda_aol_sources = (mazda_aol_sources & 5U) | (GET_BIT(msg, 50U) ? 2U : 0U);
    } else if (msg_matches(msg, 0x243U, 2U, 8U)) {
      mazda_aol_seen |= 8U;
      mazda_aol_cam_ts = now;
      mazda_aol_sources = (mazda_aol_sources & 3U) | (GET_BIT(msg, 16U) ? 4U : 0U);
      if (!mazda_aol_ti && ((mazda_aol_sources & 4U) != 0U)) {
        mazda_aol_clear();
        mazda_aol_startup_pending = false;
      }
    } else {
    }
  }
}

static void mazda_aol_rx(const CANPacket_t *msg) {
  if (mazda_aol_enabled) {
    const bool cam_fault = !mazda_aol_ti && ((mazda_aol_sources & 4U) != 0U);
    if (msg_matches(msg, 0x21CU, 0U, 8U)) {
      mazda_aol_seen |= 1U;
      mazda_aol_main_ts = microsecond_timer_get();
      acc_main_on = GET_BIT(msg, 17U);
      if ((mazda_aol_session && !heartbeat_engaged) || !aol_rx_healthy() || !mazda_aol_current() || safety_rx_checks_invalid || cam_fault) {
        mazda_aol_clear();
      } else if (!acc_main_on) {
        mazda_aol_clear();
        mazda_aol_startup_pending = false;
        mazda_aol_neutral = true;
      } else if (mazda_aol_startup_pending && GET_BIT(msg, 3U)) {
        mazda_aol_startup_pending = false;
      } else if (mazda_aol_startup_pending && vehicle_moving && mazda_aol_sources_ok() && !brake_pressed &&
                 (mazda_aol_ti || !gas_pressed) &&
                 ((aol_host_axis_mask & 1U) != 0U) &&
                 (safety_get_ts_elapsed(microsecond_timer_get(), aol_host_request_ts) <= AOL_HOST_REQUEST_TIMEOUT_US)) {
        // Dom follows fresh MAIN at boot. Wait through physical restrictions,
        // then require a strictly later host ACK within the original deadline.
        // TI profile: the gas pressed while driving off is no restriction (drive 00000003: the boot request at 11.5 s
        // came with the gas down and was never granted); the brake still is.
        mazda_aol_startup_pending = false;
        mazda_aol_grant();
        mazda_aol_pending = true;
        mazda_aol_session = false;
      } else if (mazda_aol_neutral) {
        mazda_aol_grant();
        mazda_aol_neutral = false;
      } else {
      }
    } else if (msg_matches(msg, 0x9DU, 0U, 8U)) {
      // Mapped Cancel can request LAT only after the same fresh physical edge
      // and current host acknowledgment used by the other cruise buttons.
      const bool press = (msg->data[0] & 0x35U) != 0U;
      if ((mazda_aol_session && !heartbeat_engaged) || !aol_rx_healthy() || !mazda_aol_current() || safety_rx_checks_invalid || cam_fault) {
        mazda_aol_clear();
      } else if (!press) {
        mazda_aol_buttons_neutral = true;
      } else if (mazda_aol_buttons_neutral && acc_main_on) {
        mazda_aol_grant();
        mazda_aol_buttons_neutral = false;
      } else {
      }
    } else {
    }
  }
}

// Observe the ordinary receiver's accepted cruise edge, not a host assertion.
// A healthy inactive observation is required; startup-active and held-active
// packets cannot create or restore an independent token after a disarming fault.
static void mazda_aol_engagement(const CANPacket_t *msg, bool cruise_engaged, bool normal_engagement) {
  if (mazda_aol_enabled && msg_matches(msg, 0x21CU, 0U, 8U)) {
    const bool request_current = !mazda_aol_requested ||
      (safety_get_ts_elapsed(microsecond_timer_get(), aol_host_request_ts) <= AOL_HOST_REQUEST_TIMEOUT_US);
    // TI profile: the cruise engaged with the gas pressed (the driver's SET while accelerating, or the gas auto-resume's
    // RES, which always has the gas down) is a driver engagement too; without it the token was missing and steering
    // stopped at the next brake (drive 00000002: 858 / 987 / 1013 / 1026 s). The brake rule is unchanged.
    const bool pedals_ok = !brake_pressed && (mazda_aol_ti || !gas_pressed);
    const bool healthy = !(mazda_aol_session && !heartbeat_engaged) && acc_main_on && mazda_aol_sources_ok() &&
      pedals_ok && !relay_malfunction && !safety_rx_checks_invalid &&
      request_current && aol_rx_healthy() && mazda_aol_current();
    if (!healthy) {
      mazda_aol_cruise_neutral = false;
    } else if (!cruise_engaged) {
      mazda_aol_cruise_neutral = true;
    } else {
      if (normal_engagement && mazda_aol_cruise_neutral) {
        mazda_aol_grant();
      }
      mazda_aol_cruise_neutral = false;
    }
  }
}

static void mazda_aol_tx_commit(const CANPacket_t *msg, bool accepted) {
  if (mazda_aol_enabled && !mazda_aol_ti && msg_matches(msg, 0x243U, 0U, 8U)) {
    const unsigned int raw_torque = ((msg->data[0] & 15U) << 8U) | msg->data[1];
    const int torque = (int)raw_torque - 2048;
    mazda_aol_owned = accepted && (torque != 0) && ((mazda_aol_permission() & 1U) != 0U);
    mazda_aol_accepted_ts = microsecond_timer_get();
  }
}

static bool mazda_aol_fwd(int bus, int addr) {
  return mazda_aol_enabled && !mazda_aol_ti && (bus == 2) && ((addr == 0x243) || (addr == 0x440)) &&
    mazda_aol_owned && ((mazda_aol_permission() & 1U) != 0U) &&
    (safety_get_ts_elapsed(microsecond_timer_get(), mazda_aol_accepted_ts) <= AOL_HOST_REQUEST_TIMEOUT_US);
}
