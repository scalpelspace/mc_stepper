/*******************************************************************************
 * @file can_handlers.c
 * @brief Custom CAN handlers.
 *******************************************************************************
 */

/** Includes. *****************************************************************/

#include "can.h"
#include "configuration.h"
#include "controls.h"
#include "rtc.h"
#include "tmc2209_runner.h"
#include "uid_hash48.h"
#include "ws2812b_hal_pwm.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

/** Private variables. ********************************************************/

// Deferred stepper reconfiguration. CAN RX handlers run in interrupt context,
// but the TMC2209 register updates perform blocking UART transfers. Requests
// are captured here and applied from the main context via
// can_stepper_reconfig_run().
static volatile bool currents_pending = false;
static uint16_t currents_run_ma;    // VREF DAC target current (mA).
static uint8_t currents_run;        // IRUN scaler [0,31].
static uint8_t currents_hold;       // IHOLD scaler [0,31].
static uint8_t currents_hold_delay; // IHOLDDELAY [0,15].

static volatile bool motion_pending = false;
static uint16_t motion_step_size;       // Microsteps [1,256].
static float motion_max_accel_rad_s2;   // rad/s^2.
static float motion_max_velocity_rad_s; // rad/s.

static volatile bool stallguard_pending = false;
static bool stallguard_enable;    // StallGuard detection enabled.
static uint8_t stallguard_sgthrs; // SGTHRS threshold [0,255].

/** Private functions. ********************************************************/

static void can_rx_command_stepper(const can_header_t *header,
                                   const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_COMMAND_STEPPER];

  const can_node_id_t node_id =
      (can_node_id_t)decode_signal(&msg->signals[0], data);
  const control_mode_t control_mode =
      (control_mode_t)decode_signal(&msg->signals[1], data);
  const bool enable = (bool)decode_signal(&msg->signals[2], data);
  const bool clear_faults = (bool)decode_signal(&msg->signals[3], data);
  // &msg->signals[4] is reserved0.

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  // Fault clear: must be processed before any enable/setpoint logic so that a
  // single frame can atomically clear and re-enable.
  if (clear_faults && controls_state == CONTROLS_FAULT) {
    controls_state = CONTROLS_IDLE;
  }

  // Enable/disable gate. Disabling suppresses the setpoint update below, a
  // disabled motor should not silently accept a new target.
  if (enable) {
    tmc2209_enable();
    // Bring the state machine out of DISABLE so it can accept setpoints.
    if (controls_state == CONTROLS_DISABLE) {
      controls_state = CONTROLS_IDLE;
    }
  } else {
    tmc2209_disable();
    // Park the state machine so the control loop stops commanding steps.
    controls_state = CONTROLS_DISABLE;
    return; // No setpoint update when disabled.
  }

  // Setpoint dispatch. Only send a setpoint when the state machine is live
  // (IDLE, EXECUTING, or ON_POSITION_TARGET). Skip FAULT, caller must send
  // clear_faults first to recover, then send a new setpoint in a follow-up
  // frame or a combined frame (clear_faults=1 + valid mode in same message).
  if (controls_state == CONTROLS_FAULT) {
    return;
  }

  // Dynamically resolve muxed setpoint signal.
  uint32_t mux = 0;
  float setpoint = 0.0f;
  bool has_setpoint = false;
  if (can_message_get_mux_value(msg, data, &mux)) {
    for (int i = 0; i < msg->signal_count; ++i) {
      const can_signal_t *s = &msg->signals[i];
      if (s->mux_role == CAN_MUX_DEPENDENT && can_signal_is_active(s, mux)) {
        setpoint = (float)decode_signal(s, data);
        has_setpoint = true;
        break; // Only one dependent is active per mux value.
      }
    }
  }

  // Update setpoint commands accordingly. CONTROL_MODE_NONE, unknown modes,
  // or unresolved muxed setpoints make no controls change, allowing frames
  // that only clear faults or toggle enable.
  if (has_setpoint && (control_mode == CONTROL_MODE_POSITION ||
                       control_mode == CONTROL_MODE_SPEED ||
                       control_mode == CONTROL_MODE_POSITION_RELATIVE ||
                       control_mode == CONTROL_MODE_POSITION_OPEN_LOOP)) {
    const mc_stepper_command_t cmd = {.mode = control_mode,
                                      .setpoint = setpoint};
    controls_set_command(cmd);
  }
}

static void can_rx_command_stepper_zero(const can_header_t *header,
                                        const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_COMMAND_STEPPER_ZERO];

  const can_node_id_t node_id =
      (can_node_id_t)decode_signal(&msg->signals[0], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  // Request a software zero.
  controls_request_zero();
}

static void can_rx_command_motion_config_set(const can_header_t *header,
                                             const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_MOTION_CONFIG_SET];

  const uint8_t node_id = (uint8_t)decode_signal(&msg->signals[0], data);
  const uint16_t step_size = (uint16_t)decode_signal(&msg->signals[1], data);
  const float max_acceleration_rad_s2 =
      (float)decode_signal(&msg->signals[2], data);
  const float max_velocity_rad_s = (float)decode_signal(&msg->signals[3], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  // Safety: only reconfigure while the driver is disabled. Changing the
  // microstep resolution mid-move would glitch the step stream.
  if (controls_state != CONTROLS_DISABLE) {
    return;
  }

  // Reject an implausible microstep setting; zero would collapse steps_per_rad.
  if (step_size == 0) {
    return;
  }

  // Capture the request; applied from the main context (see notes above).
  motion_step_size = step_size;
  motion_max_accel_rad_s2 = max_acceleration_rad_s2;
  motion_max_velocity_rad_s = max_velocity_rad_s;
  motion_pending = true;
}

static void can_rx_command_motion_config_get(const can_header_t *header,
                                             const uint8_t *data) {
  const can_message_t *req =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_MOTION_CONFIG_GET];

  const uint8_t node_id = (uint8_t)decode_signal(&req->signals[0], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_MOTION_CONFIG_RESPONSE];
  const uint32_t values[] = {
      physical_to_raw(controls_get_microsteps(), &msg->signals[0]),
      physical_to_raw(controls_get_max_accel_rad_s2(), &msg->signals[1]),
      physical_to_raw(controls_get_max_velocity_rad_s(), &msg->signals[2]),
  };
  can_send_message_raw32(&HCAN, msg, values);
}

static void can_rx_command_current_config_set(const can_header_t *header,
                                              const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CURRENT_CONFIG_SET];

  const uint8_t node_id = (uint8_t)decode_signal(&msg->signals[0], data);
  const uint16_t run_current_ma =
      (uint16_t)decode_signal(&msg->signals[1], data);
  const uint8_t current_run = (uint8_t)decode_signal(&msg->signals[2], data);
  const uint8_t current_hold = (uint8_t)decode_signal(&msg->signals[3], data);
  const uint8_t current_hold_delay =
      (uint8_t)decode_signal(&msg->signals[4], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  // Safety: only reconfigure while the driver is disabled.
  if (controls_state != CONTROLS_DISABLE) {
    return;
  }

  // Capture the request; applied from the main context (see notes above).
  currents_run_ma = run_current_ma;
  currents_run = current_run;
  currents_hold = current_hold;
  currents_hold_delay = current_hold_delay;
  currents_pending = true;
}

static void can_rx_command_current_config_get(const can_header_t *header,
                                              const uint8_t *data) {
  const can_message_t *req =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CURRENT_CONFIG_GET];

  const uint8_t node_id = (uint8_t)decode_signal(&req->signals[0], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  uint16_t run_current_ma;
  uint8_t current_run, current_hold, current_hold_delay;
  tmc2209_get_currents(&run_current_ma, &current_run, &current_hold,
                       &current_hold_delay);

  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CURRENT_CONFIG_RESPONSE];
  const uint32_t values[] = {
      physical_to_raw(run_current_ma, &msg->signals[0]),
      physical_to_raw(current_run, &msg->signals[1]),
      physical_to_raw(current_hold, &msg->signals[2]),
      physical_to_raw(current_hold_delay, &msg->signals[3]),
  };
  can_send_message_raw32(&HCAN, msg, values);
}

static void can_rx_controls_config_set(const can_header_t *header,
                                       const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CONTROLS_CONFIG_SET];

  const uint8_t node_id = (uint8_t)decode_signal(&msg->signals[0], data);
  // signals[1] is reserved0.
  const float k_p = (float)decode_signal(&msg->signals[2], data);
  const float k_i = (float)decode_signal(&msg->signals[3], data);
  const float k_d = (float)decode_signal(&msg->signals[4], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  controls_set_gains(k_p, k_i, k_d);
}

static void can_rx_controls_config_get(const can_header_t *header,
                                       const uint8_t *data) {
  const can_message_t *req =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CONTROLS_CONFIG_GET];

  const uint8_t node_id = (uint8_t)decode_signal(&req->signals[0], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  float k_p, k_i, k_d;
  controls_get_gains(&k_p, &k_i, &k_d);

  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CONTROLS_CONFIG_RESPONSE];
  const uint32_t values[] = {
      physical_to_raw(k_p, &msg->signals[0]),
      physical_to_raw(k_i, &msg->signals[1]),
      physical_to_raw(k_d, &msg->signals[2]),
  };
  can_send_message_raw32(&HCAN, msg, values);
}

static void can_rx_stallguard_set(const can_header_t *header,
                                  const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_STALLGUARD_SET];

  const uint8_t node_id = (uint8_t)decode_signal(&msg->signals[0], data);
  const bool enable = (bool)decode_signal(&msg->signals[1], data);
  const uint8_t sgthrs = (uint8_t)decode_signal(&msg->signals[2], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  // Capture applied from the main context (blocking UART writes).
  stallguard_enable = enable;
  stallguard_sgthrs = sgthrs;
  stallguard_pending = true;
}

static void can_rx_stallguard_get(const can_header_t *header,
                                  const uint8_t *data) {
  const can_message_t *req =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_STALLGUARD_GET];

  const uint8_t node_id = (uint8_t)decode_signal(&req->signals[0], data);

  // Node ID filter.
  if (node_id != can_node_id || node_id == CAN_ID_NODE_ID_BROADCAST
#ifdef REQUIRE_NODE_ID_ASSIGNMENT
      || node_id == CAN_ID_NODE_ID_UNASSIGNED
#endif
  ) {
    return;
  }

  bool enable, stalled;
  uint8_t sgthrs;
  uint16_t sg_result;
  tmc2209_stallguard_get(&enable, &sgthrs, &sg_result, &stalled);

  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_STALLGUARD_RESPONSE];
  const uint32_t values[] = {
      physical_to_raw(enable, &msg->signals[0]),
      physical_to_raw(sgthrs, &msg->signals[1]),
      physical_to_raw(sg_result, &msg->signals[2]),
      physical_to_raw(stalled, &msg->signals[3]),
  };
  can_send_message_raw32(&HCAN, msg, values);
}

static void can_rx_datetime_set(const can_header_t *header,
                                const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_DATETIME_SET];

  const uint8_t year = (uint8_t)decode_signal(&msg->signals[0], data);
  const uint8_t month = (uint8_t)decode_signal(&msg->signals[1], data);
  const uint8_t date = (uint8_t)decode_signal(&msg->signals[2], data);
  const uint8_t weekday = (uint8_t)decode_signal(&msg->signals[3], data);
  const uint8_t hours = (uint8_t)decode_signal(&msg->signals[4], data);
  const uint8_t minutes = (uint8_t)decode_signal(&msg->signals[5], data);
  const uint8_t seconds = (uint8_t)decode_signal(&msg->signals[6], data);

  set_date(year, month, date, weekday);
  set_time(hours, minutes, seconds);
}

static void can_rx_datetime_get(const can_header_t *header,
                                const uint8_t *data) {
  RTC_DateTypeDef sDate = {0};
  RTC_TimeTypeDef sTime = {0};

  // NOTE: Time must be read before date on STM32 HAL to unlock the shadow
  // registers correctly - reading date first can latch stale values.
  HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
  HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_DATETIME_RESPONSE];
  const uint32_t values[] = {
      sDate.Year,  sDate.Month,   sDate.Date,    sDate.WeekDay,
      sTime.Hours, sTime.Minutes, sTime.Seconds,
  };

  can_send_message_raw32(&HCAN, msg, values);
}

static void can_rx_rgb_led_set(const can_header_t *header,
                               const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_RGB_LED_SET];
  const uint8_t r = (uint8_t)decode_signal(&msg->signals[0], data);
  const uint8_t g = (uint8_t)decode_signal(&msg->signals[1], data);
  const uint8_t b = (uint8_t)decode_signal(&msg->signals[2], data);
  ws2812b_set_colour(0, r, g, b);
  ws2812b_update();
}

static void can_rx_version_get(const can_header_t *header,
                               const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_VERSION_RESPONSE];
  const uint32_t values[] = {
      MC_STEPPER_VERSION_MAJOR,
      MC_STEPPER_VERSION_MINOR,
      MC_STEPPER_VERSION_PATCH,
      MC_STEPPER_VERSION_IDENTIFIER,
  };

  can_send_message_raw32(&HCAN, msg, values);
}

/** Public functions. *********************************************************/

void can_stepper_reconfig_run(void) {
  // Currents: update VREF DAC and IHOLD/IRUN/IHOLDDELAY.
  if (currents_pending) {
    // Snapshot atomically against the RX interrupt, then clear the flag so a
    // concurrent request is not lost mid-apply.
    __disable_irq();
    const uint16_t run_ma = currents_run_ma;
    const uint8_t run = currents_run;
    const uint8_t hold = currents_hold;
    const uint8_t hold_delay = currents_hold_delay;
    currents_pending = false;
    __enable_irq();

    // Re-check the safety gate; the driver may have been enabled since the
    // request was queued.
    if (controls_state == CONTROLS_DISABLE) {
      tmc2209_set_currents(run_ma, run, hold, hold_delay);
    }
  }

  // Motion: update microstep resolution and the controls motion envelope.
  if (motion_pending) {
    __disable_irq();
    const uint16_t step_size = motion_step_size;
    const float max_accel_rad_s2 = motion_max_accel_rad_s2;
    const float max_velocity_rad_s = motion_max_velocity_rad_s;
    motion_pending = false;
    __enable_irq();

    if (controls_state == CONTROLS_DISABLE) {
      // controls_set_microsteps() updates steps_per_rad first; the accel set
      // then re-derives the step-rate cap against the new calibration.
      controls_set_microsteps(step_size);
      controls_set_max_accel_rad_s2(max_accel_rad_s2);
      controls_set_max_velocity_rad_s(max_velocity_rad_s);
      tmc2209_set_step_size(step_size);
    }
  }

  // StallGuard: register writes are non-disruptive, so apply in any state.
  if (stallguard_pending) {
    __disable_irq();
    const bool enable = stallguard_enable;
    const uint8_t sgthrs = stallguard_sgthrs;
    stallguard_pending = false;
    __enable_irq();

    tmc2209_stallguard_config(enable, sgthrs);
  }
}

void can_handlers_register(void) {
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_COMMAND_STEPPER].rx_handler =
      can_rx_command_stepper;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_COMMAND_STEPPER_ZERO].rx_handler =
      can_rx_command_stepper_zero;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_MOTION_CONFIG_SET].rx_handler =
      can_rx_command_motion_config_set;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_MOTION_CONFIG_GET].rx_handler =
      can_rx_command_motion_config_get;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CURRENT_CONFIG_SET].rx_handler =
      can_rx_command_current_config_set;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CURRENT_CONFIG_GET].rx_handler =
      can_rx_command_current_config_get;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CONTROLS_CONFIG_SET].rx_handler =
      can_rx_controls_config_set;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_CONTROLS_CONFIG_GET].rx_handler =
      can_rx_controls_config_get;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_STALLGUARD_SET].rx_handler =
      can_rx_stallguard_set;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_STALLGUARD_GET].rx_handler =
      can_rx_stallguard_get;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_DATETIME_SET].rx_handler =
      can_rx_datetime_set;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_DATETIME_GET].rx_handler =
      can_rx_datetime_get;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_RGB_LED_SET].rx_handler =
      can_rx_rgb_led_set;
  mod_dbc_messages[MC_STEPPER_CAN_DBC_IDX_VERSION_GET].rx_handler =
      can_rx_version_get;
}
