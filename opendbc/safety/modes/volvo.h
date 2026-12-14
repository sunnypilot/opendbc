#pragma once

#include "opendbc/safety/declarations.h"

// Safety-relevant CAN messages for EUCD platform.
#define VOLVO_EUCD_AccPedal      0x020U  // RX, gas pedal
#define VOLVO_EUCD_GAS_PRESS     100U    // AccPedal raw (0.1 %)
#define VOLVO_EUCD_GAS_RELEASE   90U
#define VOLVO_EUCD_FSM0          0x051U  // TX by OP, camera's relayed; ACC state
#define VOLVO_EUCD_EngineData    0x12AU  // RX, ECM ACC state; TX by OP to camera
#define VOLVO_EUCD_VehicleSpeed1 0x148U  // RX, vehicle speed
#define VOLVO_EUCD_Brake_Info    0x20aU  // RX, driver brake pressed
#define VOLVO_EUCD_CCButtons     0x127U  // RX, LKA on/off; TX by OP, CC buttons
#define VOLVO_EUCD_PSCM1         0x246U  // TX by OP to camera, PSCM state
#define VOLVO_EUCD_WHEEL_REAR    0x220U  // TX by OP to camera, rear wheel speeds + brake request active
#define VOLVO_EUCD_BRAKE_REQ_ACK 0x299U  // TX by OP to camera, brake request ack
#define VOLVO_EUCD_BRAKE_HOLD    0x1FFU  // TX by OP to camera, brake hold state (held while stopped with OP owning the ECM)
#define VOLVO_EUCD_ACC_HOLD      0x325U  // TX by OP to camera, ECM ACC hold state (shown as standby while OP owns the ECM)
#define VOLVO_EUCD_FSM1          0x260U  // TX by OP, ACC radar/distance message (oplong)
#define VOLVO_EUCD_FSM2          0x262U  // TX by OP, LKA command
#define VOLVO_EUCD_FSM3          0x270U  // TX by OP, ACC accel request + status
#define VOLVO_EUCD_FSM4          0x31AU  // TX by OP, camera's relayed; brake request

// CAN bus numbers.
#define VOLVO_MAIN_BUS 0U
#define VOLVO_AUX_BUS  1U
#define VOLVO_CAM_BUS  2U

// The camera's own FSM3/FSM4 just received: may go back unchanged beyond OP's limits, nothing else
#define VOLVO_EUCD_CAM_FRAME_MAX_AGE_US 100000U

// OP owns the ECM (camera shown standby, ECM engaged): camera FSM1/FSM3 kept off the ECM also on the gas, per ECM frame
#define VOLVO_EUCD_OP_OWNS_ECM_FRAMES 3

static void volvo_cam_frames_clear(VolvoCamFrames *frames) {
  frames->index = 0U;
  for (uint8_t i = 0U; i < VOLVO_CAM_FRAMES; i++) {
    frames->valid[i] = false;
  }
}

static void volvo_cam_frames_store(VolvoCamFrames *frames, const CANPacket_t *msg) {
  for (uint8_t byte = 0U; byte < 8U; byte++) {
    frames->data[frames->index][byte] = msg->data[byte];
  }
  frames->ts[frames->index] = safety_ts;
  frames->valid[frames->index] = true;
  frames->index = (frames->index + 1U) % VOLVO_CAM_FRAMES;
}

static bool volvo_cam_frames_match(const VolvoCamFrames *frames, const CANPacket_t *msg) {
    bool matches_cam = false;
  for (uint8_t i = 0U; i < VOLVO_CAM_FRAMES; i++) {
    bool matches = frames->valid[i] && (safety_get_ts_elapsed(safety_ts, frames->ts[i]) <= VOLVO_EUCD_CAM_FRAME_MAX_AGE_US);
    for (uint8_t byte = 0U; byte < 8U; byte++) {
      matches &= msg->data[byte] == frames->data[i][byte];
    }
    matches_cam |= matches;
  }
  return matches_cam;
}

static void volvo_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == VOLVO_MAIN_BUS) {
    const unsigned int addr = msg->addr;
    if (addr == VOLVO_EUCD_VehicleSpeed1) {
      // Signal: VehicleSpeed
      unsigned int speed_raw = ((unsigned int)msg->data[6] << 8) | (unsigned int)msg->data[7];
      safety.vehicle_moving = speed_raw >= 36U;
      UPDATE_VEHICLE_SPEED(speed_raw * 0.01 / 3.6);
    }

    if (addr == VOLVO_EUCD_AccPedal) {
      // Signal: AccPedal
      unsigned int gas_raw = (((unsigned int)msg->data[2] & 0x03U) << 8) | (unsigned int)msg->data[3];
      // 10% to press, under 9% to release, or a held foot flickers it
      safety.gas_pressed = gas_raw >= (safety.gas_pressed ? VOLVO_EUCD_GAS_RELEASE : VOLVO_EUCD_GAS_PRESS);
    }

    if (addr == VOLVO_EUCD_CCButtons) {
      // Signal: LKA_State, flipped by each LKA button press
      const bool lka_state = GET_BIT(msg, 18U);
      // the first frame only gives the reference state
      if (safety.volvo_lka_state_seen) {
        safety.mads_button_press = (lka_state != safety.volvo_lka_state_prev) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
      }
      safety.volvo_lka_state_prev = lka_state;
      safety.volvo_lka_state_seen = true;
    }

    if (addr == VOLVO_EUCD_Brake_Info) {
      // Signal: BrakePedal
      safety.brake_pressed = (((unsigned int)msg->data[2] & 0x0CU) >> 2U) == 2U;
    }

    if (addr == VOLVO_EUCD_PSCM1) {
      // Signal: SteeringAngleServo (16-bit big-endian, bytes 2-3, factor 0.0447, offset -1465 deg).
      // Stored as angle_deg * 100 to match VOLVO_STEERING_LIMITS.angle_deg_to_can in the tx hook.
      unsigned int angle_raw = ((unsigned int)msg->data[2] << 8) | (unsigned int)msg->data[3];
      int angle_meas_new = ROUND(((angle_raw * 0.0447f) - 1465.0f) * 100.0f);
      update_sample(&safety.angle_meas, angle_meas_new);
    }

    if (addr == VOLVO_EUCD_EngineData) {
      // Signal: ACC_State_ECM (byte 4 bits 5:4: 1 off, 2 standby, 3 engaged)
      bool cruise_engaged = (((unsigned int)msg->data[4] >> 4) & 0x3U) == 0x3U;
      pcm_cruise_check(cruise_engaged);
      if (safety.volvo_op_owns_ecm_fresh > 0) {
        safety.volvo_op_owns_ecm_fresh--;
      }
    }
  } else if (msg->bus == VOLVO_CAM_BUS) {
    if (msg->addr == VOLVO_EUCD_FSM0) {
      // Signal: ACC_Available, the camera's ACC main on
      safety.acc_main_on = GET_BIT(msg, 17U);
    }
  } else {
    // no other bus is monitored
  }
}

// Every frame, not only the rx-checked ones: the camera's FSM3/FSM4 as it sends them
static void volvo_rx_all_hook(const CANPacket_t *msg) {
  if (msg->bus == VOLVO_CAM_BUS) {
    if (msg->addr == VOLVO_EUCD_FSM3) {
      volvo_cam_frames_store(&safety.volvo_cam_fsm3, msg);
    }
    if (msg->addr == VOLVO_EUCD_FSM4) {
      volvo_cam_frames_store(&safety.volvo_cam_fsm4, msg);
    }
  }
}

// OP sends LKAAngleReq=0 with LKASteerDirection=NONE when not steering, so the angle must be exactly zero while
// disabled (the generic check wants it near the measurement); otherwise the same rate limits as steer_angle_cmd_checks
static bool volvo_angle_cmd_checks(int desired_angle, bool steer_control_enabled, const AngleSteeringLimits limits) {
  const bool allowed = safety.controls_allowed || safety.controls_allowed_lateral;
  bool violation = false;

  if (allowed && steer_control_enabled) {
    // speed fudged by 1 m/s, with 1 count of margin
    const float fudged_speed = (safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.;
    int delta_angle_up = (safety_interpolate(limits.angle_rate_up_lookup, fudged_speed) * limits.angle_deg_to_can) + 1.;
    int delta_angle_down = (safety_interpolate(limits.angle_rate_down_lookup, fudged_speed) * limits.angle_deg_to_can) + 1.;

    int highest_desired_angle = safety.desired_angle_last + ((safety.desired_angle_last > 0) ? delta_angle_up : delta_angle_down);
    int lowest_desired_angle = safety.desired_angle_last - ((safety.desired_angle_last >= 0) ? delta_angle_down : delta_angle_up);

    violation |= safety_max_limit_check(desired_angle, highest_desired_angle, lowest_desired_angle);
  }
  safety.desired_angle_last = desired_angle;

  if (!steer_control_enabled) {
    violation |= desired_angle != 0;
  }

  // No angle control allowed when controls are not allowed
  if (!allowed) {
    violation |= steer_control_enabled;
  }

  if (violation || !allowed) {
    safety.desired_angle_last = 0;
  }

  return violation;
}

static bool volvo_tx_hook(const CANPacket_t *msg) {
  // FSM3 byte1 = ACC_AccelerationRequest (factor 0.04, offset -5.04); raw_accel = byte1 - 126.
  // +50 raw = +2.0 m/s^2 max accel; -88 raw = -3.52 m/s^2 max decel (openpilot's -3.5 on the 0.04 step).
  static const LongitudinalLimits VOLVO_LONG_LIMITS = {
    .max_accel = 50,
    .min_accel = -88,
    .inactive_accel = 0,
  };

  // Angle steering limits — mirror CarControllerParams.ANGLE_LIMITS in values.py.
  // angle_deg_to_can = 100 so desired_angle / angle_meas are carried as angle_deg * 100.
  static const AngleSteeringLimits VOLVO_STEERING_LIMITS = {
    .max_angle = 9000,  // 90 deg
    .angle_deg_to_can = 100,
    .angle_rate_up_lookup = {
      {0., 5., 15.},
      {5., .8, .15}
    },
    .angle_rate_down_lookup = {
      {0., 5., 15.},
      {5., 3.5, .4}
    },
  };

  bool tx = true;
  bool violation = false;
  const unsigned int addr = msg->addr;

  // CC buttons to the car; the camera bus gets every CEM frame relayed, which cannot engage the ECM
  if ((addr == VOLVO_EUCD_CCButtons) && (msg->bus == VOLVO_MAIN_BUS)) {
    // Violation if resume button is pressed while controls not allowed, or
    // if cancel button is pressed when cruise isn't engaged.
    violation |= !safety.cruise_engaged_prev && (GET_BIT(msg, 59U) || !(GET_BIT(msg, 43U)));  // Signals: ACCOnOffBtn, ACCOnOffBtnInv (cancel)
    violation |= !safety.controls_allowed && (GET_BIT(msg, 61U) || !(GET_BIT(msg, 45U)));  // Signals: ACCResumeBtn, ACCResumeBtnInv (resume)
  }

  // FSM0 from OP may report ACC enabled only while the ECM is engaged, so OP can never engage ACC by itself.
  if (addr == VOLVO_EUCD_FSM0) {
    bool acc_enabled = ((unsigned int)msg->data[2] & 0x04U) != 0U;
    violation |= acc_enabled && !safety.cruise_engaged_prev;
  }

  // Safety check for Lane Keep Assist action.
  if (addr == VOLVO_EUCD_FSM2) {
    // Signal: LKAAngleReq (14-bit big-endian over bytes 3-4, factor 0.04, offset -327.68 deg).
    // raw*0.04 - 327.68 deg, carried here as angle_deg * 100 => raw*4 - 32768.
    unsigned int angle_raw = (((unsigned int)msg->data[3] & 0x3FU) << 8) | (unsigned int)msg->data[4];
    int desired_angle = ((int)angle_raw * 4) - 32768;

    // Gate on angle command, not LKASteerDirection: EUCD needs ~8-frame NONE pause on
    // direction change while OP still emits a tracking angle — gating direction would stall lat.
    bool steer_control_enabled = safety.controls_allowed || safety.controls_allowed_lateral;

    if (volvo_angle_cmd_checks(desired_angle, steer_control_enabled, VOLVO_STEERING_LIMITS)) {
      violation = true;
    }

    // Signal: LKASteerDirection, the steering request: none while controls are not allowed
    const bool steer_requested = ((unsigned int)msg->data[5] & 0x03U) != 0U;
    violation |= steer_requested && !steer_control_enabled;
  }

  // EngineData to the camera showing ACC standby with the ECM engaged: OP owns the ECM, it sends the ECM's FSM1/FSM3
  if ((addr == VOLVO_EUCD_EngineData) && (msg->bus == VOLVO_CAM_BUS)) {
    const bool shows_standby = (((unsigned int)msg->data[4] >> 4) & 0x3U) == 0x2U;
    if (shows_standby && safety.cruise_engaged_prev && safety.controls_allowed) {
      safety.volvo_op_owns_ecm_fresh = VOLVO_EUCD_OP_OWNS_ECM_FRAMES;
    }
  }

  // Longitudinal control: gate on controls_allowed + range check.
  // check_relay=false lets stock FSM3 flow cam->main; OP overlays only when long-active.
  if (addr == VOLVO_EUCD_FSM3) {
    int raw_accel = (int)(unsigned int)msg->data[1] - 126;
    // When controls are not allowed, only the inactive (neutral) accel is permitted so OP
    // can relay stock FSM3 at 50Hz without faulting the ECU. When controls are allowed,
    // enforce the standard accel range.
    // The camera's own frame (its hard brake below the limit) may go back unchanged while OP's long is allowed.
    const bool cam_frame = get_longitudinal_allowed() && volvo_cam_frames_match(&safety.volvo_cam_fsm3, msg);
    bool accel_violation;
    if (safety.controls_allowed) {
      accel_violation = longitudinal_accel_checks(raw_accel, VOLVO_LONG_LIMITS) && !cam_frame;
    } else {
      accel_violation = raw_accel != VOLVO_LONG_LIMITS.inactive_accel;
    }
    if (accel_violation) {
      violation = true;
    }
  }

  // FSM4 brake request only with OP's long allowed, or the camera's own frame unchanged
  if (addr == VOLVO_EUCD_FSM4) {
    const bool brake_request = ((unsigned int)msg->data[5] & 0x40U) != 0U;
    violation |= brake_request && !get_longitudinal_allowed() && !volvo_cam_frames_match(&safety.volvo_cam_fsm4, msg);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static bool volvo_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  // Camera FSM1/FSM3 blocked while OP controls; on the gas they go to the ECM, except while OP owns it (OP sends no accel)
  const bool op_owns_ecm = safety.volvo_op_owns_ecm_fresh > 0;
  if (((unsigned int)bus_num == VOLVO_CAM_BUS) && safety.controls_allowed && (!safety.gas_pressed || op_owns_ecm)) {
    if (((unsigned int)addr == VOLVO_EUCD_FSM1) || ((unsigned int)addr == VOLVO_EUCD_FSM3)) {
      block_msg = true;
    }
  }
  // FSM0 never forwarded main->cam (check_relay on CAM_BUS would trip on the camera's own FSM0)
  if (((unsigned int)bus_num == VOLVO_MAIN_BUS) && ((unsigned int)addr == VOLVO_EUCD_FSM0)) {
    block_msg = true;
  }
  return block_msg;
}

static safety_config volvo_init(uint16_t param) {
  (void)param;
  volvo_cam_frames_clear(&safety.volvo_cam_fsm3);
  volvo_cam_frames_clear(&safety.volvo_cam_fsm4);
  safety.volvo_op_owns_ecm_fresh = 0;
  safety.volvo_lka_state_prev = false;
  safety.volvo_lka_state_seen = false;

  static const CanMsg VOLVO_EUCD_TX_MSGS[] = {
    {VOLVO_EUCD_CCButtons, VOLVO_MAIN_BUS, 8, .check_relay = false},
    // relayed by OP, Set/Minus/Resume released while the camera is shown standby; check_relay so the CEM's frame does not pass
    {VOLVO_EUCD_CCButtons, VOLVO_CAM_BUS,  8, .check_relay = true},
    {VOLVO_EUCD_PSCM1,     VOLVO_CAM_BUS,  8, .check_relay = true},   // OP replaces stock steering servo state
    // car -> camera, relayed by OP
    {VOLVO_EUCD_WHEEL_REAR,    VOLVO_CAM_BUS, 8, .check_relay = true},
    {VOLVO_EUCD_BRAKE_REQ_ACK, VOLVO_CAM_BUS, 8, .check_relay = true},
    {VOLVO_EUCD_BRAKE_HOLD,    VOLVO_CAM_BUS, 8, .check_relay = true},
    {VOLVO_EUCD_ACC_HOLD,      VOLVO_CAM_BUS, 8, .check_relay = true},
    {VOLVO_EUCD_EngineData,    VOLVO_CAM_BUS, 8, .check_relay = true},  // camera sees ACC standby while OP owns the ECM
    {VOLVO_EUCD_FSM2,      VOLVO_MAIN_BUS, 8, .check_relay = true},   // OP replaces stock LKA command
    // FSM1/FSM3: camera's pass through while OP does not control (relay delay faults the ECM)
    {VOLVO_EUCD_FSM1,      VOLVO_MAIN_BUS, 8, .check_relay = false},
    {VOLVO_EUCD_FSM3,      VOLVO_MAIN_BUS, 8, .check_relay = false},
    // camera -> car, relayed by OP
    {VOLVO_EUCD_FSM4,      VOLVO_MAIN_BUS, 8, .check_relay = true},
    {VOLVO_EUCD_FSM0,      VOLVO_MAIN_BUS, 8, .check_relay = true},
  };

  // TODO: add counters
  static RxCheck volvo_eucd_rx_checks[] = {
    {.msg = {{VOLVO_EUCD_AccPedal,      VOLVO_MAIN_BUS, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 100U}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EUCD_FSM0,          VOLVO_CAM_BUS,  8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 100U}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EUCD_EngineData,    VOLVO_MAIN_BUS, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 67U}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EUCD_CCButtons,     VOLVO_MAIN_BUS, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 66U}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EUCD_VehicleSpeed1, VOLVO_MAIN_BUS, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EUCD_Brake_Info,    VOLVO_MAIN_BUS, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EUCD_PSCM1,         VOLVO_MAIN_BUS, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},  // steering angle meas
  };

  return BUILD_SAFETY_CFG(volvo_eucd_rx_checks, VOLVO_EUCD_TX_MSGS);
}

const safety_hooks volvo_hooks = {
  .init = volvo_init,
  .rx = volvo_rx_hook,
  .rx_all = volvo_rx_all_hook,
  .tx = volvo_tx_hook,
  .fwd = volvo_fwd_hook,
};
