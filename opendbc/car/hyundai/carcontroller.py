import numpy as np
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.common.filter_simple import FirstOrderFilter

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs, rate_limit
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance, apply_steer_angle_limits_vm
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, hyundaican
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CarControllerParams, CAR
from opendbc.car.interfaces import CarControllerBase

from openpilot.common.params import Params

from opendbc.sunnypilot.car.hyundai.ccnc import CcncCarController
from opendbc.sunnypilot.car.hyundai.escc import EsccCarController
from opendbc.sunnypilot.car.hyundai.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.hyundai.lfa_alt import LFA_ALT_ANGLE_LIMITS, create_lfa_alt
from opendbc.sunnypilot.car.hyundai.longitudinal.controller import LongitudinalController
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadDataCarController
from opendbc.sunnypilot.car.hyundai.mads import MadsCarController
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# On some HKG CAN and CAN FD non-CANFD_ALT_BUTTONS, the cancel button (CF_Clu_CruiseSwState / CRUISE_BUTTONS = 4) is
# a pause/resume toggle, not a dedicated cancel. Firing it mid-brake inadvertently can cause a re-enable attempt
# and triggers the "SCC Conditions Not Met" alert. Delaying the button send lets factory SCC disengage
# naturally on brake press. We send ~100 ms later if it fails to do so, or if we want to cancel for another reason.
CANCEL_BUTTON_DELAY_FRAMES = 10

MAX_ANGLE_RATE = 5
ANGLE_SAFETY_BASELINE_MODEL = "KIA_SPORTAGE_HEV_2026"


def get_baseline_safety_cp():
  from opendbc.car.hyundai.interface import CarInterface
  return CarInterface.get_non_essential_params(ANGLE_SAFETY_BASELINE_MODEL)


def compute_torque_reduction_gain(steering_torque, v_ego, lat_active, last_gain, override_floor=0.30):
  if lat_active:
    ceiling = np.interp(v_ego, [0.5, 1.5], [1.0, 0.85])
    shelf = np.interp(v_ego, [2, 11], [0.45, 0.6])
    floor = np.interp(v_ego, [2, 22], [min(0.1, override_floor), override_floor])
    bp1 = np.interp(v_ego, [2, 11], [75, 125])
    bp2 = np.interp(v_ego, [2, 11], [125, 150])
    bp3 = np.interp(v_ego, [2, 11], [175, 275])
    bp4 = np.interp(v_ego, [2, 22], [400, 700])
    target = np.interp(abs(steering_torque), [bp1, bp2, bp3, bp4], [ceiling, shelf, shelf, floor])

  else:
    target = 0.0
  gain = rate_limit(target, last_gain, -0.014, 0.004)
  return round(gain / 0.004) * 0.004


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


def parse_tq_rdc_gain(val):
  """
  Returns the float value divided by 100 if val is not None, else returns None.
  """
  if val is not None:
    return float(val) / 100
  return None


def parse_scaled_value(val, scale=10):
  if val is not None:
    return float(val) / scale
  return None


class CarController(CarControllerBase, CcncCarController, EsccCarController, LeadDataCarController, LongitudinalController, MadsCarController,
                    IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    CcncCarController.__init__(self, CP, CP_SP)
    EsccCarController.__init__(self, CP, CP_SP)
    MadsCarController.__init__(self)
    LeadDataCarController.__init__(self, CP)
    LongitudinalController.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    if self.lfa_alt_steering:
      self.params.ANGLE_LIMITS = LFA_ALT_ANGLE_LIMITS
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0
    self.angle_filter = FirstOrderFilter(0.0, 0.2, DT_CTRL)
    self._params_reader = Params()
    self._turn_personality = 0

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(CP)
    self.BASELINE_VM = VehicleModel(get_baseline_safety_cp())
    self.apply_angle_last = 0

    self.accel_last = 0
    self.apply_torque_last = 0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    self.cancel_counter = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    EsccCarController.update_escc(self, CS)
    LeadDataCarController.update_lead_data(self, CC_SP)
    MadsCarController.update_mads(self, self.CP, CC, CC_SP, self.frame)
    if self.frame % 5 == 0:
      LongitudinalController.update_longitudinal(self, CC, CS)

    actuators = CC.actuators
    hud_control = CC.hudControl

    # steering torque
    if not self.CP_SP.flags & HyundaiFlagsSP.CANFD_ANGLE_STEERING:
      self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                         self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                         MAX_ANGLE_CONSECUTIVE_FRAMES)
      new_torque = int(round(actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    # angle control
    else:
      v_ego_raw = CS.out.vEgoRaw
      desired_angle = float(np.clip(actuators.steeringAngleDeg, -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX, self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))

      if not hasattr(self, '_unwind_rate_last'):
        self._unwind_rate_last = 0.0
        self._prev_steering_pressed = False
        self._soften_override_step = 0
        self._steer_override_prob = 0.0
        self._proactive_curve_boost = 0.0
        try:
          from cereal import messaging
          self._model_sm = messaging.SubMaster(['modelV2'])
        except Exception:
          self._model_sm = None

      if self._model_sm is not None and self.frame % 5 == 0:
        self._model_sm.update(0)
        if self._model_sm.updated['modelV2']:
          m = self._model_sm['modelV2']
          probs = m.meta.disengagePredictions.steerOverrideProbs
          raw_ov_p = float(probs[0]) if len(probs) > 0 else 0.0
          self._steer_override_prob = 0.85 * self._steer_override_prob + 0.15 * raw_ov_p
          oz = m.orientationRate.z
          if len(oz) > 20 and CS.out.vEgo > 6.5:
            peak_curv = max(abs(float(x)) for x in oz[10:21]) / max(CS.out.vEgo, 6.5)
            raw_curve = float(np.interp(peak_curv, [0.015, 0.045], [0.0, 0.35]))
          else:
            raw_curve = 0.0
          self._proactive_curve_boost = 0.85 * self._proactive_curve_boost + 0.15 * raw_curve

      if self.frame % 20 == 0:
        try:
          raw_val = self._params_reader.get("TurnPersonality")
          self._turn_personality = int(raw_val) if raw_val is not None else 0
        except (TypeError, ValueError):
          self._turn_personality = 0
        try:
          raw_ov = self._params_reader.get("SoftenLfa2Override")
          self._soften_override_step = int(raw_ov) if raw_ov is not None else 0
        except (TypeError, ValueError):
          self._soften_override_step = 0

      # Keep apply_angle_last strictly continuous while latActive; only reset unwind jerk state on release
      if self._prev_steering_pressed and not CS.out.steeringPressed and CC.latActive:
        self._unwind_rate_last = 0.0
      self._prev_steering_pressed = bool(CS.out.steeringPressed)

      # 0 = Flat Center (stock), 1 = Standard Curve, 2 = Balanced Curve, 3 = Aggressive Curve
      filter_profiles = {
        0: [0.20, 0.10, 0.0],
        1: [0.20, 0.10, 0.0],
        2: [0.12, 0.06, 0.0],
        3: [0.06, 0.03, 0.0],
      }
      lat_scale_profiles = {
        0: 1.00,
        1: 1.00,
        2: 1.15,
        3: 1.30,
      }
      profile_alpha = filter_profiles.get(self._turn_personality, filter_profiles[0])
      lat_scale = lat_scale_profiles.get(self._turn_personality, 1.00)

      # Asymmetric smoothing: gradual turn-in vs. smooth unwinding
      is_entering = abs(desired_angle) > abs(CS.out.steeringAngleDeg)
      base_alpha = float(np.interp(CS.out.vEgo, [5, 10, 20], profile_alpha))
      if self._turn_personality == 0:
        active_alpha = base_alpha
      else:
        active_alpha = base_alpha * 1.15 if is_entering else base_alpha * 1.35
      self.angle_filter.update_alpha(float(np.clip(active_alpha, 0.0, 1.0)))
      desired_angle = self.angle_filter.update(desired_angle)

      # Dynamic scaling: adapts automatically to both turn sharpness and vehicle speed
      if lat_scale > 1.0:
        # 0.0 below 12 deg (straight/gentle), ramps smoothly to 1.0 at 65+ deg
        angle_factor = float(np.interp(abs(desired_angle), [28, 55, 85], [0.0, 0.5, 1.0]))
        if abs(desired_angle) > 8.0 and CS.out.vEgo > 6.5:
          angle_factor = min(1.0, angle_factor + self._proactive_curve_boost)
        # Full boost below ~10 mph (4.5 m/s), tapers to 0.0 by ~25 mph (11.2 m/s)
        speed_factor = float(np.interp(CS.out.vEgo, [4.5, 7.5, 11.2], [1.0, 0.5, 0.0]))
        dynamic_scale = 1.0 + (lat_scale - 1.0) * angle_factor * speed_factor
        desired_angle = float(np.clip(
          desired_angle * dynamic_scale,
          -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
          self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
        ))

      # Jerk-limited, error-bypassed unwind for Curve Assistant (personalities 1..3)
      # Include a 0.5 deg holdband so tiny model jitters don't kick the rack backwards mid-unwind
      is_unwinding = (
        CC.latActive
        and self._turn_personality > 0
        and not CS.out.steeringPressed
        and abs(self.apply_angle_last) > 5.0
        and abs(desired_angle) < abs(self.apply_angle_last) + 0.5
        and (desired_angle * self.apply_angle_last >= 0.0)
      )
      tracking_error = abs(desired_angle - CS.out.steeringAngleDeg)
      prev_apply_angle = self.apply_angle_last
      if is_unwinding and tracking_error <= 12.0:
        # Smoothly limit angular acceleration (jerk) during exit, tapering below 35 deg
        # Clamp tiny reverse jitters to 0 during active unwind
        if abs(desired_angle) > abs(self.apply_angle_last):
          desired_angle = self.apply_angle_last
        delta = desired_angle - self.apply_angle_last
        max_jerk_step = float(np.interp(abs(self.apply_angle_last), [5.0, 35.0, 120.0], [0.04, 0.12, 0.22]))
        smooth_delta = float(np.clip(delta, self._unwind_rate_last - max_jerk_step, self._unwind_rate_last + max_jerk_step))
        # Never overshoot past desired_angle or push in the wrong direction
        if delta < 0:
          smooth_delta = float(np.clip(smooth_delta, delta, 0.0))
        else:
          smooth_delta = float(np.clip(smooth_delta, 0.0, delta))
        desired_angle = self.apply_angle_last + smooth_delta

      apply_angle = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, v_ego_raw, CS.out.steeringAngleDeg, CC.latActive, self.params, self.VM)
      self._unwind_rate_last = (apply_angle - prev_apply_angle) if (CC.latActive and apply_angle is not None) else 0.0

      # if we are not the baseline model, we use the baseline model for further limits to prevent a panda block since it is hardcoded for baseline model.
      # if self.CP.carFingerprint != ANGLE_SAFETY_BASELINE_MODEL:
      #   apply_angle = apply_steer_angle_limits_vm(apply_angle or desired_angle, self.apply_angle_last, v_ego_raw, CS.out.steeringAngleDeg, CC.latActive,
      #                                             self.params, self.BASELINE_VM)

      # 5-step Soften Driver Override (0=Stock 0.30, 1=Firm 0.25, 2=Balanced 0.20, 3=Light 0.16, 4=Soft 0.12)
      override_floors = {0: 0.30, 1: 0.25, 2: 0.20, 3: 0.16, 4: 0.12}
      override_floor = override_floors.get(self._soften_override_step, 0.30)
      # Dynamic pre-softening from modelV2 2s steerOverrideProbs
      pre_soften = float(np.interp(self._steer_override_prob, [0.35, 0.75], [0.0, 0.06]))
      override_floor = max(0.10, override_floor - pre_soften)
      apply_torque = compute_torque_reduction_gain(CS.out.steeringTorque, v_ego_raw, CC.latActive, self.apply_torque_last, override_floor=override_floor)
      apply_steer_req = CC.latActive and apply_torque != 0

      # Failsafe if we detected we'd violate safety
      if apply_angle is None:
        apply_torque = 0
        apply_angle = CS.out.steeringAngleDeg
        apply_steer_req = False

      # After we've used the last angle wherever we needed it, we now update it.
      self.apply_angle_last = apply_angle

      if not CC.latActive:
        self.apply_angle_last = float(np.clip(CS.out.steeringAngleDeg, -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX, self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
        self.angle_filter.x = self.apply_angle_last

    if not CC.latActive:
      apply_torque = 0

    self.apply_torque_last = apply_torque

    # accel + longitudinal
    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if self.frame % 100 == 0 and not ((self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) or self.ESCC.enabled) and \
            self.CP.openpilotLongitudinalControl:
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    # Delay the cancel button send so the brake can disengage factory SCC first.
    # Reset whenever openpilot is no longer requesting cancel.
    self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

    # *** CAN/CAN FD specific ***
    if self.CP.flags & HyundaiFlags.CANFD:
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, set_speed_in_units, accel,
                                              stopping, hud_control, CS, CC))
      can_sends.extend(CcncCarController.update_ccnc(self, CS, CC))
    else:
      # Hold torque with induced temporary fault when cutting the actuation bit
      # FIXME: we don't use this with CAN FD?
      torque_fault = CC.latActive and not apply_steer_req

      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    # Intelligent Cruise Button Management
    can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, self.CAN))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.accel = self.tuning.actual_accel

    self.frame += 1
    return new_actuators, can_sends

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning,
                                              self.lkas_icon))

    # Button messages
    if not self.CP.openpilotLongitudinalControl:
      if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      # TODO: unclear if this is needed
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
      use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
      can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                      self.lead_data, hud_control, set_speed_in_units, stopping,
                                                      CC.cruiseControl.override, use_fca, self.CP,
                                                      CS.main_cruise_enabled, self.tuning, self.ESCC))

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC.enabled, self.lfa_icon))

    # 5 Hz ACC options
    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP, self.ESCC))

    # 2 Hz front radar options
    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl and not self.ESCC.enabled:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    can_sends = []

    lka_steering = self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl

    # steering control
    if self.lfa_alt_steering:
      can_sends.append(create_lfa_alt(self.packer, self.CAN, apply_steer_req, self.apply_angle_last, apply_torque))
    else:
      can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CP_SP, self.CAN, CC.enabled, apply_steer_req, apply_torque,
                                                             self.apply_angle_last, self.lkas_icon))

    # prevent LFA from activating on LKA steering cars by sending "no lane lines detected" to ADAS ECU
    if self.frame % 5 == 0 and lka_steering:
      can_sends.append(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                                        self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT))

    # LFA and HDA icons
    if self.frame % 5 == 0 and (not lka_steering or lka_steering_long) and not self.ccnc_lfa_steering:
      can_sends.append(hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, CC.enabled, self.lfa_icon))

    # blinkers
    if lka_steering and self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

    if self.CP.openpilotLongitudinalControl:
      if lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame))
      elif not self.ccnc_lfa_steering:
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame))
      if self.frame % 2 == 0:
        can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping, CC.cruiseControl.override,
                                                         set_speed_in_units, hud_control, self.lead_data, CS.main_cruise_enabled, self.tuning))
        self.accel_last = accel
    else:
      # button presses
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        if CC.cruiseControl.cancel:
          # Here we send ACC message to cancel, not buttons. Don't delay
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and not lka_steering:
            can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info))
            self.last_button_frame = self.frame
          elif not self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

    return can_sends
