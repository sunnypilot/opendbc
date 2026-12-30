import math
from dataclasses import dataclass

import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, rate_limit, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.interfaces import ACCEL_MIN
from opendbc.car.subaru.values import CAR, CarControllerParams

Ecu = structs.CarParams.Ecu
Table = tuple[list[float], list[float]]  # speeds (m/s), values

THROTTLE_MIN = CarControllerParams.THROTTLE_MIN
THROTTLE_INACTIVE = CarControllerParams.THROTTLE_INACTIVE
BRAKE_MAX = CarControllerParams.BRAKE_MAX

# Same curve as SUBARU_PG_MAX_GAS_LOOKUP in safety/modes/subaru_preglobal.h
THROTTLE_MAX: Table = ([2., 5., 29.], [2550, 2916, 4250])
THROTTLE_MAX_ABS = 4100

ACCEL_RATE_LIMIT = 4.0 * DT_CTRL     # m/s^2 per frame
LAUNCH_RELEASE_RATE = 15.0 * DT_CTRL # m/s^2 per frame, the stock camera releases its standstill hold in 0.15 s
GRADE_ACCEL_MAX = 1.5                # m/s^2
LAUNCH_STEP_FULL_ACCEL = 0.3         # m/s^2, request that gets the whole throttle step

# Hysteresis on whether a deceleration is requested
DECEL_REQ_ON, DECEL_REQ_OFF = -0.05, 0.35    # m/s^2
# Close the throttle for any deceleration near a stop, where the car creeps against its own brake. Not at 5 mph:
# holding it takes small requests that stay inside the hysteresis, and the car swung from 3.6 to 6.6 mph.
DECEL_THROTTLE_KEEP: Table = ([1., 2.], [0., 1.])
# Minimum brake to finish a stop, ramped in
CRAWL_BRAKE: Table = ([0.8, 1.5], [130., 0.])
CRAWL_BRAKE_RATE = 130. / 0.39 * DT_CTRL     # per frame

BRAKE_ENGAGE, BRAKE_RELEASE = 30, 12         # below this it only drags
FULL_BRAKE_SPAN = 0.5                        # m/s^2 above ACCEL_MIN, blends to BRAKE_MAX

RPM_RATE_UP, RPM_RATE_DOWN = 2000. * DT_CTRL, 400. * DT_CTRL  # per frame

# Brake lights, following the stock camera: a sustained brake that slows the car
LAMP_BRAKE_ON, LAMP_BRAKE_OFF = 80, 20
LAMP_ACCEL_ON, LAMP_ACCEL_OFF = -0.7, -0.4   # m/s^2
LAMP_CRAWL_ON, LAMP_CRAWL_OFF = 5., 6.       # m/s, below this only the brake decides
LAMP_FRAMES = round(0.4 / DT_CTRL)

GAS_TAP_PEDAL = 5                            # raw, the only pedal value safety allows
GAS_TAP_MAX_FRAMES = int(2. / DT_CTRL)


@dataclass(frozen=True)
class LongTune:
  """What it takes to add an engine: tables fit to its own drives"""
  engine_fw: tuple[bytes, ...]    # engines the tables were measured on, others can't enable longitudinal
  actuator_delay: float           # s
  ki: Table

  throttle_hold: Table            # throttle that holds speed on a flat road
  throttle_gain: Table            # extra throttle per m/s^2
  throttle_step: Table            # extra throttle as soon as the car is asked to accelerate
  coast_accel: Table              # m/s^2 with the throttle closed
  throttle_closed_decel: Table    # m/s^2 of requested deceleration that closes the throttle

  rpm_hold: Table
  rpm_gain: Table
  rpm_gain_down: float = 100
  throttle_max: Table = THROTTLE_MAX


# A car needs an entry here to enable openpilot longitudinal, one for each engine
LONG_TUNE: dict[str, tuple[LongTune, ...]] = {
  CAR.SUBARU_OUTBACK_PREGLOBAL_2018: (
    # 2.5i. throttle_hold, throttle_gain, coast_accel, throttle_closed_decel and the throttle below 3 m/s
    # were measured on a 2019 car.
    # The rest is from a 2021 Forester, which has a similar 2.5L engine and CVT.
    # All of it was tuned and driven while openpilot read speed 5% too high, so the speeds here are 0.95 times those.
    LongTune(
      engine_fw=(b'\xc4"@0\x07',),
      actuator_delay=0.6,
      ki=([0., 2., 5., 35.], [0., 0.25, 0.25, 0.2]),  # none at a standstill, it would build up until the car moves
      throttle_hold=([0., 7.6, 9.5, 11.4, 13.3, 15.2, 17.1, 19., 20.9, 22.8, 24.7, 26.6, 28.5, 30.4, 32.3, 34.2, 36.1],
                     [1818, 1876, 1958, 1980, 2030, 2030, 2110, 2180, 2245, 2245, 2310, 2374, 2492, 2608, 2751, 2812, 2825]),
      throttle_gain=([1.43, 2.85, 5.23, 7.6, 10.45, 14.73, 20.43], [410, 440, 615, 600, 895, 1250, 1550]),
      throttle_step=([1.43, 2.85, 5.23, 7.6, 10.45, 14.73], [0, 173, 222, 447, 300, 0]),
      coast_accel=([0., 0.95, 2.85, 4.75, 6.65, 8.55, 11.4, 15.2, 19., 22.8, 26.6],
                   [0.22, 0.15, -0.17, -0.21, -0.31, -0.33, -0.34, -0.35, -0.33, -0.37, -0.39]),
      throttle_closed_decel=([4.75, 7.6, 8.55, 11.4, 15.2, 19., 22.8, 26.6], [0.15, 0.25, 0.33, 0.34, 0.35, 0.33, 0.37, 0.39]),
      rpm_hold=([0., 7.6, 9.5, 11.4, 13.3, 15.2, 17.1, 19., 20.9, 22.8, 24.7, 26.6, 28.5, 30.4, 32.3, 34.2, 36.1],
                [600, 1066, 1095, 1116, 1152, 1169, 1193, 1264, 1334, 1456, 1611, 1677, 1788, 1982, 2156, 2326, 2452]),
      rpm_gain=([2.85, 5.23, 7.6, 10.45, 14.73, 20.43], [210, 330, 450, 650, 1150, 1350]),
    ),
  ),
}


def get_long_tune(candidate: str, car_fw: list[structs.CarParams.CarFw]) -> LongTune | None:
  engines = [fw.fwVersion for fw in car_fw if fw.ecu == Ecu.engine]
  for tune in LONG_TUNE.get(candidate, ()):
    if any(fw in tune.engine_fw for fw in engines):
      return tune
  return None


def interp(v: float, table: Table) -> float:
  return float(np.interp(v, *table))


def preglobal_aeb_event(CS) -> bool:
  # matches subaru_stock_aeb in safety/modes/subaru_preglobal.h
  cam = CS.es_brake_msg
  precharge = cam["Cruise_Brake_Active"] and not CS.out.cruiseState.enabled
  return bool(precharge or any(cam[s] for s in ("PCB_Braking", "PCB_Full", "PCB_Full_2", "PCB_Warning", "PCB_Warning_2")))


class LongController:
  def __init__(self, tune: LongTune):
    self.tune = tune

    # to be sent in the camera's messages
    self.throttle = THROTTLE_INACTIVE
    self.rpm = 0
    self.brake = 0
    self.brake_lamp = False

    self.throttle_sent = THROTTLE_INACTIVE
    self.brake_sent = 0

    self.stock_aeb = False
    self.pitch = FirstOrderFilter(0.0, 0.5, DT_CTRL)
    self.lamp_accel = FirstOrderFilter(0.0, 0.15, DT_CTRL)
    self.lamp_frames = 0
    self.gas_tap_frames = 0
    self.reset()

  def reset(self):
    self.accel = 0.0
    self.decel_req = False
    self.braking = False
    self.crawl_brake = 0.0
    self.rpm_last: float | None = None

  def update(self, CC, CS, aeb_event: bool):
    if len(CC.orientationNED) == 3:
      self.pitch.update(CC.orientationNED[1])
    self.update_stock_aeb(aeb_event, CS.es_brake_msg["Brake_Pressure"])

    if CC.longActive:
      self.update_actuators(CC.actuators.accel, CS.out.vEgo, CS.out.standstill)
    else:
      self.reset()
      self.throttle, self.rpm, self.brake = THROTTLE_INACTIVE, 0, 0

    self.update_brake_lamp(CS)
    self.update_gas_tap(CC, CS)

  def update_stock_aeb(self, aeb_event: bool, cam_brake: float):
    # matches subaru_stock_aeb in safety/modes/subaru_preglobal.h
    if self.stock_aeb:
      self.stock_aeb = (aeb_event and (cam_brake > 0 or self.brake_sent == 0)) or cam_brake > self.brake_sent
    else:
      self.stock_aeb = aeb_event and cam_brake >= self.brake_sent

  def update_actuators(self, accel_cmd: float, v_ego: float, standstill: bool):
    tune = self.tune
    launching = standstill and accel_cmd > 0.
    rate_up = LAUNCH_RELEASE_RATE if launching and self.accel < 0. else ACCEL_RATE_LIMIT
    self.accel = rate_limit(accel_cmd, self.accel, -ACCEL_RATE_LIMIT, rate_up)
    self.decel_req = self.accel < (DECEL_REQ_OFF if self.decel_req and not launching else DECEL_REQ_ON)
    grade_accel = math.sin(self.pitch.x) * ACCELERATION_DUE_TO_GRAVITY
    accel = self.accel + float(np.clip(grade_accel, -GRADE_ACCEL_MAX, GRADE_ACCEL_MAX))

    # throttle, from what holds this speed
    hold = interp(v_ego, tune.throttle_hold)
    if accel >= 0.:
      step = interp(v_ego, tune.throttle_step) * min(accel / LAUNCH_STEP_FULL_ACCEL, 1.0)
      throttle = hold + step + accel * interp(v_ego, tune.throttle_gain)
    else:
      throttle = hold + accel * (hold - THROTTLE_MIN) / interp(v_ego, tune.throttle_closed_decel)
    if self.decel_req:
      throttle = THROTTLE_MIN + (throttle - THROTTLE_MIN) * interp(v_ego, DECEL_THROTTLE_KEEP)
    throttle = int(round(throttle))

    # CVT ratio, coupled to the throttle
    rpm_hold = interp(v_ego, tune.rpm_hold)
    rpm = rpm_hold + accel * (interp(v_ego, tune.rpm_gain) if accel >= 0. else tune.rpm_gain_down)
    self.rpm_last = int(round(rate_limit(rpm, rpm_hold if self.rpm_last is None else self.rpm_last, -RPM_RATE_DOWN, RPM_RATE_UP)))

    # brake, for what the closed throttle doesn't cover
    throttle_closed = float(np.clip((hold - throttle) / max(hold - THROTTLE_MIN, 1.0), 0.0, 1.0))
    brake_accel = min(0.0, accel - interp(v_ego, tune.coast_accel) * throttle_closed)
    brake = int(round(np.interp(brake_accel, CarControllerParams.BRAKE_LOOKUP_BP, CarControllerParams.BRAKE_LOOKUP_V)))
    if brake < (BRAKE_RELEASE if self.braking else BRAKE_ENGAGE):
      brake = 0
    self.braking = brake > 0

    crawl_brake = interp(v_ego, CRAWL_BRAKE) if self.decel_req else 0.0
    self.crawl_brake = rate_limit(crawl_brake, 0.0 if launching else self.crawl_brake, -CRAWL_BRAKE_RATE, CRAWL_BRAKE_RATE)
    full_brake = np.interp(self.accel, [ACCEL_MIN, ACCEL_MIN + FULL_BRAKE_SPAN], [BRAKE_MAX, 0.0])
    brake = max(brake, int(round(self.crawl_brake)), int(round(full_brake)))

    # safety blocks frames over its limits instead of clipping them
    self.throttle = int(round(np.clip(throttle, THROTTLE_MIN, min(interp(v_ego, tune.throttle_max), THROTTLE_MAX_ABS))))
    self.rpm = int(np.clip(self.rpm_last, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX))
    self.brake = int(np.clip(brake, 0, BRAKE_MAX))

    # no throttle while the brake is still releasing
    if self.brake > 0:
      self.throttle = min(self.throttle, THROTTLE_INACTIVE)
    if self.stock_aeb:
      self.throttle, self.rpm, self.rpm_last = THROTTLE_MIN, 0, None

  def update_brake_lamp(self, CS):
    self.lamp_accel.update(CS.out.aEgo)
    self.lamp_frames = self.lamp_frames + 1 if self.brake >= LAMP_BRAKE_ON else 0
    if self.brake_lamp:
      slowing = CS.out.vEgo < LAMP_CRAWL_OFF or self.lamp_accel.x <= LAMP_ACCEL_OFF
      self.brake_lamp = self.brake > LAMP_BRAKE_OFF and slowing
    else:
      slowing = CS.out.vEgo < LAMP_CRAWL_ON or self.lamp_accel.x <= LAMP_ACCEL_ON
      self.brake_lamp = self.lamp_frames >= LAMP_FRAMES and slowing

  def update_gas_tap(self, CC, CS):
    # The camera holds the car at a standstill until the driver presses the gas, and faults if it drives off
    # anyway. Tap the gas in its copy of Throttle once openpilot has released the brake and wants to go.
    leaving_hold = CC.longActive and CS.out.standstill and CS.es_brake_msg["Cruise_Brake_Active"] and \
                   self.brake_sent == 0 and self.throttle_sent > THROTTLE_INACTIVE
    self.gas_tap_frames = min(self.gas_tap_frames + 1, GAS_TAP_MAX_FRAMES) if leaving_hold else 0

  @property
  def gas_tap(self) -> int:
    return GAS_TAP_PEDAL if 0 < self.gas_tap_frames < GAS_TAP_MAX_FRAMES else 0
