from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.volvo.carcontroller import CarController
from opendbc.car.volvo.carstate import CarState
from opendbc.car.volvo.radar_interface import RadarInterface
from opendbc.car.volvo.values import DBC


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  # ESR radar tracks
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "volvo"

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.volvo)]

    # Delphi ESR radar tracks
    ret.radarUnavailable = Bus.radar not in DBC[candidate]

    ret.steerControlType = structs.CarParams.SteerControlType.angle

    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 0.8

    # OP long: the stock ACC engages and keeps the set speed; OP owns the ECM, the camera shown ACC standby
    ret.alphaLongitudinalAvailable = True
    ret.openpilotLongitudinalControl = alpha_long
    if ret.openpilotLongitudinalControl:
      ret.longitudinalActuatorDelay = 0.5  # FSM3 accel to aEgo delay
      # Integral-only accel loop: the car brakes short of OP's request
      ret.longitudinalTuning.kiBP = [0.]
      ret.longitudinalTuning.kiV = [0.2]

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
 car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    ret.intelligentCruiseButtonManagementAvailable = True
    return ret
