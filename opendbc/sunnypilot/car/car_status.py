"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import StrEnum

from opendbc.can import CANParser
from opendbc.can.dbc import DBC
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import HyundaiFlags

FORD_LOW_TPMS_KPA = 180.0

HYUNDAI_CAN_STATUS_MESSAGES: tuple[str, ...] = (
  "CLU13",
  "CLU12",
  "CGW1",
  "FATC11",
  "DATC11",
  "CGW3",
  "TPMS11",
  "BAT11",
)

HYUNDAI_CANFD_STATUS_MESSAGES: tuple[str, ...] = (
  "DOORS_SEATBELTS",
  "PDC_FD_03_200ms",
  "ICU_10_200ms",
  "ICU_05_200ms",
)

BRAND_STATUS_MESSAGES: dict[str, tuple[str, ...]] = {
  "ford": (
    "Battery_Traction_4_FD1",
    "Cluster_HEV_Data1_FD1",
    "Cluster_Info_3_FD1",
    "Powertrain_Data_4",
    "IPC_Send_Signals_2_FD1",
    "Locking_Systems_2_FD1",
    "BodyInfo_3_FD1",
    "Cluster_Info1_FD1",
    "Climate_Control_Data_FD1",
    "Tire_Pressure_Data_FD1",
    "Battery_Mgmt_3_FD1",
  ),
  "toyota": (
    "UI_SETTING",
    "BODY_CONTROL_STATE_2",
    "DOOR_LOCKS",
  ),
  "honda": (
    "ODOMETER",
    "DOORS_STATUS",
  ),
  "volkswagen": (
    "Kombi_02",
    "Kombi_03",
    "Diagnose_01",
    "Kombi_3",
    "Kombi_2",
    "Gateway_72",
    "Gateway_05",
    "BSG_Kombi",
    "ZV_02",
    "RDK_Status",
  ),
  "mazda": (
    "DOORS",
    "TRACTION",
  ),
  "rivian": (
    "Cluster",
    "BCM_Status",
  ),
  "psa": (
    "Dat6_BSI",
  ),
  "chrysler": (
    "BCM_1",
    "DOORS",
  ),
  "subaru": (
    "BodyInfo",
  ),
  "nissan": (
    "DOORS_LIGHTS",
  ),
}


def _status_messages_for(CP: structs.CarParams) -> tuple[str, ...]:
  if CP.brand == "hyundai":
    if CP.flags & HyundaiFlags.CANFD:
      return HYUNDAI_CANFD_STATUS_MESSAGES
    return HYUNDAI_CAN_STATUS_MESSAGES
  return BRAND_STATUS_MESSAGES.get(CP.brand, ())


def create_status_parsers(CP: structs.CarParams, can_parsers: dict[StrEnum, CANParser]) -> dict[StrEnum, CANParser]:
  """Optional frequency-0 parsers isolated from ADAS canValid checks."""
  candidates = _status_messages_for(CP)
  if not candidates:
    return {}

  parsers: dict[StrEnum, CANParser] = {}
  for bus, cp in can_parsers.items():
    if cp is None:
      continue
    dbc = DBC(cp.dbc_name)
    present = [(msg, 0) for msg in candidates if msg in dbc.name_to_msg]
    if present:
      parsers[bus] = CANParser(cp.dbc_name, present, cp.bus)
  return parsers


def _seen(cp: CANParser, msg: str, sig: str) -> bool:
  return msg in cp.ts_nanos and sig in cp.ts_nanos[msg] and cp.ts_nanos[msg][sig] > 0


def _find(parsers: dict[StrEnum, CANParser], msg: str, sig: str) -> float | None:
  for cp in parsers.values():
    if _seen(cp, msg, sig):
      return float(cp.vl[msg][sig])
  return None


def _first_in_range(
  parsers: dict[StrEnum, CANParser],
  candidates: tuple[tuple[str, str], ...],
  lo: float,
  hi: float,
) -> float | None:
  for msg, sig in candidates:
    val = _find(parsers, msg, sig)
    if val is not None and lo <= val <= hi:
      return val
  return None


def _update_ford(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  hv_soc = _find(parsers, "Battery_Traction_4_FD1", "BattTracSoc2_Pc_Actl")
  if hv_soc is not None and 0.0 <= hv_soc <= 100.0:
    status.hvSocValid = True
    status.hvSocPct = hv_soc

  chrg = _find(parsers, "Cluster_HEV_Data1_FD1", "ChrgStat_D_Dsply")
  if chrg is not None and chrg != 7:
    status.chargingValid = True
    status.charging = int(chrg) == 4  # VAL_TABLE_: 4 = In_Progress

  fuel = _first_in_range(
    parsers,
    (("Cluster_Info_3_FD1", "FuelLvl_Pc_Dsply"), ("Powertrain_Data_4", "FuelLvl_Pc_DsplyEng")),
    0.0,
    100.0,
  )
  if fuel is not None:
    status.fuelLevelValid = True
    status.fuelLevelPct = fuel

  fuel_range = _first_in_range(
    parsers,
    (("IPC_Send_Signals_2_FD1", "FuelRange_L_Dsply"), ("Powertrain_Data_4", "FuelRange_L_DsplyEng")),
    1.0,
    3000.0,
  )
  if fuel_range is not None:
    status.fuelRangeValid = True
    status.fuelRangeKm = fuel_range

  lock = _find(parsers, "Locking_Systems_2_FD1", "Veh_Lock_Status")
  if lock is not None:
    status.doorsLockedValid = True
    status.doorsLocked = int(lock) in (0, 1)  # 0=LOCK_DBL, 1=LOCK_ALL

  tgate = _find(parsers, "BodyInfo_3_FD1", "DrStatTgate_B_Actl")
  if tgate is not None:
    inner = _find(parsers, "BodyInfo_3_FD1", "DrStatInnrTgate_B_Actl") or 0.0
    status.trunkOpenValid = True
    status.trunkOpen = bool(tgate) or bool(inner)

  hood = _find(parsers, "BodyInfo_3_FD1", "DrStatHood_B_Actl")
  if hood is not None:
    status.hoodOpenValid = True
    status.hoodOpen = bool(hood)

  odo = _find(parsers, "Cluster_Info1_FD1", "OdometerMasterValue")
  if odo is not None and 0.0 < odo < 2_000_000.0:
    status.odometerValid = True
    status.odometerKm = odo

  temp = _find(parsers, "Climate_Control_Data_FD1", "Outside_Air_Temp_Stat")
  if temp is not None and -50.0 <= temp <= 80.0:
    status.outsideTempValid = True
    status.outsideTempC = temp

  pressures = [
    _find(parsers, "Tire_Pressure_Data_FD1", sig)
    for sig in ("Tire_Press_LF_Data", "Tire_Press_RF_Data", "Tire_Press_LR_OLR_Data", "Tire_Press_RR_ORR_Data")
  ]
  valid_pressures = [p for p in pressures if p is not None and 50.0 <= p <= 600.0]
  if valid_pressures:
    status.tpmsLowValid = True
    status.tpmsLow = any(p < FORD_LOW_TPMS_KPA for p in valid_pressures)

  soc_12v = _find(parsers, "Battery_Mgmt_3_FD1", "BSBattSOC")
  if soc_12v is not None and 0.0 <= soc_12v <= 100.0:
    status.battery12vSocValid = True
    status.battery12vSocPct = soc_12v


def _update_hyundai_can(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  fuel_lvl = _find(parsers, "CLU13", "CF_Clu_FuelDispLvl")
  if fuel_lvl is not None and 0.0 <= fuel_lvl <= 31.0:
    status.fuelLevelValid = True
    status.fuelLevelPct = min(100.0, (fuel_lvl / 31.0) * 100.0)

  dte = _find(parsers, "CLU13", "CF_Clu_DTE")
  if dte is not None and 0.0 < dte < 1020.0:
    unit = _find(parsers, "CLU13", "CF_Clu_TripUnit")
    status.fuelRangeValid = True
    status.fuelRangeKm = dte * CV.MPH_TO_KPH if unit == 1 else dte

  odo = _find(parsers, "CLU12", "CF_Clu_Odometer")
  if odo is not None and 0.0 < odo < 2_000_000.0:
    status.odometerValid = True
    status.odometerKm = odo

  trunk = _find(parsers, "CGW1", "CF_Gway_TrunkTgSw")
  if trunk is not None:
    status.trunkOpenValid = True
    status.trunkOpen = bool(trunk)

  hood = _find(parsers, "CGW1", "CF_Gway_HoodSw")
  if hood is not None:
    status.hoodOpenValid = True
    status.hoodOpen = bool(hood)

  temp = _first_in_range(
    parsers,
    (
      ("FATC11", "CR_Fatc_OutTemp"),
      ("DATC11", "CR_Datc_OutTempC"),
      ("CGW3", "C_MirOutTempSns"),
    ),
    -50.0,
    80.0,
  )
  if temp is not None:
    status.outsideTempValid = True
    status.outsideTempC = temp

  tpms_lamp = _find(parsers, "TPMS11", "TPMS_W_LAMP")
  if tpms_lamp is not None:
    pos_lamps = [
      _find(parsers, "TPMS11", sig) or 0.0
      for sig in ("POS_FL_W_LAMP", "POS_FR_W_LAMP", "POS_RL_W_LAMP", "POS_RR_W_LAMP")
    ]
    status.tpmsLowValid = True
    status.tpmsLow = bool(tpms_lamp) or any(bool(v) for v in pos_lamps)

  soc_12v = _find(parsers, "BAT11", "BAT_SOC")
  if soc_12v is not None and 0.0 <= soc_12v <= 100.0:
    status.battery12vSocValid = True
    status.battery12vSocPct = soc_12v


def _update_hyundai_canfd(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  doors = [
    _find(parsers, "DOORS_SEATBELTS", sig)
    for sig in ("DRIVER_DOOR", "PASSENGER_DOOR", "DRIVER_REAR_DOOR", "PASSENGER_REAR_DOOR")
  ]
  if any(d is not None for d in doors):
    status.doorOpenValid = True
    status.doorOpen = any(bool(d) for d in doors if d is not None)

  lock = _find(parsers, "PDC_FD_03_200ms", "DoorLock_DrvDrUnLkSta")
  if lock is None:
    lock = _find(parsers, "ICU_05_200ms", "DoorLock_DrvDrUnLkSta")
  if lock is not None and int(lock) in (0, 1):
    status.doorsLockedValid = True
    status.doorsLocked = int(lock) == 0  # 0=Lock, 1=Unlock

  trunk = _find(parsers, "ICU_05_200ms", "Trunk_TrnkTlgtSwSta")
  if trunk is not None and int(trunk) in (0, 1):
    status.trunkOpenValid = True
    status.trunkOpen = int(trunk) == 1

  soc_12v = _find(parsers, "ICU_10_200ms", "ICU_BS2SoC")
  if soc_12v is not None and 0.0 <= soc_12v <= 100.0:
    status.battery12vSocValid = True
    status.battery12vSocPct = soc_12v


def _update_toyota(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  odo = _find(parsers, "UI_SETTING", "ODOMETER")
  if odo is not None and 0.0 < odo < 1_048_575.0:
    units = _find(parsers, "BODY_CONTROL_STATE_2", "UNITS")
    status.odometerValid = True
    status.odometerKm = odo * CV.MPH_TO_KPH if units in (3, 4) else odo

  lock = _find(parsers, "DOOR_LOCKS", "LOCK_STATUS")
  if lock is not None:
    status.doorsLockedValid = True
    status.doorsLocked = int(lock) == 0  # 0=locked, 1=unlocked


def _update_honda(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  odo = _find(parsers, "ODOMETER", "ODOMETER")
  if odo is not None and 0.0 < odo < 2_000_000.0:
    status.odometerValid = True
    status.odometerKm = odo

  trunk = _find(parsers, "DOORS_STATUS", "TRUNK_OPEN")
  if trunk is not None:
    status.trunkOpenValid = True
    status.trunkOpen = bool(trunk)


def _update_volkswagen(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  fuel_l = _find(parsers, "Kombi_03", "KBI_Tankinhalt_hochaufl")
  max_l = _find(parsers, "Kombi_03", "KBI_Max_Tankinhalt")
  if fuel_l is not None and max_l is not None and 10.0 <= max_l <= 126.5 and 0.0 <= fuel_l <= max_l * 1.05:
    status.fuelLevelValid = True
    status.fuelLevelPct = min(100.0, (fuel_l / max_l) * 100.0)

  lock = _find(parsers, "ZV_02", "ZV_verriegelt_extern_ist")
  if lock is not None:
    status.doorsLockedValid = True
    status.doorsLocked = bool(lock)

  trunk = _find(parsers, "Gateway_72", "ZV_HD_offen")
  if trunk is not None:
    status.trunkOpenValid = True
    status.trunkOpen = bool(trunk)

  hood = _find(parsers, "Gateway_72", "BCM1_MH_Schalter")
  if hood is None:
    hood = _find(parsers, "BSG_Kombi", "Motorhaube_geoeffnet")
  if hood is not None:
    status.hoodOpenValid = True
    status.hoodOpen = bool(hood)

  odo = _first_in_range(
    parsers,
    (
      ("Kombi_02", "KBI_Kilometerstand"),
      ("Diagnose_01", "KBI_Kilometerstand"),
      ("Kombi_3", "Kilometerstand"),
    ),
    1.0,
    2_000_000.0,
  )
  if odo is not None:
    status.odometerValid = True
    status.odometerKm = odo

  temp = _first_in_range(
    parsers,
    (
      ("Kombi_02", "KBI_Aussen_Temp_gef"),
      ("Gateway_72", "BCM1_Aussen_Temp_ungef"),
      ("Gateway_05", "BCM1_Aussen_Temp_ungef"),
      ("Kombi_2", "Aussentemperatur_gefiltert"),
    ),
    -50.0,
    80.0,
  )
  if temp is not None:
    status.outsideTempValid = True
    status.outsideTempC = temp

  tpms = _find(parsers, "RDK_Status", "RKS_Lampe")
  if tpms is not None:
    status.tpmsLowValid = True
    status.tpmsLow = bool(tpms)


def _update_mazda(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  unlocked = _find(parsers, "DOORS", "DOORS_UNLOCKED")
  if unlocked is not None:
    status.doorsLockedValid = True
    status.doorsLocked = not bool(unlocked)

  tpms = _find(parsers, "TRACTION", "TPMS_WARNING_DOUBLE_BLINK")
  if tpms is not None:
    status.tpmsLowValid = True
    status.tpmsLow = bool(tpms)


def _update_rivian(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  odo = _find(parsers, "Cluster", "Cluster_Odometer")
  if odo is not None and 0.0 < odo < 2_000_000.0:
    status.odometerValid = True
    status.odometerKm = odo

  temp = _find(parsers, "BCM_Status", "BCM_AmbientAirTemperature")
  if temp is not None and -50.0 <= temp <= 80.0:
    status.outsideTempValid = True
    status.outsideTempC = temp


def _update_psa(status: structs.CarStatus, parsers: dict[StrEnum, CANParser]) -> None:
  soc_12v = _find(parsers, "Dat6_BSI", "P272_Com_rBattCh")
  if soc_12v is not None and 0.0 <= soc_12v <= 100.0:
    status.battery12vSocValid = True
    status.battery12vSocPct = soc_12v


def _update_trunk_only(status: structs.CarStatus, parsers: dict[StrEnum, CANParser], brand: str) -> None:
  candidates: dict[str, tuple[tuple[str, str], ...]] = {
    "chrysler": (("BCM_1", "DOOR_OPEN_TRUNK"), ("DOORS", "TRUNK")),
    "subaru": (("BodyInfo", "DOOR_OPEN_TRUNK"),),
    "nissan": (("DOORS_LIGHTS", "BOOT_OPEN"),),
  }
  for msg, sig in candidates.get(brand, ()):
    val = _find(parsers, msg, sig)
    if val is not None:
      status.trunkOpenValid = True
      status.trunkOpen = bool(val)
      return


def update_car_status(
  CP: structs.CarParams,
  CS: structs.CarState,
  status_parsers: dict[StrEnum, CANParser],
) -> structs.CarStatus:
  status = structs.CarStatus()
  brand = CP.brand

  if brand == "ford":
    _update_ford(status, status_parsers)
  elif brand == "hyundai":
    if CP.flags & HyundaiFlags.CANFD:
      _update_hyundai_canfd(status, status_parsers)
    else:
      _update_hyundai_can(status, status_parsers)
  elif brand == "toyota":
    _update_toyota(status, status_parsers)
  elif brand == "honda":
    _update_honda(status, status_parsers)
  elif brand == "volkswagen":
    _update_volkswagen(status, status_parsers)
  elif brand == "mazda":
    _update_mazda(status, status_parsers)
  elif brand == "rivian":
    _update_rivian(status, status_parsers)
  elif brand == "psa":
    _update_psa(status, status_parsers)
  elif brand in ("chrysler", "subaru", "nissan"):
    _update_trunk_only(status, status_parsers, brand)
  elif brand == "body":
    if CS.fuelGauge > 0.0:
      status.hvSocValid = True
      status.hvSocPct = min(100.0, CS.fuelGauge * 100.0)
    status.chargingValid = True
    status.charging = bool(CS.charging)

  if not status.doorOpenValid and brand not in ("body", "mock"):
    status.doorOpenValid = True
    status.doorOpen = bool(CS.doorOpen)

  return status
