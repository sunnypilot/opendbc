"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.car_status import create_status_parsers, update_car_status


def _pack_frames(dbc_name: str, bus: int, frames: list[tuple[str, dict[str, float]]]) -> list[tuple[int, list[CanData]]]:
  packer = CANPacker(dbc_name)
  can_datas = [CanData(*packer.make_can_msg(msg, bus, values)) for msg, values in frames]
  return [(1_000_000_000, can_datas)]


class TestCarStatus(unittest.TestCase):
  def _run_brand(
    self,
    brand: str,
    dbc_name: str,
    frames: list[tuple[str, dict[str, float]]],
    *,
    flags: int = 0,
    bus: int = 0,
    bus_enum: Bus = Bus.pt,
    door_open: bool = False,
  ) -> structs.CarStatus:
    CP = structs.CarParams(brand=brand, flags=flags)
    CS = structs.CarState(doorOpen=door_open)
    base_parsers = {bus_enum: CANParser(dbc_name, [], bus)}
    status_parsers = create_status_parsers(CP, base_parsers)
    if frames:
      packets = _pack_frames(dbc_name, bus, frames)
      for cp in status_parsers.values():
        cp.update(packets)
    return update_car_status(CP, CS, status_parsers)

  def test_unseen_messages_stay_invalid(self):
    status = self._run_brand("toyota", "toyota_nodsu_pt_generated", [])
    self.assertFalse(status.odometerValid)
    self.assertFalse(status.doorsLockedValid)
    self.assertFalse(status.fuelLevelValid)
    self.assertFalse(status.hvSocValid)
    self.assertTrue(status.doorOpenValid)
    self.assertFalse(status.doorOpen)

  def test_toyota_odometer_miles_and_locks(self):
    status = self._run_brand(
      "toyota",
      "toyota_nodsu_pt_generated",
      [
        ("UI_SETTING", {"ODOMETER": 10000}),
        ("BODY_CONTROL_STATE_2", {"UNITS": 3}),
        ("DOOR_LOCKS", {"LOCK_STATUS": 0}),
      ],
      door_open=True,
    )
    self.assertTrue(status.odometerValid)
    self.assertAlmostEqual(status.odometerKm, 16093.44, places=1)
    self.assertTrue(status.doorsLockedValid)
    self.assertTrue(status.doorsLocked)
    self.assertTrue(status.doorOpenValid)
    self.assertTrue(status.doorOpen)

    unlocked = self._run_brand(
      "toyota",
      "toyota_nodsu_pt_generated",
      [("DOOR_LOCKS", {"LOCK_STATUS": 1})],
    )
    self.assertTrue(unlocked.doorsLockedValid)
    self.assertFalse(unlocked.doorsLocked)

  def test_hyundai_can_metrics(self):
    status = self._run_brand(
      "hyundai",
      "hyundai_can_generated",
      [
        ("CLU13", {"CF_Clu_FuelDispLvl": 16, "CF_Clu_DTE": 300}),
        ("CLU12", {"CF_Clu_Odometer": 54321.5}),
        ("CGW1", {"CF_Gway_TrunkTgSw": 1, "CF_Gway_HoodSw": 0}),
        ("FATC11", {"CR_Fatc_OutTemp": 22.5}),
        ("TPMS11", {"TPMS_W_LAMP": 1}),
        ("BAT11", {"BAT_SOC": 84}),
      ],
    )
    self.assertTrue(status.fuelLevelValid)
    self.assertAlmostEqual(status.fuelLevelPct, (16 / 31.0) * 100.0, places=1)
    self.assertTrue(status.fuelRangeValid)
    self.assertAlmostEqual(status.fuelRangeKm, 300.0, places=1)
    self.assertTrue(status.odometerValid)
    self.assertAlmostEqual(status.odometerKm, 54321.5, places=1)
    self.assertTrue(status.trunkOpenValid)
    self.assertTrue(status.trunkOpen)
    self.assertTrue(status.hoodOpenValid)
    self.assertFalse(status.hoodOpen)
    self.assertTrue(status.outsideTempValid)
    self.assertAlmostEqual(status.outsideTempC, 22.5, places=1)
    self.assertTrue(status.tpmsLowValid)
    self.assertTrue(status.tpmsLow)
    self.assertTrue(status.battery12vSocValid)
    self.assertAlmostEqual(status.battery12vSocPct, 84.0, places=1)

  def test_hyundai_canfd_metrics_and_cam_bus(self):
    status = self._run_brand(
      "hyundai",
      "hyundai_canfd_generated",
      [
        ("DOORS_SEATBELTS", {"DRIVER_DOOR": 0, "PASSENGER_REAR_DOOR": 1}),
        ("PDC_FD_03_200ms", {"DoorLock_DrvDrUnLkSta": 0}),
        ("ICU_05_200ms", {"Trunk_TrnkTlgtSwSta": 1}),
        ("ICU_10_200ms", {"ICU_BS2SoC": 78}),
      ],
      flags=int(HyundaiFlags.CANFD),
      bus=2,
      bus_enum=Bus.cam,
    )
    self.assertTrue(status.doorOpenValid)
    self.assertTrue(status.doorOpen)
    self.assertTrue(status.doorsLockedValid)
    self.assertTrue(status.doorsLocked)
    self.assertTrue(status.trunkOpenValid)
    self.assertTrue(status.trunkOpen)
    self.assertTrue(status.battery12vSocValid)
    self.assertAlmostEqual(status.battery12vSocPct, 78.0, places=1)

  def test_ford_full_metrics(self):
    status = self._run_brand(
      "ford",
      "ford_lincoln_base_pt",
      [
        ("Battery_Traction_4_FD1", {"BattTracSoc2_Pc_Actl": 82.5}),
        ("Cluster_HEV_Data1_FD1", {"ChrgStat_D_Dsply": 4}),
        ("Cluster_Info_3_FD1", {"FuelLvl_Pc_Dsply": 64.0}),
        ("IPC_Send_Signals_2_FD1", {"FuelRange_L_Dsply": 410.0}),
        ("Locking_Systems_2_FD1", {"Veh_Lock_Status": 1}),
        ("BodyInfo_3_FD1", {"DrStatTgate_B_Actl": 0, "DrStatHood_B_Actl": 1}),
        ("Cluster_Info1_FD1", {"OdometerMasterValue": 12345}),
        ("Climate_Control_Data_FD1", {"Outside_Air_Temp_Stat": 19.5}),
        ("Tire_Pressure_Data_FD1", {
          "Tire_Press_LF_Data": 240,
          "Tire_Press_RF_Data": 240,
          "Tire_Press_LR_OLR_Data": 165,
          "Tire_Press_RR_ORR_Data": 240,
        }),
        ("Battery_Mgmt_3_FD1", {"BSBattSOC": 91}),
      ],
    )
    self.assertTrue(status.hvSocValid)
    self.assertAlmostEqual(status.hvSocPct, 82.5, places=1)
    self.assertTrue(status.chargingValid)
    self.assertTrue(status.charging)
    self.assertTrue(status.fuelLevelValid)
    self.assertAlmostEqual(status.fuelLevelPct, 64.0, places=0)
    self.assertTrue(status.fuelRangeValid)
    self.assertAlmostEqual(status.fuelRangeKm, 410.0, places=0)
    self.assertTrue(status.doorsLockedValid)
    self.assertTrue(status.doorsLocked)
    self.assertTrue(status.trunkOpenValid)
    self.assertFalse(status.trunkOpen)
    self.assertTrue(status.hoodOpenValid)
    self.assertTrue(status.hoodOpen)
    self.assertTrue(status.odometerValid)
    self.assertAlmostEqual(status.odometerKm, 12345.0, places=0)
    self.assertTrue(status.outsideTempValid)
    self.assertAlmostEqual(status.outsideTempC, 19.5, places=1)
    self.assertTrue(status.tpmsLowValid)
    self.assertTrue(status.tpmsLow)
    self.assertTrue(status.battery12vSocValid)
    self.assertAlmostEqual(status.battery12vSocPct, 91.0, places=0)

  def test_vw_mqb_and_mazda(self):
    vw = self._run_brand(
      "volkswagen",
      "vw_mqb",
      [
        ("Kombi_03", {"KBI_Tankinhalt_hochaufl": 30.0, "KBI_Max_Tankinhalt": 60.0}),
        ("Kombi_02", {"KBI_Kilometerstand": 80000, "KBI_Aussen_Temp_gef": 12.0}),
        ("Gateway_72", {"ZV_HD_offen": 1, "BCM1_MH_Schalter": 0}),
      ],
    )
    self.assertTrue(vw.fuelLevelValid)
    self.assertAlmostEqual(vw.fuelLevelPct, 50.0, places=1)
    self.assertTrue(vw.odometerValid)
    self.assertAlmostEqual(vw.odometerKm, 80000.0, places=0)
    self.assertTrue(vw.outsideTempValid)
    self.assertAlmostEqual(vw.outsideTempC, 12.0, places=1)
    self.assertTrue(vw.trunkOpen)
    self.assertFalse(vw.hoodOpen)

    mazda = self._run_brand(
      "mazda",
      "mazda_2017",
      [
        ("DOORS", {"DOORS_UNLOCKED": 0}),
        ("TRACTION", {"TPMS_WARNING_DOUBLE_BLINK": 1}),
      ],
    )
    self.assertTrue(mazda.doorsLockedValid)
    self.assertTrue(mazda.doorsLocked)
    self.assertTrue(mazda.tpmsLowValid)
    self.assertTrue(mazda.tpmsLow)


if __name__ == "__main__":
  unittest.main()
