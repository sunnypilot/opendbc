from dataclasses import dataclass, field

from opendbc.car.structs import CarParams
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimits
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts, SupportType
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries, p16, uds

from opendbc.sunnypilot.car.psa.values_ext import PSAFlagsSP

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 1

  ANGLE_LIMITS: AngleSteeringLimits = AngleSteeringLimits(
    390, # deg
    ([0., 5., 25.], [2.5, 1.5, .2]),
    ([0., 5., 25.], [5., 2., .3]),
  )
  STEER_DRIVER_ALLOWANCE = 0.5  # Driver intervention threshold, Nm


@dataclass
class PSACarDocs(CarDocs):
  package: str = "Adaptive Cruise Control (ACC) & Lane Assist"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.psa_a]))


@dataclass
class PSANonAccCarDocs(PSACarDocs):
  package: str = "No Adaptive Cruise Control (Non-ACC)"
  support_type: SupportType = SupportType.COMMUNITY
  support_link: str | None = "community"


@dataclass
class PSAPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'psa_aee2010_r3',
  })


@dataclass
class PSANonAccPlatformConfig(PSAPlatformConfig):
  def init(self):
    self.sp_flags |= PSAFlagsSP.NON_ACC


class CAR(Platforms):
  PSA_PEUGEOT_208 = PSAPlatformConfig(
    [PSACarDocs("Peugeot 208 2019-25")],
    CarSpecs(wheelbase=2.54, steerRatio=17.6),
  )

  # port extensions
  PSA_CITROEN_BERLINGO_NON_ACC = PSANonAccPlatformConfig(
    [PSANonAccCarDocs("Citroen Berlingo Non-ACC 2025")],
    CarSpecs(wheelbase=2.785, steerRatio=17.6),
  )


# PSA ECUs respond on tx address - 0x20. The ZA zone (F080) holds the ECU part numbers.
PSA_DIAGNOSTIC_REQUEST = bytes([uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL, uds.SESSION_TYPE.DEFAULT])
PSA_DIAGNOSTIC_RESPONSE = bytes([uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL + 0x40, uds.SESSION_TYPE.DEFAULT])
PSA_ZA_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + p16(0xF080)
PSA_ZA_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + p16(0xF080)
PSA_RX_OFFSET = -0x20

FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"(?:\d{9}|\x98[\x00-\xff]{3}\x80[\x00-\xff]{17})",
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.UDS_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.UDS_VERSION_RESPONSE],
      bus=0,
      whitelist_ecus=[Ecu.fwdRadar],
    ),
    Request(
      [PSA_DIAGNOSTIC_REQUEST, PSA_ZA_REQUEST],
      [PSA_DIAGNOSTIC_RESPONSE, PSA_ZA_RESPONSE],
      rx_offset=PSA_RX_OFFSET,
      bus=0,
      obd_multiplexing=False,
      whitelist_ecus=[Ecu.eps],
    ),
  ],
)

DBC = CAR.create_dbc_map()
