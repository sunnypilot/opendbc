""" AUTO-FORMATTED USING opendbc/car/debug/format_fingerprints.py, EDIT STRUCTURE THERE."""
from opendbc.car.structs import CarParams
from opendbc.car.psa.values import CAR

from opendbc.sunnypilot.car.fingerprints_ext import merge_fw_versions
from opendbc.sunnypilot.car.psa.fingerprints_ext import FW_VERSIONS_EXT

Ecu = CarParams.Ecu

FW_VERSIONS = {
  CAR.PSA_PEUGEOT_208: {
    (Ecu.fwdRadar, 0x6b6, None): [
      b'212053276',
    ],
  },
}

FW_VERSIONS = merge_fw_versions(FW_VERSIONS, FW_VERSIONS_EXT)
