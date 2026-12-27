"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car.structs import CarParams
from opendbc.car.psa.values import CAR

Ecu = CarParams.Ecu

FW_VERSIONS_EXT = {
  CAR.PSA_CITROEN_BERLINGO_NON_ACC: {
    (Ecu.eps, 0x6b5, None): [
      b'\x98bWY\x80\x00!\x98r\x01T\x80\xd0\x12\xff\xff\xff\x01\xff\xff\xff\xff',
    ],
  },
}
