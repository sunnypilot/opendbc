"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import StrEnum
from opendbc.car import Bus, structs

from opendbc.car.subaru.values import SubaruFlags
from opendbc.sunnypilot.mads_base import MadsCarStateBase
from opendbc.can.parser import CANParser

ButtonType = structs.CarState.ButtonEvent.Type


class MadsCarState(MadsCarStateBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)
    # Forester pre-global LKAS_Button is a latched on/off level, not a momentary press.
    # None until the first real frame so startup does not look like a click.
    self._preglobal_lkas_latched: int | None = None

  @staticmethod
  def create_lkas_button_events(cur_btn: int, prev_btn: int,
                                buttons_dict: dict[int, structs.CarState.ButtonEvent.Type]) -> list[structs.CarState.ButtonEvent]:
    events: list[structs.CarState.ButtonEvent] = []

    if cur_btn == prev_btn:
      return events

    state_changes = [
      {"pressed": prev_btn != cur_btn and cur_btn != 2 and not (prev_btn == 2 and cur_btn == 1)},
      {"pressed": prev_btn != cur_btn and cur_btn == 2 and cur_btn != 1},
    ]

    for change in state_changes:
      if change["pressed"]:
        events.append(structs.CarState.ButtonEvent(pressed=change["pressed"],
                                                   type=buttons_dict.get(cur_btn, ButtonType.unknown)))
    return events

  def update_mads(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    cp_cam = can_parsers[Bus.cam]

    self.prev_lkas_button = self.lkas_button
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      # All pre-global DBCs have ES_DashStatus (Forester 0x163, Outback/Legacy 0x166).
      # LKAS_Button (bit 38) is Forester-only; .get keeps other pre-global platforms at 0.
      # Each physical click toggles the bit and leaves it there. Honor either edge so one
      # click toggles MADS. The global helper below only emits on the value becoming 1,
      # which made a click from the usual "on" state do nothing until a second click.
      dash_ts = cp_cam.ts_nanos.get("ES_DashStatus", {})
      cur = int(cp_cam.vl["ES_DashStatus"].get("LKAS_Button", 0))
      if dash_ts.get("LKAS_Button", 0) > 0:
        if self._preglobal_lkas_latched is not None and cur != self._preglobal_lkas_latched:
          ret.buttonEvents = [structs.CarState.ButtonEvent(pressed=True, type=ButtonType.lkas)]
        self._preglobal_lkas_latched = cur
      self.lkas_button = cur
    else:
      self.lkas_button = int(cp_cam.vl["ES_LKAS_State"]["LKAS_Dash_State"])
      ret.buttonEvents = self.create_lkas_button_events(self.lkas_button, self.prev_lkas_button, {1: ButtonType.lkas})
