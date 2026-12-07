import math
from collections.abc import Mapping

from opendbc.car.carlog import carlog
from opendbc.can.dbc import DBC, Signal, SignalType


class CANPacker:
  def __init__(self, dbc_name: str):
    self.dbc = DBC(dbc_name)
    self.counters: dict[int, int] = {}
    self._msg_cache: dict[int, tuple] = {}

  def _get_msg_entry(self, address: int):
    entry = self._msg_cache.get(address)
    if entry is not None:
      return entry
    msg = self.dbc.addr_to_msg.get(address)
    if msg is None:
      return None
    counter_sigs = tuple(s for s in msg.sigs.values() if s.type == SignalType.COUNTER or s.name == "COUNTER")
    counter_names = frozenset(s.name for s in counter_sigs)
    checksum_sigs = tuple(s for s in msg.sigs.values() if s.calc_checksum is not None)
    entry = (msg, msg.size, msg.sigs, counter_sigs, counter_names, checksum_sigs)
    self._msg_cache[address] = entry
    return entry

  def pack(self, address: int, values: Mapping[str, float]) -> bytearray:
    entry = self._get_msg_entry(address)
    if entry is None:
      carlog.error(f"msg not found for {address=}")
      return bytearray()
    msg, msg_size, sigs, counter_sigs, counter_names, checksum_sigs = entry
    dat = bytearray(msg_size)
    counter_set = False
    floor = math.floor
    for name, value in values.items():
      sig = sigs.get(name)
      if sig is None:
        carlog.error(f"unknown signal {name=} in {msg.name}")
        continue
      if sig._unit_scale:
        ival = int(floor(value + 0.5))
      else:
        ival = int(floor((value - sig.offset) * sig._inv_factor + 0.5))
      if ival < 0:
        ival = (1 << sig.size) + ival
      if ival != 0:
        set_value(dat, sig, ival)
      if name in counter_names:
        counter_set = True
    if counter_set:
      self.counters[address] = sum(s.get_raw_value(dat) << s.counter_shift for s in counter_sigs)
    elif counter_sigs:
      counter = self.counters.get(address, 0)
      for sig in counter_sigs:
        set_value(dat, sig, counter >> sig.counter_shift)
      self.counters[address] = (counter + 1) % (counter_sigs[0].max_counter + 1)
    for sig in checksum_sigs:
      checksum = sig.calc_checksum(address, sig, dat)
      set_value(dat, sig, checksum)
    return dat

  def make_can_msg(self, name_or_addr, bus: int, values: Mapping[str, float]):
    if isinstance(name_or_addr, int):
      addr = name_or_addr
    else:
      msg = self.dbc.name_to_msg.get(name_or_addr)
      if msg is None:
        carlog.error(f"msg not found for {name_or_addr=}")
        return 0, b'', bus
      addr = msg.address
    dat = self.pack(addr, values)
    if len(dat) == 0:
      return 0, b'', bus
    return addr, bytes(dat), bus


def set_value(msg: bytearray, sig: Signal, ival: int) -> None:
  n = len(msg)
  if sig._le_single_byte:
    idx = sig._le_start
    if idx < n:
      msg[idx] = (msg[idx] & sig._pack_inv_mask) | ((ival & sig._le_mask) << sig._le_shift)
    return
  if sig._pack_mask >= 0:
    ival &= sig._pack_mask
  for idx, shift, val_mask, inv_mask, rshift in sig._pack_steps:
    if idx >= n:
      break
    msg[idx] = (msg[idx] & inv_mask) | (((ival >> rshift) & val_mask) << shift)
