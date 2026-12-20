"""Prepare fixed, non-overlapping DBC fields once for the Sonata Hybrid 100 Hz loop."""

import math

from opendbc.can import CANPacker


class SonataHybridPacker(CANPacker):
  def __init__(self, dbc_name):
    super().__init__(dbc_name)
    self._layouts = {}
    for name in ("LKAS11", "SCC11", "SCC12", "SCC14", "FCA11", "LFAHDA_MFC"):
      msg = self.dbc.name_to_msg.get(name)
      if msg is None or not 0 < msg.size <= 8:
        continue
      fields = {}
      used = 0
      for sig in msg.sigs.values():
        # Automated counters, checksum callbacks and nontrivial layouts belong
        # to CANPacker. Hyundai's explicit checksum fields are ordinary inputs.
        if (sig.type != 0 or sig.calc_checksum is not None or sig.name == "COUNTER" or
            not sig.is_little_endian or sig.lsb < 0 or sig.size <= 0 or sig.lsb + sig.size > 8 * msg.size):
          break
        mask = (1 << sig.size) - 1
        if used & (mask << sig.lsb):
          break
        used |= mask << sig.lsb
        fields[sig.name] = sig.offset, sig.factor, mask, sig.lsb
      else:
        self._layouts[msg.address] = msg.size, fields

  def pack(self, address: int, values: dict[str, float]) -> bytearray:
    layout = self._layouts.get(address)
    if layout is None:
      return super().pack(address, values)
    size, fields = layout
    word = 0
    for name, value in values.items():
      field = fields.get(name)
      if field is None:
        return super().pack(address, values)
      offset, factor, mask, shift = field
      # Same rounding as CANPacker. Masking also gives the low bits of a
      # negative value, identical to adding 2**width before truncation.
      word |= (math.floor((value - offset) / factor + 0.5) & mask) << shift
    return bytearray(word.to_bytes(size, "little"))
