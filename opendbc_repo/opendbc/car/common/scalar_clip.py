"""np.clip for one Python number, without numpy's per-call overhead.

Callers convert the result with float() or int(), so only the selected number matters.
"""
import numpy as np

_EXACT_REAL_MAX = 2 ** 53


def _plain(value) -> bool:
  # Exact int, or finite nonzero float, both exactly representable as float64.
  kind = type(value)
  return (kind is int or (kind is float and value != 0.0)) and -_EXACT_REAL_MAX < value < _EXACT_REAL_MAX


def clip(value, lower, upper):
  """The number np.clip(value, lower, upper) selects.

  numpy clips as min(max(x, lo), hi). For exact ints and finite floats below 2**53 the promoted comparisons
  select the same number in Python. NaN, inf, signed float zeros (whose tie-breaking is numpy's), large values
  and other operand types keep numpy's own result.
  """
  if _plain(value) and _plain(lower) and _plain(upper):
    value = value if value > lower else lower
    return value if value < upper else upper
  return np.clip(value, lower, upper)
