"""cheapcore3pnw: the radar parser decodes only the RadarPoint signals that RadarInterface reads. All frames are random bytes."""
import random

import pytest

from opendbc.can import CANParser
from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla.radar_interface import POINT_SIGNALS, RadarInterface
from opendbc.car.tesla.values import CAR


class Spy(dict):
  def __init__(self, name, sigs, reads):
    super().__init__(sigs)
    self.name, self.reads = name, reads

  def __getitem__(self, key):
    if self.name.startswith("RadarPoint"):
      self.reads.add(key)
    return super().__getitem__(key)


def output(ret):
  return None if ret is None else ([(p.trackId, p.dRel, p.yRel, p.vRel) for p in ret.points],
                                   (ret.errors.canError, ret.errors.radarFault, ret.errors.radarUnavailableTemporary))


@pytest.mark.parametrize("car", [CAR.TESLA_MODEL_S_HW3, CAR.TESLA_MODEL_S_HW1])
def test_same_points_as_with_all_signals(car):
  CP = interfaces[car].get_non_essential_params(car)
  CP.radarUnavailable = False
  new, full = RadarInterface(CP), RadarInterface(CP)
  rcp = new.rcp
  full.rcp = CANParser(rcp.dbc.name, [(s.name, s.frequency) for s in rcp.message_states.values()], rcp.bus)
  points = [s for s in rcp.message_states.values() if s.name.startswith("RadarPoint")]
  assert len(points) == 2 * new.num_points

  # without a counter and a checksum, no other signal decides if a frame is good
  assert all(sig.type == 0 and sig.calc_checksum is None for s in points for sig in rcp.dbc.name_to_msg[s.name].sigs.values())
  assert {sig.name for s in points for sig in s.signals} == set(POINT_SIGNALS)
  assert all(len(s.signals) == len(rcp.dbc.name_to_msg[s.name].sigs) for s in rcp.message_states.values() if s not in points)

  rng, seen = random.Random(0), 0
  for i in range(200):
    # some rounds without some messages: the interface then reads the older value
    frames = [(a, rng.randbytes(s.size), rcp.bus) for a, s in rcp.message_states.items() if a == new.trigger_msg or rng.random() < 0.9]
    frames.sort(key=lambda f: f[0] == new.trigger_msg)
    strings = [(i * 60_000_000 + 1, frames)]
    a, b = output(new.update(strings)), output(full.update(strings))
    assert a is not None and a == b
    seen += len(a[0])
  assert seen > 1000

  reads: set[str] = set()
  new._update(type("Rcp", (), {"can_valid": True, "vl": {s.name: Spy(s.name, rcp.vl[s.name], reads) for s in rcp.message_states.values()}}), set())
  assert reads <= set(POINT_SIGNALS), "a signal that is read but not decoded is always 0"
