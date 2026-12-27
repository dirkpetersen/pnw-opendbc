"""autostart2pnw: Ford's own lead object (Steer_Assist_Data 0x3D7, camera bus), read only."""
import math
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.values import DBC, FordFlags
from opendbc.car.pnw_vehicle import PnwVehicle

FP = "FORD_F_150_LIGHTNING_MK1"


def _cp(op_long=True):
  cp = structs.CarParams()
  cp.carFingerprint, cp.brand, cp.openpilotLongitudinalControl, cp.flags = FP, "ford", op_long, int(FordFlags.CANFD)
  cp.safetyConfigs = [structs.CarParams.SafetyConfig()]
  return cp


MS = 1_000_000


class Reader:
  """The real read function on the real camera parser, as card calls it."""
  def __init__(self, monkeypatch, parser=None):
    self.lines, self.ns = [], 10**9
    monkeypatch.setattr("opendbc.car.ford.carstate.carlog", SimpleNamespace(warning=self.lines.append))
    self.parser = parser or CarState.get_can_parsers(_cp())[Bus.cam]
    self.pack = CANPacker(DBC[FP][Bus.pt])
    self.me = SimpleNamespace(LEAD_OBJECT_MSG=CarState.LEAD_OBJECT_MSG, _age_ok=CarState._age_ok, _lead_object_ok_ns=0, _lead_object_bad_ns=0,
                              _lead_object_lost=False)

  def __call__(self, d=None, conf=1, dt=50 * MS, cls=1, lat=0.):
    self.ns += dt
    msgs = [] if d is None else [self.pack.make_can_msg(CarState.LEAD_OBJECT_MSG, 2, {
      "CmbbObjDistLong_L_Actl": d, "CmbbObjConfdnc_D_Stat": conf, "CmbbObjClass_D_Stat": cls, "CmbbObjDistLat_L_Actl": lat})]
    self.parser.update([(self.ns, msgs)])
    return CarState._read_lead_object(self.me, self.parser)

  def said(self):
    return ["missing or faulty" in x for x in self.lines]   # False = "there again"


def test_the_distance_and_the_codes_that_are_no_distance(monkeypatch):
  read = Reader(monkeypatch)
  assert read.parser.message_states[0x3D7].ignore_alive, "it can never touch canValid"
  assert math.isnan(read()), "never received"
  assert read(12.3) == pytest.approx(12.3)
  assert all(math.isnan(read(*x)) for x in ((12.3, 0), (0.,), (95.,), (102.2,), (102.3,)))
  assert read(9.) == 9. and read() == 9. and math.isnan(read(dt=300 * MS)), "too old"
  assert read.lines == []


def test_only_a_vehicle_in_front_of_us_counts(monkeypatch):
  read = Reader(monkeypatch)
  assert [c for c in range(16) if not math.isnan(read(10., cls=c))] == [1, 2, 3, 6]
  got = []
  for o in [dict(cls=c) for c in range(16)] + [dict(cls=4, lat=1.6), dict(cls=4, lat=25.5), dict(cls=4, conf=0), dict(cls=4, d=14.1), dict(cls=4, d=102.2)]:
    read(**{"d": 14.} | o)
    got.append(read.me.lead_obstacle)
  assert [c for c, x in enumerate(got) if x] == [0, 4, 5, *range(7, 16)], "an obstacle: near, in front and not a vehicle"
  read(9., cls=4)
  assert read.me.lead_obstacle and math.isnan(read(dt=400 * MS)) and not read.me.lead_obstacle, "too old"
  assert [x for x in (-25.5, -3.5, -1.6, -1.4, -.7, .2, 1.4, 1.6, 3.5, 25.5, 25.6) if not math.isnan(read(10., lat=x))] == [-1.4, -.7, .2, 1.4]
  assert read.lines == []


@pytest.mark.parametrize("bad", [None, 102.3])
def test_missing_or_faulty_is_logged_once_and_there_again_after_a_second(monkeypatch, bad):
  read = Reader(monkeypatch)
  read(12.)
  for _ in range(110):   # 5.5 s
    read(bad)
  assert read.said() == [True]
  for _ in range(20):    # it flaps
    for d in [12.] * 10 + [bad] * 8:
      read(d)
  assert read.said() == [True]
  for _ in range(22):
    read(12.)
  assert read.said() == [True, False]


def test_no_object_is_no_fault(monkeypatch):
  read = Reader(monkeypatch)
  assert all(math.isnan(read(102.2, 0)) for _ in range(300)) and read.lines == []


def test_a_parser_without_the_message_is_logged_and_never_registers_it(monkeypatch):
  parser = CarState.get_can_parsers(_cp(False))[Bus.cam]
  read = Reader(monkeypatch, parser)
  assert all(math.isnan(read(12.)) for _ in range(110)) and read.said() == [True]
  assert 0x3D7 not in parser.message_states


def test_only_with_openpilot_longitudinal():
  assert PnwVehicle(_cp()).auto_start and not PnwVehicle(_cp(False)).auto_start
  assert 0x3D7 not in CarState.get_can_parsers(_cp(False))[Bus.cam].message_states
