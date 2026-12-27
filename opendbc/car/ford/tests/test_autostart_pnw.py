"""autostart2pnw: Ford's own lead object (Steer_Assist_Data 0x3D7, camera bus), read only."""
import math
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.ford.carstate import LEAD_OBJECT_LOST_NS, CarState
from opendbc.car.ford.values import DBC, FordFlags
from opendbc.car.pnw_vehicle import PnwVehicle

FP = "FORD_F_150_LIGHTNING_MK1"


def _cp(op_long=True):
  cp = structs.CarParams()
  cp.carFingerprint, cp.brand, cp.openpilotLongitudinalControl, cp.flags = FP, "ford", op_long, int(FordFlags.CANFD)
  cp.safetyConfigs = [structs.CarParams.SafetyConfig()]
  return cp


def test_the_distance_and_the_codes_that_are_no_distance(monkeypatch):
  lines = []
  monkeypatch.setattr("opendbc.car.ford.carstate.carlog", SimpleNamespace(warning=lines.append))
  cp = _cp()
  parser = CarState.get_can_parsers(cp)[Bus.cam]
  assert parser.message_states[0x3D7].ignore_alive, "it can never touch canValid"
  pack = CANPacker(DBC[FP][Bus.pt])
  me = SimpleNamespace(LEAD_OBJECT_MSG=CarState.LEAD_OBJECT_MSG, _age_ok=CarState._age_ok, _lead_object_ok_ns=0, _lead_object_lost=False)
  ns = 10**9

  def read(d=None, conf=3, dt=50_000_000):
    nonlocal ns
    ns += dt
    msgs = [] if d is None else [pack.make_can_msg(CarState.LEAD_OBJECT_MSG, 2, {"CmbbObjDistLong_L_Actl": d, "CmbbObjConfdnc_D_Stat": conf})]
    parser.update([(ns, msgs)])
    return CarState._read_lead_object(me, parser)

  assert math.isnan(read()), "never received"
  assert read(12.3) == pytest.approx(12.3)
  assert all(math.isnan(read(*x)) for x in ((12.3, 0), (0.,), (95.,), (102.2,), (102.3,)))
  assert read(9.) == 9. and read() == 9. and math.isnan(read(dt=300_000_000)), "too old"
  assert lines == []
  read(dt=LEAD_OBJECT_LOST_NS)
  read(8.)
  assert ["missing" in x for x in lines] == [True, False]


def test_only_with_openpilot_longitudinal():
  assert PnwVehicle(_cp()).auto_start and not PnwVehicle(_cp(False)).auto_start
  assert 0x3D7 not in CarState.get_can_parsers(_cp(False))[Bus.cam].message_states
