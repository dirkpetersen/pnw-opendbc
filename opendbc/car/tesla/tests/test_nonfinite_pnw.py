"""port0113 review: a NaN or inf from openpilot must not end card in the CAN packer"""
import pytest

from opendbc.can import CANParser
from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla import carcontroller
from opendbc.car.tesla.values import CANBUS, CAR, DBC

NAN, INF = float("nan"), float("inf")


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
@pytest.mark.parametrize("car", [CAR.TESLA_MODEL_S_HW3, CAR.TESLA_MODEL_3])
def test_bad_numbers_give_no_control(monkeypatch, car, bad):
  # an HW1 car changes these in the class, for all cars of this process
  monkeypatch.setattr(CANBUS, "powertrain", 4)
  monkeypatch.setattr(CANBUS, "autopilot_powertrain", 6)
  logged = []
  monkeypatch.setattr(carcontroller.carlog, "error", lambda msg, *_: logged.append(str(msg)))
  CI = interfaces[car]
  ci = CI(CI.get_params(car, {b: {} for b in range(8)}, [], True, False, False))
  ci.CS.out.vEgo = ci.CS.out.vEgoRaw = 15.
  ci.CS.out.steeringAngleDeg = 7.
  ci.CS.hands_on_level = 0

  def run(frames, angle=10., accel=1.):
    cc = structs.CarControl()
    cc.enabled = cc.latActive = cc.longActive = True
    cc.actuators.steeringAngleDeg, cc.actuators.accel = angle, accel
    cc = cc.as_reader()
    parsers, sent = {}, 0
    for _ in range(frames):
      act, msgs = ci.apply(cc, int(ci.CC.frame * DT_CTRL * 1e9))
      sent += len(msgs)
      for addr, dat, bus in msgs:
        if addr in (0x488, 0x2b9, 0x2bf):
          parsers[addr] = (dat, bus)
    assert sent > frames // 2
    return act, parsers

  act, good = run(60)
  assert act.steeringAngleDeg == pytest.approx(10.) and not logged
  act, msgs = run(60, angle=bad, accel=bad)
  assert act.steeringAngleDeg == pytest.approx(7.), "the measured angle, as without steering"
  assert len(logged) == 2 and "steeringAngleDeg is not finite" in logged[0] + logged[1] and "accel is not finite" in logged[0] + logged[1]

  dbc = next(d for d in DBC[car].values() if d)
  parser = CANParser(dbc, [("DAS_steeringControl", 0)], msgs[0x488][1])
  parser.update([(1, [(0x488, *good[0x488])])])
  assert parser.vl["DAS_steeringControl"]["DAS_steeringControlType"] != 0
  parser.update([(2, [(0x488, *msgs[0x488])])])
  assert parser.vl["DAS_steeringControl"]["DAS_steeringControlType"] == 0
  act, _ = run(60)
  assert act.steeringAngleDeg == pytest.approx(10.), "it steers again"
