"""usshold3pnw: the front centre ultrasonic sensors (0x20E, bus 1) as CS.front_sonar in m, inf = nothing, NaN = no message.

RECORDED frames: 2026-12-29 16:0x PT, segment 000004f8--8c88ce4eda--3."""
import math

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.pnw_vehicle import PnwVehicle
from opendbc.car.tesla import carstate
from opendbc.car.tesla.values import CANBUS, CAR

DT = 10_000_000


@pytest.fixture(autouse=True)
def canbus(monkeypatch):
  for k in ("party", "vehicle", "radar", "autopilot_party", "powertrain", "chassis", "autopilot_powertrain"):
    monkeypatch.setattr(CANBUS, k, getattr(CANBUS, k))


@pytest.fixture
def logs(monkeypatch):
  lines = []
  monkeypatch.setattr(carstate.carlog, "warning", lambda msg, *a: lines.append(msg) if "usshold3pnw" in msg else None)
  return lines


def frame(*cm) -> bytes:
  return sum(v << 9 * i for i, v in enumerate(cm)).to_bytes(8, "little")


class Car:
  def __init__(self, platform=CAR.TESLA_MODEL_S_HW3, op_long=True, sonar=None):
    CI = interfaces[platform]
    CP = CI.get_params(platform, gen_empty_fingerprint(), [], False, False, False)
    CP.openpilotLongitudinalControl = op_long
    self.CI = CI(CP)
    if sonar is not None:
      self.CI.CS.pnw.front_sonar = sonar
    self.t = 0
    self.CI.update([(0, [])])

  def run(self, seconds, dat=None, address=0x20E, bus=1):
    for i in range(round(seconds * 100)):
      self.t += DT
      self.CI.update([(self.t, [CanData(address, dat, bus)] if dat is not None and i % 4 == 0 else [])])
    return self.CI.CS.front_sonar


def test_the_recorded_layout():
  car = Car()
  for dat, cm in (("57e8d3a7df6f9cb3", [87, 500, 500, 500, 253, 227]), ("5700d1a71f705cca", [87, 128, 500, 500, 257, 227])):
    assert car.run(.04, bytes.fromhex(dat)) == math.inf
    assert [car.CI.can_parsers["chassis"].vl["PNW_sonarFront"][f"sonarFront{i}"] for i in range(6)] == cm


@pytest.mark.parametrize("left,right,m", [
  (62, 72, .62), (110, 58, .58), (424, 455, 4.24), (430, 409, 4.09), (200, 500, 2.), (500, 150, 1.5),
  (500, 500, math.inf), (0, 500, math.inf), (511, 511, math.inf),
  (1, 17, .01), (1, 1, .01), (16, 131, .16),      # really close: the other one sees it too
  (1, 500, math.inf), (500, 16, math.inf),        # alone (2026-12-20 18:48:28, 10 m of free road): no thing
  (201, 500, math.inf), (500, 284, math.inf),     # 2026-10-26 20:07:38, a normal start behind a car that left
  (21, 500, .21)])
def test_the_nearer_centre_sensor_counts(left, right, m):
  assert Car().run(.1, frame(30, 40, left, right, 50, 1)) == pytest.approx(m)


def test_a_missing_or_old_message_is_nan_and_logged_once(logs):
  car = Car()
  assert math.isnan(car.run(9.9)) and not logs
  assert math.isnan(car.run(20.)) and len(logs) == 1 and "never received" in logs[0]
  car = Car()
  assert car.run(1., frame(*[300] * 6)) == 3.
  assert car.run(.45) == 3. and math.isnan(car.run(.1))
  assert len(logs) == 2 and "older than" in logs[1]
  assert car.run(1., frame(*[300] * 6)) == 3. and math.isnan(car.run(9.)) and len(logs) == 2


def test_a_missing_message_is_no_can_error():
  """Never seen, or seen and gone: canValid of every tick is as without the reader."""
  def valid(sonar, first):
    car = Car(sonar=sonar)
    parser, out = car.CI.can_parsers["chassis"], []
    others = {a: bytes(s.size) for a, s in Car(sonar=False).CI.can_parsers["chassis"].message_states.items() if a != 0x20E}
    for i in range(600):
      car.t += DT
      frames = others | ({0x20E: frame(*[300] * 6)} if first and i < 300 else {})
      car.CI.update([(car.t, [CanData(a, d, 1) for a, d in frames.items()] if i % 4 == 0 else [])])
      out.append(parser.can_valid)
    return out
  assert valid(True, False) == valid(False, False) and valid(True, True) == valid(True, False) and valid(True, True)[-1]


def test_only_the_tesla_hw3_with_openpilot_longitudinal():
  dat = frame(*[300] * 6)
  assert Car().run(.1, dat) == 3.
  assert math.isnan(Car().run(.1, dat, bus=0)) and math.isnan(Car().run(.1, dat, bus=4))
  assert math.isnan(Car(op_long=False).run(.1, dat))
  for other in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_3):
    car = Car(other)
    assert not PnwVehicle(car.CI.CP).front_sonar and math.isnan(car.run(.1, dat))
