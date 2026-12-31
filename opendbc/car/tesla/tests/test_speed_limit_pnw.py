"""teslalimit2pnw: the Tesla HW3's own speed limit (0x399 DAS_fusedSpeedLimit, bus 1) in speed_limit_sign / speed_limit_sign_status. SYNTHETIC frames."""
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.pnw_vehicle import PnwVehicle
from opendbc.car.tesla import carstate
from opendbc.car.tesla.values import CANBUS, CAR

DT = 10_000_000
START = 1_000_000_000_000   # the parser's clock is the time since boot


@pytest.fixture(autouse=True)
def canbus(monkeypatch):
  for k in ("party", "vehicle", "radar", "autopilot_party", "powertrain", "chassis", "autopilot_powertrain"):
    monkeypatch.setattr(CANBUS, k, getattr(CANBUS, k))


@pytest.fixture
def logs(monkeypatch):
  lines = []
  monkeypatch.setattr(carstate.carlog, "warning", lambda msg, *a: lines.append(msg) if "teslalimit2pnw" in msg else None)
  monkeypatch.setattr(carstate.carlog, "exception", lambda msg, *a: lines.append("EXC " + msg))
  return lines


def lim(raw, vision=31) -> bytes:   # raw: 5 mph
  return (raw << 8 | vision << 16).to_bytes(8, "little")


def unit(kph=0) -> bytes:
  return (kph << 46 | 31 << 48).to_bytes(8, "little")   # a map limit of "none": only the unit is read here


def cluster(kph=0) -> bytes:
  return (kph << 31).to_bytes(8, "little")


class Car:
  def __init__(self, platform=CAR.TESLA_MODEL_S_HW3):
    CI = interfaces[platform]
    self.CI = CI(CI.get_params(platform, gen_empty_fingerprint(), [], False, False, False))
    self.t = START
    self.CI.update([(self.t, [])])

  def run(self, seconds, fused=None, u=None, cl=None, bus=1):
    """0x399 at 2 Hz, 0x2F8 at 1 Hz, 0x368 at 10 Hz"""
    for i in range(round(seconds * 100)):
      self.t += DT
      self.CI.update([(self.t, [CanData(a, d, bus) for a, d, n in ((0x399, fused, 50), (0x2F8, u, 100), (0x368, cl, 10)) if d is not None and i % n == 0])])
    return self.CI.CS.speed_limit_sign, self.CI.CS.speed_limit_sign_status


@pytest.mark.parametrize("raw,expected", [(1, (5., "valid")), (5, (25., "valid")), (14, (70., "valid")), (30, (150., "valid")),
                                          (0, (0., "noLimit")), (31, (0., "noLimit"))])
def test_the_values(raw, expected):
  assert Car().run(2, lim(raw), unit(), cluster()) == expected


def test_the_camera_part_is_not_used():
  assert Car().run(2, lim(31, vision=9), unit(), cluster()) == (0., "noLimit")


@pytest.mark.parametrize("u,cl", [(unit(1), cluster()), (unit(), cluster(1)), (None, cluster())])
def test_only_mph(logs, u, cl):
  """A km/h number must never be read as mph. No unit at all is the same."""
  assert Car().run(12, lim(11), u, cl) == (0., "stale")
  assert len(logs) == 1 and "the unit is not" in logs[0]


def test_an_old_unit_is_no_unit():
  car = Car()
  assert car.run(1, lim(9), unit(), cluster()) == (45., "valid")
  assert car.run(4, lim(9), None, cluster()) == (45., "valid")
  assert car.run(1.1, lim(9), None, cluster()) == (0., "stale")


def test_a_late_limit_is_stale_and_comes_back():
  car = Car()
  assert car.run(1, lim(9), unit(), cluster()) == (45., "valid")   # the last 0x399 is 0.49 s old
  assert car.run(1.5, None, unit(), cluster()) == (45., "valid")
  assert car.run(.1, None, unit(), cluster()) == (0., "stale")
  assert car.run(.1, lim(5), unit(), cluster()) == (25., "valid")


@pytest.mark.parametrize("bus", [0, 2, 6, 129])
def test_other_buses_are_ignored(bus):
  assert Car().run(2, lim(9), unit(), cluster(), bus=bus) == (0., "stale")


def test_changes_are_logged_at_most_every_10_s(logs):
  car = Car()
  car.run(9.9, lim(9), unit(), cluster())
  assert logs == []
  car.run(.3, lim(9), unit(), cluster())
  assert len(logs) == 1 and "45 mph (valid)" in logs[0]
  car.run(30, lim(9), unit(), cluster())
  assert len(logs) == 1
  car.run(3)
  assert len(logs) == 2 and "no fresh 0x399 (stale)" in logs[1]
  car.run(5, lim(31), unit(), cluster())
  assert len(logs) == 2
  car.run(6, lim(31), unit(), cluster())
  assert len(logs) == 3 and "no limit (noLimit)" in logs[2]


def test_never_received_is_logged_once(logs):
  Car().run(30)
  assert len(logs) == 1 and "no fresh 0x399" in logs[0]


def test_an_error_never_reaches_card(logs, monkeypatch):
  car = Car()
  monkeypatch.setitem(car.CI.can_parsers["chassis"].ts_nanos, "UI_gpsVehicleSpeed", None)
  car.CI.CS.pnw.car_gps = False   # it reads the same message
  assert car.run(1, lim(9), None, cluster()) == (0., "stale")
  assert logs == ["EXC teslalimit2pnw: speed limit decode failed (%d so far), only the map counts"]


def test_it_changes_nothing_for_can_valid():
  """0x399 was alive-checked before (blind spot), 0x2F8 is not. canValid and the messages that count are as without the reader."""
  def valid(reader, unit_ticks):
    car = Car()
    car.CI.CS.pnw.camera_speed_limit = reader
    parser, out = car.CI.can_parsers["chassis"], []
    others = {a: bytes(s.size) for a, s in parser.message_states.items() if a != 0x2F8}
    for i in range(1500):
      car.t += DT
      frames = others | ({0x2F8: unit()} if i < unit_ticks else {})
      car.CI.update([(car.t, [CanData(a, d, 1) for a, d in frames.items()] if i % 4 == 0 else [])])
      out.append(parser.can_valid)
    return out, sorted((a, s.ignore_alive) for a, s in parser.message_states.items())
  expected = valid(False, 0)
  assert expected[0][-1] and valid(True, 0) == expected and valid(True, 300) == expected


def test_only_the_tesla_hw3():
  for other in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_3):
    car = Car(other)
    assert not PnwVehicle(car.CI.CP).camera_speed_limit
    assert car.run(2, lim(9), unit(), cluster()) == (0., "unavailable")
