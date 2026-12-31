"""teslagps2pnw: the Tesla HW3's own GPS fix (0x3D8 and 0x2F8, bus 1) as the /dev/shm mem-param CarGps. All frames are SYNTHETIC."""
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.pnw_vehicle import PnwVehicle
from opendbc.car.tesla import carstate
from opendbc.car.tesla.values import CANBUS, CAR

DT = 10_000_000
LAT, LON = 10.123456, -20.654321   # in the Atlantic


@pytest.fixture(autouse=True)
def canbus(monkeypatch):
  for k in ("party", "vehicle", "radar", "autopilot_party", "powertrain", "chassis", "autopilot_powertrain"):
    monkeypatch.setattr(CANBUS, k, getattr(CANBUS, k))


@pytest.fixture
def logs(monkeypatch):
  lines = []
  monkeypatch.setattr(carstate.carlog, "warning", lambda msg, *a: lines.append(msg) if "teslagps2pnw" in msg else None)
  monkeypatch.setattr(carstate.carlog, "exception", lambda msg, *a: lines.append("EXC " + msg))
  return lines


def loc(lat=LAT, lon=LON, acc=5) -> bytes:   # acc: raw, 0.2 m
  return (round(lat * 1e6) & (1 << 28) - 1 | (round(lon * 1e6) & (1 << 29) - 1) << 28 | acc << 57).to_bytes(8, "little")


def vel(hdop=6, hdg=90., kph=100., mia=0) -> bytes:
  return (hdop | round(hdg / 0.0078125) << 8 | round(kph / 0.00390625) << 24 | mia << 53).to_bytes(8, "little")


class Store(list):
  def put(self, key, val):
    assert key == "CarGps"
    self.append(val)


class Car:
  def __init__(self, platform=CAR.TESLA_MODEL_S_HW3):
    CI = interfaces[platform]
    self.CI = CI(CI.get_params(platform, gen_empty_fingerprint(), [], False, False, False))
    self.out = self.CI.CS._cargps_params = Store()
    self.t = 0
    self.CI.update([(0, [])])

  def run(self, seconds, dat=None, v=None, bus=1):
    """0x2F8 at 0.0 s and 0x3D8 at 0.9 s of each second"""
    for i in range(round(seconds * 100)):
      self.t += DT
      frames = [CanData(a, d, bus) for a, d, at in ((0x2F8, v, 0), (0x3D8, dat, 90)) if d is not None and i % 100 == at]
      self.CI.update([(self.t, frames)])
    return self.out


def test_the_decode(logs):
  out = Car().run(3, loc(), vel(hdop=231, hdg=271.5))
  assert len(out) == 3, "one publish for each position frame"
  blob = out[-1]
  assert blob.pop("ts") > 1.7e9
  assert blob == {"lat": LAT, "lon": LON, "hdg": 271.5, "spd": 62.1, "hdop": 23.1, "acc": 1., "age": 0.}
  assert logs == ["teslagps2pnw: the car's GPS (0x3D8) is good"]


@pytest.mark.parametrize("dat,v", [
  (loc(0, 0), vel()), (loc(0, LON), vel()), (loc(LAT, 0), vel()),
  (loc(acc=0), vel()), (loc(acc=127), vel()), (loc(acc=101), vel()),
  (loc(), None), (loc(), vel(mia=1)), (loc(), vel(hdg=511.)), (loc(), vel(kph=65535 / 256)),
  (loc()[:3], vel())])     # the 3 byte message of the same ID, which comes on other buses only
def test_no_fix_is_not_published_and_logged_once(logs, dat, v):
  assert Car().run(5, dat, v) == []
  assert len(logs) == 1 and "not used" in logs[0]


def test_the_limits_of_a_good_fix():
  assert len(Car().run(1, loc(acc=100), vel(hdg=360.))) == 1


@pytest.mark.parametrize("bus", [0, 4, 6, 129])
def test_other_buses_are_ignored(bus):
  assert Car().run(3, loc(), vel(), bus=bus) == []


def test_no_message_is_silence_and_is_logged_with_its_end(logs):
  car = Car()
  assert car.run(9.9) == [] and not logs
  car.run(20)
  assert len(logs) == 1 and "never received" in logs[0]
  assert len(car.run(3, loc(), vel())) == 3
  assert len(car.run(9.9)) == 3 and len(logs) == 2
  car.run(20)
  assert len(car.out) == 3 and len(logs) == 3 and "no message" in logs[2]


def test_an_old_speed_and_heading_stops_the_publish(logs):
  car = Car()
  car.run(2, loc(), vel())
  assert len(car.run(5, loc())) == 2 + 1   # 1.9 s old, then 2.9 s
  assert "no fresh speed" in logs[-1]


def test_an_error_never_reaches_card(logs):
  car = Car()
  car.CI.CS._cargps_params = object()
  car.run(3, loc(), vel())
  assert logs == ["EXC teslagps2pnw: CarGps publish failed (%d so far), the maps use the comma's GPS"]


def test_a_missing_message_is_no_can_error():
  """Never seen, or seen and gone: canValid of every tick is as without the reader."""
  gps = {0x3D8: loc(), 0x2F8: vel()}

  def valid(reader, gps_ticks):
    car = Car()
    car.CI.CS.pnw.car_gps = reader
    parser, out = car.CI.can_parsers["chassis"], []
    others = {a: bytes(s.size) for a, s in parser.message_states.items() if a not in gps}
    for i in range(1500):
      car.t += DT
      frames = others | (gps if i < gps_ticks else {})
      car.CI.update([(car.t, [CanData(a, d, 1) for a, d in frames.items()] if i % 4 == 0 else [])])
      out.append(parser.can_valid)
    return out
  expected = valid(False, 0)
  assert expected[-1] and valid(True, 0) == expected and valid(True, 300) == expected


def test_only_the_tesla_hw3():
  for other in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_3):
    car = Car(other)
    assert not PnwVehicle(car.CI.CP).car_gps and car.run(3, loc(), vel()) == []
