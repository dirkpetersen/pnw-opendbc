"""tesladial2pnw: the distance dial of the Tesla's stalk (DTR_Dist_Rq, byte 1 of 0x45, bus 1) as CS.gap_setting, 1 to 7.

RECORDED: the first frame of each new value in 0000023a--d1dade659d segments 97 and 98 (2026-09-28, 72 mph), pushed through the real
CarInterface.update. The full logs were replayed too (docs/pnw/TESLADIAL2PNW.md in pnw-pilot).
"""
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.pnw_vehicle import PnwVehicle
from opendbc.car.tesla import carstate
from opendbc.car.tesla.values import CANBUS, CAR

DT = 10_000_000
RECORDED = [  # s, frame, position
  (0.060, "40210030000000d5", 2), (56.774, "40000030000070e2", 1), (58.475, "40210030000080f3", 2), (58.675, "404200300000a0c6", 3),
  (59.475, "4064003000002041", 4), (60.575, "404200300000d09f", 3), (60.674, "402100300000e067", 2), (60.875, "40000030000000bb", 1),
  (66.776, "402100300000b0b9", 2), (69.376, "4000003000005065", 1)]


@pytest.fixture(autouse=True)
def canbus(monkeypatch):
  for k in ("party", "vehicle", "radar", "autopilot_party", "powertrain", "chassis", "autopilot_powertrain"):
    monkeypatch.setattr(CANBUS, k, getattr(CANBUS, k))


@pytest.fixture
def logs(monkeypatch):
  lines = []
  monkeypatch.setattr(carstate.carlog, "warning", lambda msg, *a: lines.append(msg) if "tesladial2pnw" in msg else None)
  return lines


def frame(raw: int) -> bytes:
  return bytes([0x40, raw, 0, 0x30, 0, 0, 0, 0])


class Car:
  def __init__(self, platform=CAR.TESLA_MODEL_S_HW3, alpha_long=False):
    CI = interfaces[platform]
    self.CI = CI(CI.get_params(platform, gen_empty_fingerprint(), [], alpha_long, False, False))
    self.t = 0
    self.CI.update([(0, [])])

  def run(self, seconds, dat=None, address=0x45, bus=1):
    """dat at 10 Hz, None = no frame. The position at the end."""
    for i in range(round(seconds * 100)):
      self.t += DT
      self.CI.update([(self.t, [CanData(address, dat, bus)] if dat is not None and i % 10 == 0 else [])])
    return self.CI.CS.gap_setting


def test_the_recorded_dial_moves():
  car, seen = Car(), []
  for (t, dat, _), (end, _, _) in zip(RECORDED, RECORDED[1:] + [(70.0, "", 0)], strict=True):
    seen.append(car.run(end - t, bytes.fromhex(dat)))
  assert seen == [pos for _, _, pos in RECORDED]


def test_every_raw_value(logs):
  car = Car()
  got = {raw: car.run(0.1, frame(raw)) for raw in range(256)}
  assert {raw: pos for raw, pos in got.items() if pos is not None} == {0: 1, 33: 2, 66: 3, 100: 4, 133: 5, 166: 6, 200: 7}


def test_a_frame_that_never_came_is_not_position_1(logs):
  car = Car()
  assert car.run(30.0) is None
  assert len(logs) == 1 and "never received" in logs[0]


def test_an_old_frame_is_no_setting(logs):
  car = Car()
  assert car.run(20.0, frame(200)) == 7       # the last frame is 0.09 s old
  assert car.run(0.9) == 7 and car.run(0.02) is None
  assert car.run(60.0) is None and len(logs) == 1 and "older than 1 s" in logs[0]
  assert car.run(0.1, frame(100)) == 4        # at once
  car.run(20.0)
  assert len(logs) == 2                       # the next loss is logged again


@pytest.mark.parametrize("raw", [255, 1, 99, 201])
def test_a_value_that_is_not_listed_is_no_setting(raw, logs):
  car = Car()
  assert car.run(20.0, frame(0)) == 1
  assert car.run(30.0, frame(raw)) is None and len(logs) == 1 and f"value {raw}" in logs[0]


def test_a_flapping_value_is_logged_at_most_once_per_10_s(logs):
  car = Car()
  for _ in range(30):
    car.run(0.5, frame(0))
    car.run(0.5, frame(255))
  assert 1 <= len(logs) <= 3


def test_only_0x45_on_bus_1():
  assert Car().run(5.0, frame(0), bus=4) is None
  assert Car().run(5.0, frame(0), address=0x238) is None


def test_the_dial_does_not_change_can_valid():
  """The stalk buttons read 0x45 already, so the parser watches it as before: the same messages and the same canValid, with and without."""
  def states(dial):
    car = Car()
    car.CI.CS.pnw.dial_gap = dial
    parser, out = car.CI.can_parsers["chassis"], []
    for dat in (None, frame(33), None, frame(255), frame(0)):
      for _ in range(150):
        car.run(0.01, dat)
        out.append(parser.can_valid)
    return out, {a: (s.ignore_alive, s.frequency, s.timeout_threshold) for a, s in parser.message_states.items()}
  assert states(True) == states(False)


def test_only_the_tesla_hw3_with_openpilot_longitudinal():
  car = Car()
  assert PnwVehicle(car.CI.CP).dial_gap and not PnwVehicle(car.CI.CP).truck_gap
  car.CI.CP.openpilotLongitudinalControl = False
  assert not PnwVehicle(car.CI.CP).dial_gap
  for platform in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_X_HW1, CAR.TESLA_MODEL_X_HW2):
    other = Car(platform)
    assert not PnwVehicle(other.CI.CP).dial_gap and other.run(5.0, frame(33), bus=other.CI.can_parsers["chassis"].bus) is None
  CI = interfaces["FORD_F_150_LIGHTNING_MK1"]
  truck = PnwVehicle(CI.get_params("FORD_F_150_LIGHTNING_MK1", gen_empty_fingerprint(), [], True, False, False))
  assert truck.truck_gap and not truck.dial_gap
