"""fsdguard2pnw: CarState.tesla_autopilot on the Raven (TESLA_MODEL_S_HW3), through the real DBC, CANParser and
Tesla CarInterface.update -- the path card runs. 0x218 MCU_latControlEnable (the setting on the car's screen) on the chassis bus,
stock 0x488 DAS_steeringControl on the autopilot-party bus."""
import pytest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla import carstate
from opendbc.car.tesla.carstate import LAT_ENABLE_MAX_AGE_NS, tesla_autopilot_state
from opendbc.car.tesla.values import CANBUS, CAR

DT = 10_000_000   # 100 Hz


@pytest.fixture
def canbus(monkeypatch):
  for k in ("party", "vehicle", "radar", "autopilot_party", "powertrain", "chassis", "autopilot_powertrain"):
    monkeypatch.setattr(CANBUS, k, getattr(CANBUS, k))


# frames of the owner's car, parked, 2026-12-30: "Traffic-Aware Cruise" and then "Autosteer" chosen on its screen
CRUISE_ONLY = bytes.fromhex("c044513c00cf8131")
AUTOSTEER = bytes.fromhex("c045513c00cf6112")


class Car:
  def __init__(self, platform=CAR.TESLA_MODEL_S_HW3):
    CarInterface = interfaces[platform]
    self.CI = CarInterface(CarInterface.get_params(platform, gen_empty_fingerprint(), [], False, False, False))
    self.packer = CANPacker("tesla_can")
    self.t = 0
    self.cnt = 0
    self.cs = self.CI.update([(self.t, [])])

  def tick(self, setting=None, steer_type=None, status=None):
    """One 10 ms step. None = that frame is not sent this step. The setting comes every 0.5 s, as in the car."""
    self.t += DT
    frames = []
    if setting is not None and self.cnt % 50 == 0:
      frames.append(CanData(0x218, setting, self.CI.can_parsers["chassis"].bus))
    if status is not None:
      frames.append(CanData(0x399, bytes([status]) + bytes(7), self.CI.can_parsers["chassis"].bus))
    if steer_type is not None:
      _, dat, _ = self.packer.make_can_msg("DAS_steeringControl", 0, {
        "DAS_steeringControlType": steer_type, "DAS_steeringControlCounter": self.cnt % 16})
      frames.append(CanData(0x488, dat, self.CI.can_parsers["ap_party"].bus))   # the packer fills the checksum
    self.cnt += 1
    self.cs = self.CI.update([(self.t, frames)])
    return self.CI.CS.tesla_autopilot

  def run(self, setting, steer_type, status=None, steps=200):
    return [self.tick(setting, steer_type, status) for _ in range(steps)][-1]


@pytest.fixture
def log(monkeypatch):
  lines = []
  monkeypatch.setattr(carstate.carlog, "warning", lambda m, *a: lines.append(m) if "fsdguard2pnw" in m else None)
  return lines


@pytest.mark.parametrize("lat_enable, steer_type, expected", [
  (0, 0, "taccOnly"),
  (1, 0, "selected"),
  (2, 0, "missing"),            # never seen
  (3, 0, "missing"),
  (0, 1, "stockSteering"),      # stock ANGLE_CONTROL
  (1, 1, "stockSteering"),
  (0, 2, "stockSteering"),      # lane keep assist
  (None, 1, "stockSteering"),   # the warning does not need the setting
  (None, 0, "missing"),
  (0, None, "missing"),
  (1, None, "selected"),
  (None, None, "missing"),
])
def test_pure_rule(lat_enable, steer_type, expected):
  assert tesla_autopilot_state(lat_enable, steer_type) == expected


@pytest.mark.parametrize("status", [0, 1, 2, 6])
@pytest.mark.parametrize("setting, steer_type, expected", [
  (CRUISE_ONLY, 0, "taccOnly"), (AUTOSTEER, 0, "selected"), (CRUISE_ONLY, 1, "stockSteering"), (AUTOSTEER, 1, "stockSteering"),
])
def test_the_setting_decides_and_not_the_status_of_0x399(canbus, status, setting, steer_type, expected):
  """2026-11-24: status 1 with FSD selected, and openpilot started against it"""
  assert Car().run(setting, steer_type, status) == expected


def test_a_change_of_the_setting_counts_at_its_next_frame(canbus):
  car = Car()
  for setting, expected in ((CRUISE_ONLY, "taccOnly"), (AUTOSTEER, "selected"), (CRUISE_ONLY, "taccOnly")):
    assert car.run(setting, 0, steps=50) == expected


def test_before_any_frame_it_is_missing(canbus):
  assert Car().tick() == "missing"
  assert Car().run(None, 0, steps=100) == "missing", "a setting that never came reads 0, which is not cruise only"


def test_no_setting_is_missing_logged_once_and_never_a_can_error(canbus, log):
  car = Car()
  assert car.run(None, 0, status=1, steps=1000) == "missing"
  assert len(log) == 1 and "missing" in log[0]
  assert car.CI.can_parsers["chassis"].message_states[0x218].valid(car.t, False), "0x218 must not count for canValid"


def test_a_setting_that_stops_goes_missing_and_comes_back(canbus, log):
  car = Car()
  assert car.run(CRUISE_ONLY, 0) == "taccOnly"   # last frame at step 150 of 200
  left = LAT_ENABLE_MAX_AGE_NS // DT - 50
  assert car.run(None, 0, steps=left) == "taccOnly" and not log
  assert car.run(None, 0, steps=5) == "missing"
  car.run(None, 0, steps=1000)
  assert len(log) == 1 and "missing" in log[0]
  assert car.run(CRUISE_ONLY, 0, steps=50) == "taccOnly"
  assert len(log) == 2 and "known again" in log[1]


def test_no_stock_steering_frame_is_missing(canbus):
  car = Car()
  assert car.run(CRUISE_ONLY, 0) == "taccOnly"
  assert car.run(CRUISE_ONLY, None, steps=300) == "missing"


def test_lightning_is_unavailable():
  CarInterface = interfaces["FORD_F_150_LIGHTNING_MK1"]
  CI = CarInterface(CarInterface.get_params("FORD_F_150_LIGHTNING_MK1", gen_empty_fingerprint(), [], False, False, False))
  CI.update([(0, [])])
  assert CI.CS.tesla_autopilot == "unavailable"


@pytest.mark.parametrize("left, right", [(0, 0), (1, 0), (0, 2), (2, 1)])
def test_blind_spot_from_the_same_message(canbus, left, right):
  """bsm2pnw: 0x399 carries the blind spot warnings of the Raven, 1 and 2 are warning levels"""
  car = Car()
  dat = CANPacker("tesla_can").make_can_msg("AutopilotStatus", 0, {"DAS_blindSpotRearLeft": left, "DAS_blindSpotRearRight": right})[1]
  for i in range(1, 20):
    cs = car.CI.update([(i * DT, [CanData(0x399, dat, car.CI.can_parsers["chassis"].bus)])])
  assert (cs.leftBlindspot, cs.rightBlindspot) == (left > 0, right > 0)
