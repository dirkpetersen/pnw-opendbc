"""chargelog2pnw: BattStatus decode against REAL frames, and its null-with-reason contract.

The frames are copied byte for byte from rlogs (no position data in them):
  Tesla Model S HW3, bus 4, route 00000004--3893e8f952: segment 0 parked (pack discharging ~4 kW), segment 4 driving.
  Ford F-150 Lightning, bus 0, route 000001a9--7e6e254017 segment 0, parked + AC charging. The 0x24C value matches the
  hand decode of the 2026-11-29 charging analysis (53.46 %).
"""
import math

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import DBC as FORD_DBC
from opendbc.car.tesla.carstate import CarState as TeslaCarState
from opendbc.car.tesla.values import CANBUS
import opendbc.car.battstatus_pnw as bs

S = 1_000_000_000
TESLA_PARK = {0x3D2: "0af0f001e3f0d901", 0x302: "f61d0700a3265000", 0x382: "91034d6b4e038025"}
TESLA_DRIVE = {0x3D2: "93f0f0017ff2d901", 0x302: "f4150700a3265000", 0x382: "91eb0c6b48038025"}
FORD_PARK_24C = "4ba08a14e2007000"
FORD_DBC_NAME = FORD_DBC["FORD_F_150_LIGHTNING_MK1"][Bus.pt]


def tesla_parser():
  CI = interfaces["TESLA_MODEL_S_HW3"]
  CP = CI.get_params("TESLA_MODEL_S_HW3", gen_empty_fingerprint(), [], False, False, False)
  return TeslaCarState.get_can_parsers(CP)[Bus.pt]


def feed(cp, t_ns, frames: dict, bus: int):
  cp.update([[t_ns, [(a, bytes.fromhex(h), bus) for a, h in frames.items()]]])


class Capture:
  def __init__(self):
    self.puts = []

  def put_nonblocking(self, key, value):
    self.puts.append((key, value))


class Clock:
  def __init__(self):
    self.t = 100.0

  def monotonic(self):
    return self.t

  def time(self):
    return 1.8e9 + self.t


class TestRealFrames:
  def test_tesla_parked_frames_decode(self):
    cp = tesla_parser()
    feed(cp, S, TESLA_PARK, CANBUS.powertrain)
    vals, why = bs.decode(cp, bs.TESLA_FIELDS)
    assert why == {}
    assert vals == {"socPct": 45.5, "chgKwh": 32567.306, "dchgKwh": 31060.195, "remKwh": 41.6, "fullKwh": 91.3}

  def test_0x382_11_bit_fields_agree_with_the_display_soc(self):
    # The 10-bit decode gave remaining 83.2 > ... of a 91.3 pack at 45.5 % SoC; 11-bit fields give 45.56 %.
    for frames in (TESLA_PARK, TESLA_DRIVE):
      cp = tesla_parser()
      feed(cp, S, frames, CANBUS.powertrain)
      v, _ = bs.decode(cp, bs.TESLA_FIELDS)
      assert abs(100.0 * v["remKwh"] / v["fullKwh"] - v["socPct"]) < 0.15

  def test_first_0x3d2_word_is_charge(self):
    # First and last 0x3D2 of the parked segment, 61 s apart, pack discharging ~4.3 kW (0x102 V x I): the first
    # word stays flat, the second rises 75 Wh (~4.4 kW). So the first word is CHARGE, the second DISCHARGE.
    a, b = tesla_parser(), tesla_parser()
    feed(a, S, TESLA_PARK, CANBUS.powertrain)
    feed(b, S, {0x3D2: "0af0f0012ef1d901"}, CANBUS.powertrain)
    pa, _ = bs.decode(a, bs.TESLA_FIELDS)
    pb, _ = bs.decode(b, bs.TESLA_FIELDS)
    assert pb["chgKwh"] == pa["chgKwh"]
    assert math.isclose(pb["dchgKwh"] - pa["dchgKwh"], 0.075, abs_tol=1e-6)

  def test_tesla_bms_frames_are_not_alive_checked(self):
    cp = tesla_parser()
    names = {cp.dbc.addr_to_msg[a].name: st for a, st in cp.message_states.items()}
    for m in ("BMS_socStatus", "BMS_energyStatus", "BMS_kwhCounter"):
      assert names[m].ignore_alive, m
    cp.update([[S, []]])
    cp.update([[60 * S, []]])
    assert cp.can_valid   # none of them ever arrived, and the car stays driveable

  def test_ford_parked_charging_frame_decodes(self):
    cp = CANParser(FORD_DBC_NAME, [("Battery_Traction_4_FD1", float("nan"))], 0)
    feed(cp, S, {0x24C: FORD_PARK_24C}, 0)
    assert bs.decode(cp, bs.FORD_FIELDS) == ({"socPct": 53.46}, {})


class TestNullWithReason:
  def test_never_received(self):
    cp = tesla_parser()
    cp.update([[S, []]])
    vals, why = bs.decode(cp, bs.TESLA_FIELDS)
    assert all(v is None for v in vals.values())
    assert set(why.values()) == {"never"}

  def test_stale_is_null_not_the_last_number(self):
    cp = tesla_parser()
    feed(cp, S, TESLA_PARK, CANBUS.powertrain)
    cp.update([[S + int((bs.FRESH_S + 1) * S), []]])
    vals, why = bs.decode(cp, bs.TESLA_FIELDS)
    assert vals["chgKwh"] is None and why["chgKwh"] == "stale6s"

  def test_ford_sentinel_is_null(self):
    cp = CANParser(FORD_DBC_NAME, [("Battery_Traction_4_FD1", float("nan"))], 0)
    cp.update([[S, [(0x24C, _ford_frame(163.83), 0)]]])   # raw 16383 = Faulty
    vals, why = bs.decode(cp, bs.FORD_FIELDS)
    assert vals["socPct"] is None and why["socPct"] == "range"


def _ford_frame(soc):
  from opendbc.can import CANPacker
  return CANPacker(FORD_DBC_NAME).make_can_msg("Battery_Traction_4_FD1", 0, {"BattTracSoc2_Pc_Actl": soc})[1]


class TestPublisher:
  def setup_method(self):
    self.clock = Clock()
    self.cap = Capture()

  def make(self, monkeypatch, fields):
    monkeypatch.setattr(bs, "time", self.clock)
    b = bs.BattStatus(fields)
    b._params = self.cap
    return b

  def test_publishes_once_per_second_with_ts_and_why(self, monkeypatch):
    b = self.make(monkeypatch, bs.TESLA_FIELDS)
    cp = tesla_parser()
    feed(cp, S, TESLA_PARK, CANBUS.powertrain)
    for _ in range(100):           # one second of 100 Hz CarState.update()
      b.update(cp)
      self.clock.t += 0.01
    assert len(self.cap.puts) == 1
    key, payload = self.cap.puts[0]
    assert key == "BattStatus" and payload["socPct"] == 45.5 and payload["why"] == {}
    assert math.isclose(payload["ts"], 1.8e9 + 100.0)

  def test_missing_message_turns_off_and_never_raises(self, monkeypatch):
    b = self.make(monkeypatch, bs.TESLA_FIELDS)
    cp = CANParser("tesla_can", [], CANBUS.powertrain)    # HW1 pt DBC: no BMS messages
    b.update(cp)
    assert b._off and self.cap.puts == []

  def test_a_raising_parser_never_reaches_the_car(self, monkeypatch):
    b = self.make(monkeypatch, bs.TESLA_FIELDS)

    class Broken:
      @property
      def ts_nanos(self):
        raise RuntimeError("boom")
    b.update(Broken())
    assert b._err == 1 and not b._off


class TestWiredIntoCarState:
  """The real CarInterface of each car publishes BattStatus from its own update() (card's 100 Hz loop)."""

  def run(self, monkeypatch, CI, batt, frames: dict, bus: int, seconds: float = 1.5):
    clock, cap = Clock(), Capture()
    monkeypatch.setattr(bs, "time", clock)
    batt._params = cap
    t = 0
    for _ in range(int(seconds * 100)):
      t += S // 100
      clock.t += 0.01
      CI.update([(t, [(a, bytes.fromhex(h), bus) for a, h in frames.items()])])
    return cap

  def test_lightning_publishes_soc_without_an_everdrive(self, monkeypatch):
    CarInterface = interfaces["FORD_F_150_LIGHTNING_MK1"]
    fp = gen_empty_fingerprint()
    fp[0][0x5A] = 8
    CI = CarInterface(CarInterface.get_params("FORD_F_150_LIGHTNING_MK1", fp, [], False, False, False))
    ed_cap = Capture()
    CI.CS._everdrive._params = ed_cap
    cap = self.run(monkeypatch, CI, CI.CS._batt, {0x24C: FORD_PARK_24C}, 0)
    assert cap.puts and cap.puts[-1][1]["socPct"] == 53.46
    assert ed_cap.puts == []     # no 0x2A7: EverDriveStatus stays absent, the SoC does not depend on it

  def test_tesla_hw3_publishes_counters(self, monkeypatch):
    CarInterface = interfaces["TESLA_MODEL_S_HW3"]
    CI = CarInterface(CarInterface.get_params("TESLA_MODEL_S_HW3", gen_empty_fingerprint(), [], False, False, False))
    cap = self.run(monkeypatch, CI, CI.CS.batt, TESLA_PARK, CANBUS.powertrain)
    assert cap.puts and cap.puts[-1][1]["chgKwh"] == 32567.306 and cap.puts[-1][1]["socPct"] == 45.5


class TestOnlyWithTheCapability:
  """A car whose decode was never checked builds no publisher; the ces_events record then says "unsupported"."""

  def cs(self, fp, can_fp=None):
    CarInterface = interfaces[fp]
    return CarInterface(CarInterface.get_params(fp, can_fp or gen_empty_fingerprint(), [], False, False, False)).CS

  def test_the_two_cars_build_it(self):
    fp = gen_empty_fingerprint()
    fp[0][0x5A] = 8
    assert self.cs("FORD_F_150_LIGHTNING_MK1", fp)._batt is not None
    assert self.cs("TESLA_MODEL_S_HW3").batt is not None

  def test_a_non_legacy_tesla_and_another_ford_do_not(self):
    assert self.cs("TESLA_MODEL_3").batt is None
    assert self.cs("FORD_BRONCO_SPORT_MK1")._batt is None
