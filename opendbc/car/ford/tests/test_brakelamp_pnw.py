"""brakelamp2pnw: brake bit only when we really brake, or when the motor cannot do it (toggle FordSmootherBrakeLights, default OFF).

The rule and its replay: workbench drives/2026-12-26/lightning-impala-first-drive/WOBBLE_GEMINI.md, sections 5 and 5a. The Truck of
test_hwybrake_pnw.py reads the ACCDATA bytes of the real CarController.update and offers each one to the real panda safety.
"""
import importlib.util
import math
import sys
import types
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford import carcontroller as cc_mod
from opendbc.car.ford import carstate as cs_mod
from opendbc.car.ford.carcontroller import motor_first_brake_bit
from opendbc.car.ford.tests.test_hwybrake_pnw import Truck
from opendbc.car.ford.values import CAR
from opendbc.car.pnw_vehicle import PnwVehicle

pytestmark = pytest.mark.skipif(importlib.util.find_spec("cereal") is None, reason="cereal not on PYTHONPATH, run from the pnw-pilot venv")

LIGHTNING = CAR.FORD_F_150_LIGHTNING_MK1
FULL = -3076.  # Nm, the usual motor limit


def pitch_of(accel):
  return math.asin(accel / ACCELERATION_DUE_TO_GRAVITY)


@pytest.fixture
def make(monkeypatch):
  def _make(on=True, cap=FULL):
    truck = Truck(monkeypatch, True)
    cc = truck.ci.CC
    assert cc._motor_first_capable
    cc._read_motor_first = lambda: None
    cc._motor_first_wanted = cc._motor_first = on   # as after a start with openpilot off
    truck.ci.CS.regen_cap = cap
    return truck
  return _make


def road(seed, n=1500):
  """random requests (each held 0.1 to 0.6 s), speeds and slopes"""
  rng = np.random.default_rng(seed)
  v, out = rng.uniform(0., 35.), []
  for _ in range(n // 20):
    v = float(np.clip(v + rng.normal(0., 1.), 0., 35.))
    out.append((float(np.clip(rng.normal(-0.2, 0.5), -3.5, 2.)), [v] * int(rng.integers(5, 30) * 2), pitch_of(rng.uniform(-0.9, 0.9))))
  return out


# --- the rule

@pytest.mark.parametrize("brake,request_accel,slope,cap,v,want,threshold", [
  (False, -0.42, 0., FULL, 20., False, -0.43),
  (False, -0.44, 0., FULL, 20., True, -0.43),
  (False, -0.51, 2., FULL, 20., True, -0.43),       # uphill, but we really brake
  (False, -0.1, -0.4, FULL, 20., True, -0.43),      # downhill: the motor is too weak
  (True, -0.14, 0., FULL, 20., True, -0.43),
  (True, -0.12, 0., FULL, 20., False, -0.43),
  (True, -0.31, 1., FULL, 20., True, -0.43),        # never released below -0.3
  (True, -0.29, 1., FULL, 20., False, -0.43),
  (False, -0.05, 0., 0., 20., True, 0.),            # no motor data: the stock thresholds
  (True, 0.29, 0., 0., 20., True, 0.),
  (True, 0.31, 0., 0., 20., False, 0.),
  (False, -0.05, 0., FULL, 2., True, 0.),           # low speed: the stock thresholds
  (False, -0.2, 0., FULL, 3.5, False, -0.215),
  (False, -0.21, 0., -600., 20., True, -0.2),       # weak motor
])
def test_rule(brake, request_accel, slope, cap, v, want, threshold):
  got, t = motor_first_brake_bit(brake, request_accel, request_accel + slope, cap, v)
  assert got is want and t == pytest.approx(threshold)


def test_capability():
  def caps(car, op_long):
    return PnwVehicle(SimpleNamespace(carFingerprint=car, openpilotLongitudinalControl=op_long)).motor_first_braking
  assert caps(LIGHTNING, True)
  assert not caps(LIGHTNING, False) and not caps(CAR.FORD_MUSTANG_MACH_E_MK1, True) and not PnwVehicle(None).motor_first_braking


# --- the bytes that are sent

@pytest.mark.parametrize("cap", [0., -300., FULL])
@pytest.mark.parametrize("slope", [-1., 0., 1.5])
def test_a_real_brake_request_has_the_bit_in_the_same_frame(make, cap, slope):
  truck = make(cap=cap)
  for v in (0., 1., 3., 5., 10., 20., 38.):
    for request in (-0.51, -1., -2., -3.5):
      assert truck.run(1.6, [v] * 60, pitch_of(slope))[-1].brake == 0
      sent = truck.run(request, [v] * 160, pitch_of(slope))
      assert all(m.brake == 1 and m.precharge == 1 and m.gas == -5. for m in sent)
      assert sent[-1].accel <= request + 0.004


def test_light_slowing_is_for_the_motor_alone_without_the_regen_bias(make):
  m = make().run(-0.3, [20.] * 100)[-1]
  assert (m.brake, m.precharge) == (0, 0) and m.gas == pytest.approx(-0.3, abs=0.006)
  stock = make(on=False).run(-0.3, [20.] * 100)[-1]
  assert (stock.brake, stock.precharge) == (1, 1) and stock.gas > -0.2   # the bias


def test_gas_is_cut_under_the_brake_bit_with_a_gap(make):
  """downhill, the bit stays on"""
  truck, down = make(), pitch_of(-1.)
  assert truck.run(-0.15, [20.] * 100, down)[-1].gas == pytest.approx(-0.15, abs=0.006)
  assert truck.run(-0.25, [20.] * 20, down)[-1].gas == -5.
  assert truck.run(-0.05, [20.] * 20, down)[-1].gas == -5.
  m = truck.run(0.1, [20.] * 20, down)[-1]
  assert m.brake == 1 and m.gas == pytest.approx(0.1, abs=0.006)


def test_stop_and_hold_and_pull_away_have_the_stock_bit(make):
  """from 2 m/s down, flat, and pull-away also uphill and downhill"""
  for slope in (-0.8, 0., 0.8):
    new, stock = make(), make(on=False)
    for truck in (new, stock):
      truck.bits = []
      for request, v in ((-1., 2.), (-0.7, 1.), (-2., 0.), (-2., 0.), (0.2, 0.), (0.5, 0.), (0.8, 1.)):
        truck.bits += [m.brake for m in truck.run(request, [v] * 50, pitch_of(slope))]
    # uphill the stock bit comes 0.2 s late for the -1. at 2 m/s: the slope hides the request. The new one never comes later
    assert new.bits[25:] == stock.bits[25:] and all(n >= o for n, o in zip(new.bits, stock.bits, strict=True)) and 1 in new.bits


def test_no_brake_bit_and_no_gas_while_openpilot_does_not_drive_the_pedals(make):
  truck = make()
  assert truck.run(-1., [20.] * 40)[-1].brake == 1
  cc, step = truck.ci.CC, truck.ci.CC._motor_first_step
  off = SimpleNamespace(longActive=False, orientationNED=[0., 0., 0.], actuators=SimpleNamespace(accel=-1.))
  cc.brake_request = False   # what the stock rule says
  assert step(off, truck.ci.CS, True, -1., -5., -5.) == -5. and cc.brake_request is False


@pytest.mark.parametrize("seed", range(3))
def test_toggle_off_is_the_stock_controller(make, seed):
  off, stock = make(on=False), make(on=True)
  stock.ci.CC._motor_first_capable = False   # the controller of every other car
  for args in road(seed):
    assert off.run(*args) == stock.run(*args)
  assert not off.ci.CC._motor_first


def test_bit_chatter_is_not_worse_than_stock(make):
  def switches(on, seed):
    truck = make(on)
    bits = [m.brake for args in road(seed) for m in truck.run(*args)]
    return int(np.abs(np.diff(bits)).sum())
  new, stock = (sum(switches(on, seed) for seed in range(4)) for on in (True, False))
  assert 0 < new <= stock


# --- the switch while driving

@pytest.mark.parametrize("first", [False, True])
def test_a_switch_in_a_braking_does_not_drop_the_bit(make, first):
  truck = make(on=first)
  cc, changes = truck.ci.CC, 0
  for i, (request, speeds, pitch) in enumerate(road(5, 6000)):
    if i % 7 == 0:
      cc._motor_first_wanted = not cc._motor_first_wanted
    for v in speeds[::2]:
      was, bit = cc._motor_first, cc.brake_request
      m = truck.run(request, [v, v], pitch)[0]
      stock = make_stock_bit(bit, m.accel + math.sin(pitch) * ACCELERATION_DUE_TO_GRAVITY)
      if cc._motor_first != was:
        changes += 1
        new = motor_first_brake_bit(bit, request, m.accel + math.sin(pitch) * ACCELERATION_DUE_TO_GRAVITY, FULL, v)[0]
        assert request > 0. or new == stock
  assert changes > 20


def make_stock_bit(bit, a):
  return False if a > 0.3 else True if a < 0. else bit


def test_a_light_braking_keeps_the_rule_until_it_ends(make):
  truck = make(on=False)
  assert truck.run(-0.1, [20.] * 40)[-1].brake == 1
  truck.ci.CC._motor_first_wanted = True
  assert all(m.brake == 1 for m in truck.run(-0.1, [20.] * 200)) and not truck.ci.CC._motor_first
  assert truck.run(0.05, [20.] * 2)[-1].brake == 0 and truck.ci.CC._motor_first
  assert truck.run(-0.1, [20.] * 40)[-1].brake == 0
  truck.ci.CC._motor_first_wanted = False
  assert all(m.brake == 0 for m in truck.run(-0.1, [20.] * 200)) and truck.ci.CC._motor_first   # no lamp from the switch itself
  truck.run(-1., [20.] * 2)
  assert not truck.ci.CC._motor_first   # both rules brake: changed at once


# --- input that is missing or not a number

@pytest.mark.parametrize("ned", [[], [0., float("nan"), 0.]])
def test_unknown_slope_gives_the_stock_threshold(make, ned):
  truck = make()
  step = truck.ci.CC._motor_first_step

  def cc(request):
    return SimpleNamespace(longActive=True, orientationNED=ned, actuators=SimpleNamespace(accel=request))
  a = -0.1 if not ned else float("nan")
  assert step(cc(-0.1), truck.ci.CS, False, a, -0.1, -0.1) == -0.1 and truck.ci.CC.brake_request is True
  assert truck.ci.CC._motor_first_tele["blT"] == 0.
  step(cc(-0.6), truck.ci.CS, False, a, -5., -5.)
  assert truck.ci.CC.brake_request is True


def can_frames(regen, drive):
  packer = CANPacker("ford_lincoln_base_pt")
  msgs = (("VehicleOperatingModes", "PrplWhlRgenMn_Tq_Actl", regen), ("TorqueDataEngFlags", "PrplWhlTot_Tq_Rq", drive))
  return [CanData(*packer.make_can_msg(name, 0, {sig: val})) for name, sig, val in msgs if val is not None]


def car(alpha_long=True):
  CI = interfaces[LIGHTNING]
  ci = CI(CI.get_params(LIGHTNING, gen_empty_fingerprint(), [], alpha_long, False, False))
  ci.update([(1, [])])
  return ci


@pytest.mark.parametrize("regen,drive,want", [
  (-2868, 220, -3088.), (-204, 2844, -3048.), (-3076, -400, -3076.), (400, 0, 0.),
  (16384, 0, 0.),       # Faulty
  (-16380, 0, 0.),      # a frame of zeros
  (-3076, 131068, 0.),  # an impossible drive request must not look like a strong motor
  (None, 0, 0.), (-3076, None, 0.),
])
def test_regen_cap(regen, drive, want):
  ci = car()
  ci.update([(10_000_000, can_frames(regen, drive))])
  assert ci.CS.regen_cap == want


def test_regen_cap_goes_to_zero_when_old_and_says_so_once(monkeypatch):
  lines = []
  monkeypatch.setattr(cs_mod.carlog, "error", lambda m, *a: lines.append(m))
  monkeypatch.setattr(cs_mod.carlog, "warning", lambda m, *a: lines.append(m))
  ci = car()
  for i in range(1, 600):
    t = i * 10_000_000
    ci.update([(t, can_frames(-3076, 0) if i <= 300 or i > 500 else can_frames(None, 0))])
    assert ci.CS.regen_cap == (-3076. if i <= 350 or i > 500 else 0.), i
  lines = [x for x in lines if "brakelamp2pnw" in x]
  assert len(lines) == 2 and "older" in lines[0] and "again" in lines[1]


def test_missing_messages_never_make_the_car_invalid():
  """no frame for 20 s: neither message has a part in can_valid"""
  ci = car()
  for i in range(1, 2001):
    ci.update([(i * 10_000_000, [])])
  cp = next(p for p in ci.can_parsers.values() if p.bus == 0)
  for name in cs_mod.CarState.REGEN_MSGS:
    state = cp.message_states[cp.dbc.name_to_msg[name].address]
    assert state.ignore_alive and state.valid(cp._last_update_nanos, False)
  assert ci.CS.regen_cap == 0. and ci.CS._regen_cap_bad_logged
  other = car(alpha_long=False)
  assert all(name not in other.can_parsers[k].vl for name in cs_mod.CarState.REGEN_MSGS for k in other.can_parsers)


# --- toggle and telemetry

def test_toggle_read(monkeypatch, make):
  truck = make(on=False)
  cc = truck.ci.CC
  del cc._read_motor_first
  store, lines = {"FordSmootherBrakeLights": True}, []

  class Params:
    def get(self, key):
      if isinstance(store[key], Exception):
        raise store[key]
      return store[key]
  monkeypatch.setitem(sys.modules, "openpilot.common.params", types.SimpleNamespace(Params=Params))
  monkeypatch.setattr(cc_mod.carlog, "exception", lambda m, *a: lines.append(m))
  truck.run(0.5, [20.] * 102)
  assert cc._motor_first_wanted and cc._motor_first     # within 1 s, no restart
  for bad in (None, OSError("x")):
    store["FordSmootherBrakeLights"] = bad
    truck.run(0.5, [20.] * 300)
    assert cc._motor_first and len(lines) == 1 and "stays ON" in lines[0]
  store["FordSmootherBrakeLights"] = False
  truck.run(0.5, [20.] * 102)
  assert not cc._motor_first


def test_telemetry(make):
  truck = make()
  put = []
  truck.ci.CC._latstat_params = SimpleNamespace(put_nonblocking=lambda k, v: put.append((k, v)))
  truck.run(-1., [20.] * 60)
  assert put[-1][0] == "FordLatStatus"
  assert {k: v for k, v in put[-1][1].items() if k[:2] == "bl"} == {"blOn": True, "blBit": True, "blCap": -3076, "blT": -0.43}
