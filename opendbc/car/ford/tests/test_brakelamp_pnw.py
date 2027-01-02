"""brakelamp2pnw: brake bit only when we really brake, or when the motor cannot do it (on by default, opt-out toggle DisableFordSmootherBrakeLights).

The rule and its replay: workbench drives/2026-12-26/lightning-impala-first-drive/WOBBLE_GEMINI.md, sections 5 and 5a. The Truck of
test_hwybrake_pnw.py reads the ACCDATA bytes of the real CarController.update and offers each one to the real panda safety.
"""
import importlib.util
import json
import math
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford import carcontroller as cc_mod
from opendbc.car.ford import carstate as cs_mod
from opendbc.car.ford.carcontroller import motor_first_brake_bit
from opendbc.car.ford.tests.test_hwybrake_pnw import Truck
from opendbc.car.ford.values import CAR
from opendbc.car.pnw_vehicle import PnwVehicle

pytestmark = pytest.mark.skipif(importlib.util.find_spec("openpilot") is None, reason="openpilot not on PYTHONPATH, run from the pnw-pilot venv")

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
    cc._motor_first_wanted = cc._motor_first = on   # as after a start with openpilot off
    truck.ci.CS.regen_cap, truck.ci.CS.regen_cap_why, truck.ci.CS.batt_limit = cap, "", ""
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
  (True, -0.31, 0.5, FULL, 20., True, -0.43),       # never released below -0.3
  (True, -0.31, 1., FULL, 20., True, -0.43),        # a gap to -0.5, also uphill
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


def test_uphill_the_bit_goes_and_the_drive_torque_comes_back(make):
  up = pitch_of(1.)
  new, stock = make(), make(on=False)
  for truck in (new, stock):
    truck.run(-0.6, [20.] * 60, up)
  assert new.ci.CC.brake_request   # below -0.5 always
  for request in (-0.45, -0.29, -0.6, -0.29, -0.6, -0.45):
    n, s = (truck.run(request, [20.] * 40, up) for truck in (new, stock))
    assert all(m.brake == (request < -0.3) for m in n) and all(m.brake == 0 for m in s)
    if request > -0.5:   # also under the bit: gravity alone slows more than asked
      assert all(m.gas == pytest.approx(request, abs=0.006) for m in n)


def test_the_gas_cut_ends_when_the_truck_needs_drive(make):
  """2.5 % up with a motor that cannot slow: the bit stays until 0.3 with slope, the gas cut only until 0.2"""
  truck, up = make(cap=0.), pitch_of(0.25)
  assert truck.run(-0.35, [20.] * 40, up)[-1].gas == -5.
  assert truck.run(-0.1, [20.] * 20, up)[-1].gas == -5.   # 0.15
  m = truck.run(-0.03, [20.] * 20, up)[-1]                # 0.22
  assert m.brake == 1 and m.gas == pytest.approx(-0.03, abs=0.006)


@pytest.mark.parametrize("hold", [1, 4])   # ACC frames on each side; 4: the rate limit lets the sent acceleration follow
@pytest.mark.parametrize("slope", [0., 0.5, 1.])
@pytest.mark.parametrize("center,dither", [(-0.5, 0.01), (-0.5, 0.082), (-0.425, 0.082), (-0.4, 0.082), (-0.35, 0.03), (-0.35, 0.082)])
def test_a_request_with_ripple_does_not_chatter(make, slope, center, dither, hold):
  """the recorded ripple (0.164 from peak to peak) around -0.5 and in the gap up to -0.3, from a braking with -0.6 on. The bit stays on; it
  goes, once and for good, only uphill and only where the ripple passes -0.3"""
  want = not (slope > 0. and center + dither > -0.3)

  def sent(truck):
    out = truck.run(-0.6, [20.] * 80, pitch_of(slope))[-1:]
    for i in range(200):
      out += truck.run(center + (dither if i // hold % 2 else -dither), [20.] * 2, pitch_of(slope))
    return [m.brake for m in out], [m.gas == -5. for m in out]
  (bit, cut), (_, stock_cut) = sent(make()), sent(make(on=False))
  assert bit[0] == 1 and set(bit[40:]) == {want} and np.abs(np.diff(bit)).sum() == 1 - want
  if slope == 0.:
    assert len(set(cut[40:])) == 1
  if slope == 1.:   # the truck needs drive: only the cut that openpilot always has below -0.5
    assert cut == stock_cut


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
  off = SimpleNamespace(longActive=False, orientationNED=[0., 0., 0.])
  cc.brake_request = False   # what the stock rule says
  assert step(off, truck.ci.CS, True, -1., -1., -1., -5., -5.) == -5. and cc.brake_request is False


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
      truck.run(request, [v, v], pitch)
      p = cc.accel + math.sin(pitch) * ACCELERATION_DUE_TO_GRAVITY
      stock = make_stock_bit(bit, p)
      if cc._motor_first != was:
        changes += 1
        both_brake = motor_first_brake_bit(bit, request, p, FULL, v)[0] and stock and (request < -0.5 or request >= 0.)   # there both send the same gas
        assert (request > 0. and p > 0.) or both_brake
  assert changes > 20


@pytest.mark.parametrize("request_accel,pitch", [(-0.25, -math.atan(0.025)), (-0.45, 0.)])
@pytest.mark.parametrize("first", [False, True])
@pytest.mark.parametrize("by", ["battery", "toggle"])
def test_a_switch_in_a_light_braking_changes_no_byte(make, request_accel, pitch, first, by):
  """both rules want the bit, but only the new one sends no gas"""
  def switch(on):
    truck.ci.CS.batt_limit = "" if on or by == "toggle" else HIGH
    truck.ci.CC._motor_first_wanted = on or by == "battery"
  truck = make()
  cc = truck.ci.CC
  switch(first)
  truck.run(0.5, [20.] * 40, pitch)
  before = truck.run(request_accel, [20.] * 100, pitch)[-1]
  assert before.brake == 1 and (before.gas == -5.) is first and cc._motor_first is first
  for on in (not first, first, not first):
    switch(on)
    assert all(m == before for m in truck.run(request_accel, [20.] * 100, pitch)) and cc._motor_first is first
  assert all(m.gas == -5. and m.brake == 1 for m in truck.run(-0.6, [20.] * 40, pitch)) and cc._motor_first is not first


def test_a_full_battery_on_a_long_downgrade_switches_without_a_step(make):
  """65 mph, 3 % down: request at most +0.2, so never above 0 with the slope; both rules brake"""
  truck, stock, down = make(), make(on=False), -math.atan(0.03)
  cc, cs = truck.ci.CC, truck.ci.CS

  def soc(t, value):
    truck.ci.update([(t, [battery(value, 14.5)])])
    cs.regen_cap = FULL   # 0x167 still shows the full motor braking
  soc(100_000_000, 95.)
  truck.run(-0.2, [29.] * 60, down)
  before = truck.run(0.1, [29.] * 60, down)[-1]
  assert before.brake == 1 and cc._motor_first and cs.batt_limit == ""
  soc(200_000_000, 95.1)
  assert all(m == before for m in truck.run(0.1, [29.] * 10, down)) and not cc._motor_first
  stock.run(-0.2, [29.] * 60, down)
  for request in (0.1, 0.15, 0.2, 0.05, 0., -0.1, 0.2):
    assert truck.run(request, [29.] * 60, down)[-1] == stock.run(request, [29.] * 60, down)[-1]
  assert cc.brake_request   # the new rule lets go at +0.18


def test_a_switch_waits_in_a_slowing_without_brakes(make):
  """uphill: no rule wants the bit, but the gas differs by the regen bias"""
  truck, up = make(), pitch_of(1.)
  before = truck.run(-0.25, [20.] * 60, up)[-1]
  truck.ci.CS.batt_limit = HIGH
  assert before.brake == 0 and all(m == before for m in truck.run(-0.25, [20.] * 100, up))
  truck.run(0.1, [20.] * 2, up)
  assert not truck.ci.CC._motor_first


def make_stock_bit(bit, a):
  return False if a > 0.3 else True if a < 0. else bit


def test_a_switch_downhill_waits_while_the_stock_rule_brakes(make):
  """request above 0, but below 0 with the slope"""
  truck = make(on=False)
  assert truck.run(0.05, [20.] * 40, pitch_of(-0.15))[-1].brake == 1
  truck.ci.CC._motor_first_wanted = True
  assert all(m.brake == 1 for m in truck.run(0.05, [20.] * 40, pitch_of(-0.15))) and not truck.ci.CC._motor_first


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

NAN = float("nan")


@pytest.mark.parametrize("ned,v", [([], 0.5), ([0., NAN, 0.], 0.5), ([], 20.), ([0., NAN, 0.], 20.), ([0., 0.1, 0.], NAN), ([0., -0.1, 0.], NAN)])
def test_unknown_slope_or_speed_gives_the_stock_bit(make, ned, v):
  """apart from the gap up to a request of -0.3; from accel, the value with creep compensation and rate limit that is sent, not from the
  request; a known slope still counts.
  A speed that is not a number is checked in this step only: in the whole controller accel is then NaN and the message cannot be packed, as
  with the stock rule. The speed is a 16 bit integer in CAN, so it does not happen in the truck."""
  cc = make().ci.CC
  cs = SimpleNamespace(regen_cap=FULL, regen_cap_why="", batt_limit="", out=SimpleNamespace(vEgo=v, aEgo=0.))
  for was in (False, True):
    for request, accel in ((0., -0.6), (0.05, -0.4), (-0.05, 0.93), (-0.05, 0.2), (-0.3, -0.3), (-0.45, -0.1), (0.4, 0.4)):
      p = accel + math.sin(ned[1]) * ACCELERATION_DUE_TO_GRAVITY if ned else accel
      cc.brake_request = stock = make_stock_bit(was, p if math.isfinite(p) else accel)
      control = SimpleNamespace(longActive=True, orientationNED=ned)
      cc._motor_first_step(control, cs, was, request, accel, p, request, request)
      assert cc.brake_request is (stock or (was and request <= -0.3)), (was, request, accel)
      assert cc._motor_first_tele["blT"] == 0.
      json.dumps(cc._motor_first_tele, allow_nan=False)
    cc._motor_first_step(control, cs, was, -0.6, 0.9, p, -5., -5.)
    assert cc.brake_request is True   # below -0.5 always
  assert cc._motor_first_why == ("speed unknown" if math.isnan(v) else "slope unknown")


def test_unknown_slope_keeps_the_creep_braking(make):
  """through the whole controller: request 0 at walking speed is -0.6 with the creep compensation"""
  truck = make()
  truck.run(1., [0.5] * 20, NAN)
  m = truck.run(0., [0.5] * 60, NAN)[-1]
  assert m.accel == pytest.approx(-0.6, abs=0.004) and (m.brake, m.precharge) == (1, 1)


@pytest.mark.parametrize("on", [False, True])
def test_fault_lines_are_10_s_apart_and_only_with_the_toggle_on(monkeypatch, make, on):
  truck, lines = make(on), []
  monkeypatch.setattr(cc_mod.carlog, "warning", lambda m, *a: lines.append(m) if "brakelamp2pnw" in m and "Smoother" not in m else None)
  for i in range(1250):   # 25 s, a fault that comes and goes
    truck.ci.CS.regen_cap_why = "" if i % 2 else "motor limit invalid"
    truck.run(-0.1, [20.] * 2)
  assert len(lines) == on and all("motor limit invalid" in m for m in lines)   # never "valid again" while the fault comes back
  truck.ci.CS.regen_cap_why = ""
  truck.run(-0.1, [20.] * 990)
  assert len(lines) == on
  truck.run(-0.1, [20.] * 20)
  assert len(lines) == 2 * on and (not on or "valid again" in lines[1])
  for i in range(1250):   # and again: the first one at once, then at most one line per 10 s
    truck.ci.CS.regen_cap_why = f"fault {i}"
    truck.run(-0.1, [20.] * 2)
  assert len(lines) == (5 if on else 0)


def can_frames(regen, drive):
  packer = CANPacker("ford_lincoln_base_pt")
  msgs = (("VehicleOperatingModes", "PrplWhlRgenMn_Tq_Actl", regen), ("TorqueDataEngFlags", "PrplWhlTot_Tq_Rq", drive))
  return [CanData(*packer.make_can_msg(name, 0, {sig: val})) for name, sig, val in msgs if val is not None]


def car(alpha_long=True):
  CI = interfaces[LIGHTNING]
  ci = CI(CI.get_params(LIGHTNING, gen_empty_fingerprint(), [], alpha_long, False, False))
  ci.update([(1, [])])
  return ci


@pytest.mark.parametrize("regen,want,known", [
  (-3076, -3076., True), (-204, -204., True), (400, 0., True),
  (16384, 0., False),    # Faulty
  (-16380, 0., False),   # a frame of zeros
  (None, 0., False),
])
def test_regen_cap(regen, want, known):
  ci = car()
  for i in range(1, 321):
    ci.update([(i * 10_000_000, can_frames(regen, 0))])
    assert ci.CS.regen_cap == max(want, -10. * i)
  assert (ci.CS.regen_cap_why == "") is known


def test_regen_cap_goes_to_zero_when_old():
  ci = car()
  for i in range(1, 900):
    t = i * 10_000_000
    ci.update([(t, can_frames(-3076, 0) if i <= 400 or i > 500 else can_frames(None, 0))])
    assert ci.CS.regen_cap == (max(-3076., -10. * i) if i <= 410 else 0. if i <= 500 else max(-3076., -10. * (i - 500))), i
    assert ("older" in ci.CS.regen_cap_why) == (410 < i <= 500)


def test_the_drive_request_never_adds_motor_braking():
  """full battery (the motor cannot slow): 0x167 follows the drive request or stays at 0, and 0x200 is late or stops"""
  ci = car()
  for i in range(1, 100):
    ci.update([(i * 10_000_000, can_frames(3000, 3000) if i <= 30 else can_frames(0, 3000) if i <= 60 else can_frames(0, None))])
    assert ci.CS.regen_cap == 0. and ci.CS.regen_cap_why == ""


def test_a_weaker_motor_counts_at_once():
  ci = car()
  for i in range(1, 400):
    ci.update([(i * 10_000_000, can_frames(-3076, 0))])
  assert ci.CS.regen_cap == -3076.
  ci.update([(4_000_000_000, can_frames(-300, 0))])
  assert ci.CS.regen_cap == -300.


@pytest.mark.parametrize("sig", ["AbsActv_B_Actl", "StabCtlBrkActv_B_Actl", "PrplDrgCtlActv_B_Actl"])
def test_abs_or_esc_drops_the_motor_braking_at_once_and_it_comes_back_slowly(sig):
  """from the CAN frames; 0x167 still shows the full motor braking"""
  ci, packer = car(), CANPacker("ford_lincoln_base_pt")
  for i in range(1, 800):
    active = 400 <= i < 420
    ci.update([(i * 10_000_000, can_frames(-3076, 0) + [CanData(*packer.make_can_msg("DesiredTorqBrk", 0, {sig: active}))])])
    assert ci.CS.regen_cap == (max(-3076., -10. * i) if i < 400 else 0. if active else max(-3076., -10. * (i - 419))), i
    assert ci.CS.regen_cap_why == ("" if not active else "motor braking cut by the brake module" if "PrplDrg" in sig else "ABS or ESC active")


# --- the battery limits

def battery(soc, temp):
  return CanData(*CANPacker("ford_lincoln_base_pt").make_can_msg("Battery_Traction_4_FD1", 0, {"BattTracSoc2_Pc_Actl": soc, "BattTrac_Te_Actl": temp}))


HIGH, INVALID, OLD = "battery over 95 %", "battery state invalid", "battery state older than 5 s"
NEVER = "battery state not received"


def test_battery_limits_with_a_gap_from_the_can_frames():
  ci, t = car(), 0
  assert ci.CS.batt_limit == NEVER
  for soc, temp, want in ((58., 14.5, ""), (95., 14.5, ""), (95.1, 14.5, HIGH), (93.1, 14.5, HIGH), (93., 14.5, ""), (94.9, 14.5, ""),
                          # coldgone3pnw: the temperature and 55 % charge do not count
                          (54., -10., ""), (55.01, -10., ""), (94.9, -10., ""), (95.1, -10., HIGH), (93.1, -10., HIGH), (93., -10., ""), (90., 3., "")):
    t += 100_000_000
    ci.update([(t, [battery(soc, temp)])])
    assert ci.CS.batt_limit == want, (soc, temp)


def test_a_battery_message_that_stops_is_a_limit_and_never_invalid_can():
  ci = car()
  parser = next(p for p in ci.can_parsers.values() if p.bus == 0)
  for i in range(1, 2001):
    ci.update([(i * 10_000_000, [battery(58., 14.5)] if i <= 200 and i % 10 == 0 else [])])
    assert ci.CS.batt_limit == (NEVER if i < 10 else "" if i <= 700 else OLD), i
  state = parser.message_states[parser.dbc.name_to_msg["Battery_Traction_4_FD1"].address]
  assert state.ignore_alive and state.valid(parser._last_update_nanos, False)


@pytest.mark.parametrize("bad", [(163.82, 14.5), (58., 461.), (58., 461.5), None])
def test_after_bad_battery_data_ten_seconds_of_good_data(bad):
  ci = car()

  def run(start, end, value):
    for i in range(start, end):
      ci.update([(i * 100_000_000, [battery(*value)] if value else [])])
      yield i, ci.CS.batt_limit
  want = INVALID if bad else OLD
  assert not any(limit for _, limit in run(1, 20, (58., 14.5)))
  assert all(limit == (want if bad or i > 69 else "") for i, limit in run(20, 80, bad))   # invalid counts at once, silence after 5 s
  assert all(limit == (want if i < 179 else "") for i, limit in run(80, 200, (58., 14.5)))
  assert not any(limit for _, limit in run(200, 220, None)) and not any(limit for _, limit in run(220, 230, (58., 14.5)))   # 2 s: no new fault
  assert all(limit == (OLD if i > 279 else "") for i, limit in run(230, 300, None))
  for k in range(20):   # comes and goes: no change to and fro
    assert all(limit == INVALID for _, limit in run(300 + 10 * k, 305 + 10 * k, (58., 461.)))
    assert all(limit == INVALID for _, limit in run(305 + 10 * k, 310 + 10 * k, (58., 14.5)))


@pytest.mark.parametrize("bad,want", [((163.82, -10.), INVALID), ((90., 461.), INVALID), ((90., 461.5), INVALID), (None, OLD)])
def test_bad_data_from_a_cold_battery_is_the_stock_rule(bad, want):
  ci = car()
  for i in range(1, 300):
    ci.update([(i * 100_000_000, [battery(90., -10.)] if i < 50 or i >= 150 else [battery(*bad)] if bad else [])])
    limit = ci.CS.batt_limit
    if i < 50 or i >= 250:
      assert limit == "", i
    elif 110 <= i < 249:   # after a fault 10 s of good data
      assert limit == want, i


@pytest.mark.parametrize("soc,temp,runs", [(50., -10., True), (94.9, -10., True), (96., -10., False)])
def test_a_cold_battery_from_the_can_frames_to_the_brake_bit(make, soc, temp, runs):
  """the real CarState and CarController, light slowing that the motor can do"""
  truck = make(on=False)
  cc, cs = truck.ci.CC, truck.ci.CS
  cc._motor_first_wanted = True
  for i in range(1, 400):
    truck.ci.update([(i * 10_000_000, can_frames(-2300, 0) + [battery(soc, temp)])])
  assert cs.regen_cap == -2300.
  truck.run(0.5, [30.] * 40)
  assert truck.run(-0.3, [30.] * 60)[-1].brake == (0 if runs else 1) and cc._motor_first is runs
  for i in range(400, 700):   # the motor limit goes away in the cold: the brake bit comes, the rule needs no new reason
    truck.ci.update([(i * 10_000_000, can_frames(0, 0) + [battery(soc, temp)])])
  assert truck.run(-0.3, [30.] * 60)[-1].brake == 1


@pytest.mark.parametrize("gap,ends", [(50, False), (12, False), (10, True)])   # x 0.1 s
def test_silence_is_not_good_battery_data(gap, ends):
  """after a fault, single frames with silence in between"""
  ci = car()
  ci.update([(100_000_000, [battery(58., 14.5)])])
  limits = []
  for i in range(2, 600):
    ci.update([(i * 100_000_000, [battery(58., 14.5)] if i >= 100 and i % gap == 0 else [])])
    limits.append(ci.CS.batt_limit)
  assert limits[60] == OLD and all(limit == OLD for limit in limits[60:190])
  assert ("" in limits[60:]) is ends and (not ends or limits[-1] == "")


def test_the_reason_when_the_battery_message_stops_after_an_invalid_value():
  ci = car()
  ci.update([(100_000_000, [battery(58., 461.)])])
  for i in range(2, 200):
    ci.update([(i * 100_000_000, [battery(58., 14.5)] if i <= 50 else [])])   # not long enough good
    assert ci.CS.batt_limit == (INVALID if i <= 100 else OLD), i


def test_a_parser_without_the_battery_message():
  """the probe of the DBC failed in get_can_parsers: no exception in card, and no late registration"""
  cp = CANParser("ford_lincoln_base_pt", [("DesiredTorqBrk", 50)], 0)
  assert car().CS._read_batt_limit(cp) == NEVER and "Battery_Traction_4_FD1" not in cp.vl


def test_openpilot_off_switches_the_rule_at_once(make):
  """request 0, so nothing else in the switch gate is true"""
  truck = make()
  cc = truck.ci.CC
  off = structs.CarControl(orientationNED=[0., 0., 0.]).as_reader()
  for limit in (HIGH, "", HIGH):
    truck.ci.CS.batt_limit = limit
    for _ in range(2):
      truck.ci.apply(off, 0)
    assert cc._motor_first is (limit == "")


def test_a_late_first_battery_message_counts_at_once():
  ci = car()
  for i in range(1, 700):
    ci.update([(i * 100_000_000, [battery(58., 14.5)] if i >= 650 else [])])
    assert ci.CS.batt_limit == (NEVER if i < 650 else "")


@pytest.mark.parametrize("updates", [0, 1, 700])
def test_the_start_without_a_battery_message_is_the_stock_rule(monkeypatch, make, updates):
  """the real CarState, also before its first update"""
  truck, stock = Truck(monkeypatch, True), make(on=False)
  cc, cs = truck.ci.CC, truck.ci.CS
  if updates == 0:
    cs.batt_limit = type(cs)(cs.CP).batt_limit
  for i in range(1, updates + 1):
    truck.ci.update([(i * 10_000_000, [])])
  cs.regen_cap, cc._motor_first_wanted = FULL, True
  assert cs.batt_limit == NEVER
  for args in road(6):
    assert truck.run(*args) == stock.run(*args)
  assert not cc._motor_first


def test_log_of_the_state(monkeypatch, make):
  """one line when the reason changes, also from the start, never more than one per 10 s"""
  truck, lines = make(on=False), []
  cc, cs = truck.ci.CC, truck.ci.CS
  monkeypatch.setattr(cc_mod.carlog, "warning", lambda m, *a: lines.append(m.split("Lights ")[1]) if "Smoother" in m else None)
  cs.batt_limit = HIGH
  truck.run(0.5, [20.] * 1500)
  assert lines == []   # opt-out: no battery reason
  cc._motor_first_wanted = True
  truck.run(0.5, [20.] * 1500)
  assert lines == [f"OFF {HIGH}"]
  cs.batt_limit = OLD
  truck.run(0.5, [20.] * 1100)
  assert lines == [f"OFF {HIGH}", f"OFF {OLD}"]
  for i in range(1500):   # 30 s
    cs.batt_limit = "" if i % 2 else INVALID
    truck.run(0.5, [20.] * 2)
  assert len(lines) <= 5
  cs.batt_limit = ""
  truck.run(0.5, [20.] * 1100)
  assert lines[-1] == "ON"
  cs.batt_limit = HIGH
  n = len(lines)
  truck.run(-0.25, [20.] * 1100)
  assert len(lines) == n   # it still runs
  truck.run(0.5, [20.] * 2)
  assert lines[n:] == [f"OFF {HIGH}"]
  cc._motor_first_wanted = False
  truck.run(0.5, [20.] * 1100)
  assert lines[-1] == "OFF"


def test_log_from_the_start(monkeypatch, make):
  truck, lines = make(on=False), []
  monkeypatch.setattr(cc_mod.carlog, "warning", lambda m, *a: lines.append(m) if "Smoother" in m else None)
  truck.ci.CC._motor_first_wanted, truck.ci.CS.batt_limit = True, NEVER
  truck.run(0.5, [20.] * 990)
  assert not lines   # the first message can still come
  truck.run(0.5, [20.] * 1000)
  assert len(lines) == 1 and NEVER in lines[0]


@pytest.mark.parametrize("limit", [HIGH, OLD])
def test_a_battery_limit_in_a_light_slowing_waits_and_then_is_the_stock_rule(make, limit):
  truck, stock = make(), make(on=False)
  assert truck.run(-0.3, [20.] * 60)[-1].brake == 0   # the motor alone
  truck.ci.CS.batt_limit = limit
  assert all(m.brake == 0 and m.gas == pytest.approx(-0.3, abs=0.006) for m in truck.run(-0.3, [20.] * 200))   # no jolt
  assert truck.ci.CC._motor_first and truck.ci.CC._motor_first_tele["blWhy"] == limit
  assert truck.run(-1., [20.] * 40)[-1].brake == 1 and not truck.ci.CC._motor_first   # both rules brake
  for t in (truck, stock):
    t.run(0.5, [20.] * 40)
  for args in road(3):
    assert truck.run(*args) == stock.run(*args)
  assert truck.run(0.5, [20.] * 40)[-1].brake == 0 and truck.run(-0.3, [20.] * 60)[-1].brake == 1
  truck.ci.CS.batt_limit = ""
  assert truck.run(-0.3, [20.] * 100)[-1].brake == 1   # back in range in a braking: the bit stays
  truck.run(0.3, [20.] * 60)
  assert truck.ci.CC._motor_first and truck.run(-0.3, [20.] * 60)[-1].brake == 0


def test_missing_messages_never_make_the_car_invalid():
  """no frame for 20 s: neither message has a part in can_valid"""
  ci = car()
  for i in range(1, 2001):
    ci.update([(i * 10_000_000, [])])
  cp = next(p for p in ci.can_parsers.values() if p.bus == 0)
  for name in cs_mod.CarState.REGEN_MSGS:
    state = cp.message_states[cp.dbc.name_to_msg[name].address]
    assert state.ignore_alive and state.valid(cp._last_update_nanos, False)
  assert ci.CS.regen_cap == 0. and "missing" in ci.CS.regen_cap_why
  other = car(alpha_long=False)
  assert all(name not in other.can_parsers[k].vl for name in cs_mod.CarState.REGEN_MSGS for k in other.can_parsers)


# --- motorshort3pnw: the live check

WEAK = "motor slowed less than asked"
DRAG = lambda v: 0.05 + 0.00034 * v * v   # noqa: E731  m/s^2, from the recordings


def drive(truck, share, v, slope=0., request=-0.35, seconds=20., noise=0., react=0.):
  """A simple truck. The motor slows with at most 490 Nm (0.31 m/s^2) without the brake bit and gives only share of it; the torque changes
  by 1 m/s^2 per s; the brakes need 0.35 s and then do what is asked. slope in m/s^2, up is +; openpilot reads 0.2 more.
  react: the request grows by this for each m/s that the truck is too fast, 0 = the worst case.
  Returns the trips as (time, speed not taken away until then), all brake bits and the speed that is missing at the end."""
  rng, pitch, cc = np.random.default_rng(1), pitch_of(slope + 0.2), truck.ci.CC
  motor, a, want, t, trips, bits, on_since = DRAG(v) + slope, 0., v, 0., [], [], None
  while t < seconds and v > 2.5:
    was = cc._motor_short_until
    ask = request - react * (v - want)
    m = truck.run(ask, [v] * 2, pitch, a_ego=a + rng.normal(0., noise))[-1]
    bits.append(m.brake)
    on_since = (t if on_since is None else on_since) if m.brake else None
    if cc._motor_short_until != was:
      trips.append((t, v - want))
    asked = float(np.clip((0. if m.gas == -5. else m.gas) + slope + DRAG(v), -0.31, 2.))
    asked = asked * share if asked < 0. else asked
    motor += float(np.clip(asked - motor, -0.02, 0.02))
    a = min(motor - slope - DRAG(v), m.accel if on_since is not None and t - on_since > 0.35 else 9.)
    v, want, t = v + a * 0.02, want + request * 0.02, t + 0.02
  return trips, bits, v - want


@pytest.mark.parametrize("v,slope,late,lost", [(20., -0.15, 4.5, 1.4), (12., 0., 8., 2.1), (12., -0.15, 3.5, 1.3), (6., 0., 6., 1.7),
  (6., -0.15, 3.2, 1.3), (4., 0., 5.3, 1.5),
])
def test_a_motor_that_gives_nothing_is_found(make, v, slope, late, lost):
  """flat, downhill and slow, with the noise of aEgo; the request stays the same, which is the worst case"""
  truck = make()
  truck.run(0.5, [v] * 40)
  trips, bits, missing = drive(truck, 0., v, slope, noise=0.35, seconds=12.)
  assert len(trips) == 1 and trips[0][0] < late and trips[0][1] < lost
  i = int(trips[0][0] / 0.02)
  assert not any(bits[:i - 1]) and all(bits[i + 1:])   # on once, no flashing
  assert missing < lost + 0.3
  assert truck.ci.CC._motor_first_tele["blWhy"] == WEAK and not truck.ci.CC._motor_first
  quiet = make()
  quiet.ci.CC._motor_too_weak = lambda *a: False
  quiet.run(0.5, [v] * 40)
  assert drive(quiet, 0., v, slope, noise=0.35, seconds=12.)[2] > missing + 0.5   # without the check the brakes do not come


@pytest.mark.parametrize("v", [4., 12., 30.])
def test_downhill_the_brakes_come_before_the_check(make, v):
  truck = make()
  truck.run(0.5, [v] * 40)
  trips, bits, missing = drive(truck, 0., v, -0.4, noise=0.35)
  assert not trips and all(bits[20:]) and missing < 0.5


@pytest.mark.parametrize("v,slope", [(30., 0.), (30., -0.2), (20., 0.), (12., 0.), (6., 0.), (4., 0.), (12., 0.5), (30., 1.)])
def test_a_good_motor_never_trips(make, v, slope):
  for request in (-0.1, -0.2, -0.3, -0.4):
    truck = make()
    truck.run(0.5, [v] * 40)
    trips, bits, _ = drive(truck, 1., v, slope, request, noise=0.35)
    assert not trips, request


def test_a_trip_gives_the_stock_rule_for_five_minutes_and_says_so(monkeypatch, make):
  truck, stock, lines = make(), make(on=False), []
  cc = truck.ci.CC
  monkeypatch.setattr(cc_mod.carlog, "warning", lambda m, *a: lines.append(m))
  for t in (truck, stock):
    t.run(0.5, [20.] * 1200)
  lines.clear()
  sent = truck.run(-0.3, [20.] * 400, a_ego=0.)
  i = next(i for i, m in enumerate(sent) if m.brake)
  assert 2. < i * 0.02 < 4. and all(m.brake == 1 for m in sent[i:]) and not cc._motor_first
  assert sum(WEAK in m and "motorshort3pnw" in m for m in lines) == 1
  for t in (truck, stock):
    t.run(0.5, [20.] * 100)
  assert 29500 < cc._motor_short_until - cc.frame < 30000
  for args in road(8, 8000):   # what the stock rule sends, also while the truck does not slow
    a, b = truck.run(*args, a_ego=0.), stock.run(*args, a_ego=0.)
    assert a == b
    assert not cc._motor_first and cc._motor_first_tele["blWhy"] == WEAK and not cc._motor_first_tele["blWant"]
  cc._motor_short_until = cc.frame + 200
  while cc.frame < cc._motor_short_until - 2:
    truck.run(0.5, [20.] * 2)
    assert not cc._motor_first
  truck.run(-0.1, [20.] * 200)
  assert not cc._motor_first and cc.brake_request   # not in a slowing
  truck.run(0.5, [20.] * 1100)
  assert cc._motor_first and cc._motor_first_tele["blWhy"] == "" and sum("motorshort3pnw" in m for m in lines) == 1


@pytest.mark.parametrize("share,slope", [(0., 0.), (0., -0.3), (0.3, -0.3), (0.5, -0.3)])
def test_a_weak_motor_does_not_make_the_brake_lights_flash(make, share, slope):
  """5.5 minutes of slowing 15 s and driving 10 s, aEgo with noise"""
  truck, trips = make(), []
  for _ in range(13):
    truck.run(0.5, [12.] * 1000)
    found, bits, _ = drive(truck, share, 12., slope, seconds=15., noise=0.35)
    trips += found
    assert sum(x != y for x, y in zip(bits, bits[1:], strict=False)) <= 1   # goes on once in a slowing, and stays
  assert len(trips) <= 2


def test_brakes_that_come_and_go_over_a_weak_motor_end_in_a_trip(make):
  """the request goes below -0.5 and back in one slowing, each time too short for a trip alone; the next slowing starts at 0"""
  truck, n = make(), 0
  cc = truck.ci.CC
  truck.run(0.5, [20.] * 40)
  while cc._motor_short_until == 0 and n < 10:
    n += 1
    sent = truck.run(-0.2, [20.] * 120, pitch_of(0.1), a_ego=0.1)
    if cc._motor_short_until == 0:
      assert sent[-1].brake == 0 and truck.run(-0.6, [20.] * 40, a_ego=-0.6)[-1].brake == 1
  assert 2 <= n <= 4 and cc.brake_request
  truck = make()
  for _ in range(10):
    truck.run(-0.2, [20.] * 120, a_ego=0.1)
    truck.run(0.2, [20.] * 40)
  assert truck.ci.CC._motor_short_until == 0


def test_the_planner_covers_a_motor_at_half_power(make):
  """too little for a trip on a flat road: the truck goes too fast, the request goes below -0.5 and the brakes come"""
  for share in (0., 0.5):
    truck = make()
    truck.run(0.5, [12.] * 40)
    _, bits, missing = drive(truck, share, 12., react=0.5, seconds=12.)
    assert missing < 0.6


@pytest.mark.parametrize("up,bit", [(0.45, 1), (0.8, 0)])
def test_the_bit_at_a_trip_uphill(make, up, bit):
  """our slope is between the stock limits: the bit comes at the trip and stays. Steeper the stock rule wants no bit: no flash"""
  truck = make()
  sent = truck.run(-0.3, [20.] * 1000, pitch_of(up), a_ego=0.2)
  assert truck.ci.CC._motor_short_until > 0 and sent[-1].brake == bit
  assert sum(a.brake != b.brake for a, b in zip(sent, sent[1:], strict=False)) == bit


def test_the_slow_change_from_driving_to_slowing_is_no_trip(make):
  """the truck takes its drive torque away at about 1 m/s^3"""
  truck, a = make(), 1.2
  truck.run(1.2, [20.] * 100)
  while a > -0.3:
    truck.run(-0.3, [20.] * 2, a_ego=a)
    a -= 0.02
  truck.run(-0.3, [20.] * 1000)
  assert truck.ci.CC._motor_short_until == 0


def test_no_trip_when_the_motor_is_not_asked_alone(make):
  """brakes on, request above 0, walking speed, openpilot off, opt-out"""
  for on, request, v, a in ((True, -0.8, 20., 0.5), (True, 0.1, 20., 1.5), (True, -0.02, 1.5, 0.5), (False, -0.3, 20., 0.5)):
    truck = make(on)
    truck.run(request, [v] * 1500, a_ego=a)
    assert truck.ci.CC._motor_short_until == 0, (request, v)
  truck = make()
  truck.run(-0.1, [1.5] * 1500, pitch_of(1.5), a_ego=0.5)   # walking speed uphill, no bit
  assert truck.ci.CC._motor_short_until == 0 and not truck.ci.CC.brake_request
  truck = make()
  off = structs.CarControl(orientationNED=[0., 0., 0.]).as_reader()
  for _ in range(1500):
    truck.ci.apply(off, 0)
  assert truck.ci.CC._motor_short_until == 0


def test_an_unknown_acceleration_is_too_weak_and_does_not_stay(make):
  truck = make()
  cc = truck.ci.CC
  assert not cc._motor_too_weak(False, False, 0.5, NAN) and not cc._motor_too_weak(True, True, -0.3, -0.3)
  assert cc._motor_too_weak(True, True, -0.3, NAN)
  assert not cc._motor_too_weak(False, False, 0.5, 0.5) and not cc._motor_too_weak(True, True, -0.3, 0.4)


# --- toggle and telemetry

def read_real_param(monkeypatch, tmp_path, cc):
  """the real Params class in its own folder"""
  from openpilot.common.params import Params
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  del cc._read_motor_first
  return Params(), lines_of(monkeypatch)


def lines_of(monkeypatch):
  lines = []
  monkeypatch.setattr(cc_mod.carlog, "exception", lambda m, *a: lines.append(m))
  return lines


def test_toggle_read(monkeypatch, make, tmp_path):
  """opt-out: a file with 0 runs the rule, everything else is the stock rule"""
  truck = make(on=False)
  cc = truck.ci.CC
  params, lines = read_real_param(monkeypatch, tmp_path, cc)
  path = params.get_param_path(cc_mod.MOTOR_FIRST_KEY)
  for disabled in (False, True, False):   # within 1 s, no restart
    params.put_bool(cc_mod.MOTOR_FIRST_KEY, disabled, block=True)
    truck.run(0.5, [20.] * 102)
    assert cc._motor_first_wanted is cc._motor_first is not disabled and not lines
  monkeypatch.setitem(sys.modules, "openpilot.common.params", None)   # Params() is made only once
  for bad in (None, b"", b"x", b"1\n", b"0\n", b"00", b"False"):
    if bad is None:
      params.remove(cc_mod.MOTOR_FIRST_KEY)
    else:
      with open(path, "wb") as f:
        f.write(bad)
    lines.clear()
    cc._motor_first_err_frame = -cc_mod.MOTOR_FIRST_LOG_FRAMES
    truck.run(0.5, [20.] * 300)
    assert not cc._motor_first and len(lines) == 1 and "the stock brake rule applies" in lines[0]
    assert cc._motor_first_tele["blWhy"] == "toggle unreadable"
    params.put_bool(cc_mod.MOTOR_FIRST_KEY, True, block=True)   # directly from the error
    truck.run(0.5, [20.] * 102)
    assert not cc._motor_first and cc._motor_first_tele["blWhy"] == ""   # an opt-out has no reason, also after an error
    params.put_bool(cc_mod.MOTOR_FIRST_KEY, False, block=True)
    truck.run(0.5, [20.] * 102)
    assert cc._motor_first and cc._motor_first_tele["blWhy"] == ""   # readable again


def test_opt_out_is_the_stock_rule_from_the_first_frame(monkeypatch, make, tmp_path):
  """card starts again in a light slowing"""
  truck, stock = Truck(monkeypatch, True), make(on=False)   # Truck: as the constructor leaves it
  cc = truck.ci.CC
  truck.ci.CS.regen_cap, truck.ci.CS.batt_limit = FULL, ""
  params, lines = read_real_param(monkeypatch, tmp_path, cc)
  params.put_bool(cc_mod.MOTOR_FIRST_KEY, True, block=True)
  for request in (-0.3, 0.5, -0.3):   # without slowing in between: there a wrong switch comes
    for _ in range(150):
      assert truck.run(request, [20.]) == stock.run(request, [20.]) and not cc._motor_first and not cc._motor_first_wanted
    assert cc.brake_request is (request < 0.)
  assert not lines


def test_an_openpilot_without_the_toggle_runs_the_stock_rule(monkeypatch, make, tmp_path):
  """after a rollback of openpilot alone the file can still be there"""
  truck = make(on=False)
  params, lines = read_real_param(monkeypatch, tmp_path, truck.ci.CC)
  monkeypatch.setattr(cc_mod, "MOTOR_FIRST_KEY", "NotRegisteredBrakeLamp")
  with open(params.get_param_path("NotRegisteredBrakeLamp"), "wb") as f:
    f.write(b"0")
  truck.run(0.5, [20.] * 102)
  assert not truck.ci.CC._motor_first_wanted and not truck.ci.CC._motor_first and len(lines) == 1


@pytest.mark.parametrize("before,request_accel,slope,bit,end", [(-0.6, -0.35, 1., 1, 0.1), (0.5, -0.3, 0., 0, -1.)])
def test_a_read_error_in_a_braking_waits_until_both_rules_want_the_same_bit(monkeypatch, make, before, request_accel, slope, bit, end):
  """uphill the new rule holds the bit and the stock rule would drop it; in light slowing on a flat road it is the other way round"""
  truck, pitch = make(on=True), pitch_of(slope)
  cc = truck.ci.CC
  truck.run(before, [20.] * 60, pitch)
  assert truck.run(request_accel, [20.] * 60, pitch)[-1].brake == bit
  assert make_stock_bit(bool(bit), cc.accel + slope) != bool(bit)   # else this test shows nothing
  lines = lines_of(monkeypatch)
  del cc._read_motor_first
  cc._motor_first_path = "/nonexistent"
  assert all(m.brake == bit for m in truck.run(request_accel, [20.] * 200, pitch)) and cc._motor_first and lines
  assert truck.run(end, [20.] * 40, pitch)[-1].brake == (end == -1.) and not cc._motor_first


def test_telemetry(make):
  truck = make()
  put = []
  truck.ci.CC._latstat_params = SimpleNamespace(put=lambda k, v: put.append((k, v)))
  truck.run(-1., [20.] * 60)
  assert put[-1][0] == "FordLatStatus"
  assert {k: v for k, v in put[-1][1].items() if k[:2] == "bl"} == {"blOn": True, "blBit": True, "blCap": -3076, "blT": -0.43, "blWant": True, "blWhy": ""}
  cc = truck.ci.CC
  truck.ci.CS.batt_limit = HIGH
  for wanted, err, want, why in ((True, "", False, HIGH), (False, "", False, ""), (False, "toggle unreadable", False, "toggle unreadable")):
    cc._motor_first_wanted, cc._motor_first_read_err = wanted, err
    truck.run(0.5, [20.] * 2)
    assert (cc._motor_first_tele["blWant"], cc._motor_first_tele["blWhy"]) == (want, why)
  truck.ci.CS.batt_limit, truck.ci.CS.regen_cap_why, cc._motor_first_read_err = "", "ABS or ESC active", ""
  for wanted in (True, False):
    cc._motor_first_wanted = wanted
    truck.run(0.5, [20.] * 2)
    assert cc._motor_first_tele["blWhy"] == ("ABS or ESC active" if wanted else "")
