"""port0113 review: bad numbers and exceptions in our Ford code never reach the CAN packer (card dies on it), never become a steering
command, and are logged. Needs openpilot on PYTHONPATH."""
import importlib.util
import json
import math
from types import SimpleNamespace

import pytest

from opendbc.can import CANParser
from opendbc.car import DT_CTRL, structs
from opendbc.car.ford import carcontroller as cc_mod
from opendbc.car.ford import fordcan_pnw, lateral_curv_pnw
from opendbc.car.ford.tests.test_engaged_smoke_pnw import FORD, _make_interface, _set_speed
from opendbc.car.ford.values import FordSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

pytestmark = pytest.mark.skipif(importlib.util.find_spec("openpilot") is None, reason="openpilot not on PYTHONPATH")
NAN, INF = float("nan"), float("inf")
LIGHTNING = FORD.FORD_F_150_LIGHTNING_MK1


@pytest.fixture
def logged(monkeypatch):
  lines = []
  for level in ("error", "exception"):
    monkeypatch.setattr(cc_mod.carlog, level, lambda msg, *_: lines.append(str(msg)))
  return lines


def _cc(curvature=0.002, accel=-1., enabled=True, lat=True, pitch=0.):
  cc = structs.CarControl()
  cc.enabled = cc.longActive = enabled
  cc.latActive = lat
  cc.actuators.curvature = curvature
  cc.actuators.accel = accel
  cc.orientationNED = [0., pitch, 0.]
  return cc.as_reader()


def _truck(v=15.):
  ci = _make_interface(LIGHTNING, alpha_long=True)
  ci.update([])
  _set_speed(ci, v)
  return ci


def _run(ci, cc, frames=60):
  sent = []
  for _ in range(frames):
    sent += ci.apply(cc, int(ci.CC.frame * DT_CTRL * 1e9))[1]
  return sent


def _with_angle_mode(ci):
  from opendbc.car.ford.lateral_angle_pnw import LateralAngleExt
  ci.CC._latext, ci.CC._latext_angle = None, LateralAngleExt(ci.CP)
  return ci


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
def test_4_signal_path_gives_way_on_a_bad_curvature(logged, bad):
  ci = _truck()
  sent = _run(ci, _cc()) + _run(ci, _cc(curvature=bad), 300)
  assert ci.CC._latext is None and ci.CC.apply_curvature_last == 0.
  assert sum(m[0] == 0x3d6 for m in sent) == 360 // 5 - 1, "one frame is lost at the change"
  assert sum("LateralCurvExt" in line for line in logged) == sum("curvature is not finite" in line for line in logged) == 1, logged


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
@pytest.mark.parametrize("car", [LIGHTNING, FORD.FORD_BRONCO_SPORT_MK1])
def test_stock_path_steers_again_after_a_bad_curvature(logged, monkeypatch, car, bad):
  """anti_overshoot (Bronco) kept the NaN of one frame for the rest of the drive"""
  ci = _make_interface(car, alpha_long=True)
  ci.update([])
  _set_speed(ci, 15.)
  ci.CC._latext = ci.CC._latext_angle = None
  _run(ci, _cc(), 10)
  _run(ci, _cc(curvature=bad), 300)
  assert ci.CC.apply_curvature_last == pytest.approx(0., abs=3e-4)
  assert sum("curvature is not finite" in line for line in logged) == 1, logged
  _run(ci, _cc(), 300)
  assert ci.CC.apply_curvature_last > 0.0015


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
def test_bad_accel_is_no_accel(logged, bad):
  ci = _truck()
  _run(ci, _cc())
  assert ci.CC.accel < -0.5
  sent = _run(ci, _cc(accel=bad), 300)
  assert ci.CC.accel == ci.CC.gas == 0. and any(m[0] == 0x186 for m in sent)
  assert sum("accel is not finite" in line for line in logged) == 1, logged


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
@pytest.mark.parametrize("pitch", [-0.01, 0., 0.015])
@pytest.mark.parametrize("braking,pending", [(False, False), (True, False), (True, True)])
def test_bad_accel_is_no_accel_with_smoother_brake_lights(logged, braking, pending, pitch, bad):
  """Neon 5: the rule read the raw request. -inf set the brake bits and took the gas off, NaN kept the bits on up a slope,
  +inf up a slope let a pending switch of the toggle through in the braking"""
  def run(accel):
    ci = _truck()
    ci.CC._motor_first_capable, ci.CC._read_motor_first = True, lambda: None
    ci.CC._motor_first_wanted, ci.CC._motor_first_read_err, ci.CC._motor_first = True, "", True
    ci.CS.regen_cap, ci.CS.regen_cap_why, ci.CS.batt_limit = -2000., "", ""
    _run(ci, _cc(accel=-1.5 if braking else 0.), 100)
    assert ci.CC.brake_request is braking and ci.CC._motor_first
    ci.CC._motor_first = not pending
    sent = [m for m in _run(ci, _cc(accel=accel, pitch=pitch), 100) if m[0] == 0x186]
    return sent, ci.CC.brake_request, ci.CC._motor_first, ci.CC._motor_first_gas_off, ci.CC.gas
  assert run(bad) == run(0.)
  assert sum("accel is not finite" in line for line in logged) == 1, logged


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
def test_angle_mode_never_turns_a_bad_number_into_full_lock(logged, bad):
  ci = _with_angle_mode(_truck())
  _run(ci, _cc())
  assert ci.CC._latext_angle is not None and ci.CC._angle_mode_engaged
  sent = _run(ci, _cc(curvature=bad))
  assert ci.CC._latext_angle is None and not ci.CC._angle_mode_engaged
  assert any("not finite" in line or "stock" in line for line in logged)
  parser = CANParser("ford_lincoln_base_pt", [("LateralMotionControl2", 0)], 0)
  parser.update([(1, [m for m in sent if m[0] == 0x3d6][-1:])])
  assert parser.vl["LateralMotionControl2"]["LatCtlPath_An_Actl"] == pytest.approx(0.)


def test_4_signal_output_is_finite_or_the_stock_path_takes_over(logged):
  ci = _truck()
  ci.CC._latext.LC_PID_controller.update = lambda *_: NAN
  ci.CC._latext.enable_lane_positioning = True
  _run(ci, _cc())
  assert ci.CC._latext is None and logged
  assert math.isfinite(ci.CC.apply_curvature_last)


def test_4_signal_state_of_one_episode_does_not_steer_the_next(logged):
  ext = _truck().CC._latext
  ext.curvature_rate_deque.extend([0.01, 0.02])
  ext.human_turn_hold_timer_s, ext.reset_steering_last, ext.human_turn = 1., True, True
  ext.post_reset_ramp_active = ext.post_lane_change_active = ext.lane_change_last = True
  CS = SimpleNamespace(out=structs.CarState())
  ext.update(_cc(lat=False), CS, _cc().actuators, 0., None)
  assert not ext.curvature_rate_deque and ext.human_turn_hold_timer_s == 0.
  assert not any((ext.human_turn, ext.reset_steering_last, ext.post_reset_ramp_active, ext.post_lane_change_active, ext.lane_change_last))


@pytest.mark.parametrize("angle_mode", [False, True])
def test_update_sm_failure_falls_back_to_the_stock_path(logged, monkeypatch, angle_mode):
  ci = _with_angle_mode(_truck()) if angle_mode else _truck()
  _run(ci, _cc())
  ext = ci.CC._latext_angle if angle_mode else ci.CC._latext
  monkeypatch.setattr(ext, "update_sm", lambda: 1 / 0)
  sent = _run(ci, _cc())
  assert ci.CC._latext is None and ci.CC._latext_angle is None and not ci.CC._angle_mode_engaged
  assert any(m[0] == 0x3d6 for m in sent) and any("update_sm" in line for line in logged)


def test_other_failures_do_not_end_card(logged, monkeypatch):
  ci = _truck()
  monkeypatch.setattr(ci.CC, "_motor_first_step", lambda *_: 1 / 0)
  monkeypatch.setattr(ci.CC, "_icbm_buttons", lambda *_: 1 / 0)
  monkeypatch.setattr(fordcan_pnw, "compute_dm_msg_values", lambda *_: 1 / 0)
  ci.CC._motor_first_capable = ci.CC._icbm_enabled = True
  ci.CC._motor_first_tele = {"blOn": True}
  sent = _run(ci, _cc())
  assert ci.CC.brake_request and not ci.CC._motor_first_capable, "the stock rule brakes at -1 m/s^2"
  assert ci.CC._motor_first_tele == {}, "the last state of the rule is old, FordLatStatus must not show it"
  assert {0x18a, 0x186, 0x3d6} <= {m[0] for m in sent}
  assert [sum(w in line for line in logged) for w in ("the rule failed", "icbm2pnw", "cluster message")] == [1, 1, 1], logged


@pytest.mark.parametrize("content", ['{"%s": NaN}', '{"%s": Infinity}', '[1]', '7', 'null'])
def test_bad_regen_tuning_gives_the_defaults(logged, monkeypatch, tmp_path, content):
  key = next(iter(cc_mod._REGEN_DEFAULTS))
  path = tmp_path / "regen.json"
  monkeypatch.setattr(cc_mod, "REGEN_CFG_PATH", str(path))
  path.write_text(json.dumps({key: 0.125}))
  assert cc_mod._load_regen_config()[key] == 0.125, "positive control: the file is read"
  path.write_text(content.replace("%s", key))
  assert cc_mod._load_regen_config() == cc_mod._REGEN_DEFAULTS
  assert logged


def test_update_lateral_params_logs_an_unknown_key(logged):
  ext = _truck().CC._latext

  class NoKeys:
    def get(self, key, **_):
      raise KeyError(key)
    get_bool = get
  ext.update_lateral_params(NoKeys())
  assert logged


class _Panda:
  """The commands of a truck through the C code, which gets the same speed and curvature"""
  def __init__(self, enabled, v):
    self.safety, self.packer = libsafety_py.libsafety, CANPackerSafety("ford_lincoln_base_pt")
    self.safety.safety_alternative_experience(ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
    self.safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, int(FordSafetyFlags.CANFD | FordSafetyFlags.LONG_CONTROL))
    self.safety.init_tests()
    self.rx(0., v)
    self.safety.set_controls_allowed(enabled)
    self.safety.set_controls_allowed_lateral(True)
    self.parser = CANParser("ford_lincoln_base_pt", [("LateralMotionControl2", 0)], 0)

  def rx(self, measured, v):
    for msg, values in (("BrakeSysFeatures", {"Veh_V_ActlBrk": v * 3.6, "VehVActlBrk_D_Qf": 3}),
                        ("EngVehicleSpThrottle2", {"Veh_V_ActlEng": v * 3.6, "VehVActlEng_D_Qf": 3}),
                        ("Yaw_Data_FD1", {"VehYaw_W_Actl": -measured * v, "VehYawWActl_D_Qf": 3})):
      self.safety.safety_rx_hook(self.packer.make_can_msg_safety(msg, 0, values))

  def step(self, ci, cc, frame, measured, v):
    """One 100 Hz frame. Returns the signals of the steering frame, None without one"""
    ci.CS.out.yawRate = -measured * v
    self.safety.set_timer(frame * 10_000)
    self.rx(measured, v)
    steer = None
    for addr, dat, bus in ci.apply(cc, frame * 10_000_000)[1]:
      ok = self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      if addr == 0x3d6:
        assert ok, (frame, dat.hex(), measured)
        self.parser.update([(frame * 10_000_000 + 1, [(addr, dat, bus)])])
        steer = dict(self.parser.vl["LateralMotionControl2"])
    return steer


@pytest.mark.parametrize("fault", ["update", "update_sm"])
@pytest.mark.parametrize("v,curvature", [(15., 0.006), (20., 0.005), (15., -0.006)])
@pytest.mark.parametrize("angle_mode", [True, False])
def test_the_panda_accepts_the_change_to_the_stock_path_in_a_curve(logged, monkeypatch, angle_mode, v, curvature, fault):
  """Neon N8: the path angle of the failed path stays in the PSCM and the panda, a jump to 0 while steering would be refused forever"""
  ci = _with_angle_mode(_truck(v)) if angle_mode else _truck(v)
  if not angle_mode:  # a path angle next to the curvature
    ci.CC._latext.LC_PID_controller.update, ci.CC._latext.enable_lane_positioning = (lambda *_: 0.1), True
  panda, steer = _Panda(False, v), []
  for frame in range(800):
    if frame == 400:
      last = steer[-1]
      monkeypatch.setattr(ci.CC._latext_angle if angle_mode else ci.CC._latext, fault, lambda *_: 1 / 0)
    # the truck follows
    msg = panda.step(ci, _cc(curvature, enabled=False), frame, curvature * min(1., frame / 100), v)
    if msg is not None:
      steer.append(msg)
  assert ci.CC._latext is None and ci.CC._latext_angle is None and logged
  assert abs(last["LatCtlPath_An_Actl"]) > (0.05 if angle_mode else 0.) and last["LatCtl_D2_Rq"] == 1
  after = steer[-(400 // 5 - (fault == "update")):]
  assert [m["LatCtl_D2_Rq"] for m in after] == [0] + [1] * (len(after) - 1)
  assert not any(after[0][s] for s in ("LatCtlPath_An_Actl", "LatCtlCurv_No_Actl", "LatCtlPathOffst_L_Actl"))
  assert abs(after[-1]["LatCtlCurv_No_Actl"]) > 0.8 * abs(curvature), "the stock path steers"


@pytest.mark.parametrize("enabled", [True, False], ids=["full engagement", "steering only"])
@pytest.mark.parametrize("curvature", [0.010, -0.010])
def test_the_panda_accepts_a_stop_in_a_curve_on_the_4_signal_path(enabled, curvature):
  """Neon N7: the reset below 0.1 m/s is one jump to 0"""
  ci = _truck(3.)
  panda, steer = _Panda(enabled, 3.), []
  for frame in range(900):
    v = 3. if frame < 300 else max(0.15, 3. - (frame - 300) * 0.02) if frame < 600 else 0.09 if frame < 700 else 3.
    if frame == 700:
      panda.safety.set_controls_allowed(False)  # the speeds of this test jump, that is not the subject
      panda.rx(0., v)
      panda.safety.set_controls_allowed(enabled)
      panda.safety.set_controls_allowed_lateral(True)
    _set_speed(ci, v)
    msg = panda.step(ci, _cc(curvature, enabled=enabled), frame, curvature * min(1., frame / 100), v)
    if msg is not None:
      steer.append(msg)
  modes = [m["LatCtl_D2_Rq"] for m in steer]
  assert modes[120:140] == [0] * 20 and modes[60:120] == [1] * 60 and modes[-20:] == [1] * 20
  assert abs(steer[119]["LatCtlCurv_No_Actl"]) > 0.005 and abs(steer[-1]["LatCtlCurv_No_Actl"]) > 0.005
  assert all(m["LatCtlCurv_No_Actl"] == m["LatCtlPath_An_Actl"] == 0 for m in steer[121:139])


@pytest.mark.parametrize("sign", [-1, 1])
def test_full_lock_in_angle_mode_does_not_wrap_to_the_other_side(sign):
  """000002f4 seg 2, 2026-10-15: tight right turn at 7 m/s. The wire has the negated value and ends at -0.5: +0.501 went out as full lock the other way"""
  ci = _with_angle_mode(_truck(7.))
  panda, steer = _Panda(True, 7.), []
  for frame in range(500):
    msg = panda.step(ci, _cc(sign * (0.0985 if frame < 300 else 0.2)), frame, sign * 0.02, 7.)  # 0.447 rad first, as recorded
    if msg is not None:
      steer.append(msg["LatCtlPath_An_Actl"])
  assert min(-sign * pa for pa in steer) >= 0. and -sign * steer[-1] == pytest.approx(0.5)


@pytest.mark.parametrize("enabled", [True, False], ids=["full engagement", "steering only"])
def test_the_panda_accepts_a_human_turn_on_the_4_signal_path(enabled):
  """The driver turns the truck at 15 m/s with openpilot engaged, then lets go: no blocked frame, and openpilot steers again"""
  ci = _truck()
  assert isinstance(ci.CC._latext, lateral_curv_pnw.LateralCurvExt)
  panda, modes, measured = _Panda(enabled, 15.), [], 0.
  for frame in range(1200):
    turning = 200 <= frame < 500
    measured += max(-1e-4, min(1e-4, (0.012 if turning else 0.) - measured))
    ci.CS.out.steeringPressed, ci.CS.out.steeringAngleDeg = turning, measured * 9000
    msg = panda.step(ci, _cc(enabled=enabled), frame, measured, 15.)
    if msg is not None:
      modes.append(msg["LatCtl_D2_Rq"])
  assert len(modes) == 240 and 15 < modes.count(0) < 70 and modes[-1] == 1
  assert abs(ci.CC.apply_curvature_last) > 0.001, "openpilot steers again"
