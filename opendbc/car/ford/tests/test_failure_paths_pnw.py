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
from opendbc.car.ford.fordlat_pnw import apply_ford_curvature_limits
from opendbc.car.ford.tests.test_engaged_smoke_pnw import FORD, _make_interface, _set_speed
from opendbc.car.ford.values import FordFlags, FordSafetyFlags
from opendbc.car.ford.values_pnw import BP_ANGLE_LIMITS, FORD_SAFETY_ANGLE_LIMITS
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


def _cc(curvature=0.002, accel=-1., enabled=True, lat=True):
  cc = structs.CarControl()
  cc.enabled = cc.longActive = enabled
  cc.latActive = lat
  cc.actuators.curvature = curvature
  cc.actuators.accel = accel
  cc.orientationNED = [0., 0., 0.]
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


@pytest.mark.parametrize("limits", [FORD_SAFETY_ANGLE_LIMITS, BP_ANGLE_LIMITS])
@pytest.mark.parametrize("bad", [NAN, INF, -INF])
def test_nonfinite_curvature_request_ramps_to_zero(logged, limits, bad):
  CP = structs.CarParams(carFingerprint=LIGHTNING, flags=int(FordFlags.CANFD))
  assert apply_ford_curvature_limits(bad, 0.005, 0.005, 20., True, CP, limits) == \
         apply_ford_curvature_limits(0., 0.005, 0.005, 20., True, CP, limits) > 0.
  assert "not finite" in logged[0]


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
  sent = _run(ci, _cc())
  assert ci.CC.brake_request and not ci.CC._motor_first_capable, "the stock rule brakes at -1 m/s^2"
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


@pytest.mark.parametrize("enabled", [True, False], ids=["full engagement", "steering only"])
def test_the_panda_accepts_a_human_turn_on_the_4_signal_path(enabled):
  """The driver turns the truck at 15 m/s with openpilot engaged, then lets go: no blocked frame, and openpilot steers again"""
  ci = _truck()
  assert isinstance(ci.CC._latext, lateral_curv_pnw.LateralCurvExt)
  safety, packer = libsafety_py.libsafety, CANPackerSafety("ford_lincoln_base_pt")
  safety.safety_alternative_experience(ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
  safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, int(FordSafetyFlags.CANFD | FordSafetyFlags.LONG_CONTROL))
  safety.init_tests()
  safety.set_controls_allowed(enabled)
  safety.set_controls_allowed_lateral(True)
  parser = CANParser("ford_lincoln_base_pt", [("LateralMotionControl2", 0)], 0)
  modes, measured, v_can = [], 0., 54.
  for frame in range(1200):
    turning = 200 <= frame < 500
    measured += max(-1e-4, min(1e-4, (0.012 if turning else 0.) - measured))
    ci.CS.out.steeringPressed, ci.CS.out.steeringAngleDeg = turning, measured * 9000
    ci.CS.out.yawRate = -measured * v_can / 3.6
    safety.set_timer(frame * 10_000)
    for msg, values in (("BrakeSysFeatures", {"Veh_V_ActlBrk": v_can, "VehVActlBrk_D_Qf": 3}),
                        ("EngVehicleSpThrottle2", {"Veh_V_ActlEng": v_can, "VehVActlEng_D_Qf": 3}),
                        ("Yaw_Data_FD1", {"VehYaw_W_Actl": -measured * v_can / 3.6, "VehYawWActl_D_Qf": 3})):
      safety.safety_rx_hook(packer.make_can_msg_safety(msg, 0, values))
    for addr, dat, bus in ci.apply(_cc(enabled=enabled), frame * 10_000_000)[1]:
      if addr == 0x3d6:
        assert safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (frame, dat.hex(), measured)
        parser.update([(frame * 10_000_000 + 1, [(addr, dat, bus)])])
        modes.append(parser.vl["LateralMotionControl2"]["LatCtl_D2_Rq"])
  assert len(modes) == 240 and 15 < modes.count(0) < 70 and modes[-1] == 1
  assert abs(ci.CC.apply_curvature_last) > 0.001, "openpilot steers again"
