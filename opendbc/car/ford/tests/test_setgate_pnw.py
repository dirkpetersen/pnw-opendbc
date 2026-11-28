"""setgate2pnw: openpilot's AUTOMATIC cruise-button presses stand down while the driver holds a set/resume button.

Why: openpilot's 0x083 frames carry the panda-gated set/resume bits as 0 (fordcan.create_button_msg), so a frame
sent while the driver holds one of those buttons makes the car see that bit go 1, 0, 1, ... Cancel is never held back.

Part 1 drives the two executors (_icbm_buttons, _resume_button) on stub controllers: a held button must neither
send nor consume a press -- the offer / cap survives and presses after the release; a hold that starts mid-press
aborts it. Part 2 runs the real Lightning CarController (needs cereal: run from the pnw-pilot venv).
"""
import importlib.util
import json
import time
from types import SimpleNamespace

import pytest

from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.ford.carcontroller import DRIVER_CC_BUTTONS, CarController
from opendbc.car.ford.icbm_pnw import (GAP_FRAMES, RESUME_DIR, SET_DIR, IcbmCommand, PressGovernor, RestoreGuard,
                                       ResumePress)

HAVE_CEREAL = importlib.util.find_spec("cereal") is not None and importlib.util.find_spec("openpilot") is not None
MPH = 0.44704


@pytest.fixture
def warns(monkeypatch):
  out = []
  monkeypatch.setattr(carlog, "warning", lambda m, *a, **k: out.append(m % a if a else m))
  return out


def _with_note(stub):
  stub._cc_held_block = 0
  stub._note_cc_held = lambda what: CarController._note_cc_held(stub, what)
  return stub


# ---- part 1a: ICBM / speed-adjust taps --------------------------------------------------------------------------------
def _icbm_stub():
  return _with_note(SimpleNamespace(frame=1, _icbm_params=None, _last_dec_ts=None, _sa_cmd=None,
                                    _icbm_guard=RestoreGuard(), _icbm_governor=PressGovernor(),
                                    _icbm_cmd=IcbmCommand(target_ms=25 * MPH, ceiling_ms=40 * MPH, ts=time.time(), dir="dec")))


def _icbm(stub, held):
  out = structs.CarState()
  out.cruiseState.enabled = True
  out.cruiseState.speed = 30 * MPH
  btn = CarController._icbm_buttons(stub, SimpleNamespace(out=out), held)
  stub.frame += 1
  if stub.frame % 25 == 0:  # skip the 4 Hz mem-param read: the command is injected
    stub.frame += 1
  return btn


def test_icbm_holds_the_tap_while_the_driver_holds_a_button_then_presses(warns):
  stub = _icbm_stub()
  assert [_icbm(stub, True) for _ in range(30)] == [None] * 30, "no tap while the driver holds a button"
  assert len(warns) == 1 and "ICBM" in warns[0] and "held back" in warns[0], warns
  assert _icbm(stub, False) == "dec", "the cap still presses after the release (nothing consumed)"


def test_icbm_hold_mid_press_aborts_then_retries():
  stub = _icbm_stub()
  assert _icbm(stub, False) == "dec"
  assert _icbm(stub, True) is None, "a hold that starts mid-press aborts the tap at once"
  btns = [_icbm(stub, False) for _ in range(GAP_FRAMES + 2)]
  assert "dec" in btns, "and the cap retries after the release"


# ---- part 1b: madsresume RESUME / gasset SET- --------------------------------------------------------------------------
def _resume_stub(mode):
  payload = json.dumps({"dir": mode, "ts": time.monotonic(), "eid": 77.0, "set": 20.0})
  return _with_note(SimpleNamespace(frame=0, _resume_cmd=None, _resume_get_fail=0, _resume_lat_block=0,
                                    _resume_press=ResumePress(), _icbm_params=SimpleNamespace(get=lambda k: payload)))


def _resume(stub, held):
  out = structs.CarState()
  out.cruiseState.enabled = False
  out.cruiseState.available = True
  ok = CarController._resume_button(stub, SimpleNamespace(out=out), True, held)
  stub.frame += 1
  return ok


@pytest.mark.parametrize("mode", [RESUME_DIR, SET_DIR])
def test_held_button_keeps_the_offer_for_after_the_release(mode, warns):
  stub = _resume_stub(mode)
  assert not any(_resume(stub, True) for _ in range(20)), "no press while the driver holds a button"
  assert stub._resume_press.used_eid is None, "a held-back press must NOT burn the eid"
  assert any("RESUME/SET" in w for w in warns), warns
  assert _resume(stub, False), "the offer presses once the button is released"
  assert stub._resume_press.used_eid == 77.0


@pytest.mark.parametrize("mode", [RESUME_DIR, SET_DIR])
def test_hold_mid_press_abandons_the_offer(mode):
  """Like a pedal touch mid-press: the driver took over the cruise buttons, so the offer is abandoned, not re-sent."""
  stub = _resume_stub(mode)
  assert _resume(stub, False)
  assert not _resume(stub, True)
  assert not any(_resume(stub, False) for _ in range(20)), "a spent offer never presses again"


# ---- part 2: the real CarController -----------------------------------------------------------------------------------
class FakeParams:
  def __init__(self, *a, **k):
    pass

  def get_bool(self, k):
    return False

  def get(self, k, *a, **kw):
    return None


def _rig(monkeypatch):
  if not HAVE_CEREAL:
    pytest.skip("cereal/openpilot not importable -- run from the pnw-pilot venv")
  import openpilot.common.params as params_mod
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.ford.values import CAR as FORD
  monkeypatch.setattr(params_mod, "Params", FakeParams)
  CarInterface = interfaces[FORD.FORD_F_150_LIGHTNING_MK1]
  cp = CarInterface.get_params(FORD.FORD_F_150_LIGHTNING_MK1, {b: {} for b in range(7)}, [], alpha_long=False,
                               is_release=False, docs=False)
  ci = CarInterface(cp.as_reader())
  ci.update([])
  ci.CS.out.canValid = True
  return ci


def _frames_0x083(ci, cc, n, held):
  stock = dict(ci.CS.buttons_stock_values)
  for s in DRIVER_CC_BUTTONS:
    stock[s] = 1 if held else 0
  ci.CS.buttons_stock_values = stock
  sent = []
  for i in range(n):
    _, sends = ci.apply(cc.as_reader(), i * int(DT_CTRL * 1e9))
    sent += [bytes(s[1]) for s in sends if s[0] == 0x083]
  return sent


def test_cancel_is_always_sent_while_the_driver_holds_every_button(monkeypatch):
  ci = _rig(monkeypatch)
  cc = structs.CarControl()
  cc.cruiseControl.cancel = True
  sent = _frames_0x083(ci, cc, 10, held=True)
  assert len(sent) == 20 and all(d[1] & 1 for d in sent), "cancel on both buses every frame, held button or not"


def test_openpilot_resume_waits_for_the_release(monkeypatch, warns):
  ci = _rig(monkeypatch)
  cc = structs.CarControl()
  cc.cruiseControl.resume = True
  assert not [d for d in _frames_0x083(ci, cc, 20, held=True) if (d[3] >> 1) & 1], "no RESUME while held"
  assert any("openpilot RESUME" in w for w in warns), warns
  assert [d for d in _frames_0x083(ci, cc, 20, held=False) if (d[3] >> 1) & 1], "RESUME goes out after the release"


@pytest.mark.parametrize("button", ["CcAslButtnSetPress", "CcAslButtnSetIncPress", "CcAslButtnSetDecPress",
                                    "CcAslButtnResIncPress", "CcAslButtnResDecPress", "CcAslButtnCnclResPress",
                                    "CcAsllButtnResPress"])
def test_each_button_alone_holds_back_openpilot_resume(monkeypatch, button):
  """Written out, not DRIVER_CC_BUTTONS: dropping a button from that tuple must fail here."""
  ci = _rig(monkeypatch)
  stock = {s: 0 for s in ci.CS.buttons_stock_values}
  stock[button] = 1
  ci.CS.buttons_stock_values = stock
  cc = structs.CarControl()
  cc.cruiseControl.resume = True
  sends = []
  for i in range(20):
    _, s = ci.apply(cc.as_reader(), i * int(DT_CTRL * 1e9))
    sends += [bytes(m[1]) for m in s if m[0] == 0x083 and (m[1][3] >> 1) & 1]
  assert sends == [], button
