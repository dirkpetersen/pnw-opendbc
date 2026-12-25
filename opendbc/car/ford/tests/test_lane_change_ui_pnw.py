"""lanechgui2pnw: the cluster lane-change display (0x4D6), lane_change_ui_pnw.py. The panda side is pinned in
opendbc/safety/tests/test_ford.py (TestFordCANFDStockLaneChangeSafety)."""
import importlib.util
from types import SimpleNamespace as NS
from unittest import mock

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import DT_CTRL, Bus, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford import interface
from opendbc.car.ford import lane_change_ui_pnw as U
from opendbc.car.ford.values import CAR, CarControllerParams, FordSafetyFlags

DBC = "ford_lincoln_base_pt"
ADDR = 0x4D6
CAN = NS(main=0, camera=2)
LIGHTNING_FRAME = '0000a60000400800'  # every camera frame (13,380) in 230 segments of the owner's 2025 Lightning
# BluePilot's: a stock BlueCruise F-150 through its lane changes, and a Mach-E
OTHER_FRAMES = ['0000a60400401008', '0003a60400401008', '0000a60800401010', '0000a6070040100e', '0000a6060040100c',
                '0000a60000401000', '0000a6050040100a', '0000a60000400000']
LC_OFF, LC_PRE, LC_STARTING, LC_FINISHING = 0, 1, 2, 3
NONE, LEFT, RIGHT = 0, 1, 2
HAVE_CEREAL = importlib.util.find_spec("cereal") is not None


def parse(h):
  cp = CANParser(DBC, [("LaneChange_Disp", float('nan'))], 2)
  cp.update([(1, [(ADDR, bytes.fromhex(h), 2)])])
  return dict(cp.vl["LaneChange_Disp"])


STOCK = parse(LIGHTNING_FRAME)


def step(ui, frame=0, lat=True, state=LC_OFF, direction=NONE, v_ego=30.0, stock=STOCK, model=True):
  m = NS(meta=NS(laneChangeState=NS(raw=state), laneChangeDirection=NS(raw=direction))) if model else None
  return ui.update(lat, m, NS(out=NS(vEgo=v_ego), lane_change_disp_stock=stock), CANPacker(DBC), CAN, frame)


@pytest.mark.parametrize("h", [LIGHTNING_FRAME, *OTHER_FRAMES])
@pytest.mark.parametrize("kw", [{"lat": False}, {"model": False}])
def test_camera_frame_is_relayed_bit_for_bit(h, kw):
  addr, dat, bus = step(U.LaneChangeUi(), stock=parse(h), state=LC_PRE, direction=LEFT, **kw)[0]
  assert (addr, dat.hex(), bus) == (ADDR, h, 0)


@pytest.mark.parametrize("state, direction, b3, b7", [
  (LC_OFF, NONE, 4, 8), (LC_PRE, LEFT, 5, 0xA), (LC_PRE, RIGHT, 6, 0xC), (LC_STARTING, LEFT, 7, 0xE),
  (LC_FINISHING, LEFT, 7, 0xE), (LC_STARTING, RIGHT, 8, 0x10), (LC_FINISHING, RIGHT, 8, 0x10)])
def test_openpilots_lane_change_in_the_stock_bytes(state, direction, b3, b7):
  dat = step(U.LaneChangeUi(), state=state, direction=direction)[0][1]
  assert (dat[3], dat[7]) == (b3, b7)
  assert dat[:3] + dat[4:7] == bytes.fromhex('0000a6004008')  # the rest is the camera's


def test_ready_only_at_lane_change_speed():
  assert step(U.LaneChangeUi(), v_ego=U.LANE_CHANGE_SPEED_MIN - 0.01)[0][1][3] == U.OFF
  assert step(U.LaneChangeUi(), v_ego=U.LANE_CHANGE_SPEED_MIN)[0][1][3] == U.READY


def test_blank_after_a_change_then_ready():
  ui = U.LaneChangeUi()
  seq = [(LC_PRE, RIGHT)] * 2 + [(LC_STARTING, RIGHT)] * 2 + [(LC_FINISHING, RIGHT)] * 2 + [(LC_OFF, NONE)] * (U.CLEAR_FRAMES + 2)
  assert [ui.display(s, d, 30.0) for s, d in seq] == [6] * 2 + [8] * 4 + [0] * U.CLEAR_FRAMES + [4] * 2


def test_one_hz_and_on_change():
  ui = U.LaneChangeUi()
  assert step(ui, frame=0) and not step(ui, frame=1)
  assert step(ui, frame=2, state=LC_PRE, direction=LEFT)[0][1][3] == 5
  assert not step(ui, frame=3, state=LC_PRE, direction=LEFT)
  assert step(ui, frame=4, lat=False)[0][1].hex() == LIGHTNING_FRAME  # disengage: the camera's frame at once
  assert step(ui, frame=CarControllerParams.LKAS_UI_STEP, lat=False)


def test_no_camera_frame_sends_nothing_and_says_so():
  ui = U.LaneChangeUi()
  with mock.patch.object(U.carlog, "error") as err:
    for f in range(3 * U.NO_STOCK_FRAMES):
      assert step(ui, frame=f, stock=None) == []
      assert err.call_count == (1 if f >= U.NO_STOCK_FRAMES - 1 else 0)


# ------------------------------------------------ through the real interface

def make_interface(platform=CAR.FORD_F_150_LIGHTNING_MK1, on=True, alpha_long=False):
  with mock.patch.object(interface, "lane_change_display_enabled", return_value=on):
    CP = interfaces[platform].get_params(platform, gen_empty_fingerprint(), [], alpha_long, False, False)
  return interfaces[platform](CP)


@pytest.mark.parametrize("platform, on, bit", [(CAR.FORD_F_150_LIGHTNING_MK1, True, True), (CAR.FORD_F_150_LIGHTNING_MK1, False, False),
                                               (CAR.FORD_ESCAPE_MK4, True, False)])
def test_bit_on_can_fd_only_and_nothing_sent_without_it(platform, on, bit):
  ci = make_interface(platform, on)
  assert bool(ci.CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.LANE_CHANGE_UI) == bit
  assert (ci.CC._lane_change_ui is not None) == bit


def test_unreadable_toggle_keeps_the_stock_display():
  import builtins
  real = builtins.__import__

  def fail(name, *a, **k):
    if name.startswith("openpilot"):
      raise ImportError(name)
    return real(name, *a, **k)
  with mock.patch.object(builtins, "__import__", fail), mock.patch.object(interface.carlog, "exception") as exc:
    assert interface.lane_change_display_enabled() is False
  assert exc.call_count == 1


def test_stale_camera_frame_is_dropped():
  ci = make_interface()
  ci.update([(0, [])])
  assert ci.CS.lane_change_disp_stock is None
  ci.update([(10_000_000, [(ADDR, bytes.fromhex(LIGHTNING_FRAME), 2)])])
  assert ci.CS.lane_change_disp_stock == STOCK
  ci.update([(3_400_000_000, [])])
  assert ci.CS.lane_change_disp_stock == STOCK
  ci.update([(3_600_000_000, [])])
  assert ci.CS.lane_change_disp_stock is None


@pytest.mark.skipif(not HAVE_CEREAL, reason="cereal not on PYTHONPATH: run from the pnw-pilot venv")
@pytest.mark.parametrize("on", [True, False])
@pytest.mark.parametrize("alpha_long", [True, False])
@pytest.mark.parametrize("ext", ["_latext_angle", "_latext"])  # angle steering (the default) and the 4-signal path
def test_card_sends_the_models_lane_change(on, alpha_long, ext):
  """The real CarController, a real modelV2 message (capnp enums), and the real panda safety code."""
  import cereal.messaging as messaging
  from opendbc.car.structs import CarParams
  from opendbc.safety.tests.libsafety import libsafety_py
  ci = make_interface(on=on, alpha_long=alpha_long)
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(CarParams.SafetyModel.ford, ci.CP.safetyConfigs[-1].safetyParam) == 0
  safety.init_tests()
  ci.update([(10_000_000, [(ADDR, bytes.fromhex(LIGHTNING_FRAME), 2)])])
  ci.CS.out.vEgo = 30.0
  msg = messaging.new_message('modelV2')
  msg.modelV2.meta.laneChangeState = 'laneChangeStarting'
  msg.modelV2.meta.laneChangeDirection = 'right'
  ci.CC._latext_angle = ci.CC._latext = None
  setattr(ci.CC, ext, NS(model=msg.as_reader().modelV2, update_sm=lambda: None, ss=None))  # no lateral step on frame 1
  ci.CC._longext = None
  ci.CC.frame = 1
  cc = structs.CarControl()
  cc.enabled = cc.latActive = True
  _, sends = ci.apply(cc.as_reader(), int(DT_CTRL * 1e9))
  frames = [m for m in sends if m[0] == ADDR]
  assert [(m[1][3], m[2]) for m in frames] == ([(8, 0)] if on else [])
  for m in frames:
    assert safety.safety_tx_hook(libsafety_py.make_CANPacket(m[0], m[2], m[1]))
  # one sender: the camera's copy is blocked exactly when openpilot sends its own
  assert (safety.safety_fwd_hook(2, ADDR) == -1) == on


def test_a_failure_is_logged_and_never_leaves_apply():
  from opendbc.car.ford import carcontroller
  ci = make_interface()
  ci.update([(10_000_000, [(ADDR, bytes.fromhex(LIGHTNING_FRAME), 2)])])
  ci.CC._lane_change_ui.update = mock.Mock(side_effect=RuntimeError("injected"))
  cc = structs.CarControl().as_reader()
  with mock.patch.object(carcontroller.carlog, "exception") as exc:
    for i in range(3):
      _, sends = ci.apply(cc, i * int(DT_CTRL * 1e9))
      assert not [m for m in sends if m[0] == ADDR]
  assert ci.CC._lane_change_ui is None and exc.call_count == 1


def test_never_checked_alive():
  ci = make_interface()
  state = next(s for s in ci.can_parsers[Bus.cam].message_states.values() if s.name == "LaneChange_Disp")
  assert state.ignore_alive  # a camera without it must not make the car undriveable
