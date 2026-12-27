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
HAVE_OPENPILOT = importlib.util.find_spec("openpilot") is not None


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
  with mock.patch.object(U.carlog, "error") as err, mock.patch.object(U.carlog, "warning") as back:
    for f in range(3 * U.NO_STOCK_FRAMES):
      assert step(ui, frame=f, stock=None) == []
      assert err.call_count == (1 if f >= U.NO_STOCK_FRAMES - 1 else 0)
    assert step(ui, frame=1) and back.call_count == 1


def test_a_normal_start_logs_nothing():
  ui = U.LaneChangeUi()
  with mock.patch.object(U.carlog, "error") as err, mock.patch.object(U.carlog, "warning") as back:
    for f in range(110):
      step(ui, frame=f, stock=None)
    step(ui, frame=110)
  assert err.call_count == back.call_count == 0


@pytest.mark.parametrize("state, direction", [(LC_OFF, NONE), (LC_PRE, LEFT), (LC_STARTING, RIGHT)])
def test_camera_gap_clears_the_cluster_once_and_forgets_the_change(state, direction):
  ui = U.LaneChangeUi()
  step(ui, frame=1, state=state, direction=direction)
  with mock.patch.object(U.carlog, "error") as err, mock.patch.object(U.carlog, "warning") as back:
    sent = [step(ui, frame=f, state=state, direction=direction, stock=None) for f in range(2, 300)]
    assert [m[1].hex() for m in sent[0]] == [LIGHTNING_FRAME]  # the camera's payload, state 0
    assert not any(sent[1:]) and err.call_count == 1
    # the change ended in the gap: ready at once, off the 1 Hz tick, no 50 ms blank, no old state
    assert step(ui, frame=301)[0][1][3] == U.READY
    step(ui, frame=302)
    assert err.call_count == 1 and back.call_count == 1


def test_camera_gap_with_nothing_shown_sends_no_frame():
  ui = U.LaneChangeUi()
  step(ui, frame=1, lat=False)
  assert step(ui, frame=2, lat=False, stock=None) == []
  assert step(ui, frame=3, lat=False)  # back: the camera's frame at once, not up to 1 s later


# ------------------------------------------------ through the real interface

OTHER_CANFD = [CAR.FORD_ESCAPE_MK4_5, CAR.FORD_EXPEDITION_MK4, CAR.FORD_F_150_MK14, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_RANGER_MK2]


def make_interface(platform=CAR.FORD_F_150_LIGHTNING_MK1, on=True, alpha_long=False):
  with mock.patch.object(interface, "lane_change_display_enabled", return_value=on):
    CP = interfaces[platform].get_params(platform, gen_empty_fingerprint(), [], alpha_long, False, False)
  return interfaces[platform](CP)


@pytest.mark.parametrize("platform, on, bit", [(CAR.FORD_F_150_LIGHTNING_MK1, True, True), (CAR.FORD_F_150_LIGHTNING_MK1, False, False),
                                               (CAR.FORD_ESCAPE_MK4, True, False),
                                               *[(c, True, False) for c in OTHER_CANFD]])
def test_bit_on_the_lightning_only_and_nothing_sent_without_it(platform, on, bit):
  ci = make_interface(platform, on)
  assert bool(ci.CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.LANE_CHANGE_UI) == bit
  assert (ci.CC._lane_change_ui is not None) == bit


@pytest.mark.parametrize("disabled", [None, False, True])
def test_the_real_param_read(disabled, tmp_path, monkeypatch):
  """Not mocked: an inverted read or a misspelled key fails here. A key the pilot does not know must read as stock, logged."""
  pytest.importorskip("openpilot.common.params")
  from openpilot.common.params import Params, UnknownKeyName
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  key = "DisableFordLaneChangeDisplay"
  try:
    registered = Params().check_key(key) is not None
  except UnknownKeyName:
    registered = False
  if registered and disabled is not None:
    Params().put_bool(key, disabled, block=True)
  with mock.patch.object(interface.carlog, "exception") as exc:
    got = interface.lane_change_display_enabled()
  if not registered:
    assert got is False and exc.call_count == 1
    pytest.skip(f"{key} is not in this pilot's params_keys.h: polarity NOT tested, run with the pilot commit that registers it")
  assert got is (not disabled) and exc.call_count == 0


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


@pytest.mark.skipif(not HAVE_OPENPILOT, reason="openpilot not on PYTHONPATH: run from the pnw-pilot venv")
@pytest.mark.parametrize("on", [True, False])
@pytest.mark.parametrize("alpha_long", [True, False])
@pytest.mark.parametrize("ext", ["_latext_angle", "_latext"])  # angle steering (the default) and the 4-signal path
def test_card_sends_the_models_lane_change(on, alpha_long, ext):
  """The real CarController, a real modelV2 message (capnp enums), and the real panda safety code."""
  import openpilot.cereal.messaging as messaging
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


def model_msg(state, direction):
  import openpilot.cereal.messaging as messaging
  msg = messaging.new_message('modelV2')
  msg.modelV2.meta.laneChangeState = state
  msg.modelV2.meta.laneChangeDirection = direction
  return msg.as_reader().modelV2


def lat_cc():
  cc = structs.CarControl()
  cc.enabled = cc.latActive = True
  return cc.as_reader()


def disp(sends):
  return [m[1][3] for m in sends if m[0] == ADDR]


def running_interface(frame=1):
  ci = make_interface()
  ci.update([(10_000_000, [(ADDR, bytes.fromhex(LIGHTNING_FRAME), 2)])])
  ci.CS.out.vEgo = ci.CS.out.vEgoRaw = 30.0
  ci.CC._latext_angle = ci.CC._latext = None
  ci.CC._pcblend_enabled = False
  ci.CC.frame = frame
  return ci


@pytest.mark.skipif(not HAVE_OPENPILOT, reason="openpilot not on PYTHONPATH: run from the pnw-pilot venv")
@pytest.mark.parametrize("off_frame_fails", [False, True])
def test_a_failure_is_logged_clears_the_cluster_and_never_leaves_apply(off_frame_fails):
  from opendbc.car.ford import carcontroller
  ci = running_interface()
  ci.CC._latext = NS(model=model_msg('laneChangeStarting', 'left'), update_sm=lambda: None, ss=None)
  assert disp(ci.apply(lat_cc(), 0)[1]) == [7]
  ui = ci.CC._lane_change_ui
  ui.update = mock.Mock(side_effect=RuntimeError("injected"))
  if off_frame_fails:
    ui.clear = mock.Mock(side_effect=RuntimeError("injected"))
  with mock.patch.object(carcontroller.carlog, "exception") as exc:
    sent = [disp(ci.apply(lat_cc(), i * int(DT_CTRL * 1e9))[1]) for i in range(1, 4)]
  assert sent == ([[], [], []] if off_frame_fails else [[0], [], []])
  assert ci.CC._lane_change_ui is None and exc.call_count == (2 if off_frame_fails else 1)


@pytest.mark.skipif(not HAVE_OPENPILOT, reason="openpilot not on PYTHONPATH: run from the pnw-pilot venv")
@pytest.mark.parametrize("ext", ["_latext_angle", "_latext"])
def test_lateral_fallback_in_mid_drive_is_logged_once_and_the_camera_frame_is_relayed(ext):
  from opendbc.car.ford import carcontroller
  ci = running_interface(frame=CarControllerParams.STEER_STEP - 1)

  def boom(*a, **k):
    raise RuntimeError("injected")
  setattr(ci.CC, ext, NS(model=model_msg('laneChangeStarting', 'left'), update_sm=lambda: None, ss=None, update=boom))
  with mock.patch.object(carcontroller.carlog, "error") as err, mock.patch.object(carcontroller.carlog, "exception"):
    sent = [disp(ci.apply(lat_cc(), i * int(DT_CTRL * 1e9))[1]) for i in range(20)]
  assert sent[:2] == [[7], [0]] and getattr(ci.CC, ext) is None  # frame 2 is a lateral step: it throws
  assert not any(sent[2:]) and ci.CC._lane_change_ui is not None
  assert sum("lanechgui2pnw" in c.args[0] for c in err.call_args_list) == 1


@pytest.mark.skipif(not HAVE_OPENPILOT, reason="openpilot not on PYTHONPATH: run from the pnw-pilot venv")
def test_a_frame_that_cannot_be_packed_on_disengage_still_clears_the_cluster():
  """The cluster shows 7; the disengage frame (state 0) fails to pack. It was never sent, so the OFF frame must still go out."""
  from opendbc.car.ford import carcontroller
  ci = running_interface()
  ci.CC._latext = NS(model=model_msg('laneChangeStarting', 'left'), update_sm=lambda: None, ss=None)
  assert disp(ci.apply(lat_cc(), 0)[1]) == [7]
  real, failed = ci.CC.packer.make_can_msg, []

  def fail_once(name, *a):
    if name == "LaneChange_Disp" and not failed:
      failed.append(name)
      raise RuntimeError("injected")
    return real(name, *a)
  ci.CC.packer = NS(make_can_msg=fail_once)
  with mock.patch.object(carcontroller.carlog, "exception") as exc:
    sends = ci.apply(structs.CarControl().as_reader(), int(DT_CTRL * 1e9))[1]
  assert failed and [m[1].hex() for m in sends if m[0] == ADDR] == [LIGHTNING_FRAME]
  assert ci.CC._lane_change_ui is None and exc.call_count == 1


class BlendSM(dict):
  """The blend's SubMaster: like the real one, `alive` and the data only change inside update()."""
  def __init__(self, model):
    super().__init__(modelV2=model)
    self.next_alive, self.boom = True, False
    self.alive, self.updated = {'modelV2': False}, {'modelV2': False}

  def update(self, _):
    if self.boom:
      raise RuntimeError("injected")
    self.alive, self.updated = {'modelV2': self.next_alive}, {'modelV2': self.next_alive}


@pytest.mark.skipif(not HAVE_OPENPILOT, reason="openpilot not on PYTHONPATH: run from the pnw-pilot venv")
@pytest.mark.parametrize("pause", ["disengaged", "slow"])
@pytest.mark.parametrize("after", ["alive", "dead", "raises"])
def test_blend_fallback_model_counts_only_inside_the_running_episode(pause, after):
  from opendbc.car.ford import carcontroller
  step_n = CarControllerParams.STEER_STEP
  ci = running_interface(frame=step_n)
  sm = BlendSM(model_msg('laneChangeStarting', 'left'))
  ci.CC._pcblend_enabled, ci.CC._pcblend_sm, ci.CC._pcblend_model = True, sm, None
  ci.CC._pcblend_gate, ci.CC._pcblend_tidxs = NS(filter=lambda m: m), [0.0, 1.0]
  state = []

  def run(n, lat=True, v=30.0):
    ci.CS.out.vEgo = 30.0  # the display's own 20 mph limit is not what is tested
    ci.CS.out.vEgoRaw = v
    for _ in range(n):
      state.extend(disp(ci.apply(lat_cc() if lat else structs.CarControl().as_reader(), 0)[1]))
  with mock.patch.object(carcontroller.carlog, "error") as err:
    run(step_n)
    assert state == [7]
    run(step_n + 1, lat=pause != "disengaged", v=carcontroller.PC_BLEND_MIN_V if pause == "slow" else 30.0)
    assert state == [7, 0] and err.call_count == 0
    sm.next_alive, sm.boom = after == "alive", after == "raises"
    run(step_n - 1)  # engaged again, the blend has not read a frame yet: the old lane change must not come back
    assert state == [7, 0]
    run(3 * step_n)
    assert state == ([7, 0, 7] if after == "alive" else [7, 0])
    if after == "alive":  # and a read that fails inside the episode does not freeze the last state on the cluster
      assert err.call_count == 0
      sm.boom = True
      run(2 * step_n)
      assert state == [7, 0, 7, 0]
  assert sum("lanechgui2pnw" in c.args[0] for c in err.call_args_list) == 1


def test_never_checked_alive():
  ci = make_interface()
  state = next(s for s in ci.can_parsers[Bus.cam].message_states.values() if s.name == "LaneChange_Disp")
  assert state.ignore_alive  # a camera without it must not make the car undriveable
