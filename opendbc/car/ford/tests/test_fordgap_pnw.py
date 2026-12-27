"""fordgap2pnw: the truck's own gap setting (ACCDATA_3 AccTGap_D_Dsply, sent by the camera on bus 2, 1 to 4).

carstate.py reads it, carcontroller.py publishes it in FordLatStatus, and on the Lightning with openpilot longitudinal the
cluster gets the camera's own setting and bars. The openpilot half is in selfdrive/controls/lib/tests/test_fordgap_pnw.py.
"""
import itertools
import sys
import time
import types

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford import fordcan, fordcan_pnw
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import CAR
from opendbc.car.pnw_vehicle import PnwVehicle

LIGHTNING = CAR.FORD_F_150_LIGHTNING_MK1
DBC = "ford_lincoln_base_pt"
GAP_EVENT = structs.CarState.ButtonEvent.Type.gapAdjustCruise

# Recorded on the owner's truck 2026-12-25 21:39 PT, standing in Drive, openpilot engaged with Alpha Long. Per press:
# button down (s), button up (s), the camera's first new ACCDATA_3 (s), its gap setting. The first press only shows the bars.
PRESSES = [
  (2.77, 2.96, 2.85, 1), (3.96, 4.17, 4.02, 4), (4.90, 5.08, 4.96, 3), (5.98, 6.16, 6.05, 2), (7.03, 7.20, 7.10, 1),
  (8.07, 8.23, 8.14, 4), (9.82, 9.98, 9.87, 3), (11.17, 11.30, 11.22, 2), (12.09, 12.28, 12.14, 1),
  (13.11, 13.28, 13.17, 4), (14.76, 14.96, 14.82, 3), (16.07, 16.23, 16.12, 2), (17.02, 17.20, 17.10, 1),
  (18.13, 18.27, 18.17, 4), (19.62, 19.77, 19.66, 3), (20.71, 20.88, 20.77, 2), (21.78, 21.92, 21.84, 1),
  (23.03, 23.22, 23.10, 4), (24.19, 24.36, 24.25, 3), (25.58, 25.78, 25.65, 2), (27.89, 28.13, 27.96, 1),
  (29.07, 29.26, 29.14, 4), (30.38, 30.58, 30.44, 3), (32.09, 32.31, 32.16, 2), (33.33, 33.45, 33.39, 1),
  (34.43, 34.58, 34.50, 4),
]


def interface(platform=LIGHTNING, alpha_long=True):
  CarInterface = interfaces[platform]
  return CarInterface(CarInterface.get_params(platform, gen_empty_fingerprint(), [], alpha_long, False, False))


def frames(packer, button=0, gap=None, show=0):
  out = [packer.make_can_msg("Steering_Data_FD1", 0, {"AccButtnGapTogglePress": button})]
  if gap is not None:
    out.append(packer.make_can_msg("ACCDATA_3", 2, {"AccTGap_D_Dsply": gap, "AccTGap_B_Dsply": show}))
  return [CanData(a, d, b) for a, d, b in out]


def replay():
  """(t, frames) every 10 ms of the recording; the camera frame at 10 Hz and at each change."""
  packer = CANPacker(DBC)
  gap, last = 1, None
  for i in range(3600):
    t = i / 100
    button = any(down <= t < up for down, up, _, _ in PRESSES)
    gap = next((g for _, _, cam, g in reversed(PRESSES) if cam <= t), 1)
    yield t, frames(packer, int(button), gap if gap != last or i % 10 == 0 else None, int(t >= PRESSES[0][2]))
    last = gap


def test_replay_of_the_26_recorded_presses():
  assert len(PRESSES) == 26 and [p[3] for p in PRESSES[:6]] == [1, 4, 3, 2, 1, 4]
  ci = interface()
  ci.update([(0, [])])
  seen, releases = [], 0
  for t, can in replay():
    cs = ci.update([(int((t + 1) * 1e9), can)])
    releases += sum(be.type == GAP_EVENT and not be.pressed for be in cs.buttonEvents)
    if not seen or ci.CS.gap_setting != seen[-1]:
      seen.append(ci.CS.gap_setting)
  assert seen == [p[3] for p in PRESSES]     # 1 at the start, and the first press changes nothing
  assert releases == 26


@pytest.mark.parametrize("raw", range(8))
def test_only_1_to_4_is_a_setting(raw):
  ci = interface()
  ci.update([(0, [])])
  ci.update([(10_000_000, frames(CANPacker(DBC), gap=raw))])
  assert ci.CS.gap_setting == (raw if raw in (1, 2, 3, 4) else None)
  assert raw not in (1, 2, 3, 4) or type(ci.CS.gap_setting) is int


@pytest.mark.parametrize("raw", [0, 5, 6, 7])
def test_an_invalid_value_after_a_valid_one_is_no_setting(raw):
  ci, packer = interface(), CANPacker(DBC)
  assert ci.CS.gap_setting is None       # before the first CAN batch
  ci.update([(0, [])])
  for i, (gap, expected) in enumerate(((3, 3), (raw, None), (2, 2)), 1):
    ci.update([(i * 100_000_000, frames(packer, gap=gap))])
    assert ci.CS.gap_setting == expected


def test_never_received_and_stale_are_no_setting():
  ci, packer = interface(), CANPacker(DBC)
  ci.update([(0, [])])
  ci.update([(10_000_000, frames(packer))])
  assert ci.CS.gap_setting is None
  ci.update([(20_000_000, frames(packer, gap=3))])
  assert ci.CS.gap_setting == 3
  ci.update([(2_020_000_000, frames(packer))])     # exactly 2 s
  assert ci.CS.gap_setting == 3
  ci.update([(2_030_000_000, frames(packer))])
  assert ci.CS.gap_setting is None


@pytest.fixture
def gap_log(mocker):
  log = mocker.patch("opendbc.car.ford.carstate.carlog.warning")
  return lambda: [c.args[0] for c in log.call_args_list if "fordgap2pnw" in c.args[0]]


def run_gap(ci, start, stop, gap):
  """10 Hz from start to stop (s), camera value `gap`, None = no frame."""
  packer = CANPacker(DBC)
  for i in range(round(start * 10), round(stop * 10)):
    ci.update([(i * 100_000_000, frames(packer, gap=gap))])


def test_a_bad_raw_value_is_logged_with_its_number(gap_log):
  ci = interface()
  run_gap(ci, 1, 2, 3)
  assert gap_log() == []
  run_gap(ci, 2, 2.2, 7)                 # 200 ms: between two publishes nobody else would see it
  assert len(gap_log()) == 1 and "invalid value 7" in gap_log()[0]
  run_gap(ci, 2.2, 20, 3)
  assert len(gap_log()) == 2 and "valid again: 3" in gap_log()[1]


def test_a_stale_frame_is_logged_with_its_reason(gap_log):
  ci = interface()
  run_gap(ci, 1, 2, 3)
  run_gap(ci, 2, 10, None)
  assert len(gap_log()) == 1 and "stale" in gap_log()[0]


def test_a_never_received_frame_is_logged_only_after_10_s(gap_log):
  ci = interface()
  ci.update([(0, [])])                   # card's first update has no CAN yet: the wait does not start there
  run_gap(ci, 1000, 1010, None)
  assert gap_log() == []
  run_gap(ci, 1010, 1010.1, None)
  assert len(gap_log()) == 1 and "never received" in gap_log()[0]
  run_gap(ci, 1010.1, 1040, None)
  assert len(gap_log()) == 1


def test_a_flapping_value_is_one_line_and_a_new_reason_comes_10_s_later(gap_log):
  ci = interface()
  for i in range(300):
    run_gap(ci, 1 + i / 10, 1.1 + i / 10, 3 if i % 2 else 0)
  assert len(gap_log()) == 1 and "invalid value 0" in gap_log()[0]
  run_gap(ci, 31, 31.1, 5)
  assert len(gap_log()) == 2 and "invalid value 5" in gap_log()[1]
  run_gap(ci, 31.1, 41, 6)
  assert len(gap_log()) == 2
  run_gap(ci, 41, 41.2, 6)
  assert len(gap_log()) == 3 and "invalid value 6" in gap_log()[2]


@pytest.mark.parametrize("second", [0, None])
def test_an_outage_after_valid_again_is_logged(second, gap_log):
  """Carbon 2026-12-25, scenario A: "valid again" used the time of the fault lines and hid the next 9 s."""
  ci = interface()
  run_gap(ci, 1, 2, 3)
  run_gap(ci, 2, 2.2, 7)
  run_gap(ci, 2.2, 12.1, 3)
  assert len(gap_log()) == 1
  run_gap(ci, 12.1, 12.5, 3)             # 10 s after the last bad value
  assert len(gap_log()) == 2 and "valid again: 3" in gap_log()[1]
  run_gap(ci, 12.5, 21.9, second)
  assert len(gap_log()) == 3 and ("stale" if second is None else "invalid value 0") in gap_log()[2]


def test_short_faults_again_and_again_are_not_called_valid(gap_log):
  """Carbon 2026-12-25, scenario B: 0.2 s of value 0 every 5 s."""
  ci = interface()
  run_gap(ci, 1, 2, 3)
  for start in (2, 7, 12, 17, 22):
    run_gap(ci, start, start + 0.2, 0)
    run_gap(ci, start + 0.2, start + 5, 3)
  assert len(gap_log()) == 1 and "invalid value 0" in gap_log()[0]
  run_gap(ci, 27, 40, 3)
  assert len(gap_log()) == 2 and "valid again: 3" in gap_log()[1]
  run_gap(ci, 40, 40.1, 0)
  assert len(gap_log()) == 3


@pytest.mark.parametrize("platform,alpha_long", [(LIGHTNING, False), (CAR.FORD_F_150_MK14, True)])
def test_no_log_where_nobody_uses_the_setting(platform, alpha_long, gap_log):
  ci = interface(platform, alpha_long)
  run_gap(ci, 1, 20, 0)
  assert gap_log() == []


def test_reading_it_adds_no_message_to_the_parsers():
  """ACCDATA_3 was read before (stockFcw), so carState cannot get invalid because of the gap setting."""
  ci = interface()
  ci.update([(0, [])])
  names = [m.name for m in ci.can_parsers[Bus.cam].message_states.values()]
  assert names.count("ACCDATA_3") == 1


@pytest.mark.parametrize("platform,alpha_long,expected", [
  (LIGHTNING, True, True), (LIGHTNING, False, False), (CAR.FORD_F_150_MK14, True, False), (CAR.FORD_MAVERICK_MK1, True, False)])
def test_capability(platform, alpha_long, expected):
  assert PnwVehicle(interface(platform, alpha_long).CP).truck_gap is expected


def _acc_ui(ci, gap, show, bars, n=60):
  """Decoded ACCDATA_3 frames that the real carcontroller sends while the camera sends (gap, show)."""
  packer, parser = CANPacker(DBC), CANParser(DBC, [("ACCDATA_3", float("nan"))], 0)
  CC = structs.CarControl()
  CC.enabled = CC.latActive = CC.longActive = True
  CC.hudControl.leadDistanceBars = bars
  out = []
  ci.update([(0, [])])
  for i in range(1, n):
    ci.update([(i * 10_000_000, frames(packer, gap=gap, show=show))])
    _, sends = ci.apply(CC.as_reader(), i * 10_000_000)
    for m in sends:
      if m[0] == 0x18a:
        parser.update([(i * 10_000_000, [m])])
        out.append((int(parser.vl["ACCDATA_3"]["AccTGap_D_Dsply"]), int(parser.vl["ACCDATA_3"]["AccTGap_B_Dsply"])))
  assert out
  return out


class _Latext:
  """Stands in for the 4-signal path: with it the carcontroller uses the other builder (fordcan_pnw)."""
  class ss:
    alertType = ""
  model = None
  human_turn = reset_steering_last = False

  def update_sm(self):
    pass

  def update(self, *args):
    return types.SimpleNamespace(apply_curvature=0.0, path_offset=0.0, path_angle=0.0, curvature_rate=0.0, ramp_type=0, precision_type=0)


@pytest.mark.parametrize("gap", [1, 2, 3, 4])
@pytest.mark.parametrize("show", [0, 1])
@pytest.mark.parametrize("bp_ui", [False, True])
def test_the_cluster_gets_the_trucks_own_bars(gap, show, bp_ui, mocker):
  ci = interface()
  ci.CC._latext = _Latext() if bp_ui else None
  build = mocker.spy(fordcan_pnw if bp_ui else fordcan, "create_acc_ui_msg")
  assert set(_acc_ui(ci, gap, show, bars=2)) == {(gap, show)} and build.call_count >= 3


# the 0x18a builders, directly: everything except the two gap signals must be the frame of before
STOCK = {"HaDsply_No_Cs": 200, "HaDsply_No_Cnt": 5, "AccStopStat_D_Dsply": 1, "AccTrgDist2_D_Dsply": 9, "AccStopRes_B_Dsply": 1,
         "TjaWarn_D_Rq": 2, "TjaMsgTxt_D_Dsply": 3, "IaccLamp_D_Rq": 2, "AccMsgTxt_D2_Rq": 4, "FcwDeny_B_Dsply": 1, "FcwMemStat_B_Actl": 1,
         "AccTGap_B_Dsply": 1, "CadsAlignIncplt_B_Actl": 1, "AccFllwMde_B_Dsply": 1, "CadsRadrBlck_B_Actl": 1, "CmbbPostEvnt_B_Dsply": 1,
         "AccStopMde_B_Dsply": 1, "FcwMemSens_D_Actl": 2, "FcwMsgTxt_D_Rq": 1, "AccWarn_D_Dsply": 2, "FcwVisblWarn_B_Rq": 0,
         "FcwAudioWarn_B_Rq": 0, "AccTGap_D_Dsply": 4, "AccMemEnbl_B_RqDrv": 1, "FdaMem_B_Stat": 1, "Tja_D_Stat": 0}


def _build(module, op_long, enabled, standstill, lead, fcw, bars=True, **kw):
  ci_cp = interface(alpha_long=op_long).CP
  hud = structs.CarControl().hudControl
  hud.leadDistanceBars, hud.leadVisible = 2, lead
  packer = CANPacker(DBC)
  if module is fordcan:
    msg = fordcan.create_acc_ui_msg(packer, CanBus(ci_cp), ci_cp, True, enabled, fcw, standstill, bars, hud, STOCK, **kw)
  else:
    msg = fordcan_pnw.create_acc_ui_msg(packer, CanBus(ci_cp), ci_cp, True, enabled, fcw, standstill, hud, STOCK, True, False, bars, 1, 2, **kw)
  parser = CANParser(DBC, [("ACCDATA_3", float("nan"))], 0)
  parser.update([(1, [msg])])
  return dict(parser.vl["ACCDATA_3"])


@pytest.mark.parametrize("module", [fordcan, fordcan_pnw])
@pytest.mark.parametrize("op_long", [True, False])
def test_only_the_two_gap_signals_of_0x18a_differ(module, op_long):
  gap_signals = {"AccTGap_D_Dsply", "AccTGap_B_Dsply"}
  for case in itertools.product([False, True], repeat=4):
    before = _build(module, op_long, *case)                      # the default: every other caller
    assert before == _build(module, op_long, *case, truck_gap=False)
    now = _build(module, op_long, *case, truck_gap=True)
    assert len(now) >= 24 and {k: v for k, v in now.items() if k not in gap_signals} == {k: v for k, v in before.items() if k not in gap_signals}
    assert (now["AccTGap_D_Dsply"], now["AccTGap_B_Dsply"]) == (4, 1)
    assert (before["AccTGap_D_Dsply"], before["AccTGap_B_Dsply"]) == ((2, 1) if op_long else (4, 1))
    if op_long:                                                  # the values themselves, not only "the same as before"
      enabled, standstill, lead, fcw = case
      assert (now["AccStopStat_D_Dsply"], now["AccFllwMde_B_Dsply"], now["AccStopMde_B_Dsply"]) == (2 * standstill, lead, standstill)
      assert (now["AccMsgTxt_D2_Rq"], now["AccWarn_D_Dsply"]) == (0, 0)
      assert _build(module, op_long, *case, bars=False)["AccTGap_B_Dsply"] == 0


def _ui_frames(ci, changes, n):
  """Frame numbers with a 0x18a. changes: {frame: (gap, show)} sent by the camera in that frame."""
  packer, out = CANPacker(DBC), []
  ci.update([(0, [])])
  for i in range(n):
    gap, show = changes.get(i, (None, 0))
    ci.update([((i + 1) * 10_000_000, frames(packer, gap=gap, show=show))])
    _, sends = ci.apply(structs.CarControl().as_reader(), (i + 1) * 10_000_000)
    out += [i] * any(m[0] == 0x18a for m in sends)
  return out


@pytest.mark.parametrize("bp_ui", [False, True])
def test_the_cluster_frame_goes_out_at_once_when_the_cameras_gap_or_bars_change(bp_ui):
  ci = interface()
  ci.CC._latext = _Latext() if bp_ui else None
  assert _ui_frames(ci, {0: (1, 0), 7: (1, 1), 13: (4, 1), 25: (4, 1), 33: (4, 0)}, 45) == [0, 7, 13, 20, 33, 40]


@pytest.mark.parametrize("platform,alpha_long", [(LIGHTNING, False), (CAR.FORD_F_150_MK14, True)])
def test_another_ford_and_stock_acc_keep_the_5_hz_of_the_cluster_frame(platform, alpha_long):
  assert _ui_frames(interface(platform, alpha_long), {0: (1, 0), 7: (1, 1), 13: (4, 1)}, 45) == [0, 20, 40]


@pytest.mark.parametrize("bp_ui", [False, True])
def test_another_ford_with_openpilot_longitudinal_shows_openpilots_level(bp_ui):
  ci = interface(CAR.FORD_F_150_MK14)
  ci.CC._latext = _Latext() if bp_ui else None
  got = _acc_ui(ci, gap=4, show=0, bars=2)
  assert set(got) == {(2, 1)}   # bars for 4 s after the level changed, as before


def test_stock_acc_passes_the_camera_values_as_before():
  assert set(_acc_ui(interface(alpha_long=False), gap=4, show=1, bars=2)) == {(4, 1)}


class _Mem:
  def __init__(self, fail=False):
    self.fail, self.sent = fail, []

  def put(self, key, value):
    if self.fail:
      raise OSError("shm gone")
    self.sent.append((key, value))


def test_carcontroller_publishes_the_setting():
  ci = interface()
  ci.CC._latstat_params = mem = _Mem()
  t0 = time.monotonic()
  _acc_ui(ci, gap=3, show=0, bars=2)
  assert mem.sent and all(k == "FordLatStatus" and v["gap"] == 3 and {"mode", "ts", "mono"} < set(v) for k, v in mem.sent)
  monos = [v["mono"] for _, v in mem.sent]
  assert {v["mode"] for _, v in mem.sent} <= {"4sig", "angle", "pc", "stock"}
  assert t0 <= monos[0] and monos == sorted(monos) and monos[-1] <= time.monotonic()     # never rounded into the future
  assert abs(mem.sent[-1][1]["ts"] - time.time()) < 5                                     # wall clock, for the other readers


def _published(ci, gaps, n):
  """(frame, gap) of every publish. gaps: {frame: raw value} sent by the camera in that frame."""
  ci.CC._latstat_params, packer, out = _Mem(), CANPacker(DBC), []
  ci.update([(0, [])])
  for i in range(n):
    ci.update([((i + 1) * 10_000_000, frames(packer, gap=gaps.get(i)))])
    before = len(ci.CC._latstat_params.sent)
    ci.apply(structs.CarControl().as_reader(), (i + 1) * 10_000_000)
    out += [(i, v["gap"]) for _, v in ci.CC._latstat_params.sent[before:]]
  return out


def test_a_new_setting_is_published_at_once_and_no_value_is_none():
  assert _published(interface(), {3: 1, 30: 4, 60: 7}, 80) == [(0, None), (3, 1), (25, 1), (30, 4), (50, 4), (60, None), (75, None)]


def test_the_time_stamp_is_not_rounded(monkeypatch):
  monkeypatch.setattr(time, "monotonic", lambda: 100.00678)
  ci = interface()
  _published(ci, {}, 1)
  assert ci.CC._latstat_params.sent[0][1]["mono"] == 100.00678


@pytest.mark.parametrize("platform,alpha_long", [(LIGHTNING, False), (CAR.FORD_F_150_MK14, True)])
def test_another_ford_and_stock_acc_keep_the_4_hz(platform, alpha_long):
  assert [f for f, _ in _published(interface(platform, alpha_long), {3: 1, 30: 4}, 80)] == [0, 25, 50, 75]


@pytest.fixture
def cc_log(mocker):
  logs = [mocker.patch(f"opendbc.car.ford.carcontroller.carlog.{level}") for level in ("exception", "warning")]
  return lambda: [c.args[0] for log in logs for c in log.call_args_list if "FordLatStatus" in c.args[0]]


def test_a_failed_publish_is_logged_and_changes_nothing(cc_log):
  def run(fail):
    ci = interface()
    ci.CC._latstat_params = _Mem(fail)
    return ci, _acc_ui(ci, gap=3, show=0, bars=2)
  (ok, frames_ok), (bad, frames_bad) = run(False), run(True)
  assert frames_ok == frames_bad and ok.CC.frame == bad.CC.frame == 59
  assert len(cc_log()) == 1 and bad.CC._latstat_err == 3        # frames 0, 25, 50: never at 100 Hz
  bad.CC._latstat_params.fail = False
  _acc_ui(bad, gap=3, show=0, bars=2)
  assert len(cc_log()) == 2 and "again" in cc_log()[-1] and bad.CC._latstat_err == 0
  bad.CC._latstat_params.fail = True     # the next loss is said at once, not after 1000 failures
  _acc_ui(bad, gap=3, show=0, bars=2)
  assert sum("publish failed" in m for m in cc_log()) == 2


def test_a_long_publish_failure_is_repeated_in_the_log(cc_log):
  ci = interface()
  ci.CC._latstat_params = _Mem(fail=True)
  for before, lines in ((1, 0), (498, 0), (998, 1)):
    ci.CC._latstat_err = before
    _acc_ui(ci, gap=3, show=0, bars=2)
    assert ci.CC._latstat_err >= before + 2 and len(cc_log()) == lines


def test_a_store_that_does_not_open_is_logged(cc_log, monkeypatch):

  def broken(path=None):
    raise OSError("no shm")
  monkeypatch.setitem(sys.modules, "openpilot", types.ModuleType("openpilot"))
  monkeypatch.setitem(sys.modules, "openpilot.common", types.ModuleType("openpilot.common"))
  mod = types.ModuleType("openpilot.common.params")
  mod.Params = broken
  monkeypatch.setitem(sys.modules, "openpilot.common.params", mod)
  assert interface().CC._latstat_params is None
  assert len(cc_log()) == 1 and "cannot open" in cc_log()[0]
