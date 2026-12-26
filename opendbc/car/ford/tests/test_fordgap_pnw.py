"""fordgap2pnw: the truck's own gap setting (ACCDATA_3 AccTGap_D_Dsply, sent by the camera on bus 2, 1 to 4).

carstate.py reads it, carcontroller.py publishes it in FordLatStatus, and on the Lightning with openpilot longitudinal the
cluster gets the camera's own setting and bars. The openpilot half is in selfdrive/controls/lib/tests/test_fordgap_pnw.py.
"""
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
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


def test_never_received_and_stale_are_no_setting():
  ci, packer = interface(), CANPacker(DBC)
  ci.update([(0, [])])
  ci.update([(10_000_000, frames(packer))])
  assert ci.CS.gap_setting is None
  ci.update([(20_000_000, frames(packer, gap=3))])
  assert ci.CS.gap_setting == 3
  ci.update([(2_000_000_000, frames(packer))])
  assert ci.CS.gap_setting == 3
  ci.update([(2_100_000_000, frames(packer))])
  assert ci.CS.gap_setting is None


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


@pytest.mark.parametrize("gap", [1, 2, 3, 4])
@pytest.mark.parametrize("show", [0, 1])
@pytest.mark.parametrize("bp_ui", [False, True])
def test_the_cluster_gets_the_trucks_own_bars(gap, show, bp_ui):
  ci = interface()
  if bp_ui:  # the 4-signal path sends the other builder's frame (fordcan_pnw)
    if ci.CC._latext is None:
      pytest.skip("needs cereal: run from the pnw-pilot venv")
  else:
    ci.CC._latext = None
  assert set(_acc_ui(ci, gap, show, bars=2)) == {(gap, show)}


def test_another_ford_with_openpilot_longitudinal_shows_openpilots_level():
  got = _acc_ui(interface(CAR.FORD_F_150_MK14), gap=4, show=0, bars=2)
  assert set(got) == {(2, 1)}   # bars for 4 s after the level changed, as before


def test_stock_acc_passes_the_camera_values_as_before():
  assert set(_acc_ui(interface(alpha_long=False), gap=4, show=1, bars=2)) == {(4, 1)}


class _Mem:
  def __init__(self, fail=False):
    self.fail, self.put = fail, []

  def put_nonblocking(self, key, value):
    if self.fail:
      raise OSError("shm gone")
    self.put.append((key, value))


def test_carcontroller_publishes_the_setting():
  ci = interface()
  ci.CC._latstat_params = mem = _Mem()
  _acc_ui(ci, gap=3, show=0, bars=2)
  assert mem.put and all(k == "FordLatStatus" and v["gap"] == 3 and {"mode", "ts"} < set(v) for k, v in mem.put)


def test_a_failed_publish_is_logged_once_and_changes_nothing(mocker):
  log = mocker.patch("opendbc.car.ford.carcontroller.carlog.exception")
  ci = interface()
  ci.CC._latstat_params = _Mem(fail=True)
  _acc_ui(ci, gap=3, show=0, bars=2)
  assert sum("fordgap2pnw" in c.args[0] for c in log.call_args_list) == 1 and ci.CC._latstat_err >= 2
