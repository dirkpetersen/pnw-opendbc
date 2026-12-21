"""
lkafwd2pnw: openpilot sends its own Lane_Assist_Data1 (0x3CA) only while it steers or the PSCM holds lane
centering; otherwise the panda forwards the camera's (ford.h ford_fwd_hook), so Ford's own LKA and lane-departure
vibration work while openpilot is not steering. Ported from BluePilot ford-op/opendbc d44919f3 (lka_ext.py).

The panda side (one sender at a time) is pinned in opendbc/safety/tests/test_ford.py (test_lka_*).
"""
from unittest import mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.carcontroller import LKA_FWD_CHECK_FRAMES, own_lka_frame_wanted
from opendbc.car.ford.values import CAR as FORD, FordSafetyFlags

LKA_ADDR = 0x3CA


def test_own_lka_frame_wanted():
  # while steering: always
  for lc_state in (None, 0, 1, 2, 3, 4):
    assert own_lka_frame_wanted(True, lc_state)
  # not steering: only while the PSCM is active or ramping out, or where its status is not read (CAN)
  assert own_lka_frame_wanted(False, None)
  assert own_lka_frame_wanted(False, 2)
  assert own_lka_frame_wanted(False, 3)
  for lc_state in (0, 1, 4, 5, 6, 7):
    assert not own_lka_frame_wanted(False, lc_state)


def _make_interface(platform, toggle=True):
  CarInterface = interfaces[platform]
  fingerprints = {b: {} for b in range(7)}
  with mock.patch("opendbc.car.ford.interface.lka_fallback_allowed", return_value=toggle):
    car_params = CarInterface.get_params(platform, fingerprints, [], alpha_long=False, is_release=False, docs=False)
  ci = CarInterface(car_params.as_reader())
  ci.update([])
  ci.CS.out.vEgo = ci.CS.out.vEgoRaw = 20.0
  ci.CS.out.canValid = True
  return ci


def _cc(lat_active):
  cc = structs.CarControl()
  cc.enabled = lat_active
  cc.latActive = lat_active
  return cc.as_reader()


def _lka_frames(ci, lat_active, n, now=0):
  """Run n control frames; return the frame indexes (0-based) that carried a 0x3CA, and the frame order check."""
  sent = []
  for i in range(n):
    _, can_sends = ci.apply(_cc(lat_active), now)
    now += int(DT_CTRL * 1e9)
    addrs = [m[0] for m in can_sends]
    if LKA_ADDR in addrs:
      sent.append(i)
      # sent ahead of the steering message in the same frame
      for steer_addr in (0x3D3, 0x3D6):
        if steer_addr in addrs:
          assert addrs.index(LKA_ADDR) < addrs.index(steer_addr)
  return sent, now


def test_toggle_sets_the_safety_bit_on_can_fd_only():
  for platform, toggle, bit in ((FORD.FORD_F_150_LIGHTNING_MK1, True, True), (FORD.FORD_F_150_LIGHTNING_MK1, False, False),
                                (FORD.FORD_ESCAPE_MK4, True, False)):
    ci = _make_interface(platform, toggle)
    assert bool(ci.CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.LKA_FALLBACK) == bit, (platform, toggle)


def test_toggle_read_failure_keeps_it_off():
  from opendbc.car.ford import interface
  with mock.patch("openpilot.common.params.Params", side_effect=RuntimeError("store unreadable")):
    assert interface.lka_fallback_allowed() is False


def test_lightning_toggle_off_always_sends_lka():
  """Toggle OFF (bit clear): openpilot always sends its own 0x3CA, as before lkafwd2pnw; the panda blocks the camera's."""
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1, toggle=False)
  ci.CS.pscm_lc_state = 1
  sent, _ = _lka_frames(ci, False, 60)
  assert len(sent) == 20


def test_lightning_not_steering_idle_pscm_sends_no_lka():
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  ci.CS.pscm_lc_state = 1  # Available
  ci.CS.lka_fwd_missing = False  # the panda forwards the camera's frame, or the camera is not up yet
  sent, _ = _lka_frames(ci, False, 3 * LKA_FWD_CHECK_FRAMES)
  assert sent == [], "openpilot's 0x3CA would collide with the camera's forwarded frame"


def test_lightning_falls_back_when_panda_does_not_forward():
  """Old panda firmware (camera 0x3CA statically blocked): the camera sends 0x3CA but none is echoed on bus 0, so
  after 1 s openpilot sends its own frame again, for the rest of the drive (Fable finding 3). The 1 s counts only
  frames with the camera's frame missing, not time since openpilot stopped steering (Carbon round 2, finding 2)."""
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  ci.CS.pscm_lc_state = 1
  ci.CS.lka_fwd_missing = False  # camera still booting: nothing to forward, no fallback
  sent, now = _lka_frames(ci, False, 3 * LKA_FWD_CHECK_FRAMES)
  assert sent == []
  ci.CS.lka_fwd_missing = True
  sent, now = _lka_frames(ci, False, LKA_FWD_CHECK_FRAMES + 1, now)
  assert sent == [LKA_FWD_CHECK_FRAMES], sent  # at once in the frame the check fails
  ci.CS.lka_fwd_missing = False  # latched: an echo of our own frame proves nothing about forwarding
  sent, _ = _lka_frames(ci, False, 60, now)
  assert len(sent) >= 19


def _feed(ci, packer, now, frames):
  ci.update([(now, [(addr, dat, bus) for addr, dat, bus in frames])])


def test_lightning_status_unknown_until_received_and_when_stale():
  """carstate: the parser returns 0 for a never-received LatCtlSte_D_Stat; that is unknown (None), not 0.
  A status older than 150 ms is unknown too."""
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  assert ci.CS.pscm_lc_state is None
  packer = CANPacker("ford_lincoln_base_pt")
  status = packer.make_can_msg("Lane_Assist_Data3_FD1", 0, {"LatCtlSte_D_Stat": 2})
  other = packer.make_can_msg("EngVehicleSpThrottle", 0, {})
  _feed(ci, packer, 1_000_000_000, [status])
  assert ci.CS.pscm_lc_state == 2
  _feed(ci, packer, 1_150_000_000, [other])
  assert ci.CS.pscm_lc_state == 2
  _feed(ci, packer, 1_150_000_001, [other])
  assert ci.CS.pscm_lc_state is None, "stale status must read as unknown"
  _feed(ci, packer, 1_200_000_000, [status])
  assert ci.CS.pscm_lc_state == 2
  # bus 0 goes quiet but CAN batches keep coming (camera bus only): the status must still go stale
  cam = packer.make_can_msg("IPMA_Data2", 2, {})
  _feed(ci, packer, 1_400_000_000, [cam])
  assert ci.CS.pscm_lc_state is None, "a quiet bus 0 must not freeze the status age"


def test_lightning_status_missing_logged_after_grace_only():
  """No error in the normal startup gap before the first 33 Hz status; one error if it is still missing after 2 s."""
  from opendbc.car.ford import carstate
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  packer = CANPacker("ford_lincoln_base_pt")
  other = packer.make_can_msg("EngVehicleSpThrottle", 0, {})
  with mock.patch.object(carstate.carlog, "error") as err:
    for t in range(1, 200):  # 1.99 s of 100 Hz batches without the status
      _feed(ci, packer, 1_000_000_000 + t * 10_000_000, [other])
    assert err.call_count == 0
    for t in range(200, 260):
      _feed(ci, packer, 1_000_000_000 + t * 10_000_000, [other])
    assert err.call_count == 1 and "never received" in err.call_args[0][1]


def test_lightning_forward_missing_needs_the_camera_frame_and_no_echo():
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  assert not ci.CS.lka_fwd_missing
  packer = CANPacker("ford_lincoln_base_pt")
  addr, dat, _ = packer.make_can_msg("Lane_Assist_Data1", 0, {})
  other = packer.make_can_msg("EngVehicleSpThrottle", 0, {})
  _feed(ci, packer, 1_000_000_000, [other])
  assert not ci.CS.lka_fwd_missing  # camera not up yet: nothing to forward
  _feed(ci, packer, 1_100_000_000, [(addr, dat, 2), (addr, dat, 128)])
  assert not ci.CS.lka_fwd_missing  # camera's frame and its forward on bus 0
  _feed(ci, packer, 1_610_000_000, [(addr, dat, 2)])
  assert ci.CS.lka_fwd_missing  # camera sends, the last forward is 510 ms old
  _feed(ci, packer, 2_200_000_000, [other])
  assert not ci.CS.lka_fwd_missing  # camera dropped out too: not a forwarding failure


def test_lightning_pscm_engaged_keeps_lka():
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  for lc_state in (2, 3):
    ci.CS.pscm_lc_state = lc_state
    sent, _ = _lka_frames(ci, False, 60)
    assert len(sent) >= 19, f"{lc_state=}: 0x3CA must keep its 33 Hz rate while the PSCM holds lane centering"


def test_lightning_starts_at_once_when_steering_begins():
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  ci.CS.pscm_lc_state = 1
  _, now = _lka_frames(ci, False, 7)  # frame 7 is not an LKA_STEP frame
  sent, _ = _lka_frames(ci, True, 30, now)
  assert sent[0] == 0, "the first steering frame must carry openpilot's own 0x3CA"
  assert len(sent) >= 10


def test_can_ford_always_sends_lka():
  ci = _make_interface(FORD.FORD_ESCAPE_MK4)  # a CAN Ford
  assert ci.CS.pscm_lc_state is None
  sent, _ = _lka_frames(ci, False, 60)
  assert len(sent) == 20  # 33 Hz, as before lkafwd2pnw


@pytest.mark.parametrize("toggle", [False, True])
def test_angle_mode_lka_frame_is_fresh_and_ahead_of_the_steering_frame(toggle):
  """Carbon finding 2: in angle mode the 0x3CA carries the angle-mode bit (byte 4 bit 0, ford.h) the panda uses to
  judge the 0x3D6 behind it. It must be built from THIS frame's lateral update, also on frame 0, and sent first."""
  from opendbc.car.ford.lateral_angle_pnw import LateralAngleExt
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1, toggle)
  ci.CC._latext = None  # angle mode owns lateral (as carcontroller __init__ does when FordAngleLateral is on)
  ci.CC._latext_angle = LateralAngleExt(ci.CP)
  ci.CS.pscm_lc_state = 2
  now, checked = 0, 0
  for i in range(30):
    _, can_sends = ci.apply(_cc(True), now)
    now += int(DT_CTRL * 1e9)
    addrs = [m[0] for m in can_sends]
    if LKA_ADDR in addrs and 0x3D6 in addrs:
      assert addrs.index(LKA_ADDR) < addrs.index(0x3D6), f"frame {i}: 0x3CA behind 0x3D6"
      assert can_sends[addrs.index(LKA_ADDR)][1][4] & 1, f"frame {i}: stale angle-mode bit ahead of an angle-mode 0x3D6"
      checked += 1
  assert checked >= 2  # frames 0 and 15 (LKA_STEP 3 and STEER_STEP 5 align)


def test_angle_mode_toggle_on_every_steering_frame_has_a_fresh_lka_frame():
  """Carbon round 2, finding 3: with the toggle ON, every 0x3D6 in angle mode has a fresh 0x3CA ahead of it in the
  same frame (the panda drops the angle bit on a 0x3CA sent without authority), at 40 Hz with gaps of at most 30 ms."""
  from opendbc.car.ford.lateral_angle_pnw import LateralAngleExt
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1, toggle=True)
  ci.CC._latext = None
  ci.CC._latext_angle = LateralAngleExt(ci.CP)
  ci.CS.pscm_lc_state = 2
  now, lka, steer = 0, [], 0
  for i in range(100):
    _, can_sends = ci.apply(_cc(True), now)
    now += int(DT_CTRL * 1e9)
    addrs = [m[0] for m in can_sends]
    if 0x3D6 in addrs:
      steer += 1
      assert LKA_ADDR in addrs and addrs.index(LKA_ADDR) < addrs.index(0x3D6), f"frame {i}"
    if LKA_ADDR in addrs:
      lka.append(i)
  assert steer == 20 and len(lka) == 40
  assert max(b - a for a, b in zip(lka, lka[1:], strict=False)) <= 3
