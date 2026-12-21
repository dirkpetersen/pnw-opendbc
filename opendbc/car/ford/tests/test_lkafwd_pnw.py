"""
lkafwd2pnw: openpilot sends its own Lane_Assist_Data1 (0x3CA) only while it steers or the PSCM holds lane
centering; otherwise the panda forwards the camera's (ford.h ford_fwd_hook), so Ford's own LKA and lane-departure
vibration work while openpilot is not steering. Ported from BluePilot ford-op/opendbc d44919f3 (lka_ext.py).

The panda side (one sender at a time) is pinned in opendbc/safety/tests/test_ford.py (test_lka_*).
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.carcontroller import own_lka_frame_wanted
from opendbc.car.ford.values import CAR as FORD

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


def _make_interface(platform):
  CarInterface = interfaces[platform]
  fingerprints = {b: {} for b in range(7)}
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


def test_lightning_not_steering_idle_pscm_sends_no_lka():
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  ci.CS.pscm_lc_state = 1  # Available
  sent, _ = _lka_frames(ci, False, 60)
  assert sent == [], "openpilot's 0x3CA would collide with the camera's forwarded frame"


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
