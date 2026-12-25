"""cardbc2pnw: BluePilot / commaai Ford ports of 2026-12-20.

  espactive2pnw   espActive from ABS (commaai 1df34867) or stability-control braking (ford-op 934bd32e)
  clusterstock2pnw  while openpilot is not steering: Standby / lane lines as upstream (owner 2026-12-20), openpilot's own
                    warnings win, the camera's TJA warning / text / hands-off fill in only when openpilot has none
  tjapress2pnw    the TJA-off press is held 10 frames, only while engaged, never with openpilot longitudinal (ceafafde)
  clusterspeed2pnw  vEgoCluster = ABS speed x the cluster's own calibration (ford-op 08c61db6)
  hudchecksum2pnw  ACCDATA_3's checksum covers the TJA warning openpilot sends, not the camera's (BluePilot PR #154)
  pacinggas2pnw   the LongitudinalExt pacing gas cap never goes below 0 on a downhill (ford-op 287e58bd)
"""
import importlib.util
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import DT_CTRL, Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford import fordcan, fordcan_pnw
from opendbc.car.ford.longitudinal_ext_pnw import LongitudinalExt
from opendbc.car.ford.values import CAR, CarControllerParams, FordFlags

LIGHTNING = CAR.FORD_F_150_LIGHTNING_MK1
DBC = "ford_lincoln_base_pt"
CAN = fordcan.CanBus(None, {0: {1: 8}})
HAVE_CEREAL = importlib.util.find_spec("cereal") is not None


def _interface(alpha_long=False):
  CarInterface = interfaces[LIGHTNING]
  CP = CarInterface.get_params(LIGHTNING, gen_empty_fingerprint(), [], alpha_long, False, False)
  return CarInterface(CP)


# ---------------------------------------------------------------- espactive2pnw

@pytest.mark.parametrize("abs_on,stab_on,expected", [(0, 0, False), (1, 0, True), (0, 1, True), (1, 1, True)])
def test_esp_active_from_abs_or_stability_braking(abs_on, stab_on, expected):
  ci = _interface()
  packer = CANPacker(DBC)
  ci.update([(0, [])])
  addr, dat, bus = packer.make_can_msg("DesiredTorqBrk", 0, {"AbsActv_B_Actl": abs_on, "StabCtlBrkActv_B_Actl": stab_on})
  cs = ci.update([(10_000_000, [CanData(addr, dat, bus)])])
  assert cs.espActive is expected


# ---------------------------------------------------------------- clusterspeed2pnw

def _speed_frames(packer, kph, calibration):
  frames = [packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": kph})]
  if calibration is not None:
    frames.append(packer.make_can_msg("Cluster_Info_3_FD1", 0, calibration))
  return [CanData(a, d, b) for a, d, b in frames]


@pytest.mark.parametrize("kph,expected_kph", [(100.0, 100.0 * 1.005 + 1.0), (40.0, 40.0 * 1.005 + 1.0), (0.0, 0.0)])
def test_cluster_speed_uses_cluster_calibration(kph, expected_kph):
  ci = _interface()
  packer = CANPacker(DBC)
  ci.update([(0, [])])
  cal = {"DISPLAY_SPEED_SCALING": 100.5, "DISPLAY_SPEED_OFFSET": 1.0}  # what the Lightning sends (two rlogs)
  cs = None
  for i in range(1, 4):
    cs = ci.update([(i * 10_000_000, _speed_frames(packer, kph, cal))])
  assert cs.vEgoRaw == pytest.approx(kph / 3.6, abs=0.01)
  assert cs.vEgoCluster == pytest.approx(expected_kph / 3.6, abs=0.01)


def test_cluster_speed_without_calibration_is_v_ego():
  ci = _interface()
  packer = CANPacker(DBC)
  ci.update([(0, [])])
  for i in range(1, 4):
    cs = ci.update([(i * 10_000_000, _speed_frames(packer, 100.0, None))])
  assert cs.vEgoCluster == cs.vEgo
  # registered as optional (nan): a Ford without it stays driveable
  assert any(m.name == "Cluster_Info_3_FD1" and m.ignore_alive for m in ci.can_parsers[Bus.pt].message_states.values())


# ---------------------------------------------------------------- clusterstock2pnw

class _Packer:
  """Returns the values instead of bytes, so the test reads what each signal was set to."""
  def make_can_msg(self, name, bus, values):
    return name, bus, values


def _hud(**kw):
  hud = SimpleNamespace(leftLaneDepart=False, rightLaneDepart=False, leftLaneVisible=True, rightLaneVisible=True,
                        leadVisible=False, leadDistanceBars=2)
  hud.__dict__.update(kw)
  return hud


def _cp(op_long=False):
  return SimpleNamespace(flags=FordFlags.CANFD, openpilotLongitudinalControl=op_long)


ACC_STOCK = {s: 0 for s in ["HaDsply_No_Cs", "HaDsply_No_Cnt", "AccStopStat_D_Dsply", "AccTrgDist2_D_Dsply",
                            "AccStopRes_B_Dsply", "TjaWarn_D_Rq", "TjaMsgTxt_D_Dsply", "IaccLamp_D_Rq", "AccMsgTxt_D2_Rq",
                            "FcwDeny_B_Dsply", "FcwMemStat_B_Actl", "AccTGap_B_Dsply", "CadsAlignIncplt_B_Actl",
                            "AccFllwMde_B_Dsply", "CadsRadrBlck_B_Actl", "CmbbPostEvnt_B_Dsply", "AccStopMde_B_Dsply",
                            "FcwMemSens_D_Actl", "FcwMsgTxt_D_Rq", "AccWarn_D_Dsply", "FcwVisblWarn_B_Rq",
                            "FcwAudioWarn_B_Rq", "AccTGap_D_Dsply", "AccMemEnbl_B_RqDrv", "FdaMem_B_Stat"]}
LKAS_STOCK = {s: 0 for s in ["FeatConfigIpmaActl", "FeatNoIpmaActl", "PersIndexIpma_D_Actl", "AhbcRampingV_D_Rq",
                             "LaDenyStats_B_Dsply", "CamraDefog_B_Req", "CamraStats_D_Dsply", "DasAlrtLvl_D_Dsply",
                             "DasStats_D_Dsply", "DasWarn_D_Dsply", "AhbHiBeam_D_Rq", "Passthru_63", "Passthru_48"]}


@pytest.mark.parametrize("main_on,hud_kw,expected", [
  (True, {}, 1),                            # Standby (owner 2026-12-20: keep today's look)
  (True, {"leftLaneDepart": True}, 5),      # openpilot's lane departure warning
  (True, {"rightLaneDepart": True}, 6),
  (False, {}, 0),                           # Off
  (False, {"leftLaneDepart": True}, 0),
])
@pytest.mark.parametrize("cam_tja", [0, 1, 5])
def test_acc_ui_tja_status_when_not_steering(main_on, hud_kw, expected, cam_tja):
  stock = dict(ACC_STOCK, Tja_D_Stat=cam_tja, TjaWarn_D_Rq=3, TjaMsgTxt_D_Dsply=4)
  hud = _hud(**hud_kw)
  _, _, v = fordcan.create_acc_ui_msg(_Packer(), CAN, _cp(), main_on, False, False, False,
                                      False, hud, stock)
  assert v["Tja_D_Stat"] == expected
  _, _, v = fordcan_pnw.create_acc_ui_msg(_Packer(), CAN, _cp(), main_on, False, False, False,
                                          hud, stock, True, False, False, 0, 0)
  assert (v["Tja_D_Stat"], v["TjaWarn_D_Rq"], v["TjaMsgTxt_D_Dsply"]) == (expected, 3, 4)


@pytest.mark.parametrize("alert_type,expected", [
  ("buttonCancel/userDisable", ("warn", 1)),             # "Cancelled"
  ("steerUnavailable/immediateDisable", ("warn", 3)),    # "Resume Control"
  ("driverUnresponsive/immediateDisable", ("warn", 3)),
  ("espActive/noEntry", ("msg", 1)),                     # no-entry text
])
@pytest.mark.parametrize("send_hands_free", [True, False])
def test_acc_ui_openpilot_message_wins_when_not_steering(alert_type, expected, send_hands_free):
  # the real values pnw computes from selfdriveState.alertType, exactly when openpilot stops steering
  tja_msg, tja_warn, _ = fordcan_pnw.compute_dm_msg_values(alert_type, _hud(), send_hands_free, True)
  assert (tja_warn if expected[0] == "warn" else tja_msg) == expected[1]
  stock = dict(ACC_STOCK, Tja_D_Stat=0, TjaWarn_D_Rq=0, TjaMsgTxt_D_Dsply=0)  # the camera has nothing to say
  _, _, v = fordcan_pnw.create_acc_ui_msg(_Packer(), CAN, _cp(), True, False, False, False, _hud(), stock, True, False,
                                          False, tja_warn, tja_msg)
  assert (v["TjaWarn_D_Rq"], v["TjaMsgTxt_D_Dsply"]) == (tja_warn, tja_msg)
  # and over a non-zero camera value too
  _, _, v = fordcan_pnw.create_acc_ui_msg(_Packer(), CAN, _cp(), True, False, False, False, _hud(),
                                          dict(stock, TjaWarn_D_Rq=5, TjaMsgTxt_D_Dsply=6), True, False, False,
                                          tja_warn, tja_msg)
  assert (v["TjaWarn_D_Rq"], v["TjaMsgTxt_D_Dsply"]) == (tja_warn or 5, tja_msg or 6)


def test_acc_ui_engaged_unchanged():
  stock = dict(ACC_STOCK, Tja_D_Stat=0)
  _, _, v = fordcan.create_acc_ui_msg(_Packer(), CAN, _cp(), True, True, False, False,
                                      False, _hud(), stock)
  assert v["Tja_D_Stat"] == 7  # BlueCruise blue display on CAN FD
  _, _, v = fordcan_pnw.create_acc_ui_msg(_Packer(), CAN, _cp(), True, True, False, False,
                                          _hud(), dict(stock, TjaWarn_D_Rq=3), True, False, False, 1, 2)
  assert (v["Tja_D_Stat"], v["TjaWarn_D_Rq"], v["TjaMsgTxt_D_Dsply"]) == (7, 1, 2)


# ---------------------------------------------------------------- hudchecksum2pnw

# The Lightning camera's real frames (00000479--bb7784e14b seg 3 and 5; it never warned in our logs), and the
# (counter, checksum, warning) BluePilot recorded on an F-150 while its camera did, set in the first of them.
@pytest.mark.parametrize("frame,cam_warn", [
  ("0a200801110000fa", 0), ("00200801110000ff", 0), ("1e200801110000f0", 0),
  ("00200801110003fc", 3), ("1e200801110003ed", 3), ("06200801110007f5", 7),
])
@pytest.mark.parametrize("steering", [True, False])
@pytest.mark.parametrize("op_warn", [0, 1, 3, 5])
def test_acc_ui_checksum_covers_the_warning_sent(frame, cam_warn, steering, op_warn):
  dat = bytes.fromhex(frame)
  cam = CANParser(DBC, [("ACCDATA_3", 0)], 2)
  cam.update([(1, [CanData(0x18A, dat, 2)])])
  stock = cam.vl["ACCDATA_3"]
  assert stock["TjaWarn_D_Rq"] == cam_warn and dat[7] == 255 - (dat[0] >> 1 & 0xF) - cam_warn
  _, sent, _ = fordcan_pnw.create_acc_ui_msg(CANPacker(DBC), CAN, _cp(), True, steering, False, False, _hud(), stock,
                                             True, False, False, op_warn, 0)
  warn = sent[6] & 0x7
  assert warn == (op_warn if steering else op_warn or cam_warn)
  assert sent[0] >> 1 & 0xF == dat[0] >> 1 & 0xF
  assert sent[7] == 255 - (sent[0] >> 1 & 0xF) - warn


@pytest.mark.parametrize("main_on,hud_kw,lines", [
  (True, {}, 0), (True, {"rightLaneDepart": True}, 0),
  (False, {}, 30), (False, {"leftLaneDepart": True}, 3), (False, {"rightLaneDepart": True}, 15),
])
def test_lkas_ui_lines_when_not_steering(main_on, hud_kw, lines):
  stock = dict(LKAS_STOCK, LaActvStats_D_Dsply=21, LaHandsOff_D_Dsply=2)
  _, _, v = fordcan.create_lkas_ui_msg(_Packer(), CAN, main_on, False, False, _hud(**hud_kw), stock)
  assert (v["LaActvStats_D_Dsply"], v["LaHandsOff_D_Dsply"]) == (lines, 2)  # hands-off: the camera's, no alert of ours


def test_lkas_ui_steer_alert_wins_when_not_steering():
  stock = dict(LKAS_STOCK, LaActvStats_D_Dsply=30, LaHandsOff_D_Dsply=0)
  _, _, v = fordcan.create_lkas_ui_msg(_Packer(), CAN, True, False, True, _hud(), stock)
  assert (v["LaActvStats_D_Dsply"], v["LaHandsOff_D_Dsply"]) == (0, 1)


def test_lkas_ui_engaged_unchanged():
  stock = dict(LKAS_STOCK, LaActvStats_D_Dsply=30, LaHandsOff_D_Dsply=2)
  _, _, v = fordcan.create_lkas_ui_msg(_Packer(), CAN, True, True, True, _hud(), stock)
  assert (v["LaActvStats_D_Dsply"], v["LaHandsOff_D_Dsply"]) == (6, 1)  # both lines visible, steer alert


# ---------------------------------------------------------------- tjapress2pnw

def _tja_press_frames(monkeypatch, enabled, alpha_long=False, frames=330, driver_button=None, governor_pressing=False,
                      cc_resume=False, own_press=None, icbm_calls=None):
  if not HAVE_CEREAL:
    pytest.skip("cereal not on PYTHONPATH: run from the pnw-pilot venv")
  ci = _interface(alpha_long)
  ci.update([])
  ci.CS.out.vEgo = 20.0
  ci.CS.out.canValid = True
  ci.CS.acc_tja_status_stock_values = dict(ci.CS.acc_tja_status_stock_values, Tja_D_Stat=1)  # stock TJA on
  if driver_button is not None:
    ci.CS.buttons_stock_values = dict(ci.CS.buttons_stock_values, **{driver_button: 1})
  if governor_pressing:
    ci.CC._icbm_enabled = False  # only the TJA gate is under test; the ICBM branch itself is not reached
    ci.CC._icbm_governor = SimpleNamespace(pressing=True)
  if own_press is not None:  # madsresume2pnw / gasset2pnw: openpilot's own RESUME or SET- press, held every frame
    ci.CC._resume_enabled = True
    ci.CC._resume_button = lambda *a: True
    ci.CC._resume_cmd = SimpleNamespace(mode=own_press)
  if icbm_calls is not None:  # icbm2pnw: record every executor call, never press
    ci.CC._icbm_enabled = True
    ci.CC._icbm_buttons = lambda CS, cc_held: icbm_calls.append(ci.CC.frame)
  pressed = []
  real = fordcan.create_button_msg

  def spy(packer, bus, stock_values, **kw):
    if kw.get("tja_toggle"):
      pressed.append(ci.CC.frame)
    return real(packer, bus, stock_values, **kw)
  monkeypatch.setattr(fordcan, "create_button_msg", spy)
  cc = structs.CarControl()
  cc.enabled = enabled
  cc.latActive = enabled
  cc.cruiseControl.resume = cc_resume
  cc = cc.as_reader()
  t = 0
  for _ in range(frames):
    ci.apply(cc, t)
    t += int(DT_CTRL * 1e9)
  return pressed


def test_tja_press_held_while_engaged(monkeypatch):
  pressed = _tja_press_frames(monkeypatch, True)
  # three presses of TJA_PRESS_FRAMES consecutive frames, one per TJA_PRESS_STEP
  assert pressed == [f for f in range(330) if f % CarControllerParams.TJA_PRESS_STEP < CarControllerParams.TJA_PRESS_FRAMES]
  assert len(pressed) == 30


def test_tja_press_never_when_not_engaged(monkeypatch):
  assert _tja_press_frames(monkeypatch, False) == []


def test_tja_press_never_with_openpilot_long(monkeypatch):
  assert _tja_press_frames(monkeypatch, True, alpha_long=True) == []


# ---------------------------------------------------------------- pacinggas2pnw

class _SM:
  def __init__(self, lead):
    self.valid = {'radarState': True}
    self._rs = SimpleNamespace(leadOne=lead)

  def __getitem__(self, key):
    return self._rs


def _pacing(pitch, op_gas):
  ext = LongitudinalExt()
  v = 25.0
  lead = SimpleNamespace(status=True, dRel=50.0, vRel=0.0, vLead=v)
  sm = _SM(lead)
  CC = SimpleNamespace(longActive=True)
  CS = SimpleNamespace(out=SimpleNamespace(vEgo=v, gasPressed=False, brakePressed=False))
  return ext.update(CC, CS, sm, 0.3, op_gas, pitch, 55.0, False, v)


def test_pacing_gas_not_below_zero_downhill():
  r = _pacing(-0.5, 0.3)  # 5 % downhill: 0.2 + pitch = -0.3
  assert r.bp_long_used
  assert r.gas == 0.0
  assert not r.brake_actuate


def test_pacing_gas_cap_rises_uphill():
  assert _pacing(0.5, 1.0).gas == pytest.approx(0.7)


@pytest.mark.parametrize("button", ["CcAslButtnSetIncPress", "CcAslButtnSetDecPress", "CcAsllButtnResPress"])
def test_tja_press_never_while_driver_holds_a_cruise_button(monkeypatch, button):
  # create_button_msg zeroes the set/resume bits: a burst would split the driver's press in two
  assert _tja_press_frames(monkeypatch, True, driver_button=button) == []


def test_tja_press_never_inside_an_icbm_press(monkeypatch):
  assert _tja_press_frames(monkeypatch, True, governor_pressing=True) == []


def test_tja_press_never_inside_openpilot_resume(monkeypatch):
  # the RESUME branch matches only on BUTTONS_STEP frames; the frames between must not carry a TJA burst (Carbon)
  assert _tja_press_frames(monkeypatch, True, cc_resume=True) == []


@pytest.mark.parametrize("mode", ["res", "set"])
def test_tja_press_never_inside_own_resume_or_set_press(monkeypatch, mode):
  from opendbc.car.ford.icbm_pnw import SET_DIR
  assert _tja_press_frames(monkeypatch, True, own_press=SET_DIR if mode == "set" else "res") == []


def test_tja_press_never_skips_the_icbm_executor(monkeypatch):
  calls = []
  pressed = _tja_press_frames(monkeypatch, True, icbm_calls=calls)
  assert calls == list(range(330))  # every frame, the 4 Hz poll included
  assert len(pressed) == 30         # and the TJA press still goes out when ICBM does not press


def test_press_governor_reports_a_press_in_progress():
  from opendbc.car.ford.icbm_pnw import PRESS_FRAMES, PressGovernor
  g = PressGovernor()
  assert not g.pressing
  assert g.update(0, "dec") == "dec" and g.pressing
  assert g.update(PRESS_FRAMES - 1, "dec") == "dec" and g.pressing
  g.update(PRESS_FRAMES, "dec")
  assert not g.pressing


# ---------------------------------------------------------------- Rule 2: get_can_parsers probe

def test_can_parser_probe_failure_is_logged(monkeypatch):
  """Carbon 2026-12-21 (first review, finding 4): a failing DBC probe drops GPS, Pro Power, energy, cluster and
  traffic-sign messages for the drive; that must be logged, not swallowed."""
  from unittest import mock
  from opendbc.car.ford import carstate
  CP = _interface().CP
  monkeypatch.setattr(carstate.CarState, "GPS_MSGS", None)  # None + list raises inside the probe
  with mock.patch.object(carstate.carlog, "exception") as exc:
    parsers = carstate.CarState.get_can_parsers(CP)
  assert exc.call_count == 1 and "DBC probe failed" in exc.call_args[0][0]
  assert Bus.pt in parsers  # the car still starts


# ---------------------------------------------------------------- ipmarate2pnw

@pytest.mark.parametrize("car", [CAR.FORD_ESCAPE_MK4, CAR.FORD_F_150_LIGHTNING_MK1])  # CAN and CAN FD
def test_ipma_data_burst_does_not_teach_a_short_timeout(car):
  cp = interfaces[car].get_non_essential_params(car)
  cam = interfaces[car].CarState.get_can_parsers(cp)[Bus.cam]
  cam.vl["IPMA_Data"]  # as carstate reads it: registers the message only if get_can_parsers did not
  state = next(s for s in cam.message_states.values() if s.name == "IPMA_Data")
  assert not state.ignore_alive  # still required
  packer = CANPacker("ford_lincoln_base_pt")
  burst = {i * 8 for i in range(16)}                   # 12.5 Hz for 1.2 s, in 10 ms steps
  steady = {120 + i * 100 for i in range(1, 6)}        # then the normal 1 Hz
  for i in range(max(steady) + 1):
    t = 1_000_000_000 + i * 10_000_000
    cam.update([(t, [packer.make_can_msg("IPMA_Data", 2, {})] if i in burst | steady else [])])
    assert state.valid(t, False), f"IPMA_Data timed out at {i * 10} ms"
  assert not state.valid(t + 11_000_000_000, False)    # a camera that really stops is still an error
