import copy
import time
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs, create_button_events
from opendbc.car.battstatus_pnw import TESLA_FIELDS, BattStatus
from opendbc.car.carlog import carlog
from opendbc.car.holdoff_pnw import HoldOffGate
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.pnw_vehicle import PnwVehicle
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_THRESHOLD, TeslaFlags, TeslaLegacyParams, CAR, LEGACY_CARS

ButtonType = structs.CarState.ButtonEvent.Type


# steerdebounce2pnw: separate the EPS's engage-handover artifact from a real steering inhibit.
#
# The Tesla EPS reports EAC_INHIBITED for a few frames while it hands the rack over from
# EAC_AVAILABLE to EAC_ACTIVE at engage. carstate mapped ANY EAC_INHIBITED to steerFaultTemporary,
# which is a SOFT_DISABLE event -- so that artifact produced a "Steering Temporarily Unavailable"
# alert and an enabled->softDisabling->enabled flip at engage.
#
# The discriminator is the ERROR CODE, not the duration. Surveyed over ~18,600 EPAS frames across
# four segments (2026-09-03, archived under drives/2026-09-03/hotspot-drive-tesla/, decoder
# eac_runs.py): the only inhibited run near an engage was 4 frames carrying EAC_ERROR_IDLE -- the
# EPS saying "inhibited, no reason". Every real inhibit observed (2026-08-31 seg58, driver override)
# ran 19-20 frames and carried EAC_ERROR_HANDS_ON.
#
# So: a CODED inhibit is a real fault and is reported INSTANTLY, with no debounce and no added
# latency -- strictly better than delaying every inhibit as the first cut did. Only the UNCODED
# (IDLE) class, which is the artifact class, is filtered.
#
# The uncoded filter is a leaky counter rather than a consecutive count, on review: a consecutive
# count that resets on one clean frame means an uncoded inhibit flapping faster than the threshold
# is NEVER reported, however long it lasts. Rising 3 / decaying 1 makes anything above ~25% duty
# ratchet up instead of hiding, and holds the fault ~300 ms after the last inhibit rather than
# clearing on the first healthy sample (fail-safe for a fault flag is to hold, not to clear).
# 10 consecutive uncoded frames still reports at frame 10, i.e. ~100 ms.
EAC_IDLE_RISE = 3            # per uncoded-inhibit tick
EAC_IDLE_DECAY = 1           # per healthy tick
EAC_IDLE_REPORT = 30         # -> 10 consecutive uncoded ticks (~100 ms at the 100 Hz carState rate)
EAC_IDLE_CAP = 60            # bounds the hold to ~300 ms after the last uncoded inhibit


def next_steer_fault_temporary(count: int, inhibited: bool, err_idle: bool) -> tuple[bool, int]:
  """(report_fault, new_count) for steerFaultTemporary.

  `inhibited` = eacStatus is EAC_INHIBITED. `err_idle` = eacErrorCode is EAC_ERROR_IDLE (no reason
  given). A coded inhibit reports immediately and does not touch the counter.
  """
  if inhibited and not err_idle:
    return True, 0
  count = min(count + EAC_IDLE_RISE, EAC_IDLE_CAP) if inhibited else max(count - EAC_IDLE_DECAY, 0)
  return count >= EAC_IDLE_REPORT, count


# teslastalk2pnw: the speed-control stalk (STW_ACTN_RQ 0x45, chassis bus) as a driver-reachable "off".
#
# After teslamads2pnw a brake leaves the Raven steering with TACC in STANDBY, and a stalk CANCEL leaves
# DI_cruiseState in STANDBY too -- so from the steering-only state a cancel produces NO state change and the
# only exits were a firm steer or pull-then-push. The lever itself is readable and passive (read-only, no TX,
# no panda change: 0x45 already reaches carstate, TurnIndLvr_Stat is read from it on the Model X).
#
# WHAT THE LOGS PROVE (166 rlogs, 2026-08-31 .. 09-27; drives/2026-09-28/tesla-stalk-decode/DRIVE_REPORT.md):
#   SpdCtrlLvr_Stat raw value -> lever position -> observed effect on DI_cruiseState (0x368):
#     2  RWD     pull toward driver   STANDBY -> ENABLED (engage/resume) in 29 of 32 presses from STANDBY (the 3 others: 1 FAULT, 2 at 41 m/s)
#     1  FWD     push away            ENABLED -> STANDBY 10 ms after the frame, no brake, openpilot disabled 15 ms
#                                     after -- ONE press in the whole corpus, so "cancel" is proven for the ENGAGED
#                                     state by n=1; its effect from STANDBY is NOT observed (inferred: the lever
#                                     position is the sensor, independent of DI state).
#     4/8   UP_2ND/DN_2ND, 16/32 UP_1ST/DN_1ST   speed +/-: no state change while ENABLED.
#   The DBC's UP_1ST/DN_1ST are the speed-adjust detents, NOT cancel/engage as the feasibility doc guessed.
# Only FWD and RWD are emitted; every other value (speed detents, idle, SNA) reads as "no button".
# Byte 0 was 0x40 (idle) / 0x41 / 0x42 ... in every frame: the Inv bit (7) was never set, VSL_Enbl_Rq (6) always.
STALK_FWD = 1
STALK_RWD = 2
STALK_BUTTONS = {STALK_FWD: ButtonType.mainCruise, STALK_RWD: ButtonType.resumeCruise}


def stalk_button_code(raw: int) -> int:
  """The stalk value that becomes a ButtonEvent: FWD (1), RWD (2) or 0 for anything else."""
  raw = int(raw)
  return raw if raw in STALK_BUTTONS else 0


# tesladial2pnw: the distance dial of the stalk, DTR_Dist_Rq -> position. 255 = no value (~/gh/comma/docs/STALK.md)
DIAL_POSITIONS = {0: 1, 33: 2, 66: 3, 100: 4, 133: 5, 166: 6, 200: 7}
DIAL_MAX_AGE_NS = 1_000_000_000   # the frame comes at 10 Hz
DIAL_LOG_NS = 10_000_000_000      # at most one fault line in this time, and the wait before "never received" is logged

# usshold3pnw: PNW_sonarFront (0x20E), 25 Hz. Layout and idea: GitHub user davidadamjeff. Checked in 5.7 h of this car's logs (docs/pnw/USSHOLD2PNW.md)
SONAR_MAX_AGE_NS = 500_000_000
SONAR_START_NS = 10_000_000_000   # the wait before "never received" is logged
SONAR_NOTHING = 500               # cm
# What only one of the two sees counts only here. Both see a car that is farther away. Alone there: echoes of cars beside us, and once 16 cm on a free road
SONAR_ALONE = range(21, 201)      # cm


# teslastalk2pnw: the EPS refusal detector (Fable finding 2, CLAUDE.md Rule 2).
#
# Steering-only (MADS lateral through a brake) commands angle while DI_cruiseState is STANDBY. Whether the EPS
# ACCEPTS those commands in that state has never been observed on this car. If it does not, eacStatus stays
# AVAILABLE, nothing steers, and LatControlAngle's saturation uses steer_limited_by_safety on Tesla, so no alert
# ever fired. This turns "openpilot is commanding lateral alone and the EPS is not ACTIVE" into steerFaultTemporary
# (SOFT_DISABLE: with hands off >= 1.5 s it ends lateral-only, chime but no text; with the wheel touched it is
# steerTempUnavailableSilent and re-fires every 51 frames. The angle command stops within one frame either way).
#
# THRESHOLD, from the logs (166 rlogs, 482,584 frames with latActive, EPAS_sysStatus 0x370 at 100 Hz on bus 0):
# 31 latActive rising edges; eacStatus reached ACTIVE in 25-204 ms (median 43 ms, p99 159 ms); the longest run of
# consecutive latActive frames with eacStatus != ACTIVE anywhere in the corpus was 15 frames (0.15 s), 21 frames
# counting from the latActive edge. 50 frames (0.5 s) is > 3x the longest observed run. CAVEAT: every one of those
# runs is an engage handover or a driver override -- steering-only steady state has never been recorded.
EPS_REFUSAL_FRAMES = 50
EPS_LOG_HOLDOFF_FRAMES = 200   # teslastalk2b: 2 s at 100 Hz -- the log-line hold-off for a flapping verdict


def next_eps_refusal(count: int, lateral_only_commanded: bool, eac_active: bool) -> tuple[bool, int]:
  """(refused, new_count). Consecutive frames of "lateral-only commanded and eacStatus != ACTIVE"."""
  if not lateral_only_commanded or eac_active:
    return False, 0
  count = min(count + 1, EPS_REFUSAL_FRAMES)
  return count >= EPS_REFUSAL_FRAMES, count


# fsdguard2pnw: the Raven's stock Autosteer/FSD and openpilot must not both be selected (owner, 2026-11-23). Evidence:
# docs/pnw/FSDGUARD2PNW.md in openpilot. MCU_latControlEnable (0x218, chassis bus) is the setting on the car's screen: 0 = Traffic-Aware
# Cruise only, 1 = Autosteer or FSD. It comes every 0.5 s. 0x399 autopilotStatus is not used: it also reads 1 with FSD selected.
# The names are those of CarStatePnw.TeslaAutopilot in openpilot's custom.capnp. "unavailable" = not decoded on this car.
LAT_ENABLE_MAX_AGE_NS = 3_000_000_000


# teslagps2pnw: MCU_locationStatus (0x3D8) and UI_gpsVehicleSpeed (0x2F8), both at 1 Hz on the chassis bus, up to 27 s late after the car wakes up.
# No sky: the car computes its position from its wheels, HDOP reads 23.1 and the accuracy grows slowly (docs/pnw/TESLAGPS2PNW.md in openpilot)
GPS_SILENT_NS = 10_000_000_000    # this long without a frame is logged
GPS_VEL_MAX_AGE_NS = 2_500_000_000
GPS_MAX_ACCURACY = 20.            # m, 8.2 is the worst in 5 h of logs

# teslalimit2pnw: AutopilotStatus (0x399, 2 Hz) DAS_fusedSpeedLimit. The unit bit is in 0x2F8 (1 Hz)
LIMIT_MAX_AGE_NS = 2_000_000_000        # as SIGN_STALE_S of the Ford
LIMIT_UNIT_MAX_AGE_NS = 5_000_000_000
LIMIT_LOG_NS = 10_000_000_000           # at most one line in this time


def tesla_autopilot_state(lat_enable: int | None, steer_type: int | None) -> str:
  """None = no fresh frame. Only a fresh 0 of both is clean. The values 2 and 3 of the setting were never seen: missing."""
  if steer_type:
    return "stockSteering"
  if lat_enable == 1:
    return "selected"
  return "taccOnly" if lat_enable == 0 and steer_type == 0 else "missing"


def frame_fresh(cp, name: str) -> bool:
  """The parser's own alive check for one frame: received, and not older than its learned timeout (about 10 periods)."""
  return cp.message_states[cp.dbc.name_to_msg[name].address].valid(cp._last_update_nanos, False)


def _bms_msgs(dbc_name: str) -> list:
  """chargelog2pnw: the BattStatus messages this DBC has, with nan frequency (CANParser raises on an unknown name)."""
  from opendbc.can.parser import DBC as _DBC
  known = _DBC(dbc_name).name_to_msg
  return [(m, float("nan")) for m in sorted({f[0] for f in TESLA_FIELDS.values()}) if m in known]


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])

    if self.CP.carFingerprint in LEGACY_CARS:
      if self.CP.carFingerprint == CAR.TESLA_MODEL_S_HW3:
        CANBUS.chassis = 1
        CANBUS.radar = 5
      elif self.CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1, ):
        CANBUS.powertrain = CANBUS.party
        CANBUS.autopilot_powertrain = CANBUS.autopilot_party

      self.can_define_party = CANDefine(DBC[CP.carFingerprint][Bus.party])
      self.can_define_pt = CANDefine(DBC[CP.carFingerprint][Bus.pt])
      self.can_define_chassis = CANDefine(DBC[CP.carFingerprint][Bus.chassis])
      self.can_defines = {
        **self.can_define_party.dv,
        **self.can_define_pt.dv,
        **self.can_define_chassis.dv,
      }
      self.shifter_values = self.can_defines["DI_torque2"]["DI_gear"]
    else:
      self.shifter_values = self.can_define.dv["DI_systemStatus"]["DI_gear"]

    self.autopark = False
    self.autopark_prev = False
    self.cruise_enabled_prev = False

    self.hands_on_level = 0
    self.brake_fault = False
    self.eac_idle_cnt = 0        # steerdebounce2pnw: leaky counter for UNCODED inhibits only
    self.pnw = PnwVehicle(CP)    # teslastalk2pnw: capability view (no fingerprint checks in the feature code)
    self.gap_setting: int | None = None   # tesladial2pnw: 1 to 7, None = no valid value. card publishes it
    self._dial_why = ""          # tesladial2pnw: the fault that is in the log
    self._dial_start_ns: int | None = None
    self._dial_log_ns: int | None = None   # last fault line
    self._dial_bad_ns = 0                  # last time without a valid value
    self._ap_ok_ns = 0           # fsdguard2pnw: last time the setting was known
    self._ap_lost = False
    self._sonar_start_ns: int | None = None
    self._sonar_logged = False   # usshold3pnw: a missing message is logged once a drive
    self._cargps_params = None   # teslagps2pnw: opened at the first fix
    self._cargps_ts = 0          # last position frame, 0 = none yet
    self._cargps_start_ns = 0
    self._cargps_why: str | None = None   # the state that is in the log, "" = good
    self._cargps_err = 0
    self._limit_logged = ""      # teslalimit2pnw: the state that is in the log
    self._limit_log_ns = 0
    self._limit_err = 0
    self.stalk_prev = 0          # teslastalk2pnw: previous FWD/RWD/0 stalk code
    self.eps_refusal_cnt = 0     # teslastalk2pnw: consecutive lateral-only-commanded && !EAC_ACTIVE frames
    self.eps_refused = False     # teslastalk2pnw: the detector's verdict (card.py logs it)
    self.eps_log_gate = HoldOffGate(EPS_LOG_HOLDOFF_FRAMES, initial=False)  # teslastalk2b: log hold-off (not the verdict)
    self.eps_log_frame = 0
    self.eac_status_raw = None   # teslastalk2pnw: EPAS_eacStatus / eacErrorCode as last read, for the log record
    # chargelog2pnw: BMS SoC + lifetime kWh counters -> /dev/shm BattStatus. Only with the capability (HW3, the legacy
    # update path that reads the powertrain bus); elsewhere nothing is built and the ces_events record says "unsupported".
    self.batt = BattStatus(TESLA_FIELDS) if self.pnw.battery_status else None
    self.eac_error_raw = None
    # teslastalk2pnw: written by CarController.update every frame ("openpilot is commanding lateral WITHOUT being
    # fully engaged"); the carstate side cannot see carControl, and the detector needs to know it is the
    # steering-only state (not a normal engage, not a driver override) that is being judged.
    self.lat_only_commanded = False
    self.das_control = None

  def update_autopark_state(self, autopark_state: str, cruise_enabled: bool):
    autopark_now = autopark_state in ("ACTIVE", "COMPLETE", "SELFPARK_STARTED")
    if autopark_now and not self.autopark_prev and not self.cruise_enabled_prev:
      self.autopark = True
    if not autopark_now:
      self.autopark = False
    self.autopark_prev = autopark_now
    self.cruise_enabled_prev = cruise_enabled

  def update(self, can_parsers) -> structs.CarState:
    if self.CP.carFingerprint in LEGACY_CARS:
      return self.update_legacy(can_parsers)

    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp_party.vl["DI_speed"]["DI_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Gas pedal
    ret.gasPressed = cp_party.vl["DI_systemStatus"]["DI_accelPedalPos"] > 0

    # Brake pedal
    ret.brakePressed = cp_party.vl["ESP_status"]["ESP_driverBrakeApply"] == 2

    # Steering wheel
    epas_status = cp_party.vl["EPAS3S_sysStatus"]
    self.hands_on_level = epas_status["EPAS3S_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS3S_internalSAS"]
    ret.steeringRateDeg = -cp_ap_party.vl["SCCM_steeringAngleSensor"]["SCCM_steeringAngleSpeed"]
    ret.steeringTorque = -epas_status["EPAS3S_torsionBarTorque"]

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacStatus"].get(int(epas_status["EPAS3S_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    eac_error_code = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacErrorCode"].get(int(epas_status["EPAS3S_eacErrorCode"]), None)
    # steerdebounce2pnw: a CODED inhibit is a real fault -> reported instantly, no added latency.
    # Only the UNCODED (EAC_ERROR_IDLE) class -- the engage-handover artifact -- is filtered.
    # steerFaultPermanent (EAC_FAULT) and steeringDisengage below stay instant: the first is a real
    # rack fault, the second is the panda-mirrored hard override. Neither may be delayed.
    ret.steerFaultTemporary, self.eac_idle_cnt = next_steer_fault_temporary(
      self.eac_idle_cnt, eac_status == "EAC_INHIBITED", eac_error_code == "EAC_ERROR_IDLE")

    # FSD disengages using union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    ret.steeringDisengage = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")

    # Cruise state
    cruise_state = self.can_define.dv["DI_state"]["DI_cruiseState"].get(int(cp_party.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)

    autopark_state = self.can_define.dv["DI_state"]["DI_autoparkState"].get(int(cp_party.vl["DI_state"]["DI_autoparkState"]), None)
    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")
    self.update_autopark_state(autopark_state, cruise_enabled)

    # Match panda safety cruise engaged logic
    ret.cruiseState.enabled = cruise_enabled and not self.autopark
    if speed_units == "KPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS, 1e-3)
    elif speed_units == "MPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS, 1e-3)
    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cp_party.vl["ESP_B"]["ESP_vehicleStandstillSts"] == 1
    ret.accFaulted = cruise_state == "FAULT"

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_define.dv["DI_systemStatus"]["DI_gear"].get(int(cp_party.vl["DI_systemStatus"]["DI_gear"]), "DI_GEAR_INVALID")]

    # Doors
    ret.doorOpen = cp_party.vl["UI_warning"]["anyDoorOpen"] == 1

    # Blinkers
    ret.leftBlinker = cp_party.vl["UI_warning"]["leftBlinkerBlinking"] in (1, 2)
    ret.rightBlinker = cp_party.vl["UI_warning"]["rightBlinkerBlinking"] in (1, 2)

    # Seatbelt
    ret.seatbeltUnlatched = cp_party.vl["UI_warning"]["buckleStatus"] != 1

    # Blindspot
    ret.leftBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearLeft"] != 0
    ret.rightBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearRight"] != 0

    # AEB
    ret.stockAeb = cp_ap_party.vl["DAS_control"]["DAS_aebEvent"] == 1

    # LKAS
    ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] == 2  # LANE_KEEP_ASSIST

    # Stock Autosteer should be off (includes FSD)
    # TODO: find for TESLA_MODEL_X and HW2.5 vehicles
    if not (self.CP.flags & TeslaFlags.MISSING_DAS_SETTINGS):
      ret.invalidLkasSetting = cp_ap_party.vl["DAS_settings"]["DAS_autosteerEnabled"] != 0

    # Buttons # ToDo: add Gap adjust button

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_party.vl["DAS_control"])

    return ret

  def update_legacy(self, can_parsers) -> structs.CarState:
    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    cp_pt = can_parsers[Bus.pt]
    cp_ap_pt = can_parsers[Bus.ap_pt]
    cp_chassis = can_parsers[Bus.chassis]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp_chassis.vl["ESP_B"]["ESP_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Gas pedal
    ret.gasPressed = cp_pt.vl["DI_torque1"]["DI_pedalPos"] > 0

    # Brake pedal
    # 1 is released, 2 is applied. The others are no pedal state: as in the panda (tesla_legacy.h) they end the speed control like
    # a brake, and steering too, which may survive a real brake press only
    brake_status = int(cp_chassis.vl["BrakeMessage"]["driverBrakeStatus"])
    brake_fault = brake_status not in (1, 2) and cp_chassis.ts_nanos["BrakeMessage"]["driverBrakeStatus"] != 0
    ret.brakePressed = brake_status == 2 or brake_fault
    if brake_fault != self.brake_fault:
      self.brake_fault = brake_fault
      carlog.error(f"brake pedal status {'has no valid value' if brake_fault else 'valid again'}: driverBrakeStatus={brake_status}")

    # teslayaw2pnw: yaw rate (rad/s, positive = LEFT / counter-clockwise, the Ford convention controlsd's
    # kActl = yawRate / vEgo expects). Without this carState.yawRate stayed at the capnp default 0.0, so every
    # yaw-derived steering number on the Raven (kActl, achLat, peakAchLat, kErr) was a confident zero.
    # Same frame the brake bit above rides on (0x20a on the chassis bus, 50 Hz): bits 32..43 LE, raw 2000 = 0.
    # The upper nibble of byte 5 is a separate 4-bit counter (steps by 1 on every frame), so the field is exactly
    # 12 bits. Verified on 7 Raven rlogs (2026-08-31 .. 09-07) against livePose.angularVelocityDevice.z (NEGATED:
    # the device frame is z-down) and the steering-angle sign -- see the teslayaw2pnw commit message.
    # HW3 only: that is the only platform it was measured on. Every other Tesla keeps the default, and the
    # pnw capability view (PnwVehicle.yaw_rate_source) tells telemetry that 0.0 there is no reading.
    # A missing BrakeMessage is not hidden here: the parser alive-checks it (brakePressed already reads it), so
    # its loss surfaces as a CAN error rather than as a frozen yaw rate.
    if self.CP.carFingerprint == CAR.TESLA_MODEL_S_HW3:
      ret.yawRate = cp_chassis.vl["BrakeMessage"]["ESP_yawRate"]

    # Steering wheel
    if self.CP.carFingerprint == CAR.TESLA_MODEL_S_HW3:
      epas_status = cp_party.vl["EPAS_sysStatus"]
    else:
      epas_status = cp_chassis.vl["EPAS_sysStatus"]
    self.hands_on_level = epas_status["EPAS_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS_internalSAS"]
    ret.steeringRateDeg = -cp_chassis.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]
    ret.steeringTorque = -epas_status["EPAS_torsionBarTorque"]

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"].get(int(epas_status["EPAS_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    eac_error_code = self.can_defines["EPAS_sysStatus"]["EPAS_eacErrorCode"].get(int(epas_status["EPAS_eacErrorCode"]), None)
    # steerdebounce2pnw: a CODED inhibit is a real fault -> reported instantly, no added latency.
    # Only the UNCODED (EAC_ERROR_IDLE) class -- the engage-handover artifact -- is filtered.
    # steerFaultPermanent (EAC_FAULT) and steeringDisengage below stay instant: the first is a real
    # rack fault, the second is the panda-mirrored hard override. Neither may be delayed.
    ret.steerFaultTemporary, self.eac_idle_cnt = next_steer_fault_temporary(
      self.eac_idle_cnt, eac_status == "EAC_INHIBITED", eac_error_code == "EAC_ERROR_IDLE")
    # teslastalk2pnw: EPS not following a lateral-only command -> the same steerFaultTemporary path.
    if self.pnw.eps_refusal_alert:
      self.eac_status_raw, self.eac_error_raw = int(epas_status["EPAS_eacStatus"]), int(epas_status["EPAS_eacErrorCode"])
      refused, self.eps_refusal_cnt = next_eps_refusal(self.eps_refusal_cnt, self.lat_only_commanded,
                                                       eac_status == "EAC_ACTIVE")
      # teslastalk2b: the verdict can flip every ~0.51 s (wheel touched -> steerTempUnavailableSilent re-fires); the log
      # line is held off to once per EPS_LOG_HOLDOFF_FRAMES with the suppressed flips counted. The verdict is untouched.
      self.eps_log_frame += 1
      out = self.eps_log_gate.step(refused, self.eps_log_frame)
      if out is not None:
        n = f" ({out[1]} flips suppressed)" if out[1] else ""
        if refused and out[1] == 0:
          carlog.error(f"teslastalk2pnw: EPS REFUSAL -- lateral-only commanded {EPS_REFUSAL_FRAMES} frames, eacStatus={eac_status} errorCode={eac_error_code}")
        elif refused:
          carlog.error(f"teslastalk2pnw: EPS REFUSAL{n} -- now refused, eacStatus={eac_status} errorCode={eac_error_code}")
        else:
          carlog.error(f"teslastalk2pnw: EPS refusal cleared{n}")
      self.eps_refused = refused
      ret.steerFaultTemporary = ret.steerFaultTemporary or refused
    ret.steerFaultTemporary = ret.steerFaultTemporary or brake_fault

    # FSD disengages using union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    ret.steeringDisengage = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")

    # Cruise state
    cruise_state = self.can_defines["DI_state"]["DI_cruiseState"].get(int(cp_chassis.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_defines["DI_state"]["DI_speedUnits"].get(int(cp_chassis.vl["DI_state"]["DI_speedUnits"]), None)

    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")

    # Match panda safety cruise engaged logic
    ret.cruiseState.enabled = cruise_enabled
    if speed_units == "KPH":
      ret.cruiseState.speed = max(cp_chassis.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS, 1e-3)
    elif speed_units == "MPH":
      ret.cruiseState.speed = max(cp_chassis.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS, 1e-3)
    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cruise_state == "STANDSTILL"
    ret.accFaulted = cruise_state == "FAULT"

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_defines["DI_torque2"]["DI_gear"].get(int(cp_chassis.vl["DI_torque2"]["DI_gear"]), "DI_GEAR_INVALID")]

    # Doors
    DOORS = ["DOOR_STATE_FL", "DOOR_STATE_FR", "DOOR_STATE_RL", "DOOR_STATE_RR", "DOOR_STATE_FrontTrunk", "BOOT_STATE"]
    ret.doorOpen = any((self.can_defines["GTW_carState"][door].get(int(cp_chassis.vl["GTW_carState"][door]), "OPEN") == "OPEN") for door in DOORS)

    # Blinkers
    if self.CP.carFingerprint == CAR.TESLA_MODEL_X_HW1:
      ret.leftBlinker = cp_chassis.vl["STW_ACTN_RQ"]["TurnIndLvr_Stat"] == 1
      ret.rightBlinker = cp_chassis.vl["STW_ACTN_RQ"]["TurnIndLvr_Stat"] == 2
    else:
      ret.leftBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorLStatus"] == 1
      ret.rightBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorRStatus"] == 1

    # Seatbelt
    if self.CP.flags & TeslaLegacyParams.NO_SDM1:
      ret.seatbeltUnlatched = cp_chassis.vl["RCM_status"]["RCM_buckleDriverStatus"] != 1
    else:
      ret.seatbeltUnlatched = cp_chassis.vl["SDM1"]["SDM_bcklDrivStatus"] != 1

    # Blindspot (bsm2pnw) — Tesla's own rear blind-spot warning (computed by the Autopilot computer
    # from the rear repeater cameras + ultrasonics), broadcast as AutopilotStatus (0x399) on the
    # chassis bus. 2-bit fields: 0=NO_WARNING, 1/2=WARNING, 3=SNA. Only an actual warning counts as
    # occupied; 0/SNA read as clear, so behaviour degrades to the pre-BSM baseline if the car stops
    # emitting warnings. The message is EXPLICITLY subscribed in get_can_parsers (HW3 only), so a
    # total loss of 0x399 surfaces as a CAN error instead of a silent always-clear — a silent clear
    # would defeat the DesireHelper lane-change gate while looking protected.
    if self.CP.carFingerprint == CAR.TESLA_MODEL_S_HW3:
      bsm = cp_chassis.vl["AutopilotStatus"]
      ret.leftBlindspot = bsm["DAS_blindSpotRearLeft"] in (1, 2)
      ret.rightBlindspot = bsm["DAS_blindSpotRearRight"] in (1, 2)

    # AEB
    ret.stockAeb = cp_ap_pt.vl["DAS_control"]["DAS_aebEvent"] == 1

    # LKAS
    ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] == 2  # LANE_KEEP_ASSIST
    if self.pnw.fsd_guard:
      self.tesla_autopilot = self._read_autopilot(cp_chassis, cp_ap_party)

    # Stock Autosteer should be off (includes FSD)
    # ret.invalidLkasSetting = cp_ap_party.vl["DAS_settings"]["DAS_autosteerEnabled"] != 0

    # Buttons
    # teslastalk2pnw: the speed-control stalk. FWD (push) -> mainCruise, RWD (pull) -> resumeCruise; see the
    # STALK_* notes above for what the logs prove. selfdrived turns a mainCruise press while steering-only into
    # "everything off"; a resumeCruise press cancels a pending off-request (the pull re-engages).
    if self.pnw.stalk_cruise_buttons:
      # F3 (Fable): a set Inv bit (bit 7, "SpdCtrlLvrStat_Inv") means the lever value is not valid -> no button.
      # Never set in 95,479 logged frames; this only makes the decode honour the flag.
      inv = cp_chassis.vl["STW_ACTN_RQ"]["SpdCtrlLvrStat_Inv"]
      stalk = 0 if inv else stalk_button_code(cp_chassis.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"])
      ret.buttonEvents = create_button_events(stalk, self.stalk_prev, STALK_BUTTONS)
      self.stalk_prev = stalk

    if self.pnw.dial_gap:
      self.gap_setting = self._read_dial(cp_chassis)
    if self.pnw.front_sonar:
      self.front_sonar = self._read_sonar(cp_chassis)
    if self.pnw.car_gps:
      self._publish_car_gps(cp_chassis)
    if self.pnw.camera_speed_limit:
      self.speed_limit_sign, self.speed_limit_sign_status = self._read_speed_limit(cp_chassis, speed_units)

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_pt.vl["DAS_control"])

    if self.batt is not None:
      self.batt.update(cp_pt)   # chargelog2pnw: telemetry only, never raises

    return ret

  def _read_autopilot(self, cp_chassis, cp_ap_party) -> str:
    """fsdguard2pnw: who may steer. 0x218 is not alive-checked by can_valid, so its age counts here. "missing" for 3 s is logged, and its end."""
    ts, now = cp_chassis.ts_nanos["MCU_chassisControl"]["MCU_latControlEnable"], cp_chassis._last_update_nanos
    fresh = ts != 0 and now - ts <= LAT_ENABLE_MAX_AGE_NS
    lat_enable = int(cp_chassis.vl["MCU_chassisControl"]["MCU_latControlEnable"]) if fresh else None
    steer_type = int(cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"])
    state = tesla_autopilot_state(lat_enable, steer_type if frame_fresh(cp_ap_party, "DAS_steeringControl") else None)

    if state != "missing" or self._ap_ok_ns == 0:   # 0 = before the first CAN batch
      self._ap_ok_ns = now
    lost = now - self._ap_ok_ns > LAT_ENABLE_MAX_AGE_NS
    if lost != self._ap_lost:
      self._ap_lost = lost
      carlog.warning(f"fsdguard2pnw: the Autosteer/FSD setting is {'missing, openpilot cannot start' if lost else 'known again'}: " +
                   f"state={state} MCU_latControlEnable (0x218)={lat_enable} fresh={fresh}, 0x488 type={steer_type}")
    return state

  def _read_dial(self, cp) -> int | None:
    """tesladial2pnw: 1 to 7, or None with the reason in the log, as ford/carstate.py _read_gap_setting. The age counts: a frame that never
    came reads 0 = position 1. "valid again" comes after DIAL_LOG_NS without a fault, so the next fault after it is always logged."""
    raw, ts, now = int(cp.vl["STW_ACTN_RQ"]["DTR_Dist_Rq"]), cp.ts_nanos["STW_ACTN_RQ"]["DTR_Dist_Rq"], cp._last_update_nanos
    why = "never received" if ts == 0 else "older than 1 s" if now - ts > DIAL_MAX_AGE_NS else "" if raw in DIAL_POSITIONS else f"value {raw}"
    if now != 0:   # 0 = before the first CAN batch
      if self._dial_start_ns is None:
        self._dial_start_ns = now
      if why:
        self._dial_bad_ns = now
        wait_from = self._dial_start_ns if why == "never received" else self._dial_log_ns
        if why != self._dial_why and (wait_from is None or now - wait_from >= DIAL_LOG_NS):
          self._dial_why, self._dial_log_ns = why, now
          carlog.warning(f"tesladial2pnw: DTR_Dist_Rq (0x45) {why}: no distance setting from the car")
      elif self._dial_why and now - self._dial_bad_ns >= DIAL_LOG_NS:
        self._dial_why = ""
        carlog.warning(f"tesladial2pnw: DTR_Dist_Rq (0x45) valid again: position {DIAL_POSITIONS[raw]}")
    return None if why else DIAL_POSITIONS[raw]

  def _read_sonar(self, cp) -> float:
    """usshold3pnw: m, the nearer one of the two front centre sensors. inf = nothing in their range, NaN = no message (logged once)."""
    ts, now = cp.ts_nanos["PNW_sonarFront"]["sonarFront2"], cp._last_update_nanos
    if ts == 0 or now - ts > SONAR_MAX_AGE_NS:
      if self._sonar_start_ns is None and now != 0:   # 0 = before the first CAN batch
        self._sonar_start_ns = now
      if not self._sonar_logged and now != 0 and (ts != 0 or now - self._sonar_start_ns >= SONAR_START_NS):
        self._sonar_logged = True
        carlog.warning(f"usshold3pnw: PNW_sonarFront (0x20E) {'never received' if ts == 0 else 'older than 0.5 s'}: the front sensors hold no start")
      return float("nan")
    a, b = sorted(int(cp.vl["PNW_sonarFront"][s]) or SONAR_NOTHING for s in ("sonarFront2", "sonarFront3"))   # 0 was never seen
    cm = b if b >= SONAR_NOTHING and a not in SONAR_ALONE else a
    return float("inf") if cm >= SONAR_NOTHING else cm / 100

  def _publish_car_gps(self, cp) -> None:
    """teslagps2pnw: the car's own GPS fix to /dev/shm CarGps, at each new position frame. The keys are those of ford/carstate.py _publish_car_gps.
    A bad fix is not published: after 2.5 s without one mapd_configd uses the comma's GPS. Never raises: that would take down card."""
    try:
      now, ts = cp._last_update_nanos, cp.ts_nanos["MCU_locationStatus"]["MCU_latitude"]
      if ts == self._cargps_ts:
        self._cargps_start_ns = self._cargps_start_ns or now
        if now - max(ts, self._cargps_start_ns) > GPS_SILENT_NS:
          self._log_car_gps("never received" if ts == 0 else "no message for 10 s")
        return
      self._cargps_ts = ts
      pos, vel = cp.vl["MCU_locationStatus"], cp.vl["UI_gpsVehicleSpeed"]
      vel_ts = cp.ts_nanos["UI_gpsVehicleSpeed"]["UI_gpsVehicleHeading"]
      if pos["MCU_latitude"] == 0 or pos["MCU_longitude"] == 0:
        why = "position is zero"
      elif not 0 < pos["MCU_gpsAccuracy"] <= GPS_MAX_ACCURACY:
        why = "accuracy is zero or worse than 20 m"
      elif vel_ts == 0 or now - vel_ts > GPS_VEL_MAX_AGE_NS:
        why = "no fresh speed and heading (0x2F8)"
      elif vel["UI_gpsNmeaMIA"] or vel["UI_gpsVehicleHeading"] > 360 or vel["UI_gpsVehicleSpeed"] > 250:
        why = "speed and heading (0x2F8) are not valid"
      else:
        why = ""
        if self._cargps_params is None:
          from openpilot.common.params import Params
          self._cargps_params = Params("/dev/shm/params")
        self._cargps_params.put("CarGps", {
          "lat": round(pos["MCU_latitude"], 6),
          "lon": round(pos["MCU_longitude"], 6),
          "hdg": round(vel["UI_gpsVehicleHeading"], 1),
          "spd": round(vel["UI_gpsVehicleSpeed"] * CV.KPH_TO_MPH, 1),   # MPH, as the Ford
          "hdop": round(vel["UI_gpsHDOP"], 1),
          "acc": round(pos["MCU_gpsAccuracy"], 1),
          "ts": round(time.time(), 2),
          "age": round((now - ts) / 1e9, 2),   # s since the position frame came
        })
      self._log_car_gps(why)
    except Exception:
      self._cargps_err += 1
      if self._cargps_err == 1 or self._cargps_err % 300 == 0:
        carlog.exception("teslagps2pnw: CarGps publish failed (%d so far), the maps use the comma's GPS", self._cargps_err)

  def _log_car_gps(self, why: str) -> None:
    if why != self._cargps_why:
      self._cargps_why = why
      carlog.warning(f"teslagps2pnw: the car's GPS (0x3D8) is {'not used: ' + why if why else 'good'}")

  def _read_speed_limit(self, cp, cluster_units) -> tuple[float, str]:
    """teslalimit2pnw: (the car's own speed limit in mph, status), for the fields of the Ford's sign camera. In effect it is the car's MAP: the camera
    part (DAS_visionOnlySpeedLimit) never had a value in 5 h of logs. Only mph was ever seen, so with any other or no unit there is no limit.
    Never raises: that would take down card."""
    value, status, why = 0., "stale", "no fresh 0x399"
    try:
      now = cp._last_update_nanos
      ts, unit_ts = cp.ts_nanos["AutopilotStatus"]["DAS_fusedSpeedLimit"], cp.ts_nanos["UI_gpsVehicleSpeed"]["UI_mapSpeedLimitUnits"]
      if now - ts <= LIMIT_MAX_AGE_NS:
        raw = cp.vl["AutopilotStatus"]["DAS_fusedSpeedLimit"]
        if now - unit_ts > LIMIT_UNIT_MAX_AGE_NS:
          why = "the unit is not known (0x2F8)"
        elif cp.vl["UI_gpsVehicleSpeed"]["UI_mapSpeedLimitUnits"] != 0 or cluster_units != "MPH":
          why = "the unit is not mph"
        elif 0 < raw < 155:   # 0 = unknown, 155 = none
          value, status, why = raw, "valid", f"{raw:.0f} mph"
        else:
          status, why = "noLimit", "the car has no limit"
      self._limit_log_ns = self._limit_log_ns or now   # no line in the first 10 s: the frames come late when the car wakes up
      if why != self._limit_logged and now - self._limit_log_ns >= LIMIT_LOG_NS:
        self._limit_logged, self._limit_log_ns = why, now
        carlog.warning(f"teslalimit2pnw: speed limit of the car: {why} ({status})")
    except Exception:
      self._limit_err += 1
      if self._limit_err == 1 or self._limit_err % 6000 == 0:
        carlog.exception("teslalimit2pnw: speed limit decode failed (%d so far), only the map counts", self._limit_err)
      return 0., "stale"
    return value, status

  @staticmethod
  def get_can_parsers(CP):
    if CP.carFingerprint in LEGACY_CARS:
      return {
        Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
        Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.autopilot_party),
        # chargelog2pnw: the BMS energy frames, nan frequency = NOT alive-checked (telemetry must never make the car
        # undriveable). Only where the pt DBC has them (tesla_powertrain: HW2/HW3); elsewhere BattStatus turns off, logged.
        Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], _bms_msgs(DBC[CP.carFingerprint][Bus.pt]), CANBUS.powertrain),
        Bus.ap_pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CANBUS.autopilot_powertrain),
        # bsm2pnw: explicitly subscribe AutopilotStatus (0x399, blind-spot) on the HW3 Raven so its
        # absence trips can_valid (CAN error) instead of silently reading as "no blindspot". freq=0
        # keeps the parser's learned-frequency timeout (same as every other legacy message).
        # usshold3pnw, fsdguard2pnw, teslagps2pnw: nan frequency = not alive-checked, a missing 0x20E, 0x218, 0x3D8 or 0x2F8 must never be a
        # CAN error. All are named here, because an index of an unknown message registers it alive-checked.
        Bus.chassis: CANParser(DBC[CP.carFingerprint][Bus.chassis],
                               [("AutopilotStatus", 0), ("PNW_sonarFront", float("nan")),
                                ("MCU_chassisControl", float("nan")), ("MCU_locationStatus", float("nan")),
                                ("UI_gpsVehicleSpeed", float("nan"))] if CP.carFingerprint == CAR.TESLA_MODEL_S_HW3 else [],
                               CANBUS.chassis if CP.carFingerprint == CAR.TESLA_MODEL_S_HW3 else CANBUS.party),
      }

    return {
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
      Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.autopilot_party)
    }
