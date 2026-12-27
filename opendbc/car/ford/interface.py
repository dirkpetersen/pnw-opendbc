import numpy as np
from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.radar_interface import RadarInterface
from opendbc.car.ford.values import CarControllerParams, DBC, Ecu, FordFlags, RADAR, FordSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.pnw_vehicle import PnwVehicle

TransmissionType = structs.CarParams.TransmissionType


def lka_fallback_allowed() -> bool:
  """lkafwd2pnw: the driver toggle "Allow Ford lane keeping as fallback" (AllowFordLkaFallback, default OFF).
  Read once at car init: it becomes safety-param bit LKA_FALLBACK, so it takes effect at the next drive start.
  A failed read keeps it OFF (today's behaviour: openpilot always sends its own Lane_Assist_Data1) and is logged."""
  try:
    from openpilot.common.params import Params
    return bool(Params().get_bool("AllowFordLkaFallback"))
  except Exception:
    carlog.exception("lkafwd2pnw: AllowFordLkaFallback unreadable, Ford lane keeping fallback stays OFF")
    return False


def lane_change_display_enabled() -> bool:
  """lanechgui2pnw: opt-out toggle "No Lane Change Display" (DisableFordLaneChangeDisplay, default OFF = display on).
  Read once at car init: it becomes safety-param bit LANE_CHANGE_UI, so it takes effect at the next drive start.
  A failed read leaves the bit off: the camera's own frame reaches the cluster, as on a stock truck. Logged."""
  try:
    from openpilot.common.params import Params
    return not Params().get_bool("DisableFordLaneChangeDisplay")
  except Exception:
    carlog.exception("lanechgui2pnw: DisableFordLaneChangeDisplay unreadable, the cluster lane-change display stays stock")
    return False


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.low, structs.CarState.GearShifter.manumatic)

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    # PCM doesn't allow acceleration near cruise_speed,
    # so limit limits of pid to prevent windup
    ACCEL_MAX_VALS = [CarControllerParams.ACCEL_MAX, 0.2]
    ACCEL_MAX_BP = [cruise_speed - 2., cruise_speed - .4]
    return CarControllerParams.ACCEL_MIN, np.interp(current_speed, ACCEL_MAX_BP, ACCEL_MAX_VALS)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "ford"

    ret.radarUnavailable = Bus.radar not in DBC[candidate]
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 1.0
    ret.steerAtStandstill = True

    # fordregen2pnw (2026-07-13): Ford long control was feedforward + a PURE INTEGRATOR (kp unset =0,
    # ki=0.5). On the F-150 Lightning (EV), a gentle lift command produces strong REGEN decel that the
    # long path doesn't model; the pure-integral loop then winds up on the -aEgo error and re-adds
    # throttle -> a jolt-then-accelerate limit cycle while following (planner aTarget stays smooth
    # ~+0.2 but actuator/aEgo swing 0..+0.95 / -0.87, live-measured). Add proportional damping (kp) and
    # trim the integral so the loop tracks instead of winding up. FORD-ONLY (this is the ford tuning);
    # Tesla untouched. See docs/FORDREGEN2PNW.md. (Fix B = a regen gas-bias, sized from the rlog.)
    # port0113: upstream deprecated kp in CarParams, so the kp of 0.2 comes from openpilot's pnw_vehicle.py
    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.3]

    if not ret.radarUnavailable and DBC[candidate][Bus.radar] == RADAR.DELPHI_MRR:
      # average of 33.3 Hz radar timestep / 4 scan modes = 60 ms
      # MRR_Header_Timestamps->CAN_DET_TIME_SINCE_MEAS reports 61.3 ms
      ret.radarDelay = 0.06

    CAN = CanBus(fingerprint=fingerprint)
    cfgs = [get_safety_config(structs.CarParams.SafetyModel.ford)]
    if CAN.main >= 4:
      cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
    ret.safetyConfigs = cfgs

    ret.alphaLongitudinalAvailable = ret.radarUnavailable
    if alpha_long or not ret.radarUnavailable:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.LONG_CONTROL.value
      ret.openpilotLongitudinalControl = True

    if ret.flags & FordFlags.CANFD:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.CANFD.value
      if lka_fallback_allowed():
        ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.LKA_FALLBACK.value
      if PnwVehicle(ret).lane_change_display and lane_change_display_enabled():
        ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.LANE_CHANGE_UI.value

      # TRON (SecOC) platforms are not supported.
      # LateralMotionControl2 (0x3d6) and ACCDATA (0x186) are 16 bytes on SecOC platforms, 8 bytes
      # otherwise. fordsecoc2pnw: flag SecOC only when a message is actually PRESENT at a non-8-byte
      # size (the genuine TRON signature). An ABSENT message means "ADAS camera not captured within
      # the ~1 s CAN fingerprint window" (boot/ignition race), NOT SecOC — the old `.get(addr) != 8`
      # also matched None and intermittently dashcam-locked the F-150 Lightning with a correct
      # fingerprint (FORD_SECOC2XNOR.md; recurred live 2026-07-11). Real SecOC cars are still caught.
      cam = fingerprint[CAN.camera]
      if len(cam):
        secoc = (0x3d6 in cam and cam[0x3d6] != 8) or (0x186 in cam and cam[0x186] != 8)
        if secoc:
          carlog.error('dashcamOnly: SecOC is unsupported')
          ret.dashcamOnly = True
    else:
      # Lock out if the car does not have needed lateral and longitudinal control APIs.
      # Note that we also check CAN for adaptive cruise, but no known signal for LCA exists
      pscm_config = next((fw for fw in car_fw if fw.ecu == Ecu.eps and b'\x22\xDE\x01' in fw.request), None)
      if pscm_config:
        if len(pscm_config.fwVersion) != 24:
          carlog.error('dashcamOnly: Invalid EPS FW version')
          ret.dashcamOnly = True
        else:
          config_tja = pscm_config.fwVersion[7]  # Traffic Jam Assist
          config_lca = pscm_config.fwVersion[8]  # Lane Centering Assist
          if config_tja != 0xFF or config_lca != 0xFF:
            carlog.error('dashcamOnly: Car lacks required lateral control APIs')
            ret.dashcamOnly = True

    # Auto Transmission: 0x732 ECU or Gear_Shift_by_Wire_FD1
    found_ecus = [fw.ecu for fw in car_fw]
    if Ecu.shiftByWire in found_ecus or 0x5A in fingerprint[CAN.main] or docs:
      ret.transmissionType = TransmissionType.automatic
    else:
      ret.transmissionType = TransmissionType.manual
      ret.minEnableSpeed = 20.0 * CV.MPH_TO_MS

    # BSM: Side_Detect_L_Stat, Side_Detect_R_Stat
    # TODO: detect bsm in car_fw?
    if 0x3A6 in fingerprint[CAN.main] and 0x3A7 in fingerprint[CAN.main]:
      ret.flags |= FordFlags.HAS_BSM.value

    # LCA can steer down to zero
    ret.minSteerSpeed = 0.

    ret.autoResumeSng = ret.minEnableSpeed == -1.
    ret.centerToFront = ret.wheelbase * 0.44
    return ret
