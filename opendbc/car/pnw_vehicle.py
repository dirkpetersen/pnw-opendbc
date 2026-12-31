"""
pnw_vehicle (opendbc side) — capability view over CarParams for pnw features living in opendbc.

Same rule as the openpilot-layer selfdrive/controls/lib/pnw_vehicle.py (driver directive
2026-07-11): feature code asks about CAPABILITIES, never about fingerprints. This module is the
opendbc-importable mirror (opendbc cannot import openpilot.*); keep the two in sync when adding
cars. Pure + defensive: works with structs.CarParams or None.
"""

from opendbc.car.carlog import carlog


class PnwVehicle:
  def __init__(self, CP):
    fp = str(getattr(CP, 'carFingerprint', '') or '') if CP is not None else ''

    # openpilot owns gas/brake (op-long / alpha-long active)
    self.op_long: bool = bool(getattr(CP, 'openpilotLongitudinalControl', False)) if CP is not None else False

    # stock-ACC set-speed steering via SET +/- taps on the SCCM stream (icbm_pnw executor)
    self.stock_acc_buttons: bool = fp == "FORD_F_150_LIGHTNING_MK1"

    # speedadjust-exec2pnw: the ONE generic capability that gates the shared stock-ACC button-tap
    # executor (icbm_pnw.py) — true whenever this car has stock-ACC buttons AND openpilot does NOT
    # own longitudinal. Car-agnostic by construction (no per-feature fingerprint checks): ANY
    # car-agnostic pnw brain that publishes a {target, ceiling, ts, dir?} mem-param gets slowdowns
    # for free on any car declaring this capability, arbitrated against every other live brain's
    # command by icbm_pnw.arbitrate() — the executor has no notion of "which feature" asked. Today
    # only the Lightning declares it; the fingerprint check lives HERE ONLY (pnw_vehicle's whole job),
    # never in feature/brain code (ces_pnw.py, speedadjust_controller.py, icbm_pnw.py all read only
    # this boolean).
    self.button_management: bool = self.stock_acc_buttons and not self.op_long

    # icbm2pnw: back-compat alias — same condition, kept in case anything still names it `icbm`
    # specifically (the curve brain's own capability reads, e.g. icbm_map_scale/icbm_firm_decel
    # below, are already unconditional / neutral-by-default and don't depend on this alias).
    self.icbm: bool = self.button_management

    # speedadjust-exec2pnw: same capability under the feature's own name too, for any call site that
    # wants to name the feature rather than the umbrella mechanism.
    self.speedadjust_buttons: bool = self.button_management

    # madsresume2pnw: openpilot may tap the stock ACC's RESUME button once, on the driver's behalf,
    # after a MADS brake press left it steering-only. Requires BOTH the stock-ACC button hardware
    # path (button_management -- same 0x083 SCCM frame the SET+/- taps ride on, already
    # TX-allowlisted) AND the MADS lateral authority itself, since the whole feature only exists in
    # the brake-induced lateral-only state MADS creates. Mirrors the openpilot-side
    # selfdrive/controls/lib/pnw_vehicle.py `mads_resume`; the fingerprint check lives HERE ONLY.
    # The brain (selfdrive/controls/lib/madsresume_pnw.py) additionally refuses to publish at all
    # unless madsState.available is true, i.e. unless the flashed panda actually carries MADS.
    #
    # teslamads2pnw: the Raven (internal HW3 panda) joins. Its brake press drops DI_cruiseState to STANDBY
    # while the EPS keeps accepting lateral (EAC goes AVAILABLE, not INHIBITED; drives/2026-09-28/
    # tesla-brake-census -- brake is ~55% of Raven disengages). mads_resume stays False for it:
    # button_management needs stock_acc_buttons, which the Raven does not have.
    self.mads_lateral: bool = fp in ("FORD_F_150_LIGHTNING_MK1", "TESLA_MODEL_S_HW3")
    self.mads_resume: bool = self.button_management and self.mads_lateral

    # teslastalk2pnw: the Raven's speed-control stalk (STW_ACTN_RQ 0x45, chassis bus) is read into ButtonEvents
    # (FWD push -> mainCruise, RWD pull -> resumeCruise) so a stalk cancel can end steering-only. Read-only.
    self.stalk_cruise_buttons: bool = fp == "TESLA_MODEL_S_HW3"
    # teslastalk2pnw: alert when the EPS does not follow a lateral-only command (Rule 2 for teslamads2pnw).
    self.eps_refusal_alert: bool = fp == "TESLA_MODEL_S_HW3"
    # fsdguard2pnw: carstate decodes CarState.tesla_autopilot (the setting in 0x218 + stock 0x488 type) so selfdrived can block
    # engaging while stock Autosteer/FSD is selected. Read-only, no panda change.
    self.fsd_guard: bool = fp == "TESLA_MODEL_S_HW3"

    # predicted-curvature blend (fordlat2pnw): Ford curvature-only lateral cars where the
    # BluePilot-derived turn-exit blend is validated
    self.pc_blend: bool = fp == "FORD_F_150_LIGHTNING_MK1"

    # lightning-extra2pnw: re-arm Pro Power Onboard at ignition. LIGHTNING ONLY, and the gate is
    # load-bearing rather than tidiness: 0x455 is undocumented on this platform but is `eCall_Info`
    # in ford_cgea1_2_ptcan_2011.dbc, i.e. Ford reuses the ID and on at least one platform it is an
    # EMERGENCY-CALL frame. Every Ford shares ford_lincoln_base_pt, so without this gate any other
    # Ford whose 0x44A/0x480 bits happen to read 0 would have had openpilot spoof that ID three
    # times at standstill. (Fable review 2026-09-07, must-fix 1.)
    self.pro_power_onboard: bool = fp == "FORD_F_150_LIGHTNING_MK1"

    # lanechgui2pnw: openpilot may own the cluster's lane-change display (0x4D6). Lightning only: only there was it measured
    # that no other module sends 0x4D6 on bus 0, and a single one would latch the panda's relay_malfunction.
    self.lane_change_display: bool = fp == "FORD_F_150_LIGHTNING_MK1"

    # chargelog2pnw: carstate publishes BattStatus (battstatus_pnw.py). Only where the decode was checked against real
    # rlogs. The Tesla is the legacy (Raven) carstate path; mirrors selfdrive/controls/lib/pnw_vehicle.py.
    self.battery_status: bool = fp in ("FORD_F_150_LIGHTNING_MK1", "TESLA_MODEL_S_HW3")

    # fordgap2pnw: with openpilot longitudinal the truck's own gap setting (ACCDATA_3 from the camera, 1 to 4) is the one
    # setting: the cluster keeps the camera's bars. Mirrors selfdrive/controls/lib/pnw_vehicle.py. The camera follows the
    # gap button with openpilot longitudinal on (measured on the owner's truck only, 2026-12-25).
    self.truck_gap: bool = fp == "FORD_F_150_LIGHTNING_MK1" and self.op_long

    # tesladial2pnw: carstate reads the distance dial of the cruise stalk (0x45, 1 to 7) into gap_setting. Read only. Found in the logs of
    # this car only. Mirrors selfdrive/controls/lib/pnw_vehicle.py.
    self.dial_gap: bool = fp == "TESLA_MODEL_S_HW3" and self.op_long

    # usshold3pnw: carstate reads the front ultrasonic sensors (0x20E on the chassis bus) into front_sonar. Read only. Checked in the logs of
    # this car only. Mirrors selfdrive/controls/lib/pnw_vehicle.py.
    self.front_sonar: bool = fp == "TESLA_MODEL_S_HW3" and self.op_long

    # teslagps2pnw: the Tesla carstate publishes the car's own GPS fix (0x3D8, chassis bus) as CarGps. The Ford's publisher does not ask this: it
    # looks for its messages in the DBC. Read only. Mirrors selfdrive/controls/lib/pnw_vehicle.py.
    self.car_gps: bool = fp in ("FORD_F_150_LIGHTNING_MK1", "TESLA_MODEL_S_HW3")

    # teslalimit2pnw: the Tesla carstate reads the car's own speed limit (0x399) into speed_limit_sign. The Ford's decode does not ask this: it looks
    # for its message in the DBC. Read only. Mirrors selfdrive/controls/lib/pnw_vehicle.py.
    self.camera_speed_limit: bool = fp in ("FORD_F_150_LIGHTNING_MK1", "TESLA_MODEL_S_HW3")

    # brakelamp2pnw: with openpilot longitudinal the motor slows alone while it can (opt-out toggle DisableFordSmootherBrakeLights). The limits
    # are measured on this truck only. Mirrors selfdrive/controls/lib/pnw_vehicle.py.
    self.motor_first_braking: bool = fp == "FORD_F_150_LIGHTNING_MK1" and self.op_long

    # autostart2pnw: carstate reads Ford's own lead object (0x3D7), so that the planner can start from a stop. Mirrors selfdrive/controls/lib/pnw_vehicle.py.
    self.auto_start: bool = fp == "FORD_F_150_LIGHTNING_MK1" and self.op_long

    # human-turn reset (fordlat_pnw.HumanTurnHold): flush commanded curvature during a sustained
    # manual turn so release ramps from ~0 (kills the post-override other-lane lurch)
    self.ht_reset: bool = fp == "FORD_F_150_LIGHTNING_MK1"

    # fordsafety2pnw: BluePilot (alan-polk) 4-signal lateral control (curvature + curvature_rate +
    # path_offset + path_angle via LateralCurvExt). REQUIRES the matching 4-signal panda safety
    # (opendbc/safety/modes/ford.h from the fordsafety2pnw port) — with stock ford safety the
    # nonzero curvature_rate would be blocked and lateral would go dead. When this path is active
    # it OWNS lateral: LateralCurvExt has its own predicted-curvature blend and human-turn reset,
    # so the standalone pc_blend / ht_reset helpers are bypassed by the carcontroller.
    self.four_signal_lat: bool = fp == "FORD_F_150_LIGHTNING_MK1"

    # angle2pnw-faithful2 (2026-07-19): BluePilot bp-7.0 angle-primary lateral strategy
    # (LateralAngleExt) — Alan Polk's "Return of Angle Control" design (bluepilot.dev, 2026-07-15;
    # spec archived in drives/2026-07-18/lightning-angle-steering/). Sets c2 (curvature) and c3
    # (curvature_rate) to ZERO on the LMC/LMC2 wire and derives path_angle (c1) directly as
    # path_angle = kappa_cmd * v_ego * curvature_factor(...) — see lateral_angle_pnw.py for the
    # full, faithfully-ported control law. Independent of four_signal_lat (does not require the
    # 4-signal curvature_rate panda safety); requires only the angle-mode value-range + ROC
    # additions carried into this port's opendbc/safety/modes/ford.h.
    #
    # angle_lat is the master gate, driver-flippable from the settings UI. NOTE (2026-09-05): the
    # driver-facing toggle is now NoFordAngleSteering (toggles-invert2pnw opt-out idiom); this key
    # is only its LIVE MIRROR, which pnw-pilot's manager_init re-syncs every boot and seeds True on
    # a fresh install. Angle steering therefore ships ON by DEFAULT on both 3devpnw and 3testpnw --
    # the owner confirmed on-road (2026-09-05) that it steers better than the curvature path and is
    # the safer default; a friend who dislikes it flips NoFordAngleSteering. The old "default OFF"
    # comment here described the pre-invert state and was wrong for every build since. Gated on
    # carFingerprint here (not on four_signal_lat, a DIFFERENT and unrelated capability for the
    # old 4-signal curvature-rate path) because angle mode's panda safety is a self-contained
    # addition that does not depend on four_signal_lat's curvature_rate machinery being flashed.
    # Params() read/import is RUNTIME-GUARDED (opendbc cannot assume openpilot.* is importable on a
    # bare checkout): any failure leaves angle_lat False, matching every other params-gated
    # capability in this tree.
    self.angle_lat: bool = False
    if fp == "FORD_F_150_LIGHTNING_MK1":
      try:
        from openpilot.common.params import Params
        self.angle_lat = bool(Params().get_bool("FordAngleLateral"))
      except Exception:
        carlog.exception("angle2pnw: FordAngleLateral unreadable, angle steering is OFF")
        self.angle_lat = False

    # Per-platform path_angle gain defaults (low-curvature, high-curvature gain-table endpoints),
    # Alan Polk's bp-7.0 values verbatim (his _GAIN_CAN / _GAIN_CANFD_BOF / _GAIN_CANFD_SUV and
    # their _CANFD_BOF_CARS / _CANFD_SUV_CARS set membership, opendbc/sunnypilot/car/ford/
    # lateral_angle_ext.py lines 36-52) — not user-tunable in his code either, fixed to body style.
    # He drives an F-150 Lightning himself, so the CANFD_BOF pair applies to our truck directly
    # with no reinterpretation. Populated for every Ford body style (not just the Lightning)
    # because pnw_vehicle is the correct home for ANY carFingerprint-conditioned data, even for a
    # platform we don't currently drive; consumed only when angle_lat is enabled for that platform
    # (see lateral_angle_pnw.LateralAngleExt.__init__, which also allows on-road JSON-overlay
    # tuning of this pair without moving the fingerprint check out of this file).
    _canfd_bof_cars = ("FORD_F_150_MK14", "FORD_F_150_LIGHTNING_MK1", "FORD_EXPEDITION_MK4", "FORD_RANGER_MK2")
    _canfd_suv_cars = ("FORD_MUSTANG_MACH_E_MK1", "FORD_ESCAPE_MK4_5")
    if fp in _canfd_bof_cars:
      self.angle_gain: tuple[float, float] = (0.95, 0.95)
    elif fp in _canfd_suv_cars:
      self.angle_gain = (1.00, 1.05)
    else:
      self.angle_gain = (1.00, 1.15)
