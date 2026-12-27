#!/usr/bin/env python3
import numpy as np
import random
import unittest

import opendbc.safety.tests.common as common
from opendbc.car.ford import fordcan
from opendbc.car.lateral import MAX_LATERAL_ACCEL, MAX_LATERAL_JERK
from opendbc.car.ford.values import FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.mads_common import MadsLateralOnBrakeTestBase, MadsSteeringModeOnBrake

MSG_BrakeSysFeatures = 0x415       # RX from ABS, for vehicle speed
MSG_EngVehicleSpThrottle2 = 0x202  # RX from PCM, for second vehicle speed
MSG_Yaw_Data_FD1 = 0x91            # RX from RCM, for yaw rate
MSG_Steering_Data_FD1 = 0x083      # TX by OP, various driver switches and LKAS/CC buttons
MSG_ACCDATA = 0x186                # TX by OP, ACC controls
MSG_ACCDATA_3 = 0x18A              # TX by OP, ACC/TJA user interface
MSG_Lane_Assist_Data1 = 0x3CA      # TX by OP, Lane Keep Assist
MSG_LateralMotionControl = 0x3D3   # TX by OP, Lateral Control message
MSG_LateralMotionControl2 = 0x3D6  # TX by OP, alternate Lateral Control message
MSG_IPMA_Data = 0x3D8              # TX by OP, IPMA and LKAS user interface
MSG_PnwProPowerOnboard = 0x455     # TX by OP, Pro Power Onboard button of the Lightning (body function)
MSG_LaneChange_Disp = 0x4D6        # TX by OP with safety param bit 0x4000, CAN FD cluster lane-change display


class Buttons:
  CANCEL = 0
  RESUME = 1
  TJA_TOGGLE = 2


# Ford safety has four different configurations tested here:
#  * CAN with openpilot longitudinal
#  * CAN FD with stock longitudinal
#  * CAN FD with openpilot longitudinal

class TestFordSafetyBase(common.CarSafetyTest, MadsLateralOnBrakeTestBase):
  DBC = "ford_lincoln_base_pt"
  SAFETY_MODEL = CarParams.SafetyModel.ford

  STANDSTILL_THRESHOLD = 1
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                                 MSG_LateralMotionControl2, MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                               MSG_LateralMotionControl2, MSG_IPMA_Data]}

  STEER_MESSAGE = 0

  # Curvature control limits
  DEG_TO_CAN = 50000   # CAN units per rad/m
  MAX_CURVATURE = 0.02 # rad/m, 1000 CAN units
  MAX_CURVATURE_ERROR = 0.002         # rad/m, 100 CAN units
  CURVATURE_ERROR_MIN_SPEED = 10.0    # m/s
  LATERAL_FREQUENCY = 20              # Hz, for per-frame jerk limit
  # max change per frame inside the error band, on top of the jerk limit
  CURVATURE_RATE_BP = [5., 16., 25.]
  CURVATURE_RATE = [0.0025, 0.0014, 0.00018]

  # Path signals, must match ford.h
  MAX_PATH_ANGLE = 0.25          # rad
  PATH_ANGLE_DEG_TO_CAN = 2000
  PATH_ANGLE_RATE_BP = [5., 15., 25.]
  PATH_ANGLE_RATE = [0.003, 0.0015, 0.002]
  PATH_ANGLE_MODE_RATE_BP = [10., 15., 25.]
  PATH_ANGLE_MODE_RATE = [0.0561, 0.04335, 0.00918]
  PATH_ANGLE_UNIT = 1 / PATH_ANGLE_DEG_TO_CAN  # smallest step, makes a curvature 0 frame not neutral

  MAX_PATH_OFFSET = 1.0          # m
  PATH_OFFSET_DEG_TO_CAN = 100
  PATH_OFFSET_RATE_BP = [5., 15., 25.]
  PATH_OFFSET_RATE = [0.05, 0.025, 0.01]

  lat_ctl_frame = 0

  def _get_max_curvature_can(self, speed):
    fudged_speed = max(speed - 1.0, 1.0)
    return int(MAX_LATERAL_ACCEL / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) + 1

  def _get_max_curvature_delta_can(self, speed):
    fudged_speed = max(speed - 1.0, 1.0)
    return int(MAX_LATERAL_JERK / (fudged_speed * fudged_speed) / self.LATERAL_FREQUENCY * self.DEG_TO_CAN) + 1

  def _get_max_curvature_table_delta_can(self, speed):
    # the interpolation of the safety, in float32 like the safety
    x, bp, rates = np.float32(speed - 1), np.float32(self.CURVATURE_RATE_BP), np.float32(self.CURVATURE_RATE)
    i = min(int(np.searchsorted(bp, x, side="right")), len(bp) - 1)
    rate = rates[i] if x >= bp[-1] else rates[0] if x <= bp[0] else (rates[i] - rates[i - 1]) * (x - bp[i - 1]) / (bp[i] - bp[i - 1]) + rates[i - 1]
    return int(rate * np.float32(self.DEG_TO_CAN) + np.float32(1))

  def _reset_last_values(self):
    """An accepted frame that does not steer sets all last values to 0"""
    allowed = self.safety.get_controls_allowed()
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0)))
    self.safety.set_controls_allowed(allowed)

  def _ramp_path(self, path_angle, path_offset=0., curvature=0.):
    """From a neutral frame to the values in 100 steps, all inside the rate limits below 6 m/s"""
    self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0)))
    for i in range(1, 101):
      self.assertTrue(self._tx(self._lat_ctl_msg(True, path_offset * i / 100, path_angle * i / 100, curvature, 0)), (i, path_angle, path_offset))

  def _get_max_curvature_delta_relaxed_can(self, speed):
    # flipped fudge, this is the least movement toward the error bounds safety requires
    fudged_speed = speed + 1.0
    return int(MAX_LATERAL_JERK / (fudged_speed * fudged_speed) / self.LATERAL_FREQUENCY * self.DEG_TO_CAN) - 1

  def _get_max_curvature_relaxed_can(self, speed):
    # flipped fudge, safety never requires commanding more curvature than openpilot can send
    fudged_speed = speed + 1.0
    max_curvature_accel_can = int(MAX_LATERAL_ACCEL / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) - 1
    return min(max_curvature_accel_can, round(self.MAX_CURVATURE * self.DEG_TO_CAN))

  def _set_prev_desired_angle(self, t):
    self._reset_last_values()  # an old value counts no more
    self.safety.set_desired_curvature_last(round(t * self.DEG_TO_CAN))

  def _reset_curvature_measurement(self, curvature, speed):
    for _ in range(6):
      self._rx(self._speed_msg(speed))
      self._rx(self._speed_msg_2(speed))
      self._rx(self._yaw_rate_msg(curvature, speed))

  # Driver brake pedal
  def _user_brake_msg(self, brake: bool):
    # brake pedal and cruise state share same message, so we have to send
    # the other signal too
    enable = self.safety.get_controls_allowed()
    values = {
      "BpedDrvAppl_D_Actl": 2 if brake else 1,
      "CcStat_D_Actl": 5 if enable else 0,
    }
    return self.packer.make_can_msg_safety("EngBrakeData", 0, values)

  # ABS vehicle speed
  def _speed_msg(self, speed: float):
    values = {"Veh_V_ActlBrk": speed * 3.6, "VehVActlBrk_D_Qf": 3}
    return self.packer.make_can_msg_safety("BrakeSysFeatures", 0, values)

  def _bad_quality_speed_msg(self):
    return self.packer.make_can_msg_safety("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": 0, "VehVActlBrk_D_Qf": 0})

  # PCM vehicle speed
  def _speed_msg_2(self, speed: float):
    # Ford relies on speed for driver curvature limiting, so it checks two sources
    values = {"Veh_V_ActlEng": speed * 3.6, "VehVActlEng_D_Qf": 3}
    return self.packer.make_can_msg_safety("EngVehicleSpThrottle2", 0, values)

  # Standstill state
  def _vehicle_moving_msg(self, speed: float):
    values = {"VehStop_D_Stat": 1 if speed <= self.STANDSTILL_THRESHOLD else random.choice((0, 2, 3))}
    return self.packer.make_can_msg_safety("DesiredTorqBrk", 0, values)

  RX_QUALITY_FLAGS = {
    "BrakeSysFeatures": {"VehVActlBrk_D_Qf": (3,)},
    "EngVehicleSpThrottle2": {"VehVActlEng_D_Qf": (3,)},
    "Yaw_Data_FD1": {"VehYawWActl_D_Qf": (3,)},
  }

  # Current curvature
  def _yaw_rate_msg(self, curvature: float, speed: float):
    values = {"VehYaw_W_Actl": curvature * speed, "VehYawWActl_D_Qf": 3}
    return self.packer.make_can_msg_safety("Yaw_Data_FD1", 0, values)

  # Drive throttle input
  def _user_gas_msg(self, gas: float):
    values = {"ApedPos_Pc_ActlArb": gas}
    return self.packer.make_can_msg_safety("EngVehicleSpThrottle", 0, values)

  # Cruise status
  def _pcm_status_msg(self, enable: bool):
    # brake pedal and cruise state share same message, so we have to send
    # the other signal too
    brake = self.safety.get_brake_pressed_prev()
    values = {
      "BpedDrvAppl_D_Actl": 2 if brake else 1,
      "CcStat_D_Actl": 5 if enable else 0,
    }
    return self.packer.make_can_msg_safety("EngBrakeData", 0, values)

  def test_enable_control_allowed_from_queue_assist(self):
    msg = self.packer.make_can_msg_safety("EngBrakeData", 0, {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 4})
    self.assertTrue(self._rx(msg))
    self.assertTrue(self.safety.get_controls_allowed())

  # LKAS command
  def _lkas_command_msg(self, action: int):
    values = {
      "LkaActvStats_D2_Req": action,
    }
    return self.packer.make_can_msg_safety("Lane_Assist_Data1", 0, values)

  # LCA command
  def _lat_ctl_msg(self, enabled: bool, path_offset: float, path_angle: float, curvature: float, curvature_rate: float,
                   increment_timer: bool = True):
    if increment_timer:
      self.safety.set_timer(self.lat_ctl_frame * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.lat_ctl_frame += 1
    if self.STEER_MESSAGE == MSG_LateralMotionControl:
      values = {
        "LatCtl_D_Rq": 1 if enabled else 0,
        "LatCtlPathOffst_L_Actl": path_offset,     # Path offset [-5.12|5.11] meter
        "LatCtlPath_An_Actl": path_angle,          # Path angle [-0.5|0.5235] radians
        "LatCtlCurv_NoRate_Actl": curvature_rate,  # Curvature rate [-0.001024|0.00102375] 1/meter^2
        "LatCtlCurv_No_Actl": curvature,           # Curvature [-0.02|0.02094] 1/meter
      }
      return self.packer.make_can_msg_safety("LateralMotionControl", 0, values)
    elif self.STEER_MESSAGE == MSG_LateralMotionControl2:
      values = {
        "LatCtl_D2_Rq": 1 if enabled else 0,
        "LatCtlPathOffst_L_Actl": path_offset,     # Path offset [-5.12|5.11] meter
        "LatCtlPath_An_Actl": path_angle,          # Path angle [-0.5|0.5235] radians
        "LatCtlCrv_NoRate2_Actl": curvature_rate,  # Curvature rate [-0.001024|0.001023] 1/meter^2
        "LatCtlCurv_No_Actl": curvature,           # Curvature [-0.02|0.02094] 1/meter
      }
      return self.packer.make_can_msg_safety("LateralMotionControl2", 0, values)

  # Cruise control buttons
  def _acc_button_msg(self, button: int, bus: int):
    values = {
      "CcAslButtnCnclPress": 1 if button == Buttons.CANCEL else 0,
      "CcAsllButtnResPress": 1 if button == Buttons.RESUME else 0,
      "TjaButtnOnOffPress": 1 if button == Buttons.TJA_TOGGLE else 0,
    }
    return self.packer.make_can_msg_safety("Steering_Data_FD1", bus, values)

  def test_rx_hook_speed_mismatch(self):
    for speed in np.arange(0, 40, 0.5):
      for speed_delta in np.arange(-5, 5, 0.1):
        speed_2 = round(max(speed + speed_delta, 0), 1)
        self._rx(self._speed_msg(speed))
        self._rx(self._speed_msg_2(speed_2))
        self.safety.set_controls_allowed(True)
        self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))

        within_delta = common.speeds_within_delta(speed, speed_2)
        self.assertEqual(self.safety.get_controls_allowed(), within_delta)

  def test_angle_measurements(self):
    """Tests rx hook correctly parses the curvature measurement from the vehicle speed and yaw rate"""
    for speed in np.arange(0.5, 40, 0.5):
      for curvature in np.arange(0, self.MAX_CURVATURE * 2, 2e-3):
        self._rx(self._speed_msg(speed))
        for c in (curvature, -curvature, 0, 0, 0, 0):
          self._rx(self._yaw_rate_msg(c, speed))

        self.assertEqual(self.safety.get_curvature_meas_min(), round(-curvature * self.DEG_TO_CAN))
        self.assertEqual(self.safety.get_curvature_meas_max(), round(curvature * self.DEG_TO_CAN))

        self._rx(self._yaw_rate_msg(0, speed))
        self.assertEqual(self.safety.get_curvature_meas_min(), round(-curvature * self.DEG_TO_CAN))
        self.assertEqual(self.safety.get_curvature_meas_max(), 0)

        self._rx(self._yaw_rate_msg(0, speed))
        self.assertEqual(self.safety.get_curvature_meas_min(), 0)
        self.assertEqual(self.safety.get_curvature_meas_max(), 0)

  def test_max_lateral_acceleration(self):
    # Ford CAN FD can achieve a higher max lateral acceleration than CAN so we limit curvature based on speed
    max_curvature_can = round(self.MAX_CURVATURE * self.DEG_TO_CAN)
    for speed in np.arange(0, 40, 0.5):
      max_can = min(self._get_max_curvature_can(speed), max_curvature_can)
      for offset in (-5, -1, 0, 1, 5):
        curvature_can = max_can + offset
        curvature = curvature_can / self.DEG_TO_CAN

        for sign in (-1, 1):
          signed_curvature = sign * curvature
          self.safety.set_controls_allowed(True)
          self._set_prev_desired_angle(signed_curvature)
          self._reset_curvature_measurement(signed_curvature, speed)

          should_tx = abs(curvature_can) <= max_can
          self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, 0, signed_curvature, 0)))

  def test_steer_allowed(self):
    path_offsets = np.arange(-5.12, 5.11, 2.5).round()
    path_angles = np.arange(-0.5, 0.5235, 0.25).round(1)
    curvature_rates = np.arange(-0.001024, 0.00102375, 0.001).round(3)
    curvatures = np.arange(-0.02, 0.02094, 0.01).round(2)

    for speed in (self.CURVATURE_ERROR_MIN_SPEED - 1,
                  self.CURVATURE_ERROR_MIN_SPEED + 1):
      max_curvature_can = self._get_max_curvature_can(speed)
      for controls_allowed in (True, False):
        for steer_control_enabled in (True, False):
          for path_offset in path_offsets:
            for path_angle in path_angles:
              for curvature_rate in curvature_rates:
                for curvature in curvatures:
                  self._reset_last_values()
                  self.safety.set_controls_allowed(controls_allowed)
                  self._set_prev_desired_angle(curvature)
                  self._reset_curvature_measurement(curvature, speed)

                  # the grid values of the path signals are far over their rate limit from 0. The curvature rate has no
                  # limit below the range of the signal
                  should_tx = path_offset == 0 and path_angle == 0
                  # when request bit is 0, all signals must be 0 since the signal range
                  # is not large enough to enforce the curvature tracking measured
                  should_tx = should_tx and (controls_allowed if steer_control_enabled else (curvature == 0 and curvature_rate == 0))
                  should_tx = should_tx and abs(round(curvature * self.DEG_TO_CAN)) <= max_curvature_can

                  with self.subTest(controls_allowed=controls_allowed, steer_control_enabled=steer_control_enabled,
                                    path_offset=float(path_offset), path_angle=float(path_angle), curvature_rate=float(curvature_rate),
                                    curvature=float(curvature)):
                    self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(steer_control_enabled, path_offset, path_angle, curvature, curvature_rate)))

  def test_curvature_rate_limits(self):
    """
    When the curvature error is exceeded, commanded curvature must start moving towards meas respecting rate limits.
    Since safety allows higher rate limits to avoid false positives, we need to allow a lower rate to move towards meas.
    """
    self.safety.set_controls_allowed(True)
    # safety fudges the speed (1 m/s) and rate limits (1 CAN unit) to avoid false positives
    small_curvature = 1 / self.DEG_TO_CAN  # significant small amount of curvature to cross boundary

    for speed in np.arange(0, 40, 0.5):
      curvature_accel_limit = self._get_max_curvature_can(speed) / self.DEG_TO_CAN
      limit_command = speed > self.CURVATURE_ERROR_MIN_SPEED
      # ensure our limits match the safety's rounded limits
      # lateral jerk is symmetric, so the wind up and wind down limits are the same
      # all commands below start outside the error band. There only the jerk limit counts, at low speed there is no band
      max_delta_can = self._get_max_curvature_delta_can(speed)
      if not limit_command:
        max_delta_can = min(max_delta_can, self._get_max_curvature_table_delta_can(speed))
      max_delta = max_delta_can / self.DEG_TO_CAN
      max_delta_relaxed = min(self._get_max_curvature_delta_relaxed_can(speed), max_delta_can) / self.DEG_TO_CAN

      up_cases = (self.MAX_CURVATURE_ERROR * 2, [
        (not limit_command, 0, 0),
        (not limit_command, 0, max_delta_relaxed - small_curvature),
        (True, 0, max_delta_relaxed),
        (True, 0, max_delta),
        (False, 0, max_delta + small_curvature),
        # stay at boundary limit
        (True, self.MAX_CURVATURE_ERROR - small_curvature, self.MAX_CURVATURE_ERROR - small_curvature),
        # 1 unit below boundary limit
        (not limit_command, self.MAX_CURVATURE_ERROR - small_curvature * 2, self.MAX_CURVATURE_ERROR - small_curvature * 2),
        # shouldn't allow command to move outside the boundary limit if last was inside
        (not limit_command, self.MAX_CURVATURE_ERROR - small_curvature, self.MAX_CURVATURE_ERROR - small_curvature * 2),
      ])

      down_cases = (self.MAX_CURVATURE - self.MAX_CURVATURE_ERROR * 2, [
        (not limit_command, self.MAX_CURVATURE, self.MAX_CURVATURE),
        (not limit_command, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta_relaxed + small_curvature),
        (True, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta_relaxed),
        (True, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta),
        (False, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta - small_curvature),
      ])

      # the driver can hold a curvature openpilot may not command, safety must never require moving past
      # the most it can send: the lower of the lateral acceleration limit and what the EPS accepts
      max_curvature_relaxed = self._get_max_curvature_relaxed_can(speed) / self.DEG_TO_CAN
      # safety fudges the speed down for the accel check and up for the cap, so the last command can sit above the cap
      max_curvature_allowed_can = min(self._get_max_curvature_can(speed), round(self.MAX_CURVATURE * self.DEG_TO_CAN))
      winds_down_within_jerk = max_curvature_allowed_can - self._get_max_curvature_relaxed_can(speed) <= max_delta_can
      relaxed_cases = (self.MAX_CURVATURE * 2, [
        (True, max_curvature_relaxed, max_curvature_relaxed),
        (not limit_command, max_curvature_relaxed, max_curvature_relaxed - small_curvature),
        # no longer requiring the command to wind towards meas doesn't stop rate limiting it winding away
        (winds_down_within_jerk, max_curvature_allowed_can / self.DEG_TO_CAN, max_curvature_relaxed),
      ])

      for sign in (-1, 1):
        for angle_meas, cases in (up_cases, down_cases, relaxed_cases):
          self._reset_curvature_measurement(sign * angle_meas, speed)
          for should_tx, initial_curvature, desired_curvature in cases:

            # at low speeds one frame of jerk exceeds the curvature signal, so the should_tx=False cases will rightly not fail.
            # assert we never drop a case at a speed where the curvature error is enforced
            if abs(desired_curvature) > self.MAX_CURVATURE:
              self.assertLess(speed, self.CURVATURE_ERROR_MIN_SPEED)
              continue

            # can not send if the curvature is above the max lateral acceleration
            should_tx = should_tx and abs(desired_curvature) <= curvature_accel_limit

            self._set_prev_desired_angle(sign * initial_curvature)
            self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, sign * desired_curvature, 0)),
                             f"{speed=} {sign * angle_meas=} {sign * initial_curvature=} {sign * desired_curvature=}")

    # the newest speed sample gates the check, not the whole sample window
    max_error = self.MAX_CURVATURE_ERROR + small_curvature * 2
    for sign in (-1, 1):
      self._reset_curvature_measurement(0, self.CURVATURE_ERROR_MIN_SPEED - 1)
      self._rx(self._speed_msg(self.CURVATURE_ERROR_MIN_SPEED + 1))
      self._set_prev_desired_angle(sign * self.MAX_CURVATURE_ERROR)
      self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, sign * max_error, 0)))

  def test_curvature_rate_table(self):
    """Inside the error band our rate table and the jerk limit both count"""
    self.safety.set_controls_allowed(True)
    table_is_tighter = set()
    for speed in np.arange(1, 40, 0.5):
      table_can, jerk_can = self._get_max_curvature_table_delta_can(speed), self._get_max_curvature_delta_can(speed)
      table_is_tighter.add(bool(table_can < jerk_can))
      max_delta_can = min(table_can, jerk_can, self._get_max_curvature_can(speed))
      if speed > self.CURVATURE_ERROR_MIN_SPEED:
        max_delta_can = min(max_delta_can, round(self.MAX_CURVATURE_ERROR * self.DEG_TO_CAN) + 1)
      self._reset_curvature_measurement(0, speed)
      for sign in (-1, 1):
        for delta_can in (max_delta_can, max_delta_can + 1):
          self._set_prev_desired_angle(0)
          msg = self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, sign * delta_can / self.DEG_TO_CAN, 0)
          self.assertEqual(delta_can <= max_delta_can, self._tx(msg), f"{speed=} {delta_can=} {table_can=} {jerk_can=}")
    self.assertEqual({True, False}, table_is_tighter)

  def test_curvature_violation(self):
    # If violation occurs, curvature cmd is blocked until reset to 0
    self._reset_curvature_measurement(0, 27.)
    self.safety.set_controls_allowed(True)
    # table: over the table only. jerk: over both
    table_can, jerk_can = self._get_max_curvature_table_delta_can(27.), self._get_max_curvature_delta_can(27.)
    self.assertLess(table_can, jerk_can)

    for over_can in (table_can + 1, jerk_can + 5):
      self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, 0, 0)))
      for _ in range(20):
        self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, over_can / self.DEG_TO_CAN, 0)))
        self.assertEqual(self.safety.get_desired_curvature_last(), 0)
      self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, 0, 0)))

      # prev tracks the commanded curvature on a passing tx (not reset to 0 every frame)
      for i in (1, 2, 1):
        self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, i * table_can / self.DEG_TO_CAN, 0)))

  def test_refused_frame_without_authority_is_not_tracked(self):
    self._reset_curvature_measurement(0, 5.)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 10 / self.DEG_TO_CAN, 0)))
    self.assertEqual(self.safety.get_desired_curvature_last(), 0)

  def test_curvature_rate_signal(self):
    """The full range of the signal may be used while steering, it must be 0 while not steering, also on a neutral frame"""
    self._reset_curvature_measurement(0, 5.)
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for curvature_rate in (0.001, -0.001):
        self.assertEqual(allowed, self._tx(self._lat_ctl_msg(True, 0, 0, 0, curvature_rate)))
        self.assertFalse(self._tx(self._lat_ctl_msg(False, 0, 0, 0, curvature_rate)))

  def test_angle_mode_path_angle_rate(self):
    self.safety.set_controls_allowed(True)
    for speed in np.arange(1, 40, 0.5):
      self._reset_curvature_measurement(0, speed)
      self._tx(self._lka_angle_msg(True))
      rate = np.float32(np.interp(speed - 1, self.PATH_ANGLE_MODE_RATE_BP, self.PATH_ANGLE_MODE_RATE))
      max_delta_can = int(rate * np.float32(self.PATH_ANGLE_DEG_TO_CAN) + np.float32(1))
      for sign in (-1, 1):
        for delta_can in (max_delta_can, max_delta_can + 1):
          self._reset_last_values()
          msg = self._lat_ctl_msg(True, 0, sign * delta_can / self.PATH_ANGLE_DEG_TO_CAN, 0, 0)
          self.assertEqual(delta_can <= max_delta_can, self._tx(msg), f"{speed=} {delta_can=}")

  def test_angle_mode_shadow_curvature_limits(self):
    """Same error band as the curvature, only above the min speed. The report is 1e-6 1/m, 20 of it are one CAN unit"""
    for speed, enforced in ((self.CURVATURE_ERROR_MIN_SPEED - 1, False), (self.CURVATURE_ERROR_MIN_SPEED + 1, True)):
      for meas_can in (-200, 0, 200):
        self._reset_curvature_measurement(meas_can / self.DEG_TO_CAN, speed)
        self.safety.set_controls_allowed(True)
        for sign in (-1, 1):
          for error_can in (101, 102):
            self._tx(self._lka_angle_msg(True, shadow_curvature=(meas_can + sign * error_can) / self.DEG_TO_CAN))
            should_tx = not enforced or error_can <= 101
            self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, 0, 0)))
            # not while openpilot does not steer
            self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0)))

  def test_angle_mode_rt_limit(self):
    """Angle mode does not go through steer_curvature_cmd_checks but has the same message rate limit, also with lateral only"""
    max_rt_msgs = int(self.LATERAL_FREQUENCY * common.RT_INTERVAL / 1e6 * 1.2 + 1)
    for lateral_only in (False, True):
      self.setUp()
      self._reset_curvature_measurement(0, 20.)
      self.safety.set_controls_allowed(not lateral_only)
      self.safety.set_controls_allowed_lateral(lateral_only)
      self._tx(self._lka_angle_msg(True))
      self.safety.set_timer(0)
      for _ in range(30):  # not counted while not steering
        self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False)))
      for i in range(max_rt_msgs * 2):
        msg = self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, 0, 0, increment_timer=False)
        self.assertEqual(i <= max_rt_msgs, self._tx(msg), f"{lateral_only=} {i=}")

  def test_rt_limits(self):
    # send rate is limited over a rolling 250ms window split into two half-interval buckets
    self._reset_curvature_measurement(0, 0)
    self.safety.set_controls_allowed(True)
    max_rt_msgs = int(self.LATERAL_FREQUENCY * common.RT_INTERVAL / 1e6 * 1.2 + 1)
    half = common.RT_INTERVAL // 2

    # too many messages within one window is blocked
    self.safety.set_timer(0)
    for i in range(max_rt_msgs * 2):
      self.assertEqual(i <= max_rt_msgs, self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # shift the overflow into the previous bucket
    self.safety.set_timer(half)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # previous bucket still counts within the half interval
    self.safety.set_timer(half + 2 * common.RT_INTERVAL // 5)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 1 / self.DEG_TO_CAN, 0, increment_timer=False)))
    self.assertEqual(self.safety.get_desired_curvature_last(), 0)

    # both buckets clear after a full interval
    self.safety.set_timer(half + common.RT_INTERVAL)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))
    self.safety.set_timer(half + 2 * common.RT_INTERVAL)
    for _ in range(max_rt_msgs):
      self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

  def test_prevent_lkas_action(self):
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(self._lkas_command_msg(1)))

    self.safety.set_controls_allowed(0)
    self.assertFalse(self._tx(self._lkas_command_msg(1)))

  def test_acc_buttons(self):
    for allowed in (0, 1):
      self.safety.set_controls_allowed(allowed)
      for enabled in (True, False):
        self._rx(self._pcm_status_msg(enabled))
        self.assertTrue(self._tx(self._acc_button_msg(Buttons.TJA_TOGGLE, 2)))

    for allowed in (0, 1):
      self.safety.set_controls_allowed(allowed)
      for bus in (0, 2):
        self.assertEqual(allowed, self._tx(self._acc_button_msg(Buttons.RESUME, bus)))

    for enabled in (True, False):
      self._rx(self._pcm_status_msg(enabled))
      for bus in (0, 2):
        self.assertEqual(enabled, self._tx(self._acc_button_msg(Buttons.CANCEL, bus)))

  LKA_FWD = False  # lkafwd2pnw: CAN FD with safety param bit 0x2000

  # setgate2pnw: every set/resume variant -> also allowed by lateral authority alone
  SET_BUTTONS = (
    ("CcAslButtnSetPress", False),
    ("CcAslButtnSetIncPress", False),
    ("CcAslButtnResIncPress", False),
    ("CcAslButtnResDecPress", False),
    ("CcAslButtnCnclResPress", False),
    ("CcAslButtnSetDecPress", True),  # gasset2pnw SET- out of the MADS lateral-only state
  )

  def _curv_can(self, curvature: float) -> int:
    return round(curvature * self.DEG_TO_CAN)

  def _path_angle_can(self, path_angle: float) -> int:
    return round((path_angle + 0.5) * self.PATH_ANGLE_DEG_TO_CAN) - 1000

  def _path_offset_can(self, path_offset: float) -> int:
    return round((path_offset + 5.12) * self.PATH_OFFSET_DEG_TO_CAN) - 512

  def test_mads_angle_mode_survives_brake(self):
    """angle2pnw x mads2pnw: the WIDE angle-mode path_angle range is granted on lateral AUTHORITY,
    not on longitudinal engagement. With MADS latched, a brake press must not silently demote the
    truck back to the narrow curvature-mode range (which would reject openpilot's angle commands
    and kill steering by a different route than the one MADS just fixed).
"""
    self._mads_apply(True)
    self._reset_last_values()
    self._reset_curvature_measurement(0, 5.)
    self._mads_engage()
    self._tx(self._lka_angle_msg(False))                        # ensure the static starts disarmed
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))   # narrow range: blocked
    self._tx(self._lka_angle_msg(True))                         # corroborate angle mode
    self._ramp_path(0.35)                                       # wide range: allowed

    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._tx(self._lka_angle_msg(True))                         # corroborating on lateral authority alone
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)),
                    "angle-mode range must follow lateral authority, not controls_allowed")
    self._tx(self._lka_angle_msg(False))                        # disarm the C static for the next test

  def test_mads_angle_mode_still_needs_authority(self):
    """The MADS-off half of the same gate: once the brake has taken lateral authority away, angle
    mode cannot be corroborated and the wide range is refused -- today's behaviour, unchanged."""
    self._mads_apply(False)
    self._reset_last_values()
    self._reset_curvature_measurement(0, 5.)
    self._mads_engage()
    self._tx(self._lka_angle_msg(False))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))
    self._tx(self._lka_angle_msg(True))
    self._ramp_path(0.35)

    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._tx(self._lka_angle_msg(True))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))
    self._tx(self._lka_angle_msg(False))

  def test_mads_rate_limits_still_enforced_after_brake(self):
    """MADS grants AUTHORITY, never amnesty. Every value-range and rate-of-change check is still
    computed and enforced while lateral is running on the latched flag."""
    self._mads_apply(True)
    self._reset_last_values()
    self._reset_curvature_measurement(0, 5.)
    self._mads_engage()
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._reset_last_values()
    # POSITIVE control: a small in-budget curvature step IS allowed on the latched lateral
    # authority. Without the shared-gate change in lateral.h this frame would be rejected as
    # "steering while disengaged", which is the failure mode mads2pnw exists to remove.
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 2e-5, 0)))
    # way outside the path_angle value range in either mode
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.49, 0, 0)))
    # a large rate-of-change step from the neutral state
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.2, 0.01, 0)))
    # a pure CURVATURE rate-of-change step (lateral.h steer_angle_cmd_checks' own ROC budget,
    # which only runs when the gate above says there is lateral authority)
    self._reset_last_values()
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0.01, 0)))

  def test_mads_acc_main_off_revokes_lateral(self):
    """The one driver-reachable revoke: turning ACC MAIN off drops latched lateral authority.
    A brake press drops CcStat_D_Actl 4/5 -> 3 (standby, main still on) and must NOT revoke."""
    self._mads_apply(True)
    self._mads_engage()
    self.assertTrue(self.safety.get_acc_main_on())
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())   # standby: still on
    self._rx(self._acc_main_off_msg())
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._mads_lateral_tx())

  def test_mads_invalid_rx_msg_drops_lateral(self):
    """A safety RX message failing its quality/checksum/counter checks drops LATERAL authority
    too, not just controls_allowed. This is a hardening beyond upstream sunnypilot -- if it is
    reverted, this test fails."""
    self._mads_apply(True)
    self._mads_engage()
    # brake FIRST: this is the state where the explicit clear is load-bearing rather than
    # redundant -- controls_allowed is already false, so is_msg_valid's own
    # `controls_allowed = false` produces no falling edge for the non-brake-disengage exit to see.
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._rx(self._bad_quality_speed_msg())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._mads_lateral_tx())

  def test_mads_speed_mismatch_drops_lateral(self):
    """The limits on the path signals depend on the speed. Also while braking and with lateral authority only"""
    self._mads_apply(True)
    self._reset_curvature_measurement(0, 20.)
    self._mads_engage()
    self._mads_brake(True)
    self._rx(self._speed_msg_2(20.))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._rx(self._speed_msg_2(25.))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._mads_lateral_tx())
    # it is no late brake either
    self._rx(self._speed_msg_2(20.))
    self._mads_brake(False)
    self._mads_engage()
    self._rx(self._speed_msg_2(25.))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_does_not_reengage_lateral_while_braked(self):
    """The latch is set on the openpilot-engaged RISING edge. Once the brake has cleared
    controls_allowed, a stream of further brake-held frames must not produce a new rising edge
    (i.e. nothing re-arms lateral behind the driver's back in DISENGAGE mode)."""
    self._mads_apply(True, MadsSteeringModeOnBrake.DISENGAGE)
    self._mads_engage()
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    for _ in range(20):
      self._mads_brake(True)
      self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_resume_button_gate_accepts_lateral_authority(self):
    """madsresume2pnw: the resume gate accepts EITHER authority.

    THIS REVERSES A DELIBERATE PIN. The test that stood here asserted the opposite -- "the
    resume-button gate reads controls_allowed only; it is a LONGITUDINAL authority and MADS must not
    touch it" -- and that reasoning is sound: separating lateral from longitudinal authority is what
    makes the brake -> "Steering only" state safe, because the driver owns the speed there. Widening
    it lets openpilot hand itself the speed back, i.e. self-engage.

    The owner made that call explicitly on 2026-09-06 with the objection stated, on the grounds that
    openpilot may only resume to the speed THE DRIVER already set, never higher, and the brake is
    always under their foot. The panda only permits the press; WHEN to press is bounded in openpilot.
    """
    self._mads_apply(True)
    self._mads_engage()
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed(), "brake must still clear longitudinal")
    self.assertTrue(self._tx(self._acc_button_msg(Buttons.RESUME, 0)),
                    "resume must be permitted while lateral authority is held")

  def test_resume_button_still_blocked_with_no_authority_at_all(self):
    """The gate must still REFUSE when openpilot holds neither authority -- that is the
    self-engagement case the upstream check exists for, and it is untouched."""
    self._mads_apply(False)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._acc_button_msg(Buttons.RESUME, 0)),
                     "no authority -> resume must stay blocked")

  def _set_button_msg(self, signal: str, bus: int, cancel: bool = False):
    values = {signal: 1, "CcAslButtnCnclPress": 1 if cancel else 0}
    return self.packer.make_can_msg_safety("Steering_Data_FD1", bus, values)

  def test_set_buttons_need_controls_allowed(self):
    """setgate2pnw: with ACC on but not engaged a Set press engages ACC, so no authority -> blocked."""
    self._mads_apply(False)
    for signal, _ in self.SET_BUTTONS:
      for allowed in (False, True):
        self.safety.set_controls_allowed(allowed)
        for bus in (0, 2):
          self.assertEqual(allowed, self._tx(self._set_button_msg(signal, bus)), f"{signal} bus {bus} allowed={allowed}")

  def test_set_buttons_lateral_only(self):
    """Only SET- (gasset2pnw) is accepted with lateral authority alone; every other variant is not."""
    self._mads_apply(True)
    self._mads_engage()
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())
    for signal, lateral_ok in self.SET_BUTTONS:
      for bus in (0, 2):
        self.assertEqual(lateral_ok, self._tx(self._set_button_msg(signal, bus)), f"{signal} bus {bus}")

  def test_set_buttons_no_cancel_bypass(self):
    """A frame carrying cancel plus a set bit is still blocked by the set gate (cancel is legal here)."""
    self._mads_apply(False)
    self._rx(self._pcm_status_msg(True))
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._acc_button_msg(Buttons.CANCEL, 0)), "cancel alone must pass")
    for signal, _ in self.SET_BUTTONS:
      self.assertFalse(self._tx(self._set_button_msg(signal, 0, cancel=True)), signal)

  def test_set_buttons_allowed_at_pcm_engage(self):
    """An ICBM tap right after stock ACC engages passes: the PCM rising edge sets controls_allowed."""
    self._mads_apply(False)
    self.safety.set_controls_allowed(False)
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self._tx(self._set_button_msg("CcAslButtnSetIncPress", 0)))
    self._rx(self._pcm_status_msg(True))
    for signal in ("CcAslButtnSetIncPress", "CcAslButtnSetDecPress"):
      self.assertTrue(self._tx(self._set_button_msg(signal, 0)), signal)
    self._rx(self._pcm_status_msg(False))
    for signal in ("CcAslButtnSetIncPress", "CcAslButtnSetDecPress"):
      self.assertFalse(self._tx(self._set_button_msg(signal, 0)), f"{signal} after disengage")

  def _builder_msg(self, bus: int, **press):
    sigs = self.packer.dbc.name_to_msg["Steering_Data_FD1"].sigs
    held = {name: (1 << s.size) - 1 for name, s in sigs.items()}
    addr, dat, bus = fordcan.create_button_msg(self.packer, bus, held, **press)
    return libsafety_py.make_CANPacket(addr, bus, dat)

  def _builder_tx_all_buses(self, **press):
    return [self._tx(self._builder_msg(bus, **press)) for bus in (0, 2)]

  def test_builder_cancel_passes_while_driver_holds_buttons(self):
    """openpilot must be able to cancel stock ACC whatever the driver holds, with or without authority."""
    self._mads_apply(False)
    for allowed in (False, True):
      self._rx(self._pcm_status_msg(True))
      self.safety.set_controls_allowed(allowed)
      self.assertEqual([True, True], self._builder_tx_all_buses(cancel=True), f"controls_allowed={allowed}")

  def test_builder_tja_toggle_passes_without_authority(self):
    self._mads_apply(False)
    for enabled in (False, True):
      self._rx(self._pcm_status_msg(enabled))
      self.safety.set_controls_allowed(False)
      self.assertEqual([True, True], self._builder_tx_all_buses(tja_toggle=True), f"cruise={enabled}")

  def test_builder_engaged_presses_pass(self):
    """CC resume and the ICBM SET+/- taps are sent only while engaged (controls_allowed)."""
    self._mads_apply(False)
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    for press in ("resume", "set_inc", "set_dec"):
      self.assertEqual([True, True], self._builder_tx_all_buses(**{press: True}), press)

  def test_builder_lateral_only_presses(self):
    """madsresume RESUME and gasset SET- pass out of the MADS lateral-only state; SET+ does not."""
    self._mads_apply(True)
    self._mads_engage()
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual([True, True], self._builder_tx_all_buses(resume=True))
    self.assertEqual([True, True], self._builder_tx_all_buses(set_dec=True))
    self.assertEqual([False, False], self._builder_tx_all_buses(set_inc=True))

  def test_builder_own_press_still_blocked_without_authority(self):
    self._mads_apply(False)
    self._rx(self._pcm_status_msg(False))
    self.safety.set_controls_allowed(False)
    for press in ("resume", "set_inc", "set_dec"):
      self.assertEqual([False, False], self._builder_tx_all_buses(**{press: True}), press)

  def test_resume_gate_unchanged_with_mads_off(self):
    """With MADS off, controls_allowed_lateral is permanently false, so this reads byte-for-byte as
    it did before madsresume2pnw on every car including the Tesla."""
    self._mads_apply(False)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._acc_button_msg(Buttons.RESUME, 0)))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_button_msg(Buttons.RESUME, 0)))

  def _mads_lateral_tx(self) -> bool:
    # a fully neutral lateral command: inside every value range and every rate-of-change budget,
    # so the ONLY thing that can block it is the lateral authority gate under test
    return self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))

  def _mads_engage(self) -> None:
    self._rx(self._pcm_status_msg(False))
    self._rx(self._pcm_status_msg(True))

  def _mads_brake(self, pressed: bool) -> None:
    # NOT _user_brake_msg: that helper sends CcStat_D_Actl == 0 (ACC main OFF) whenever
    # controls_allowed is False, which is not what a real Lightning does. On the truck a brake
    # press drops CcStat_D_Actl 4/5 (engaged) -> 3 (standby, main still ON). Using the stock
    # helper here would turn ACC main off as a side effect and revoke lateral for the wrong
    # reason, hiding the behaviour under test. (Gemini review finding, 2026-09-05.)
    values = {
      "BpedDrvAppl_D_Actl": 2 if pressed else 1,
      "CcStat_D_Actl": 5 if self.safety.get_controls_allowed() else 3,
    }
    self._rx(self.packer.make_can_msg_safety("EngBrakeData", 0, values))

  def _mads_disengage_no_brake(self) -> None:
    # CcStat_D_Actl 5 -> 3: cruise CANCELLED but ACC MAIN still on, brake released. Deliberately
    # not _pcm_status_msg(False), which sends 0 (main OFF) and would drop lateral via the
    # acc_main revoke instead -- masking the path under test.
    values = {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 3}
    self._rx(self.packer.make_can_msg_safety("EngBrakeData", 0, values))

  def _acc_main_off_msg(self):
    # CcStat_D_Actl == 0 -> ACC main OFF (not standby); brake released
    values = {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 0}
    return self.packer.make_can_msg_safety("EngBrakeData", 0, values)

  def _ppo_msg(self, b1: int, rest: int = 0):
    """0x455 with an explicit payload. Not in any DBC, so it is built by hand -- which is the point:
    the panda must judge the BYTES, not trust that the host built them correctly."""
    dat = bytes([0, b1] + [rest] * 6)
    return libsafety_py.make_CANPacket(MSG_PnwProPowerOnboard, 0, dat)

  def test_pro_power_only_the_ON_press_at_standstill_is_allowed(self):
    """Fable review 2026-09-07, must-fix 2. Allowlisting 0x455 bounds NOTHING on its own: before
    this pin, the OFF-request pulse, an all-0xff payload, and a press WHILE MOVING were all accepted
    by the panda. Every 'never turns it off / never while moving' guarantee lived in Python, which
    is the arrangement safety.h explicitly warns against."""
    self.safety.set_controls_allowed(False)          # deliberately: this frame needs no authority

    # standstill -- the only state in which any Pro Power press may go out
    self._rx(self._vehicle_moving_msg(0))
    self.assertTrue(self._tx(self._ppo_msg(0x40)), "the ON press at standstill must be allowed")
    self.assertFalse(self._tx(self._ppo_msg(0x00)), "the OFF request must NEVER be transmittable")
    self.assertFalse(self._tx(self._ppo_msg(0x80)), "the idle/resting payload must not be sent")
    self.assertFalse(self._tx(self._ppo_msg(0xFF, 0xFF)), "junk must be refused")
    self.assertFalse(self._tx(self._ppo_msg(0x40, 0x01)), "trailing bytes must be zero")

    # moving -- nothing at all, including the otherwise-valid press
    self._rx(self._vehicle_moving_msg(10))
    self.assertFalse(self._tx(self._ppo_msg(0x40)), "no Pro Power press may go out while moving")

    # and back at a standstill it is permitted again
    self._rx(self._vehicle_moving_msg(0))
    self.assertTrue(self._tx(self._ppo_msg(0x40)))

  def _lka_angle_msg(self, angle_mode_engaged: bool, shadow_curvature: float = 0.0):
    addr, dat, bus = self.packer.make_can_msg("Lane_Assist_Data1", 0, {"LkaActvStats_D2_Req": 0})
    dat = bytearray(dat)
    raw = int(round(shadow_curvature / 1e-6))
    raw = max(-32768, min(32767, raw)) & 0xFFFF
    dat[4] |= 1 if angle_mode_engaged else 0
    dat[5] = (raw >> 8) & 0xFF
    dat[6] = raw & 0xFF
    return libsafety_py.make_CANPacket(addr, bus, bytes(dat))

  def test_angle_mode_value_range_requires_engaged_flag(self):
    """ANTI-HOLE: the wide DBC path_angle range (+-0.5/0.5235 rad) only applies once
    ford_bp_angle_mode_engaged is corroborated via Lane_Assist_Data1 -- a frame cannot unlock it by
    merely sending curvature=0. 0.35 rad is inside the wide DBC range but outside the tight
    curvature-mode +-0.25 rad cap that applies whenever the corroboration is absent."""
    self._reset_last_values()
    speed = 5.
    self._reset_curvature_measurement(0, speed)
    self.safety.set_controls_allowed(True)

    self._tx(self._lka_angle_msg(False))  # ensure the static starts disarmed
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))

    # Corroborate angle mode
    self._tx(self._lka_angle_msg(True))
    self._ramp_path(0.35)

    # Revoking the flag re-tightens the value range on the very next frame.
    self._tx(self._lka_angle_msg(False))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))

  def test_angle_mode_curvature_zero_requires_controls_allowed(self):
    """ANTI-HOLE: when desired_curvature == 0 (angle mode's normal operating point -- it holds
    curvature at the inactive sentinel while path_angle does the real steering),
    steer_angle_cmd_checks's deviation-vs-measured logic goes moot, so this port substitutes an
    explicit controls_allowed gate in its place (bp-7.0 used `controls_allowed ||
    controls_allowed_lateral` here for MADS; this tree has none, so plain controls_allowed --
    strictly narrower -- is substituted; see the identical comment at both call sites in ford.h).
    Prove the substitution actually gates: a small path_angle command, comfortably inside both the
    ROC and (engaged, widened) value budgets so nothing else could explain a block, is allowed
    while engaged and blocked while disengaged.

    angle2pnw hardening round 2: the LKA corroboration must happen WHILE controls_allowed is
    True (see ford_bp_angle_mode_engaged's assignment gate in ford.h) -- so
    set_controls_allowed(True) now runs before the corroborating LKA send, not after."""
    self._reset_last_values()
    self._reset_curvature_measurement(0, 5.)
    self.safety.set_controls_allowed(True)
    self._tx(self._lka_angle_msg(True))  # corroborate angle mode -- the realistic operating point

    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0.03, 0, 0)))

    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.03, 0, 0)))

  def test_angle_mode_shadow_curvature_deviation_check(self):
    """angle2pnw: ford_shadow_curvature_error_check fires when angle mode is confirmed engaged and
    the commanded shadow_curvature diverges from measured curvature by more than the tolerance,
    above angle_error_min_speed -- the only cross-check angle mode has against reality, since
    desired_curvature stays pinned at the inactive sentinel (0) on the wire in that mode."""
    self._reset_last_values()
    speed = 15.  # > FORD_STEERING_LIMITS.angle_error_min_speed (10.0)
    self._reset_curvature_measurement(0, speed)  # measured curvature ~= 0
    self.safety.set_controls_allowed(True)

    self._tx(self._lka_angle_msg(True, shadow_curvature=0.0))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0.03, 0, 0)))

    # shadow_curvature far from measured (0.015 1/m, well beyond MAX_CURVATURE_ERROR=0.002): the
    # corroborated deviation check blocks it even though desired_curvature is 0 on the wire.
    self._tx(self._lka_angle_msg(True, shadow_curvature=0.015))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.03, 0, 0)))

    # Dropping the engaged flag (curvature mode) skips the check entirely -- same frame passes.
    self._tx(self._lka_angle_msg(False))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0.03, 0, 0)))

  def test_curvature_error_uses_the_newest_speed(self):
    """The error checks start above 10 m/s of the newest speed sample, not of an older one"""
    low, high = self.CURVATURE_ERROR_MIN_SPEED - 1, self.CURVATURE_ERROR_MIN_SPEED + 1

    def set_newest_speed(curvature, old, new):
      self._reset_last_values()
      self._reset_curvature_measurement(curvature, old)
      self._rx(self._speed_msg(new))
      self._rx(self._speed_msg_2(new))
      self.safety.set_controls_allowed(True)

    for old, new in ((low, high), (high, low)):
      with self.subTest(old=old, new=new):
        # angle mode: the shadow curvature is outside the error band
        set_newest_speed(0, old, new)
        self._tx(self._lka_angle_msg(True, shadow_curvature=0.01))
        self.assertEqual(new == low, self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, 0, 0)))
        self._tx(self._lka_angle_msg(False))

        # curvature: outside the error band it must go towards the measured one
        set_newest_speed(0.01, old, new)
        self.assertEqual(new == low, self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, 1 / self.DEG_TO_CAN, 0)))

        # curvature: the table is skipped on the way back to the error band
        set_newest_speed(0.01, old, new)
        step = self._get_max_curvature_delta_can(low)
        self.assertGreater(step, self._get_max_curvature_table_delta_can(low))
        self.assertEqual(new == high, self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, step / self.DEG_TO_CAN, 0)))

  def test_angle_mode_curvature_still_rate_checked(self):
    """A curvature next to the path angle gets the normal curvature checks, also in angle mode"""
    self._reset_last_values()
    self._reset_curvature_measurement(0, 15.)
    self.safety.set_controls_allowed(True)
    self._tx(self._lka_angle_msg(True))
    max_can = min(self._get_max_curvature_table_delta_can(15.), self._get_max_curvature_delta_can(15.))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, (max_can + 1) / self.DEG_TO_CAN, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, self.PATH_ANGLE_UNIT, max_can / self.DEG_TO_CAN, 0)))

  def test_angle_mode_frame_with_curvature_gets_no_angle_mode_limits(self):
    """Only the curvature is checked in such a frame, not the shadow curvature, so the path angle may be no more than a trim"""
    self._reset_curvature_measurement(0, 5.)
    self.safety.set_controls_allowed(True)
    for path_angle, step, should_tx in ((0.35, 0., False), (0.2, 0., True), (0.2, 0.01, False)):
      self._tx(self._lka_angle_msg(True))
      self._ramp_path(path_angle)
      msg = self._lat_ctl_msg(True, 0, path_angle + step, 1 / self.DEG_TO_CAN, 0)
      self.assertEqual(should_tx, self._tx(msg), f"{path_angle=} {step=}")

  def test_angle_mode_ramp_goes_on_after_the_refused_first_frame(self):
    """On an engagement the first steering frame can be older than the first declaration with authority, and is refused. The ramp that
    openpilot goes on with must pass (recorded in 0000044b and 000002f4), a faster one must not"""
    for speed, step in ((15., 0.0425), (30., 0.009)):  # below the angle mode rate, far above the narrow one
      for factor, should_tx in ((2, True), (3, False)):
        self._reset_last_values()
        self._reset_curvature_measurement(0, speed)
        self.safety.set_controls_allowed(False)
        self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0)))
        self._tx(self._lka_angle_msg(True))
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, step, 0, 0)))
        self._tx(self._lka_angle_msg(True))
        self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, factor * step, 0, 0)), (speed, factor))

  def test_angle_mode_keeps_the_path_offset_range(self):
    self._reset_curvature_measurement(0, 5.)
    self.safety.set_controls_allowed(True)
    self._tx(self._lka_angle_msg(True))
    self._ramp_path(0.1, 1.)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 1.01, 0.1, 0, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 1., 0.1, 0, 0)))

  def test_refused_lka_frame_declares_nothing(self):
    self._reset_last_values()
    self._reset_curvature_measurement(0, 5.)
    self.safety.set_controls_allowed(True)
    msg = self._lka_angle_msg(True)
    msg[0].data[0] |= 1 << 5  # an action
    self.assertFalse(self._tx(msg))
    self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))

  def test_curvature_zero_step_still_roc_checked(self):
    """BLOCKER (Gemini): in CURVATURE mode (angle mode NOT corroborated), a command of exactly 0
    must NOT skip steer_angle_cmd_checks's result. The pre-fix code (`if (desired_curvature != 0)
    { violation |= curvature_violation }`) applied regardless of mode, so curvature == 0 always
    skipped applying the check -- a one-frame step from full-lock curvature straight to 0 defeated
    the deployed unwind-rate limit. A nonzero path_angle keeps this frame out of the neutral/
    reset-frame classification, isolating the
    curvature ROC/deviation check specifically."""
    self._reset_last_values()
    speed = 25.
    self._reset_curvature_measurement(self.MAX_CURVATURE, speed)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(self.MAX_CURVATURE)  # prime desired_angle_last at full lock
    self._tx(self._lka_angle_msg(False))  # ensure curvature mode (angle NOT corroborated)

    # a one-frame step from MAX_CURVATURE to 0; a 1-CAN-unit path_angle avoids the neutral/reset
    # classification without itself being able to trip any path_angle check.
    tiny_path_angle = 1 / self.PATH_ANGLE_DEG_TO_CAN
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, tiny_path_angle, 0, 0)))

  def test_angle_mode_shadow_curvature_checked_after_a_neutral_frame(self):
    """A neutral frame, routine on any straight stretch, must not wave through a divergent shadow curvature"""
    self._reset_last_values()
    speed = 15.  # > angle_error_min_speed
    self._reset_curvature_measurement(0, speed)
    self._tx(self._lka_angle_msg(True, shadow_curvature=0.0))
    self.safety.set_controls_allowed(True)

    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))

    # a divergent shadow_curvature must still be blocked
    self._tx(self._lka_angle_msg(True, shadow_curvature=0.015))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.03, 0, 0)))

  def test_angle_mode_wide_range_requires_controls_allowed(self):
    """SHOULD-FIX (Fable + Gemini): the corroborating angle_mode_engaged bit alone must never
    unlock the wide DBC path_angle range -- controls_allowed must ALSO be true, both at the moment
    the bit is read (LKA TX) and at the moment the range is selected (LMC/LMC2 TX). Set the LKA
    angle bit while disengaged, then probe: the tight range must still apply."""
    self._reset_last_values()
    speed = 5.
    self._reset_curvature_measurement(0, speed)

    self.safety.set_controls_allowed(False)
    self._tx(self._lka_angle_msg(True))  # bit set, but controls_allowed is False right now

    self.safety.set_controls_allowed(True)
    # 0.35 rad: inside the wide DBC range, outside the tight +-0.25 cap. If the flag had latched
    # True despite being set while disengaged, this would incorrectly pass now.
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))

    # sanity: corroborating the SAME bit while controls_allowed is True DOES unlock the wide range
    self._tx(self._lka_angle_msg(True))
    self._ramp_path(0.35)

  def _lc_status_msg(self, state: int):
    return self.packer.make_can_msg_safety("Lane_Assist_Data3_FD1", 0, {"LatCtlSte_D_Stat": state})

  def _cam_lka_forwarded(self) -> bool:
    """One camera Lane_Assist_Data1 frame through the forward hook (it counts the hold down)."""
    return self.safety.safety_fwd_hook(2, MSG_Lane_Assist_Data1) == 0

  def test_lka_camera_never_forwarded_without_fallback_bit(self):
    """Without bit 0x2000, or on a CAN Ford, the camera's frame is blocked in every state, exactly as
    before lkafwd2pnw: fresh idle status, after own frames and holds ran out, after an active request."""
    if self.LKA_FWD:
      self.skipTest("bit set on CAN FD: forwards by status")
    self.safety.set_timer(1000000)
    for state in (1, 0, 4, 5, 2, 3, 1):
      self._rx(self._lc_status_msg(state))
      for _ in range(20):
        self.assertFalse(self._cam_lka_forwarded())
    self.assertTrue(self._tx(self._lkas_command_msg(0)))
    for _ in range(20):
      self._rx(self._lc_status_msg(1))
      self.assertFalse(self._cam_lka_forwarded())
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))
    self._rx(self._lc_status_msg(1))
    self.assertFalse(self._cam_lka_forwarded())

  def test_lka_camera_blocked_until_first_status(self):
    """Never-received status = unknown = blocked; the first idle status opens the forward."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    for _ in range(10):
      self.assertFalse(self._cam_lka_forwarded())
    self._rx(self._lc_status_msg(1))
    for _ in range(10):
      self.assertTrue(self._cam_lka_forwarded())

  def test_lka_camera_blocked_on_stale_status(self):
    """A status older than 150 ms (5 frames at 33 Hz) is stale: the camera's frame is blocked again,
    long before safety_tick's 1 s lag check, and the next status opens it again."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self.safety.set_timer(1000000)
    self._rx(self._lc_status_msg(1))
    self.safety.set_timer(1000000 + 150000)
    self.assertTrue(self._cam_lka_forwarded())
    self.safety.set_timer(1000000 + 150001)
    self.assertFalse(self._cam_lka_forwarded())
    self._rx(self._lc_status_msg(1))
    self.assertTrue(self._cam_lka_forwarded())

  def test_lka_stale_status_survives_timer_wrap(self):
    """Once stale, the status stays stale: the uint32 us timer wraps after ~71.6 min, and the old status time
    must not read as fresh again (Carbon round 2, finding 5)."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self.safety.set_timer(1000000)
    self._rx(self._lc_status_msg(1))
    self.safety.set_timer(2000000)
    self.assertFalse(self._cam_lka_forwarded())
    self.safety.set_timer(1000000 + 100000)  # the timer wrapped around into the old window
    self.assertFalse(self._cam_lka_forwarded())

  def test_lka_own_frame_holds_camera(self):
    """openpilot's own frame shuts the camera's out for FORD_LKA_HOLD_FRAMES camera frames."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self._rx(self._lc_status_msg(1))
    self.assertTrue(self._tx(self._lkas_command_msg(0)))
    for _ in range(7):
      self.assertFalse(self._cam_lka_forwarded())
    self.assertTrue(self._cam_lka_forwarded())
    # every own frame starts the hold again, so a host sending at 33 Hz keeps the camera out
    self.assertTrue(self._tx(self._lkas_command_msg(0)))
    self.assertFalse(self._cam_lka_forwarded())

  def test_lka_refused_own_frame_does_not_hold(self):
    """A frame the panda refuses never reaches the PSCM, so it must not shut the camera out."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self._rx(self._lc_status_msg(1))
    self.assertFalse(self._tx(self._lkas_command_msg(1)))
    self.assertTrue(self._cam_lka_forwarded())

  def test_lka_active_request_holds_until_idle_status(self):
    """From an active steering request let through, the camera stays out until the PSCM reports
    lane centering neither active nor ramping out, however long that takes."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self._reset_last_values()
    self._reset_curvature_measurement(0, 20.)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))
    self._rx(self._lc_status_msg(1))  # an idle status from before the request was processed
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))
    for _ in range(30):
      self.assertFalse(self._cam_lka_forwarded())
    for state in (2, 3):
      self._rx(self._lc_status_msg(state))
      for _ in range(30):
        self.assertFalse(self._cam_lka_forwarded())
    self._rx(self._lc_status_msg(1))
    self.assertTrue(self._cam_lka_forwarded())

  def test_lka_status_engaged_holds_camera(self):
    """The PSCM reporting lane centering active or ramping out holds the camera out by itself."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    for state in (2, 3):
      self._rx(self._lc_status_msg(state))
      self.assertFalse(self._cam_lka_forwarded())
      self._rx(self._lc_status_msg(1))
      self.assertTrue(self._cam_lka_forwarded())
    # only 2 and 3 hold: the 3-bit field's other values (6, 7 would alias to 2, 3 under a 2-bit mask) do not
    for state in (0, 4, 5, 6, 7):
      self._rx(self._lc_status_msg(state))
      self.assertTrue(self._cam_lka_forwarded(), f"{state=}")

  def test_lka_inactive_steering_frames_do_not_hold(self):
    """The host sends an inactive steering frame at 20 Hz at all times; those must not shut the camera
    out, or the feature silently does nothing (Fable finding 1b)."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self._reset_curvature_measurement(0, 20.)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for _ in range(30):
        self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0)))
        self._rx(self._lc_status_msg(1))
        self.assertTrue(self._cam_lka_forwarded())

  def test_lka_refused_active_request_does_not_hold(self):
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))
    self._rx(self._lc_status_msg(1))
    self.assertTrue(self._cam_lka_forwarded())

  def test_lka_forward_drops_angle_mode(self):
    """Once the camera's frame is forwarded, openpilot's angle-mode bit (read from its own last
    frame) is stale and must not keep the wide path_angle range open."""
    if not self.LKA_FWD:
      self.skipTest("needs CAN FD and bit 0x2000")
    self._reset_last_values()
    self._reset_curvature_measurement(0, 5.)
    self.safety.set_controls_allowed(True)
    self._tx(self._lka_angle_msg(True))
    self._ramp_path(0.35)
    self._rx(self._lc_status_msg(1))
    for _ in range(20):  # count the hold down (bounded: a hold that never counts down fails, not hangs)
      if self._cam_lka_forwarded():
        break
    else:
      self.fail("camera Lane_Assist_Data1 never forwarded after the hold")
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)), "stale angle-mode bit still unlocks the wide range")
    # a blocked camera frame changes nothing: the PSCM still has openpilot's frame
    self._tx(self._lka_angle_msg(True))
    self.assertFalse(self._cam_lka_forwarded())
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))
    # openpilot's next own frame sets it again
    self._tx(self._lka_angle_msg(True))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0.35, 0, 0)))

  def test_path_angle_limits(self):
    """Path angle: per-frame rate-of-change limit + |0.25| rad value limit (BluePilot values)."""
    self._reset_last_values()
    speed = 5.
    self._reset_curvature_measurement(2e-5, speed)
    self.safety.set_controls_allowed(True)
    curv = 2e-5  # 1 CAN unit — keeps every frame a non-reset frame
    unit = 1 / self.PATH_ANGLE_DEG_TO_CAN

    # per-frame ROC allowance (safety fudges speed by -1 m/s): interp * deg_to_can + 1
    delta = int(np.interp(speed - 1, self.PATH_ANGLE_RATE_BP, self.PATH_ANGLE_RATE) * self.PATH_ANGLE_DEG_TO_CAN + 1)

    # stepping within the ROC from 0 is allowed
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, delta * unit, curv, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 2 * delta * unit, curv, 0)))
    # exceeding the ROC is blocked
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, (3 * delta + 1) * unit, curv, 0)))

    # value limit
    self._ramp_path(self.MAX_PATH_ANGLE, curvature=curv)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, self.MAX_PATH_ANGLE + unit, curv, 0)))  # 1 unit above: value violation
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, self.MAX_PATH_ANGLE, curv, 0)))          # at the limit: allowed

    # steer request off: nonzero path_angle blocked (curvature nonzero, so not a reset frame)
    self.assertFalse(self._tx(self._lat_ctl_msg(False, 0, delta * unit, curv, 0)))

  def test_path_offset_limits(self):
    """Path offset: per-frame rate-of-change limit + |1.0| m value limit (BluePilot values)."""
    self._reset_last_values()
    speed = 5.
    self._reset_curvature_measurement(2e-5, speed)
    self.safety.set_controls_allowed(True)
    curv = 2e-5
    unit = 1 / self.PATH_OFFSET_DEG_TO_CAN

    delta = int(np.interp(speed - 1, self.PATH_OFFSET_RATE_BP, self.PATH_OFFSET_RATE) * self.PATH_OFFSET_DEG_TO_CAN + 1)

    self.assertTrue(self._tx(self._lat_ctl_msg(True, delta * unit, 0, curv, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 2 * delta * unit, 0, curv, 0)))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, (3 * delta + 1) * unit, 0, curv, 0)))

    self._ramp_path(0, self.MAX_PATH_OFFSET, curv)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, self.MAX_PATH_OFFSET + unit, 0, curv, 0)))  # 1 unit above: value violation
    self.assertTrue(self._tx(self._lat_ctl_msg(True, self.MAX_PATH_OFFSET, 0, curv, 0)))          # at the limit: allowed

    self.assertFalse(self._tx(self._lat_ctl_msg(False, delta * unit, 0, curv, 0)))

  def _start(self, speed, angle_mode=False, curvature=0.):
    """Engaged, a neutral frame of mode 0 is the last accepted one"""
    self.setUp()
    self._reset_curvature_measurement(curvature, speed)
    self.now = getattr(self, "now", 0) + 1_000_000
    self.safety.set_timer(self.now)
    self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False)))
    self.safety.set_controls_allowed(True)
    self._tx(self._lka_angle_msg(angle_mode, shadow_curvature=curvature))

  def _send_can(self, path_angle=0, path_offset=0, curvature=0, after_us=50_000):
    """CAN units. after_us: time since the last steering frame"""
    self.now = (self.now + after_us) & 0xFFFFFFFF
    self.safety.set_timer(self.now)
    return self._tx(self._lat_ctl_msg(True, path_offset / self.PATH_OFFSET_DEG_TO_CAN, path_angle / self.PATH_ANGLE_DEG_TO_CAN,
                                      curvature / self.DEG_TO_CAN, 0, increment_timer=False))

  def _path_deltas(self, speed, angle_mode=False):
    table = (self.PATH_ANGLE_MODE_RATE_BP, self.PATH_ANGLE_MODE_RATE) if angle_mode else (self.PATH_ANGLE_RATE_BP, self.PATH_ANGLE_RATE)
    return (int(np.interp(speed - 1, *table) * self.PATH_ANGLE_DEG_TO_CAN + 1),
            int(np.interp(speed - 1, self.PATH_OFFSET_RATE_BP, self.PATH_OFFSET_RATE) * self.PATH_OFFSET_DEG_TO_CAN + 1))

  def test_path_rate_is_one_step_per_frame_period_since_the_last_accepted_frame(self):
    """Refused frames move nothing. The time since the last accepted frame allows a ramp to go on, up to 3 steps"""
    for angle_mode in (False, True):
      fixed = {"path_angle": 1, "curvature": 0 if angle_mode else 1}
      for signal, delta in zip(("path_angle", "path_offset"), self._path_deltas(5., angle_mode), strict=True):
        for sign in (-1, 1):
          for elapsed_us, steps in ((0, 1), (50_000, 1), (89_999, 1), (90_000, 2), (139_999, 2), (140_000, 3), (200_000, 3), (750_000, 3)):
            for refused in (0, 2):  # frames on the way there
              with self.subTest(angle_mode=angle_mode, signal=signal, sign=sign, elapsed_us=elapsed_us, refused=refused):
                self._start(5., angle_mode)
                for _ in range(refused):
                  self.assertFalse(self._send_can(**{**fixed, signal: sign * 9 * delta}, after_us=elapsed_us // refused))
                self.assertFalse(self._send_can(**{**fixed, signal: sign * (steps * delta + 1)}, after_us=0 if refused else elapsed_us))
                self.assertTrue(self._send_can(**{**fixed, signal: sign * steps * delta}, after_us=elapsed_us % 2 if refused else 0))
                self.assertFalse(self._send_can(**{**fixed, signal: sign * ((steps + 1) * delta + 1)}, after_us=0))
                self.assertTrue(self._send_can(**{**fixed, signal: sign * (steps + 1) * delta}, after_us=0))

  def test_refused_path_frames_while_disengaged_move_no_reference(self):
    """Neon N1: 50 refused frames without authority, then the first one with it"""
    for angle_mode in (False, True):
      self._start(25., angle_mode)
      self.safety.set_controls_allowed(False)
      self._tx(self._lka_angle_msg(angle_mode))
      for _ in range(50):
        self.assertFalse(self._send_can(path_angle=1000, path_offset=100))
      self.safety.set_controls_allowed(True)
      self._tx(self._lka_angle_msg(angle_mode))
      self.assertFalse(self._send_can(path_angle=1000, path_offset=100))
      self.assertFalse(self._send_can(path_angle=3 * self._path_deltas(25., angle_mode)[0] + 1))
      self.assertFalse(self._send_can(path_angle=1, path_offset=100))

  def test_an_old_reference_is_gone(self):
    """Neon 2, Carbon 1: what the PSCM has counts for a late brake. It drops the command 1 s after the last frame. With and without authority
    in between, with refused frames, with none (the host is silent) and also when the timer wrapped"""
    angle_delta, offset_delta = self._path_deltas(5.)
    last = {"path_angle": 5 * angle_delta, "path_offset": 5 * offset_delta, "curvature": 50}
    for gap_us, kept in ((10_000, True), (361_000, True), (750_000, True), (750_001, False), (2_000_000, False), (60_000_000, False),
                         (2**32 + 100_000, False)):
      for lost_authority in (False, True):
        for frames in (0, 3):
          with self.subTest(gap_us=gap_us, lost_authority=lost_authority, frames=frames):
            self._start(5.)
            for i in range(1, 6):
              self.assertTrue(self._send_can(path_angle=i * angle_delta, path_offset=i * offset_delta, curvature=10 * i))
            self.safety.set_controls_allowed(not lost_authority)
            for _ in range(frames):   # refused for another signal than the curvature
              self.assertFalse(self._send_can(**{**last, "path_offset": 101}, after_us=gap_us // (frames + 1)))
            if gap_us > 2**32:
              self.safety.set_timer((self.now + 2_000_000) & 0xFFFFFFFF)
              self._rx(self._speed_msg(5.))
            self.safety.set_controls_allowed(True)
            after_us = gap_us - frames * (gap_us // (frames + 1))
            self.assertEqual(kept, self._send_can(**last, after_us=after_us))
            self.assertEqual(self.safety.get_desired_curvature_last(), 50 if kept else 0)
            if not kept:
              ramp = {"path_angle": 3 * angle_delta, "path_offset": 3 * offset_delta}
              self.assertFalse(self._send_can(**{**ramp, "path_angle": 3 * angle_delta + 1}, after_us=0))
              self.assertFalse(self._send_can(**{**ramp, "path_offset": 3 * offset_delta + 1}, after_us=0))
              self.assertTrue(self._send_can(**ramp, after_us=0))

  def test_no_full_lock_after_a_silent_host(self):
    """Neon 2: full lock at 7 m/s, no frame for 60 s, then the same command on the freeway"""
    for disengaged in (False, True):
      for sign in (-1, 1):
        self._start(7., True)
        for i in range(1, 11):
          self.assertTrue(self._send_can(path_angle=sign * 100 * i))
        if disengaged:
          self.safety.set_controls_allowed(False)
        self.now += 60_000_000
        self.safety.set_timer(self.now)
        self._reset_curvature_measurement(0, 30.)
        self.safety.set_controls_allowed(True)
        for _ in range(20):
          self._tx(self._lka_angle_msg(True))
          self.assertFalse(self._send_can(path_angle=sign * 1000))
        self.assertFalse(self._send_can(path_angle=sign * (3 * self._path_deltas(30., True)[0] + 1)))

  def _late_brake(self, speed, late_us, frame_after_us, angle_mode, sent, value, meas=0, refused_first=0):
    """sent: the accepted values. value(i): what openpilot sends i frames later. frame_after_us: cruise drops so long after the last of
    them. refused_first: frames refused with authority before that. Returns the results after the brake"""
    self.setUp()
    self._mads_apply(True)
    self._reset_curvature_measurement(meas / self.DEG_TO_CAN, speed)
    self._mads_engage()
    self.now = getattr(self, "now", 0) + 1_000_000
    self.safety.set_timer(self.now)
    self._tx(self._lka_angle_msg(angle_mode, shadow_curvature=meas / self.DEG_TO_CAN))
    self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False)))
    for can in sent:
      self.assertTrue(self._send_can(**can))
    for _ in range(refused_first):
      self.assertFalse(self._send_can(**{**sent[-1], "path_offset": 101}))
    drop, i = self.now + frame_after_us, refused_first + 1
    self.safety.set_timer(drop)
    self._mads_disengage_no_brake()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    while self.now + 50_000 < drop + late_us:
      self._tx(self._lka_angle_msg(angle_mode))
      self.assertFalse(self._send_can(**value(i)))
      i += 1
    self.safety.set_timer(drop + late_us)
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    result = []
    for j in range(4):
      self._tx(self._lka_angle_msg(angle_mode, shadow_curvature=meas / self.DEG_TO_CAN))
      result.append(self._send_can(**value(i + j)))
    return result

  def test_late_brake_in_a_curve_keeps_the_steering(self):
    """Neon 4, Carbon 4: the panda takes the lateral authority when cruise drops, and gives it back with the brake, 321 and 361 ms later on
    the truck and up to 600 ms. A steady command must pass after it, with an angle and with a curvature"""
    for late_us in (20_000, 60_000, 200_000, 321_000, 361_000, 599_000):
      for frame_after_us in (1_000, 49_000):
        for speed, delta, steps in ((8., 60, 8), (26., 19, 5), (30., 19, 10)):
          sent = [{"path_angle": i * delta} for i in range(1, steps + 1)]
          self.assertEqual([True] * 4, self._late_brake(speed, late_us, frame_after_us, True, sent, lambda _, last=sent[-1]: last), (speed, late_us))
        for sign in (-1, 1):
          sent = [{"curvature": sign * i * 20, "path_angle": sign} for i in range(1, 21)]
          self.assertEqual([True] * 4, self._late_brake(20., late_us, frame_after_us, False, sent, lambda _, last=sent[-1]: last, sign * 350), late_us)
    # frames refused with authority just before it
    for late_us, refused_first in ((50_000, 4), (361_000, 4)):
      sent = [{"path_angle": i * 19} for i in range(1, 11)]
      self.assertEqual([True] * 4, self._late_brake(26., late_us, 10_000, True, sent, lambda _: {"path_angle": 190}, refused_first=refused_first))
    # in the middle of the fastest ramp, up to 3 steps
    for speed in (8., 15., 25.):
      delta = self._path_deltas(speed, True)[0]
      sent = [{"path_angle": i * delta} for i in range(1, 5)]
      self.assertEqual([True] * 4, self._late_brake(speed, 60_000, 10_000, True, sent, lambda i, d=delta: {"path_angle": (4 + i) * d}))

  def test_a_neutral_frame_relaxes_no_limit(self):
    """Neon 1, Carbon 2: a frame of only zeros gave 60 frames without our rate limits, with the angle mode bit off a step of 0.25 rad and 1 m"""
    for angle_mode in (False, True):
      for speed in (5., 30.):
        angle_delta, offset_delta = self._path_deltas(speed, angle_mode)
        for sign in (-1, 1):
          self._start(speed, angle_mode)
          for value in ({"path_angle": 500, "path_offset": 100}, {"path_angle": 519}, {"path_angle": angle_delta + 1}, {"path_offset": offset_delta + 1}):
            self.assertTrue(self._send_can())
            self.assertFalse(self._send_can(**{k: sign * v for k, v in value.items()}), value)
            self._tx(self._lka_angle_msg(False))
            self.assertFalse(self._send_can(path_angle=sign * 500, path_offset=sign * 100))
            self._tx(self._lka_angle_msg(angle_mode))
          self.assertTrue(self._send_can())
          self.assertTrue(self._send_can(path_angle=sign * angle_delta, path_offset=sign * offset_delta))
          # and is no jump back while steering. Not steering is
          for i in range(2, 9):
            self.assertTrue(self._send_can(path_angle=sign * i * angle_delta, path_offset=sign * offset_delta))
          self.assertFalse(self._send_can())
          self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0)))
          self.assertTrue(self._send_can())
    # the curvature table too
    self._start(27.)
    table_can = self._get_max_curvature_table_delta_can(27.)
    for curvature, should_tx in ((table_can + 1, False), (table_can, True)):
      self.assertTrue(self._send_can())
      self.assertEqual(should_tx, self._send_can(curvature=curvature))

  def test_a_mode_change_takes_no_reference_over_the_range(self):
    """Carbon 2: from more than half lock in angle mode there is no step into the range of the curvature mode, and back only on the ramp"""
    self._start(7., True)
    for i in range(1, 9):
      self.assertTrue(self._send_can(path_angle=100 * i))
    self._tx(self._lka_angle_msg(False))
    for path_angle in (800, 500, 0, -500):
      self.assertFalse(self._send_can(path_angle=path_angle))
    self._tx(self._lka_angle_msg(True))
    self.assertFalse(self._send_can(path_angle=-500, after_us=0))
    self.assertTrue(self._send_can(path_angle=800, after_us=0))

  def test_no_jump_from_a_curvature_to_angle_mode(self):
    """Round 4: the angle mode bit skipped the curvature checks, so the curvature went to 0 in one frame, or in two with a refused one before"""
    # speed, curvature, path angle of the jump: Neon's two cases and Carbon's two
    for speed, last, path_angle in ((26., 200, -19), (9.9, 1000, -113), (25., 300, -19), (12., 1000, -104)):
      for sign in (-1, 1):
        for refused_first in (None, {"curvature": 700 * sign}, {"curvature": -last * sign}, {"curvature": 0, "path_angle": path_angle * sign}):
          with self.subTest(speed=speed, last=last, sign=sign, refused_first=refused_first):
            self._start(speed)
            for curvature in range(5, last + 5, 5):
              meas = sign * (0 if speed < 10. else curvature) / self.DEG_TO_CAN
              self._reset_curvature_measurement(meas, speed)
              self.assertTrue(self._send_can(curvature=sign * curvature))
            if refused_first is not None:
              self.assertFalse(self._send_can(**refused_first, after_us=1000))
            self._tx(self._lka_angle_msg(True, shadow_curvature=meas))
            for value in (path_angle, 0):
              self.assertFalse(self._send_can(path_angle=sign * value))
              self.assertEqual(self.safety.get_desired_curvature_last(), sign * last)
            # Neon, older: refused, then a small one of the other sign
            self.assertFalse(self._send_can(curvature=-sign))
            # openpilot changes with a frame that does not steer, then angle mode is there at once
            self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False)))
            self.assertTrue(self._send_can(path_angle=sign * path_angle))

  def test_what_moves_the_reference(self):
    """Every event against every value of the reference: only an accepted frame and the age move it"""
    angle_delta, offset_delta = self._path_deltas(5.)
    unit = 1 / self.PATH_ANGLE_DEG_TO_CAN

    def frame(**can):
      self.assertFalse(self._send_can(**can, after_us=0))

    def no_authority(send):
      self.safety.set_controls_allowed(False)
      send()
      self.safety.set_controls_allowed(True)

    def bad_lka():
      msg = self._lka_angle_msg(True)
      msg[0].data[0] |= 1 << 5
      self.assertFalse(self._tx(msg))

    def old(then_us):
      self.now = (self.now + 751_000) & 0xFFFFFFFF
      self.safety.set_timer(self.now)
      self._rx(self._speed_msg(5.))
      self.now += then_us - 50_000   # _send_can adds it

    for angle_mode in (False, True):
      ref = {"curvature": 0 if angle_mode else 50, "path_angle": 5 * angle_delta, "path_offset": 5 * offset_delta}
      zero = dict.fromkeys(ref, 0)
      delta = {"path_angle": self._path_deltas(5., angle_mode)[0], "path_offset": offset_delta}
      if not angle_mode:
        delta["curvature"] = self._get_max_curvature_table_delta_can(5.)
      events = {
        "none": (lambda: None, ref),
        "refused curvature": (lambda: frame(curvature=999), ref),
        "refused path angle": (lambda: frame(path_angle=1001), ref),
        "refused path offset": (lambda: frame(path_offset=101), ref),
        "refused neutral": (frame, ref),
        "refused not steering": (lambda: self.assertFalse(self._tx(self._lat_ctl_msg(False, 0, unit, 0, 0, increment_timer=False))), ref),
        "refused for authority": (lambda ref=ref: no_authority(lambda: frame(**ref)), ref),
        "authority away and back": (lambda: no_authority(lambda: None), ref),
        "Lane_Assist_Data1 off": (lambda: self._tx(self._lka_angle_msg(False)), ref),
        "Lane_Assist_Data1 on": (lambda: self._tx(self._lka_angle_msg(True)), ref),
        "Lane_Assist_Data1 refused": (bad_lka, ref),
        "camera Lane_Assist_Data1": (lambda: self.safety.safety_fwd_hook(2, MSG_Lane_Assist_Data1), ref),
        "received": (lambda: self._reset_curvature_measurement(0, 5.), ref),
        "not steering": (lambda: self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False))), zero),
        "not steering, no authority": (lambda: no_authority(lambda: self.assertTrue(
          self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False)))), zero),
        "too old": (lambda: old(0), zero),
        "too old, then silent": (lambda: old(200_000), zero),
      }
      for name, (event, expected) in events.items():
        steps = 3 if name.startswith("too old") else 1
        for signal in delta:
          for over in (1, 0):
            with self.subTest(angle_mode=angle_mode, event=name, signal=signal, over=over):
              self._start(5., angle_mode)
              for i in range(1, 6):
                can = {k: v * i // 5 for k, v in ref.items()}
                self.assertTrue(self._send_can(**can))
              event()
              self._tx(self._lka_angle_msg(angle_mode))
              self.assertEqual(self.safety.get_desired_curvature_last(), expected["curvature"])
              # the curvature check has no steps, the path signals have
              value = expected[signal] + (1 if signal == "curvature" else steps) * delta[signal] + over
              self.assertEqual(not over, self._send_can(**{**expected, signal: value}))
              self.assertEqual(self.safety.get_desired_curvature_last(), value if signal == "curvature" and not over else expected["curvature"])

  def test_refused_burst_buys_no_step(self):
    """Neon N1: 7 refused frames 1 ms apart, 50 of them and then one after the message rate check ends, full lock at 10 m/s"""
    self._start(25., True)
    delta = self._path_deltas(25., True)[0]
    self.assertTrue(self._send_can(path_angle=1))
    for _ in range(8):
      self.assertFalse(self._send_can(path_angle=208, after_us=1000))
    self.assertFalse(self._send_can(path_angle=1 + delta + 1, after_us=1000))

    self._start(25., True)
    self.assertTrue(self._send_can(path_angle=1))
    for _ in range(50):
      self.assertFalse(self._send_can(path_angle=1000, after_us=100))
    for after_us in (120_000, 125_000, 1000, 125_000, 125_000):
      self.assertFalse(self._send_can(path_angle=1000, after_us=after_us))
    self.assertFalse(self._send_can(path_angle=1 + 3 * delta + 1))
    self.assertTrue(self._send_can(path_angle=1 + 3 * delta))

    self._start(10., True)
    for _ in range(9):
      self.assertFalse(self._send_can(path_angle=1000))

  def test_the_angle_mode_rate_is_for_angle_mode_frames_only(self):
    """Neon N1 and Carbon C2: refused angle mode frames buy no path angle for a frame with a curvature, which has the narrow limits"""
    for frames, refused, value in ((6, 500, 500), (1, 88, 92)):
      self._start(15.)
      for _ in range(frames):
        self.assertFalse(self._send_can(path_angle=refused))
      self._tx(self._lka_angle_msg(True))
      self.assertFalse(self._send_can(path_angle=value, curvature=1))
      self.assertFalse(self._send_can(path_angle=3 * self._path_deltas(15.)[0] + 1, curvature=1))
      self.assertTrue(self._send_can(path_angle=3 * self._path_deltas(15.)[0], curvature=1))

  def test_refused_frame_does_not_move_the_curvature_reference(self):
    """Neon N3 and Carbon C3: curvatures that pass in frames that are refused for another signal"""
    for speed, meas, ramp, refused in ((9.9, 0, range(100, 800, 100), {"path_offset": 101}),
                                       (20., 200, range(25, 200, 25), {"path_offset": 500}),
                                       (9.9, 0, range(100, 800, 100), {"path_angle": 501}),
                                       (9.9, 0, range(100, 800, 100), {"path_angle": 100})):   # over the rate limit
      with self.subTest(speed=speed, refused=refused):
        self._start(speed, curvature=meas / self.DEG_TO_CAN)
        for curvature in ramp:
          self.assertFalse(self._send_can(curvature=curvature, **refused))
          self.assertEqual(self.safety.get_desired_curvature_last(), 0)
        self.assertFalse(self._send_can(curvature=ramp.stop, path_angle=1))

        # from a value, not only from 0
        self._start(5.)
        self.assertTrue(self._send_can(curvature=20, path_angle=1))
        self.assertFalse(self._send_can(curvature=40, **refused))
        self.assertEqual(self.safety.get_desired_curvature_last(), 20)
        # also one that is refused for the curvature itself: the PSCM still has the old one
        self.assertFalse(self._send_can(curvature=900, path_angle=1))
        self.assertEqual(self.safety.get_desired_curvature_last(), 20)

  def test_each_of_the_two_speeds_ends_the_controls(self):
    """Neon N2 and Carbon C1: in angle mode the limits follow the speed of 0x415, so a wrong one must not wait for the other message"""
    for angle_mode in (False, True):
      for wrong in (0., 5.):
        for msg in (self._speed_msg, self._speed_msg_2):
          self._start(25., angle_mode)
          self.safety.set_controls_allowed_lateral(True)
          self._rx(msg(25. + (wrong / 5.)))   # a small difference is normal
          self.assertTrue(self.safety.get_controls_allowed() and self.safety.get_controls_allowed_lateral())
          self._rx(msg(wrong))
          self.assertFalse(self.safety.get_controls_allowed() or self.safety.get_controls_allowed_lateral())


class TestFordCANFDStockSafety(TestFordSafetyBase):
  SAFETY_PARAM = FordSafetyFlags.CANFD

  STEER_MESSAGE = MSG_LateralMotionControl2

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl2, 0], [MSG_IPMA_Data, 0], [MSG_PnwProPowerOnboard, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                               MSG_IPMA_Data]}


class TestFordCANFDStockLaneChangeSafety(TestFordCANFDStockSafety):
  """lanechgui2pnw: with bit 0x4000 openpilot is the only sender of 0x4D6, the camera's copy is blocked. The classes
  without the bit pin the opposite (test_fwd_hook, test_spam_can_buses)."""
  SAFETY_PARAM = FordSafetyFlags.CANFD | FordSafetyFlags.LANE_CHANGE_UI
  TX_MSGS = TestFordCANFDStockSafety.TX_MSGS + [[MSG_LaneChange_Disp, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (*TestFordCANFDStockSafety.RELAY_MALFUNCTION_ADDRS[0], MSG_LaneChange_Disp)}
  FWD_BLACKLISTED_ADDRS = {2: [*TestFordCANFDStockSafety.FWD_BLACKLISTED_ADDRS[2], MSG_LaneChange_Disp]}

  def test_lane_change_display_any_payload_without_authority(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(MSG_LaneChange_Disp, 0, bytes(8))))


class TestFordCANFDStockLkaFallbackSafety(TestFordCANFDStockSafety):
  """lkafwd2pnw: with bit 0x2000 the camera's Lane_Assist_Data1 is forwarded while openpilot does not hold the PSCM
  (test_lka_*). It is still blocked before the first status."""
  SAFETY_PARAM = FordSafetyFlags.CANFD | FordSafetyFlags.LKA_FALLBACK
  LKA_FWD = True


class TestFordLongitudinalSafetyBase(TestFordSafetyBase):
  def test_mads_longitudinal_still_dies_on_brake(self):
    """MADS grants lateral authority only"""
    self._mads_apply(True)
    self._mads_engage()
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._acc_command_msg(self.INACTIVE_GAS, self.MAX_ACCEL, True)))

  MAX_ACCEL = 2.0  # accel is used for brakes, but openpilot can set positive values
  MIN_ACCEL = -3.5
  INACTIVE_ACCEL = 0.0

  MAX_GAS = 2.0
  MIN_GAS = -0.5
  INACTIVE_GAS = -5.0

  # ACC command
  def _acc_command_msg(self, gas: float, brake: float, brake_actuation: bool, cmbb_deny: bool = False, gas_pred: float | None = None,
                       brake_decel: bool | None = None):
    values = {
      "AccPrpl_A_Rq": gas,                              # [-5|5.23] m/s^2
      "AccPrpl_A_Pred": gas if gas_pred is None else gas_pred,  # [-5|5.23] m/s^2
      "AccBrkTot_A_Rq": brake,                          # [-20|11.9449] m/s^2
      "AccBrkPrchg_B_Rq": 1 if brake_actuation else 0,  # Pre-charge brake request: 0=No, 1=Yes
      "AccBrkDecel_B_Rq": 1 if (brake_actuation if brake_decel is None else brake_decel) else 0,  # Deceleration request: 0=Inactive, 1=Active
      "CmbbDeny_B_Actl": 1 if cmbb_deny else 0,         # [0|1] deny AEB actuation
    }
    return self.packer.make_can_msg_safety("ACCDATA", 0, values)

  def test_stock_aeb(self):
    # Test that CmbbDeny_B_Actl is never 1, it prevents the ABS module from actuating AEB requests from ACCDATA_2
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for cmbb_deny in (True, False):
        should_tx = not cmbb_deny
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, self.INACTIVE_ACCEL, controls_allowed, cmbb_deny)))
        should_tx = controls_allowed and not cmbb_deny
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.MAX_GAS, self.MAX_ACCEL, controls_allowed, cmbb_deny)))

  def test_gas_safety_check(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for gas in np.concatenate((np.arange(self.MIN_GAS - 2, self.MAX_GAS + 2, 0.05), [self.INACTIVE_GAS])):
        gas = round(gas, 2)  # floats might not hit exact boundary conditions without rounding
        should_tx = (controls_allowed and self.MIN_GAS <= gas <= self.MAX_GAS) or gas == self.INACTIVE_GAS
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(gas, self.INACTIVE_ACCEL, controls_allowed)))
        # both gas signals are checked on their own
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(gas, self.INACTIVE_ACCEL, controls_allowed, gas_pred=self.INACTIVE_GAS)))
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, self.INACTIVE_ACCEL, controls_allowed, gas_pred=gas)))

  def test_brake_safety_check(self):
    brake_values = self._boundary_values([self.MIN_ACCEL, self.MAX_ACCEL, self.INACTIVE_ACCEL],
                                         self.MIN_ACCEL - 2, self.MAX_ACCEL + 2, 0.05)
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for brake_actuation in (True, False):
        for brake in brake_values:
          should_tx = (controls_allowed and self.MIN_ACCEL <= brake <= self.MAX_ACCEL) or brake == self.INACTIVE_ACCEL
          should_tx = should_tx and (controls_allowed or not brake_actuation)
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, brake_actuation)))
          # both brake requests are checked on their own
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, brake_actuation, brake_decel=False)))
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, False, brake_decel=brake_actuation)))


class TestFordLongitudinalSafety(TestFordLongitudinalSafetyBase):
  # Make sure we enforce long safety even without long flag for CAN
  SAFETY_PARAM = 0
  STEER_MESSAGE = MSG_LateralMotionControl

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA, 0], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl, 0], [MSG_IPMA_Data, 0], [MSG_PnwProPowerOnboard, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                               MSG_IPMA_Data]}


class TestFordCANFDLongitudinalSafety(TestFordLongitudinalSafetyBase):
  SAFETY_PARAM = FordSafetyFlags.LONG_CONTROL | FordSafetyFlags.CANFD

  STEER_MESSAGE = MSG_LateralMotionControl2

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA, 0], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl2, 0], [MSG_IPMA_Data, 0], [MSG_PnwProPowerOnboard, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                               MSG_IPMA_Data]}


class TestFordCANFDLongitudinalLaneChangeSafety(TestFordCANFDLongitudinalSafety):
  SAFETY_PARAM = FordSafetyFlags.LONG_CONTROL | FordSafetyFlags.CANFD | FordSafetyFlags.LANE_CHANGE_UI
  TX_MSGS = TestFordCANFDLongitudinalSafety.TX_MSGS + [[MSG_LaneChange_Disp, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (*TestFordCANFDLongitudinalSafety.RELAY_MALFUNCTION_ADDRS[0], MSG_LaneChange_Disp)}
  FWD_BLACKLISTED_ADDRS = {2: [*TestFordCANFDLongitudinalSafety.FWD_BLACKLISTED_ADDRS[2], MSG_LaneChange_Disp]}


class TestFordPnwBitsWithoutCANFDSafety(TestFordLongitudinalSafety):
  """The two pnw bits do nothing on a CAN Ford: the inherited tests pin the tx and fwd lists"""
  SAFETY_PARAM = FordSafetyFlags.LANE_CHANGE_UI | FordSafetyFlags.LKA_FALLBACK

  def test_lane_change_display_blocked(self):
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(MSG_LaneChange_Disp, 0, bytes(8))))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_LaneChange_Disp))  # forwarded to bus 0


if __name__ == "__main__":
  unittest.main()
