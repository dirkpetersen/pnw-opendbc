#ifndef SAFETY_MODES_FORD_H
#define SAFETY_MODES_FORD_H

#include "opendbc/safety/declarations.h"

// Safety-relevant CAN messages for Ford vehicles.
#define FORD_EngBrakeData          0x165U   // RX from PCM, for driver brake pedal and cruise state
#define FORD_EngVehicleSpThrottle  0x204U   // RX from PCM, for driver throttle input
#define FORD_DesiredTorqBrk        0x213U   // RX from ABS, for standstill state
#define FORD_BrakeSysFeatures      0x415U   // RX from ABS, for vehicle speed
#define FORD_EngVehicleSpThrottle2 0x202U   // RX from PCM, for second vehicle speed
#define FORD_Yaw_Data_FD1          0x91U    // RX from RCM, for yaw rate
#define FORD_Steering_Data_FD1     0x083U   // TX by OP, various driver switches and LKAS/CC buttons
#define FORD_ACCDATA               0x186U   // TX by OP, ACC controls
#define FORD_ACCDATA_3             0x18AU   // TX by OP, ACC/TJA user interface
#define FORD_Lane_Assist_Data1     0x3CAU   // TX by OP, Lane Keep Assist
#define FORD_Lane_Assist_Data3_FD1 0x3CCU   // RX from PSCM, its lane-centering status (CAN FD)
#define FORD_LateralMotionControl  0x3D3U   // TX by OP, Lateral Control message
#define FORD_LateralMotionControl2 0x3D6U   // TX by OP, alternate Lateral Control message
#define FORD_IPMA_Data             0x3D8U   // TX by OP, IPMA and LKAS user interface
#define FORD_PnwProPowerOnboard    0x455U   // TX by OP, Pro Power Onboard button of the Lightning (body function, not in a Ford DBC)
#define FORD_LaneChange_Disp       0x4D6U   // TX by OP (opt-in safety param bit), CAN FD cluster lane-change display

// CAN bus numbers.
#define FORD_MAIN_BUS 0U
#define FORD_CAM_BUS  2U

static uint8_t ford_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cnt
    cnt = (msg->data[2] >> 2) & 0xFU;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYaw_No_Cnt
    cnt = msg->data[5];
  }
  return cnt;
}

static uint32_t ford_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cs
    chksum = msg->data[3];
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYawW_No_Cs
    chksum = msg->data[4];
  }
  return chksum;
}

static uint32_t ford_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    chksum += msg->data[0] + msg->data[1];  // Veh_V_ActlBrk
    chksum += msg->data[2] >> 6;                    // VehVActlBrk_D_Qf
    chksum += (msg->data[2] >> 2) & 0xFU;           // VehVActlBrk_No_Cnt
    chksum = 0xFFU - chksum;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    chksum += msg->data[0] + msg->data[1];  // VehRol_W_Actl
    chksum += msg->data[2] + msg->data[3];  // VehYaw_W_Actl
    chksum += msg->data[5];                         // VehRollYaw_No_Cnt
    chksum += msg->data[6] >> 6;                    // VehRolWActl_D_Qf
    chksum += (msg->data[6] >> 4) & 0x3U;           // VehYawWActl_D_Qf
    chksum = 0xFFU - chksum;
  }
  return chksum;
}

static bool ford_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == FORD_BrakeSysFeatures) {
    valid = (msg->data[2] >> 6) == 0x3U;           // VehVActlBrk_D_Qf
  }
  if (msg->addr == FORD_EngVehicleSpThrottle2) {
    valid = ((msg->data[4] >> 5) & 0x3U) == 0x3U;  // VehVActlEng_D_Qf
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    valid = ((msg->data[6] >> 4) & 0x3U) == 0x3U;  // VehYawWActl_D_Qf
  }
  return valid;
}

#define FORD_INACTIVE_CURVATURE 1000
#define FORD_INACTIVE_CURVATURE_RATE 4096
#define FORD_INACTIVE_PATH_OFFSET 512
#define FORD_INACTIVE_PATH_ANGLE 1000

#define FORD_CANFD_INACTIVE_CURVATURE_RATE 1024

static const CurvatureSteeringLimits FORD_STEERING_LIMITS = {
  .max_curvature = 1000,              // 0.02 rad/m * curvature_to_can
  .curvature_to_can = 50000.0f,       // CAN units per rad/m
  .frequency = 20,                    // Hz
  .max_curvature_error = 100,         // 0.002 rad/m * curvature_to_can
  .curvature_error_min_speed = 10.0f,  // m/s
  .max_steer_power = 0,               // disabled, Ford has no steed power signal
};

// fordsafety2pnw, angle2pnw: Ford steers with four signals: curvature, curvature rate, path angle and path offset.
// The signals and tables are from BluePilot (alan-polk). openpilot sends one of two modes:
//  - curvature mode: the curvature steers, the path signals are small trims
//  - angle mode: the curvature is 0 and the path angle steers. Our own Lane_Assist_Data1 declares this mode, see ford_tx_hook.
// The tables must stay looser than the ones in opendbc/car/ford/values_pnw.py and lateral_angle_pnw.py.
#define FORD_PATH_ANGLE_TO_CAN 2000.0f   // CAN units per rad
#define FORD_PATH_OFFSET_TO_CAN 100.0f   // CAN units per m
#define FORD_MAX_PATH_ANGLE 500          // 0.25 rad. Angle mode may use the full range of the signal
#define FORD_MAX_PATH_OFFSET 100         // 1 m
#define FORD_RESET_LATCH_FRAMES 60U      // 3 s at 20 Hz
// The PSCM keeps the last accepted frame when one is refused, and openpilot does not see that and goes on with its ramp. The rate
// limit is one step per 50 ms since the last accepted frame (10 ms of jitter), so that it goes on, but never more than 3 steps.
#define FORD_TWO_STEPS_US 90000U
#define FORD_THREE_STEPS_US 140000U
#define FORD_AUTHORITY_GAP_US 250000U    // a late brake takes the lateral authority for some ms, then openpilot goes on from the same path angle

// the max change per frame (20 Hz) at this speed
static int ford_max_delta(const struct lookup_t rate_lookup, float to_can) {
  const float fudged_speed = vehicle_speed_ms(safety.vehicle_speed.min) - 1.0f;
  return limit_to_can(safety_interpolate(rate_lookup, fudged_speed), to_can, 1.0f);
}

static bool ford_rate_check(int desired, int desired_last, int max_delta) {
  return safety_max_limit_check(desired, desired_last + max_delta, desired_last - max_delta);
}

// true if the curvature is too far from the measured one
static bool ford_curvature_error_check(int curvature) {
  return (vehicle_speed_ms(safety.vehicle_speed.values[0]) > FORD_STEERING_LIMITS.curvature_error_min_speed) &&
         safety_max_limit_check(curvature, safety.curvature_state.meas.max + FORD_STEERING_LIMITS.max_curvature_error + 1,
                                safety.curvature_state.meas.min - FORD_STEERING_LIMITS.max_curvature_error - 1);
}

// Our rate table for the curvature, on top of steer_curvature_cmd_checks
static bool ford_curvature_table_check(int curvature, bool steer_control_enabled) {
  static const struct lookup_t FORD_CURVATURE_RATE_LOOKUP = {{5.0f, 16.0f, 25.0f}, {0.0025f, 0.0014f, 0.00018f}};

  // Outside the error band steer_curvature_cmd_checks demands a jerk limited step towards the measured curvature, which can be larger
  // than our table. openpilot knows only one of our samples, so the band of each of them counts, not only the widest band.
  const bool error_near = (vehicle_speed_ms(safety.vehicle_speed.values[0]) > FORD_STEERING_LIMITS.curvature_error_min_speed) &&
                          safety_max_limit_check(safety.curvature_state.desired_last, safety.curvature_state.meas.min + FORD_STEERING_LIMITS.max_curvature_error,
                                                 safety.curvature_state.meas.max - FORD_STEERING_LIMITS.max_curvature_error);
  return get_lateral_allowed() && steer_control_enabled && !error_near &&
         ford_rate_check(curvature, safety.curvature_state.desired_last,
                         ford_max_delta(FORD_CURVATURE_RATE_LOOKUP, FORD_STEERING_LIMITS.curvature_to_can));
}

// Lane_Assist_Data1 (0x3CA) has two senders, openpilot and the camera, and only one of them may reach the PSCM:
// it changes its state on every frame when they are interleaved. lkafwd2pnw: openpilot has the PSCM from its own
// Lane_Assist_Data1 or an accepted steering request on, see ford_fwd_hook.
#define FORD_LKA_HOLD_FRAMES 7U            // camera frames at 33 Hz (~210 ms), well under the PSCM's 1 s receive timeout
#define FORD_LC_STATUS_MAX_AGE_US 150000U  // 5 frames of the 33 Hz status

// Safety check for all signals of LateralMotionControl and LateralMotionControl2, in CAN units with the offset removed
static bool ford_lateral_cmd_checks(bool steer_control_enabled, int curvature, int curvature_rate, int path_angle, int path_offset) {
  const bool lateral_allowed = get_lateral_allowed();
  // a frame with a curvature is no angle mode frame, whatever was declared
  const bool angle_mode = safety.ford_angle_mode_engaged && lateral_allowed && (curvature == 0);

  // *** checks that nothing relaxes ***
  // No steering without authority, and all signals are 0 while not steering
  const bool authority_violation = steer_control_enabled && !lateral_allowed;
  const bool inactive_violation = !steer_control_enabled &&
                                  ((curvature != 0) || (curvature_rate != 0) || (path_angle != 0) || (path_offset != 0));

  // the range of the curvature rate signal is its limit, steer_curvature_cmd_checks has the limits on the curvature
  const bool range_violation = safety_max_limit_check(path_offset, FORD_MAX_PATH_OFFSET, -FORD_MAX_PATH_OFFSET) ||
                               (!angle_mode && safety_max_limit_check(path_angle, FORD_MAX_PATH_ANGLE, -FORD_MAX_PATH_ANGLE));

  bool violation = authority_violation || inactive_violation || range_violation;

  // *** curvature checks ***
  const int curvature_last = safety.curvature_state.desired_last;
  bool curvature_violation = false;
  bool curvature_table_violation = false;
  if (angle_mode) {
    // The path angle steers and there is no measurement of it. openpilot reports the curvature that it stands for,
    // compare that one with the measured curvature. It is a second check on top of the limits on the path angle.
    if (steer_control_enabled) {
      const bool rt_violation = rt_curvature_rate_limit_check(FORD_STEERING_LIMITS);  // lmcrate2pnw: message rate
      violation = violation || rt_violation || ford_curvature_error_check(safety.ford_shadow_curvature);
    }
  } else {
    curvature_table_violation = ford_curvature_table_check(curvature, steer_control_enabled);
    // jerk, measured curvature, lateral accel and message rate, all of it also after a neutral frame
    curvature_violation = steer_curvature_cmd_checks(curvature, 0, steer_control_enabled, FORD_STEERING_LIMITS);
  }

  // *** path signals, rate of change from the last frame that the PSCM really got ***
  const uint32_t ts_elapsed = safety_get_ts_elapsed(safety_ts, safety.ford_accepted_ts);
  bool path_rate_violation = false;
  if (steer_control_enabled) {
    static const struct lookup_t FORD_PATH_ANGLE_RATE_LOOKUP = {{5.0f, 15.0f, 25.0f}, {0.003f, 0.0015f, 0.002f}};
    static const struct lookup_t FORD_PATH_ANGLE_MODE_RATE_LOOKUP = {{10.0f, 15.0f, 25.0f}, {0.0561f, 0.04335f, 0.00918f}};
    static const struct lookup_t FORD_PATH_OFFSET_RATE_LOOKUP = {{5.0f, 15.0f, 25.0f}, {0.05f, 0.025f, 0.01f}};

    int steps = 1;
    if (ts_elapsed >= FORD_THREE_STEPS_US) {
      steps = 3;
    } else if (ts_elapsed >= FORD_TWO_STEPS_US) {
      steps = 2;
    } else {
      // the normal case
    }
    const int max_path_angle_delta = steps * ford_max_delta(angle_mode ? FORD_PATH_ANGLE_MODE_RATE_LOOKUP : FORD_PATH_ANGLE_RATE_LOOKUP, FORD_PATH_ANGLE_TO_CAN);
    const int max_path_offset_delta = steps * ford_max_delta(FORD_PATH_OFFSET_RATE_LOOKUP, FORD_PATH_OFFSET_TO_CAN);
    const bool path_angle_violation = ford_rate_check(path_angle, safety.ford_path_angle_last, max_path_angle_delta);
    const bool path_offset_violation = ford_rate_check(path_offset, safety.ford_path_offset_last, max_path_offset_delta);
    path_rate_violation = path_angle_violation || path_offset_violation;
  }

  // After a human turn openpilot starts again from a neutral frame: for 3 s our own rate limits are relaxed, not the values.
  // Not the path signals in angle mode: there the path angle is the steering, and openpilot ramps it.
  // controls_allowed on purpose, not lateral_allowed: openpilot sends neutral frames all the time while it does not steer,
  // so with lateral authority only the latch would always be armed.
  if (!safety.controls_allowed) {
    safety.ford_reset_latch_frames = 0U;
  } else if ((curvature == 0) && (path_angle == 0)) {
    safety.ford_reset_latch_frames = FORD_RESET_LATCH_FRAMES;
    curvature_table_violation = false;
    path_rate_violation = path_rate_violation && safety.ford_angle_mode_engaged;
  } else if (safety.ford_reset_latch_frames > 0U) {
    safety.ford_reset_latch_frames -= 1U;
    curvature_table_violation = false;
    path_rate_violation = path_rate_violation && safety.ford_angle_mode_engaged;
  } else {
    // the table is active
  }
  curvature_violation = curvature_violation || curvature_table_violation;
  violation = violation || curvature_violation;

  if (!violation && !path_rate_violation) {
    // also after a relaxed table check: this is what the PSCM gets
    safety.curvature_state.desired_last = curvature;
    safety.ford_path_angle_last = path_angle;
    safety.ford_path_offset_last = path_offset;
    safety.ford_accepted_ts = safety_ts;
    if (steer_control_enabled) {
      safety.ford_lka_hold_frames = FORD_LKA_HOLD_FRAMES;
      safety.ford_lc_held = true;
    }
  } else {
    // A refused frame moves no reference, but a curvature that was refused itself starts again from 0, as in steer_curvature_cmd_checks
    safety.curvature_state.desired_last = curvature_violation ? 0 : curvature_last;
    if (!lateral_allowed && (ts_elapsed >= FORD_AUTHORITY_GAP_US)) {
      safety.curvature_state.desired_last = 0;
      safety.ford_path_angle_last = 0;
      safety.ford_path_offset_last = 0;
    }
    violation = true;
  }
  return violation;
}

// lkafwd2pnw (BluePilot d44919f3): Ford's own lane keeping aid while openpilot does not steer. The camera's
// Lane_Assist_Data1 is forwarded only with the opt-in safety param bit (CAN FD only) and when
//  - the PSCM's lane-centering status is fresh, and does not say active or ramp out,
//  - openpilot sent no accepted steering request since that status,
//  - openpilot sent no Lane_Assist_Data1 or steering request in the last FORD_LKA_HOLD_FRAMES camera frames.
// The hold counts camera frames, not time, so a silent camera can not open a gap where both go out.
static bool ford_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if ((bus_num == (int)FORD_CAM_BUS) && (addr == (int)FORD_Lane_Assist_Data1)) {
    if (safety_get_ts_elapsed(safety_ts, safety.ford_lc_status_ts) > FORD_LC_STATUS_MAX_AGE_US) {
      safety.ford_lc_status_seen = false;  // stays stale also after the timer wraps
    }
    block_msg = !safety_setup.ford_lka_fwd_available || !safety.ford_lc_status_seen || safety.ford_lc_held ||
                (safety.ford_lka_hold_frames > 0U);
    if (safety.ford_lka_hold_frames > 0U) {
      safety.ford_lka_hold_frames -= 1U;
    }
    if (!block_msg) {
      safety.ford_angle_mode_engaged = false;  // the PSCM no longer has the frame that declared it
    }
  }
  return block_msg;
}

static void ford_rx_hook(const CANPacket_t *msg) {
  // Signal: LatCtlSte_D_Stat (2 = active, 3 = ramp out)
  if (msg_matches(msg, FORD_Lane_Assist_Data3_FD1, FORD_MAIN_BUS)) {
    uint8_t lc_state = msg->data[2] & 0x7U;
    safety.ford_lc_held = (lc_state == 2U) || (lc_state == 3U);
    safety.ford_lc_status_seen = true;
    safety.ford_lc_status_ts = safety_ts;
  }

  // Update in motion state from standstill signal
  if (msg_matches(msg, FORD_DesiredTorqBrk, FORD_MAIN_BUS)) {
    // Signal: VehStop_D_Stat
    safety.vehicle_moving = ((msg->data[3] >> 3) & 0x3U) != 1U;
  }

  // Update vehicle speed
  if (msg_matches(msg, FORD_BrakeSysFeatures, FORD_MAIN_BUS)) {
    // Signal: Veh_V_ActlBrk
    UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 0, 2) * 0.01f * KPH_TO_MS);
    speed_mismatch_check(vehicle_speed_ms(safety.vehicle_speed_2.values[0]));  // the limits use this speed from now on
  }

  // Check vehicle speed against a second source
  if (msg_matches(msg, FORD_EngVehicleSpThrottle2, FORD_MAIN_BUS)) {
    // Disable controls if speeds from ABS and PCM ECUs are too far apart.
    // Signal: Veh_V_ActlEng
    float filtered_pcm_speed = (float)GET_BYTES_BE(msg, 6, 2) * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED_2(filtered_pcm_speed);
    speed_mismatch_check(filtered_pcm_speed);  // here too: angle mode does not use steer_curvature_cmd_checks
  }

  // Update vehicle yaw rate
  if (msg_matches(msg, FORD_Yaw_Data_FD1, FORD_MAIN_BUS)) {
    // FIXME: safety can receive yaw before new vehicle speed, it should recompute meas on either received
    // Signal: VehYaw_W_Actl
    // TODO: we should use the speed which results in the closest angle measurement to the desired angle
    float ford_yaw_rate = ((float)GET_BYTES_BE(msg, 2, 2) * 0.0002f) - 6.5f;
    float current_curvature = ford_yaw_rate / safety_max_float(vehicle_speed_ms(safety.vehicle_speed.values[0]), 0.1f);
    // convert current curvature into units on CAN for comparison with desired curvature
    update_sample(&safety.curvature_state.meas, ROUND(current_curvature * FORD_STEERING_LIMITS.curvature_to_can));
  }

  // Update gas pedal
  if (msg_matches(msg, FORD_EngVehicleSpThrottle, FORD_MAIN_BUS)) {
    // Pedal position: (0.1 * val) in percent
    // Signal: ApedPos_Pc_ActlArb
    safety.gas_pressed = (GET_BYTES_BE(msg, 0, 2) & 0x3FFU) > 0U;
  }

  // Update brake pedal and cruise state
  if (msg_matches(msg, FORD_EngBrakeData, FORD_MAIN_BUS)) {
    // Signal: BpedDrvAppl_D_Actl
    safety.brake_pressed = ((msg->data[0] >> 4) & 0x3U) == 2U;

    // Signal: CcStat_D_Actl
    uint8_t cruise_state = msg->data[1] & 0x07U;
    bool cruise_engaged = (cruise_state == 4U) || (cruise_state == 5U);
    // mads2pnw: 3 is standby, main on. A brake press goes there, only main off ends the lateral authority
    safety.acc_main_on = (cruise_state == 3U) || cruise_engaged;
    pcm_cruise_check(cruise_engaged);
  }
}

// lightning-extra2pnw: the only Pro Power frame openpilot may send is "press, request ON", at a standstill.
// 0x00 in byte 1 would be "request OFF".
static bool ford_pro_power_check(const CANPacket_t *msg) {
  return safety.vehicle_moving || (GET_BYTES_64_LE(msg, 0, 8) != 0x4000U);
}

static bool ford_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits FORD_LONG_LIMITS = {
    // acceleration cmd limits (used for brakes)
    // Signal: AccBrkTot_A_Rq
    .max_accel = 5641,       //  1.9999 m/s^s
    .min_accel = 4231,       // -3.4991 m/s^2
    .inactive_accel = 5128,  // -0.0008 m/s^2

    // gas cmd limits
    // Signal: AccPrpl_A_Rq & AccPrpl_A_Pred
    .max_gas = 700,          //  2.0 m/s^2
    .min_gas = 450,          // -0.5 m/s^2
    .inactive_gas = 0,       // -5.0 m/s^2
  };

  bool tx = true;

  if ((msg->addr == FORD_PnwProPowerOnboard) && ford_pro_power_check(msg)) {
    tx = false;
  }

  // Safety check for ACCDATA accel and brake requests
  if (msg->addr == FORD_ACCDATA) {
    // Signal: AccPrpl_A_Rq
    uint32_t gas = GET_BYTES_BE(msg, 6, 2) & 0x3FFU;
    // Signal: AccPrpl_A_Pred
    uint32_t gas_pred = GET_BYTES_BE(msg, 2, 2) & 0x3FFU;
    // Signal: AccBrkTot_A_Rq
    uint32_t accel = GET_BYTES_BE(msg, 0, 2) & 0x1FFFU;
    // Signal: CmbbDeny_B_Actl
    bool cmbb_deny = GET_BIT(msg, 37U);

    // Signal: AccBrkPrchg_B_Rq & AccBrkDecel_B_Rq
    bool brake_actuation = GET_BIT(msg, 54U) || GET_BIT(msg, 55U);

    const bool accel_violation = longitudinal_accel_checks((int)accel, FORD_LONG_LIMITS);
    const bool gas_violation = longitudinal_gas_checks((int)gas, FORD_LONG_LIMITS);
    const bool gas_pred_violation = longitudinal_gas_checks((int)gas_pred, FORD_LONG_LIMITS);
    const bool brake_violation = !get_longitudinal_allowed() && brake_actuation;

    // Safety check for stock AEB: do not prevent stock AEB actuation
    bool violation = accel_violation || gas_violation || gas_pred_violation || cmbb_deny || brake_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Steering_Data_FD1 button signals
  // Note: Many other signals in this message are not relevant to safety (e.g. blinkers, wiper switches, high beam)
  // which we passthru in OP.
  if (msg->addr == FORD_Steering_Data_FD1) {
    // Violation if a button that sets or resumes cruise is pressed while controls not allowed, or
    // if cancel button is pressed when cruise isn't engaged.
    const bool cancel_violation = GET_BIT(msg, 8U) && !safety.cruise_engaged_prev;   // Signal: CcAslButtnCnclPress (cancel)
    // madsresume2pnw, gasset2pnw: resume and set- also with lateral authority only (after a brake press). Owner decision:
    // openpilot resumes to the driver's own speed, or sets the speed the driver just reached with the accelerator.
    const bool resume_violation = (GET_BIT(msg, 25U) ||                              // Signal: CcAsllButtnResPress (resume)
                                   GET_BIT(msg, 28U)) && !get_lateral_allowed();     // Signal: CcAslButtnSetDecPress
    // setgate2pnw: a set press engages ACC when it is in standby
    const bool set_violation = (GET_BIT(msg, 21U) ||                                 // Signal: CcAslButtnCnclResPress
                                GET_BIT(msg, 26U) ||                                 // Signal: CcAslButtnSetPress
                                GET_BIT(msg, 27U) ||                                 // Signal: CcAslButtnSetIncPress
                                GET_BIT(msg, 29U) ||                                 // Signal: CcAslButtnResIncPress
                                GET_BIT(msg, 30U)) && !safety.controls_allowed;      // Signal: CcAslButtnResDecPress
    bool violation = cancel_violation || resume_violation || set_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Lane_Assist_Data1 action
  if (msg->addr == FORD_Lane_Assist_Data1) {
    // Do not allow steering using Lane_Assist_Data1 (Lane-Departure Aid).
    // This message must be sent for Lane Centering to work, and can include
    // values such as the steering angle or lane curvature for debugging,
    // but the action (LkaActvStats_D2_Req) must be set to zero.
    uint8_t action = msg->data[0] >> 5;
    if (action != 0U) {
      tx = false;
    } else {
      safety.ford_lka_hold_frames = FORD_LKA_HOLD_FRAMES;

      // angle2pnw: angle mode and the curvature it stands for (1e-6 1/m) are in bits that no Ford signal uses,
      // see create_lka_msg in opendbc/car/ford/fordcan_pnw.py
      safety.ford_angle_mode_engaged = get_lateral_allowed() && GET_BIT(msg, 32U);
      safety.ford_shadow_curvature = to_signed(GET_BYTES_BE(msg, 5, 2), 16) / 20;
    }
  }

  // Safety check for LateralMotionControl action
  if (msg->addr == FORD_LateralMotionControl) {
    // Signal: LatCtl_D_Rq
    bool steer_control_enabled = ((msg->data[4] >> 2) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 0, 2) >> 5;
    unsigned int raw_curvature_rate = GET_BYTES_BE(msg, 1, 2) & 0x1FFFU;
    uint32_t raw_path_angle = GET_BYTES_BE(msg, 3, 2) >> 5;
    uint32_t raw_path_offset = GET_BYTES_BE(msg, 5, 2) >> 6;

    if (ford_lateral_cmd_checks(steer_control_enabled,
                                from_offset(raw_curvature, FORD_INACTIVE_CURVATURE),
                                from_offset(raw_curvature_rate, FORD_INACTIVE_CURVATURE_RATE),
                                from_offset(raw_path_angle, FORD_INACTIVE_PATH_ANGLE),
                                from_offset(raw_path_offset, FORD_INACTIVE_PATH_OFFSET))) {
      tx = false;
    }
  }

  // Safety check for LateralMotionControl2 action
  if (msg->addr == FORD_LateralMotionControl2) {
    // Signal: LatCtl_D2_Rq
    bool steer_control_enabled = ((msg->data[0] >> 4) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 2, 2) >> 5;
    uint32_t raw_curvature_rate = GET_BYTES_BE(msg, 6, 2) >> 5;
    uint32_t raw_path_angle = (GET_BYTES_BE(msg, 3, 2) >> 2) & 0x7FFU;
    unsigned int raw_path_offset = GET_BYTES_BE(msg, 4, 2) & 0x3FFU;

    if (ford_lateral_cmd_checks(steer_control_enabled,
                                from_offset(raw_curvature, FORD_INACTIVE_CURVATURE),
                                from_offset(raw_curvature_rate, FORD_CANFD_INACTIVE_CURVATURE_RATE),
                                from_offset(raw_path_angle, FORD_INACTIVE_PATH_ANGLE),
                                from_offset(raw_path_offset, FORD_INACTIVE_PATH_OFFSET))) {
      tx = false;
    }
  }

  return tx;
}

static safety_config ford_init(uint16_t param) {
  // warning: quality flags are not yet checked in openpilot's CAN parser,
  // this may be the cause of blocked messages
  #define FORD_COMMON_RX_CHECKS \
    {.msg = {{FORD_BrakeSysFeatures, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}}, \
    /* FORD_EngVehicleSpThrottle2 has a counter that either randomly skips or by 2, likely ECU bug */ \
    /* Some hybrid models also experience a bug where this checksum mismatches for one or two frames under heavy acceleration with ACC */ \
    /* It has been confirmed that the Bronco Sport's camera only disallows ACC for bad quality flags, not counters or checksums, so we match that */ \
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}}, \
    /* These messages have no counter or checksum */ \
    {.msg = {{FORD_EngBrakeData, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_DesiredTorqBrk, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

  static const RxCheck ford_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
  };

  // 33 Hz, measured on the Lightning
  static const RxCheck ford_lka_fallback_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  #define FORD_COMMON_TX_MSGS \
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false}, \
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false}, \
    {FORD_ACCDATA_3, 0, 8, .check_relay = true},          \
    /* ford_fwd_hook alone forwards or blocks the camera's Lane_Assist_Data1 */ \
    {FORD_Lane_Assist_Data1, 0, 8, .check_relay = true, .disable_static_blocking = true}, \
    {FORD_IPMA_Data, 0, 8, .check_relay = true},          \
    {FORD_PnwProPowerOnboard, 0, 8, .check_relay = false}, \

#ifdef ALLOW_DEBUG
  static const CanMsg FORD_CANFD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  static const CanMsg FORD_CANFD_LONG_LANE_CHANGE_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
    {FORD_LaneChange_Disp, 0, 8, .check_relay = true},
  };
#endif

  static const CanMsg FORD_CANFD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  // lanechgui2pnw (BluePilot e46b94c5): openpilot is the only sender of the cluster's lane-change display, check_relay
  // blocks the camera's. Without the safety param bit the camera's one reaches the cluster.
  static const CanMsg FORD_CANFD_STOCK_LANE_CHANGE_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
    {FORD_LaneChange_Disp, 0, 8, .check_relay = true},
  };

  static const CanMsg FORD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl, 0, 8, .check_relay = true},
  };

  const uint16_t FORD_PARAM_CANFD = 2;
  const uint16_t FORD_PARAM_LKA_FALLBACK = 0x2000;    // pnw bit, CAN FD only: it has the PSCM's lane-centering status
  const uint16_t FORD_PARAM_LANE_CHANGE_UI = 0x4000;  // BluePilot's bit, CAN FD only
  const bool ford_canfd = GET_FLAG(param, FORD_PARAM_CANFD);
  const bool ford_lane_change_ui = GET_FLAG(param, FORD_PARAM_LANE_CHANGE_UI);
  safety_setup.ford_lka_fwd_available = ford_canfd && GET_FLAG(param, FORD_PARAM_LKA_FALLBACK);

  safety_config ret;
  if (ford_canfd) {
    ret = ford_lane_change_ui ? BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_STOCK_LANE_CHANGE_TX_MSGS) :
                                BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_STOCK_TX_MSGS);
#ifdef ALLOW_DEBUG
    const uint16_t FORD_PARAM_LONGITUDINAL = 1;
    if (GET_FLAG(param, FORD_PARAM_LONGITUDINAL)) {
      ret = ford_lane_change_ui ? BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_LONG_LANE_CHANGE_TX_MSGS) :
                                  BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_LONG_TX_MSGS);
    }
#endif
    if (safety_setup.ford_lka_fwd_available) {
      SET_RX_CHECKS(ford_lka_fallback_rx_checks, ret);
    }
  } else {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_LONG_TX_MSGS);
  }
  return ret;
}

static const safety_hooks ford_hooks = {
  .init = ford_init,
  .rx = ford_rx_hook,
  .tx = ford_tx_hook,
  .fwd = ford_fwd_hook,
  .get_counter = ford_get_counter,
  .get_checksum = ford_get_checksum,
  .compute_checksum = ford_compute_checksum,
  .get_quality_flag_valid = ford_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_FORD_H
