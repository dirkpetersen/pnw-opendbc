#pragma once

#include "opendbc/safety/declarations.h"

// fordsafety2pnw: 4-signal Ford lateral safety, ported faithfully from BluePilot (alan-polk),
// branch bluepilotdev/bp-dev opendbc_repo/opendbc/safety/modes/ford.h. The lateral section
// (value limits, per-signal rate-of-change checks, reset bypass latch, FORD_LIMITS rate tables)
// is numerically identical to the validated BluePilot source. Deliberate deviations from BP,
// each because the surrounding infrastructure differs in this tree (documented in FORDSAFETY2PNW
// notes / commit message):
//   - no MADS: BP's mads_button_press + acc_main_on rx additions and the Steering_Data_FD1
//     RxCheck are omitted (this tree has no sunnypilot MADS state machine).
//   - ford_init keeps the UPSTREAM longitudinal default (long is default for non-CANFD CAN);
//     BP disabled that default for its own fleet. Orthogonal to the 4-signal lateral port.
//
// angle2pnw (FIRST PASS, 2026-07-18): angle-primary lateral mode safety, ported from BluePilot
// (alan-polk) bp-7.0 opendbc_repo/opendbc/safety/modes/ford.h (captured at bp-7.0 tip
// 19858f2888). Adds: ford_bp_angle_mode_engaged / ford_bp_shadow_curvature_raw (read out of
// FORD_Lane_Assist_Data1's unused bits, corroborating the wide-range path_angle value check),
// ford_shadow_curvature_error_check (deviation-only cross-check against measured curvature when
// angle mode is confirmed engaged), and a SEPARATE angle-mode path_angle rate-limit table
// (FORD_PATH_ANGLE_LIMITS_ANGLE, only consulted when angle mode is confirmed engaged). Deliberate
// deviations from bp-7.0, each documented at the point of change below:
//   - the FORD_PATH_ANGLE_LIMITS_ANGLE split: bp-7.0 widens its SHARED FORD_PATH_ANGLE_LIMITS
//     ROC table ~10x for angle mode's full-swing actuator use, which would also silently loosen
//     the ALREADY-DEPLOYED curvature-mode path_angle trim signal (FORD_PATH_ANGLE_LIMITS is a
//     compile-time C struct — a runtime engaged-flag cannot make a shared table conditional). A
//     separate struct, selected at the call site by ford_bp_angle_mode_engaged, is strictly safer:
//     the currently-driven curvature path's ROC is untouched no matter what angle mode does.
//   - controls_allowed_lateral (MADS) substituted with controls_allowed everywhere it appeared in
//     bp-7.0's angle-mode diff (MADS symbols do not exist in this tree; this is strictly narrower).
//   - the reset-bypass latch KEEPS this tree's pnw-hardening (gated on controls_allowed, see
//     "pnw-hardening (2026-07-11)" comment below) in BOTH LMC and LMC2 — bp-7.0's own ford.h still
//     carries the unconditional bypass our 19ad2728 fix closed; NOT reintroduced here.
//   - bp-7.0's rx_hook MADS-only additions (mads_button_press, the Steering_Data_FD1 RxCheck, and
//     the acc_main_on write that rode along with them in the same diff hunk) were NOT ported here —
//     mads_button_press still isn't (no MADS button in this tree), but mads2pnw (2026-09-05) DID
//     port the acc_main_on write: it is the one driver-reachable revoke for latched lateral
//     authority. See the comment at that line in ford_rx_hook.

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
// lightning-extra2pnw: the Pro Power Onboard HMI/button frame. TX by OP to re-arm a BODY-COMFORT
// setting the truck forgets on every ignition cycle. Undocumented (not in any Ford DBC); found by
// diffing the bus while the driver toggled the setting ten times, see
// drives/2026-09-07/propower-toggle-scan/. 10 Hz, constant 0080000000000000 payload, no counter and
// no checksum.
#define FORD_PnwProPowerOnboard    0x455U   // TX by OP, Pro Power Onboard toggle (body, non-control)
#define FORD_IPMA_Data             0x3D8U   // TX by OP, IPMA and LKAS user interface
#define FORD_LaneChange_Disp       0x4D6U   // lanechgui2pnw: TX by OP (opt-in bit), CAN FD cluster lane-change display

// CAN bus numbers.
#define FORD_MAIN_BUS 0U
#define FORD_CAM_BUS  2U

static uint8_t ford_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cnt
    cnt = (msg->data[2] >> 2) & 0xFU;
  } else if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYaw_No_Cnt
    cnt = msg->data[5];
  } else {
  }
  return cnt;
}

static uint32_t ford_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cs
    chksum = msg->data[3];
  } else if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYawW_No_Cs
    chksum = msg->data[4];
  } else {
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
  } else if (msg->addr == FORD_Yaw_Data_FD1) {
    chksum += msg->data[0] + msg->data[1];  // VehRol_W_Actl
    chksum += msg->data[2] + msg->data[3];  // VehYaw_W_Actl
    chksum += msg->data[5];                         // VehRollYaw_No_Cnt
    chksum += msg->data[6] >> 6;                    // VehRolWActl_D_Qf
    chksum += (msg->data[6] >> 4) & 0x3U;           // VehYawWActl_D_Qf
    chksum = 0xFFU - chksum;
  } else {
  }
  return chksum;
}

static bool ford_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == FORD_BrakeSysFeatures) {
    valid = (msg->data[2] >> 6) == 0x3U;           // VehVActlBrk_D_Qf
  } else if (msg->addr == FORD_EngVehicleSpThrottle2) {
    valid = ((msg->data[4] >> 5) & 0x3U) == 0x3U;  // VehVActlEng_D_Qf
  } else if (msg->addr == FORD_Yaw_Data_FD1) {
    valid = ((msg->data[6] >> 4) & 0x3U) == 0x3U;  // VehYawWActl_D_Qf
  } else {
  }
  return valid;
}

#define FORD_INACTIVE_CURVATURE 1000U
#define FORD_INACTIVE_CURVATURE_RATE 4096U
#define FORD_INACTIVE_PATH_OFFSET 512U
#define FORD_INACTIVE_PATH_ANGLE 1000U

#define FORD_CANFD_INACTIVE_CURVATURE_RATE 1024U

// BluePilot: Control signal limits — curvature magnitude must match MAX_CURVATURE; rate tables must
// match opendbc/car/ford/values_pnw.py BP_ANGLE_LIMITS (FORD_LIMITS macro below).
#define FORD_CURVATURE_MIN -0.02f
#define FORD_CURVATURE_MAX 0.02f
#define FORD_CURVATURE_RATE_MIN -0.001024f
#define FORD_CURVATURE_RATE_MAX 0.00102375f
#define FORD_PATH_OFFSET_MIN -1.0f
#define FORD_PATH_OFFSET_MAX 1.0f
#define FORD_PATH_ANGLE_MIN -0.25f
#define FORD_PATH_ANGLE_MAX 0.25f

// angle2pnw: full DBC signal range for path_angle (LatCtlPath_An_Actl, 0.0005 scale). Used as the
// VALUE limit only when angle mode is confirmed engaged via ford_bp_angle_mode_engaged (see
// FORD_Lane_Assist_Data1 tx_hook check below) — a curvature-mode frame cannot unlock this wider
// range by merely sending curvature = 0. Matches lateral_angle_pnw.py's
// FORD_DBC_PATH_ANGLE_MIN/MAX. In curvature mode the tight +-0.25 cap above always applies instead.
#define FORD_DBC_PATH_ANGLE_MIN -0.5f
#define FORD_DBC_PATH_ANGLE_MAX 0.5235f



// Curvature rate limits
#define FORD_LIMITS(limit_lateral_acceleration) {                                               \
  .max_angle = 1000,          /* 0.02 curvature */                                              \
  .angle_deg_to_can = 50000,  /* 1 / (2e-5) rad to can */                                       \
  .max_angle_error = 100,     /* 0.002 * FORD_STEERING_LIMITS.angle_deg_to_can */               \
  /* BluePilot: looser symmetric ROCs (former down table); Python control uses stricter up row in values_pnw */ \
  .angle_rate_up_lookup = {                                                                     \
    {5., 16., 25.},                                                                             \
    {0.0025f, 0.0014f, 0.00018f}                                                                \
  },                                                                                            \
  .angle_rate_down_lookup = {                                                                   \
    {5., 16., 25.},                                                                             \
    {0.0025f, 0.0014f, 0.00018f}                                                                \
  },                                                                                            \
                                                                                                \
  /* no blending at low speed due to lack of torque wind-up and inaccurate current curvature */ \
  .angle_error_min_speed = 10.0,    /* m/s */                                                   \
  .frequency = 20U,                 /* LateralMotionControl / LateralMotionControl2 @ 20 Hz */   \
                                                                                                \
  .angle_is_curvature = (limit_lateral_acceleration),                                           \
  .enforce_angle_error = true,                                                                  \
  .inactive_angle_is_zero = true,                                                               \
}

// BluePilot: PathAngle rate limits
static const AngleSteeringLimits FORD_PATH_ANGLE_LIMITS = {
  .max_angle = 1000,
  // 0.0005
  .angle_deg_to_can = 2000,        // 1 / (2e-5) rad to can
  .max_angle_error = 4,           // 0.002 * FORD_STEERING_LIMITS.angle_deg_to_can
  .angle_rate_up_lookup = {
    .x = {5., 15., 25.},
    .y = {0.003, 0.0015, 0.002}
  },
  .angle_rate_down_lookup = {
    .x = {5., 15., 25.},
    .y = {0.003, 0.0015, 0.002}
  },
  .angle_error_min_speed = 9.9,   // m/s
  .frequency = 100U,              // Hz

  .enforce_angle_error = true,
  .inactive_angle_is_zero = true,
};

// angle2pnw: dedicated angle-mode path_angle ROC — ONLY consulted when
// ford_bp_angle_mode_engaged is confirmed true (see the path_angle_cmd_checks call sites in the
// LMC/LMC2 blocks below). Deliberately a SEPARATE struct from FORD_PATH_ANGLE_LIMITS above (see
// the file-header comment for why splitting is the safer option vs bp-7.0's shared-table widen).
// Values below are bp-7.0's, unmodified: interp(v_ego, [9,10,15,25], [0.055,0.055,0.0425,0.009])
// rad/call from lateral_angle_pnw.py's soft ROC, scaled x1.02 so panda is 2% LOOSER than the
// Python control and never blocks a legitimate LMC/LMC2 frame. lookup_t is fixed at 3 points;
// Python's 9 & 10 m/s nodes are both 0.055 (flat top), so {10,15,25} reproduces the curve exactly
// and speeds <10 clamp to the first point.
// bp-7.0 note (carried forward): this strategy runs once per CarControllerParams.STEER_STEP (5)
// control ticks = 20Hz, not 100Hz — the y-values here are already the real-world-rate-correct,
// 20Hz-native numbers (bp-7.0 rescaled x5 from an earlier 100Hz-authored draft; our STEER_STEP=5
// cadence is confirmed to match, see opendbc/car/ford/values.py).
static const AngleSteeringLimits FORD_PATH_ANGLE_LIMITS_ANGLE = {
  .max_angle = 1000,
  .angle_deg_to_can = 2000,        // 1 / (0.0005) rad to can — same DBC scale as curvature-mode's
  .max_angle_error = 4,            // unused by path_angle_cmd_checks (see below), kept for parity
  .angle_rate_up_lookup = {
    .x = {10., 15., 25.},
    .y = {0.0561, 0.04335, 0.00918}
  },
  .angle_rate_down_lookup = {
    .x = {10., 15., 25.},
    .y = {0.0561, 0.04335, 0.00918}
  },
  .angle_error_min_speed = 9.9,    // unused by path_angle_cmd_checks, kept for parity with bp-7.0
  .frequency = 20U,                // Hz — LateralMotionControl/LateralMotionControl2 @ 20Hz

  .enforce_angle_error = true,
  .inactive_angle_is_zero = true,
};

// BluePilot: PathOffset rate limits
static const AngleSteeringLimits FORD_PATH_OFFSET_LIMITS = {
  .max_angle = 100,               // 1.0 meter in CAN units (100 * 0.01)
  .angle_deg_to_can = 100,        // 1 / (0.01) meter to can
  .max_angle_error = 2,           // 0.02 * FORD_PATH_OFFSET_LIMITS.angle_deg_to_can
  .angle_rate_up_lookup = {
    .x = {5., 15., 25.},
    .y = {0.05, 0.025, 0.01}     // Slower rate limits for path offset
  },
  .angle_rate_down_lookup = {
    .x = {5., 15., 25.},
    .y = {0.05, 0.025, 0.01}     // Slower rate limits for path offset
  },
  .angle_error_min_speed = 5.0,   // m/s - lower speed threshold for path offset
  .frequency = 20U,               // Hz - 20Hz message rate

  .enforce_angle_error = true,
  .inactive_angle_is_zero = true,
};

// BluePilot: CurvatureRate limits (CAN scaling)
static const AngleSteeringLimits FORD_CURVATURE_RATE_LIMITS_CAN = {
  .max_angle = 100,               // 1.0 meter in CAN units (100 * 0.01)
  .angle_deg_to_can = 4000000,    // 1 / (2.5E-7) to can
  .max_angle_error = 2,           // 0.02 * FORD_PATH_OFFSET_LIMITS.angle_deg_to_can
  .angle_rate_up_lookup = {
    .x = {5., 15., 25.},
    .y = {0.05, 0.025, 0.01}     // Slower rate limits for path offset
  },
  .angle_rate_down_lookup = {
    .x = {5., 15., 25.},
    .y = {0.05, 0.025, 0.01}     // Slower rate limits for path offset
  },
  .angle_error_min_speed = 5.0,   // m/s - lower speed threshold for path offset
  .frequency = 20U,               // Hz - 20Hz message rate

  .enforce_angle_error = true,
  .inactive_angle_is_zero = true,
};

// BluePilot: CurvatureRate limits (CAN FD scaling)
static const AngleSteeringLimits FORD_CURVATURE_RATE_LIMITS_CANFD = {
  .max_angle = 100,               // 1.0 meter in CAN units (100 * 0.01)
  .angle_deg_to_can = 1000000,    // 1 / (1E-6) to can
  .max_angle_error = 2,           // 0.02 * FORD_PATH_OFFSET_LIMITS.angle_deg_to_can
  .angle_rate_up_lookup = {
    .x = {5., 15., 25.},
    .y = {0.05, 0.025, 0.01}     // Slower rate limits for path offset
  },
  .angle_rate_down_lookup = {
    .x = {5., 15., 25.},
    .y = {0.05, 0.025, 0.01}     // Slower rate limits for path offset
  },
  .angle_error_min_speed = 5.0,   // m/s - lower speed threshold for path offset
  .frequency = 20U,               // Hz - 20Hz message rate

  .enforce_angle_error = true,
  .inactive_angle_is_zero = true,
};

static const AngleSteeringLimits FORD_STEERING_LIMITS = FORD_LIMITS(false);



static int desired_path_angle_last = 0;

// BluePilot: Reset latch: allows bypass for a short period after reset (both curvature and path_angle = 0)
// This enables smooth ramp-up after human turn detection without blocked messages
// Latch activates when reset detected, stays active for ~3 seconds (60 frames at 20Hz)
// Prevents exploitation by requiring reset state first and having a timeout
// BluePilot: openpilot must send curvature_rate ~= 0 during reset and keep apply_curvature_last
// aligned with the prior TX (see carcontroller BP path); else curvature_rate_cmd_checks can trip.
static uint8_t reset_bypass_latch_counter = 0;
static const uint8_t RESET_BYPASS_LATCH_DURATION = 60;  // ~3.0 seconds at 20Hz
static bool test = false;

// angle2pnw: angle_mode_engaged + shadow_curvature, read synchronously out of Lane_Assist_Data1's
// unused bits inside ford_tx_hook below (no separate CAN message, no RX -- panda does not
// self-receive its own TX). shadow_curvature is the curvature (kappa) that angle mode's
// path_angle was derived from (see lateral_angle_pnw.py's bp_kappa_cmd) -- angle mode holds the
// real curvature signal at the inactive sentinel (0) on the wire, so without this there is no
// commanded-vs-measured deviation check for angle mode at all (steer_angle_cmd_checks is only
// meaningfully enforced when desired_curvature != 0). Feeding shadow_curvature into an equivalent
// check when angle mode is confirmed engaged restores that protection (see
// ford_shadow_curvature_error_check below).
static bool ford_bp_angle_mode_engaged = false;
static int16_t ford_bp_shadow_curvature_raw = 0;  // wire units, scale 1e-6 1/m (see fordcan_pnw.py)

// shadow_curvature is packed at scale 1e-6 1/m; convert to the CAN units steer_angle_cmd_checks /
// ford_shadow_curvature_error_check expect, matching FORD_STEERING_LIMITS.angle_deg_to_can
// (50000, i.e. physical scale 2e-5): raw * 1e-6 * 50000 = raw * 0.05.
#define FORD_BP_SHADOW_CURVATURE_TO_CAN(raw) ((int)((float)(raw) * 0.05f))

static bool path_angle_cmd_checks(int desired_path_angle, bool steer_control_enabled, const AngleSteeringLimits limits) {
  bool violation = false;

  if(steer_control_enabled){
    float speed = ((float)vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.;

    int delta_path_angle_roc = (safety_interpolate(limits.angle_rate_up_lookup, speed) * limits.angle_deg_to_can) + 1.;

    int highest_desired_path_angle = desired_path_angle_last + delta_path_angle_roc;
    int lowest_desired_path_angle = desired_path_angle_last - delta_path_angle_roc;

    violation |= safety_max_limit_check(desired_path_angle, highest_desired_path_angle, lowest_desired_path_angle);
    if (test) {
      FORD_SAFETY_DBG("path_angle_cmd_checks 1: desired_path_angle: %d desired_path_angle_last: %d highest_desired_path_angle: %d lowest_desired_path_angle: %d violation: %d \n",
                      desired_path_angle, desired_path_angle_last, highest_desired_path_angle, lowest_desired_path_angle, (int)violation);
    }
  }
  desired_path_angle_last = desired_path_angle;

  if (!steer_control_enabled) {
    violation |= (desired_path_angle != 0);
  }
  if (test) {
    FORD_SAFETY_DBG("path_angle_cmd_checks 2: violation: %d \n", (int)violation);
  }

  return violation;
}

static int desired_path_offset_last = 0;

static bool path_offset_cmd_checks(int desired_path_offset, bool steer_control_enabled, const AngleSteeringLimits limits) {
  bool violation = false;

  if(steer_control_enabled){
    float speed = ((float)vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.;

    int delta_path_offset_roc = (safety_interpolate(limits.angle_rate_up_lookup, speed) * limits.angle_deg_to_can) + 1.;

    int highest_desired_path_offset = desired_path_offset_last + delta_path_offset_roc;
    int lowest_desired_path_offset = desired_path_offset_last - delta_path_offset_roc;

    violation |= safety_max_limit_check(desired_path_offset, highest_desired_path_offset, lowest_desired_path_offset);
    if (test) {
      FORD_SAFETY_DBG("path_offset_cmd_checks 1: desired_path_offset: %d desired_path_offset_last: %d highest_desired_path_offset: %d lowest_desired_path_offset: %d violation: %d \n",
                      desired_path_offset, desired_path_offset_last, highest_desired_path_offset, lowest_desired_path_offset, (int)violation);
    }

  }
  desired_path_offset_last = desired_path_offset;

  if (!steer_control_enabled) {
    violation |= (desired_path_offset != 0);
  }
  if (test) {
    FORD_SAFETY_DBG("path_offset_cmd_checks 2: violation: %d \n", (int)violation);
  }

  return violation;
}

static int desired_curvature_rate_last = 0;

static bool curvature_rate_cmd_checks(int desired_curvature_rate, bool steer_control_enabled, const AngleSteeringLimits limits) {
  bool violation = false;

  if(steer_control_enabled){
    float speed = ((float)vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.;

    int desired_curvature_rate_roc = (safety_interpolate(limits.angle_rate_up_lookup, speed) * limits.angle_deg_to_can) + 1.;

    int highest_desired_curvature_rate = desired_curvature_rate_last + desired_curvature_rate_roc;
    int lowest_desired_curvature_rate = desired_curvature_rate_last - desired_curvature_rate_roc;

    violation |= safety_max_limit_check(desired_curvature_rate, highest_desired_curvature_rate, lowest_desired_curvature_rate);
    if (test) {
      FORD_SAFETY_DBG("curvature_rate_cmd_checks 1: desired_curvature_rate: %d desired_curvature_rate_last: %d highest_desired_curvature_rate: %d lowest_desired_curvature_rate: %d violation: %d \n",
                      desired_curvature_rate, desired_curvature_rate_last, highest_desired_curvature_rate, lowest_desired_curvature_rate, (int)violation);
    }
  }
  desired_curvature_rate_last = desired_curvature_rate;


  if (!steer_control_enabled) {
    violation |= (desired_curvature_rate != 0);
  }
  if (test) {
    FORD_SAFETY_DBG("curvature_rate_cmd_checks 2: violation: %d \n", (int)violation);
  }

  return violation;
}

// angle2pnw: angle mode has no "current path_angle" measurement to check the command against,
// unlike curvature mode, which compares desired_curvature against angle_meas (measured curvature,
// from yaw rate). Without this, a large deviation between commanded path_angle and the car's
// ACTUAL curvature -- e.g. a pothole or driver override kicking the wheel -- would go unchecked:
// path_angle's own ROC (path_angle_cmd_checks / FORD_PATH_ANGLE_LIMITS_ANGLE) only bounds how
// fast the COMMAND changes, not how far it may sit from reality.
//
// Deliberately narrower than steer_angle_cmd_checks: no rate-of-change enforcement here (that's
// path_angle_cmd_checks's job), and no shared state with curvature mode. This is a pure per-frame
// proximity check: does this frame's steering intent make physical sense given where the car is.
//
// angle2pnw hardening round 2 (Fable finding, round-2 review): shadow_curvature is a value the
// SENDER (openpilot) reports about itself -- it is NOT derived from path_angle by panda, so this
// check validates self-reported intent against measured motion, not the actual actuator. A
// compromised or buggy sender could in principle report a "consistent" shadow_curvature while
// commanding a divergent path_angle, defeating what this check is trying to corroborate.
//
// This does NOT mean path_angle itself is unbounded: it is independently, unconditionally capped
// by its own value-range check (+-0.25 rad by default, +-0.5/0.5235 rad only when angle mode is
// confirmed active -- see FORD_DBC_PATH_ANGLE_MIN/MAX and angle_mode_active in the LMC/LMC2
// blocks) and its own ROC (path_angle_cmd_checks / FORD_PATH_ANGLE_LIMITS_ANGLE), BOTH now
// value-range-class and immune to the reset-latch amnesty (see the `violation`/`roc_violation`
// split above this check's call sites). Those two checks are the real, always-enforced bound on
// what the PSCM can ever be commanded to do -- this function is a secondary corroboration signal
// on top of that bound, not the bound itself.
//
// A numeric cross-check binding shadow_curvature to path_angle directly was considered for this
// round and deliberately NOT added: the two are different physical units related by a
// speed-and-curvature-dependent gain curve computed in lateral_angle_pnw.py
// (kappa_cmd * v_ego * curvature_factor(...)), and reproducing that relationship in panda C to a
// validated tolerance is more surface than is justified before this port has ANY on-car
// telemetry. The residual gap this leaves: the corroboration can be gamed to appear consistent
// without actually being consistent -- but even then, the worst case is a path_angle command
// somewhere inside the already-enforced value-range + ROC envelope, not an uncapped one.
static bool ford_shadow_curvature_error_check(int desired_curvature, bool steer_control_enabled,
                                              const AngleSteeringLimits limits) {
  bool violation = false;
  if (steer_control_enabled && limits.enforce_angle_error &&
      ((vehicle_speed.values[0] / VEHICLE_SPEED_FACTOR) > limits.angle_error_min_speed)) {
    int lowest_allowed = angle_meas.min - limits.max_angle_error - 1;
    int highest_allowed = angle_meas.max + limits.max_angle_error + 1;
    violation = safety_max_limit_check(desired_curvature, highest_allowed, lowest_allowed);
  }
  return violation;
}

// lmcrate2pnw: the message-rate check for LateralMotionControl/LateralMotionControl2, ported in
// spirit from BluePilot bluepilot-lateral 0562414 / ace9ed8. Upstream's curvature check carries a
// real-time message-rate check (lateral.h, rt_curvature_rate_limit_check); BluePilot lost it at
// curvature 0 (every angle-mode frame) and put it back. This tree's older steer_angle_cmd_checks has
// no rate check at all, at any curvature, so pnw had the gap on EVERY Ford steering frame. Same
// condition as upstream (an active request with lateral authority) and the same limit: 1.2x the
// 20 Hz frame rate per MAX_RT_INTERVAL, plus one. It only ever blocks; it unlocks nothing.
// A blocked frame still moves the rate-of-change references (desired_angle_last and the path
// references) to its own values, as upstream steer_angle_cmd_checks_vm does on any violation
// (lateral.h: desired_angle_last = desired_angle after the rate check): not reset on purpose.
static bool ford_lat_ctl_rt_violation(bool steer_control_enabled) {
  bool violation = false;
  if ((controls_allowed || controls_allowed_lateral) && steer_control_enabled) {
    violation = rt_angle_rate_limit_check(FORD_STEERING_LIMITS);
  }
  return violation;
}

// lkafwd2pnw: ported from BluePilot ford-op/opendbc d44919f3 (#94). Ford's own Lane Keeping Aid
// and lane-departure vibration while openpilot is not steering. One rule: exactly one sender's
// Lane_Assist_Data1 (0x3CA) reaches the steering module. It is openpilot's while openpilot holds
// the module, else the camera's (forwarded by ford_fwd_hook). Two senders of one ID on the bus
// drive the nodes toward bus-off, and the PSCM flips state on every frame when two senders are
// interleaved (BluePilot measured it), so the camera's frame is forwarded only when:
//   - the car sends the PSCM's lane-centering status (CAN FD 0x3CC, an RX check) and the last one
//     arrived less than FORD_LC_STATUS_MAX_AGE_US ago (never received or stale = blocked), and
//   - the PSCM did not last report lane centering active or ramping out (LatCtlSte_D_Stat 2 or 3),
//     and openpilot sent no active steering request since that report (ford_lc_held), and
//   - openpilot sent neither its own 0x3CA nor an active steering request in the last
//     FORD_LKA_HOLD_FRAMES camera frames (ford_lka_hold_frames).
// The hold counts camera frames, not time: if the camera stops, the hold never runs out, so a
// silent camera can never open a gap where both frames go out. All of this only with safety-param bit
// FORD_PARAM_LKA_FALLBACK (ford_init); without it the camera's frame is always blocked. At init the camera's frame is
// blocked until the first status arrives; after that it passes (the host sends its own only while
// it steers, the module is engaged or the status is unknown, carcontroller.py). On CAN (no status message) the camera's frame is never
// forwarded, as before. This changes only what the panda FORWARDS from the camera; every check on
// what openpilot may SEND is unchanged.
#define FORD_LKA_HOLD_FRAMES 7U  // camera frames at 33 Hz (~210 ms), well under the PSCM's 1 s receive timeout
#define FORD_LC_STATUS_MAX_AGE_US 150000U  // 5 frames of the 33 Hz status
static bool ford_lka_fwd_available = false;
static bool ford_lc_status_seen = false;
static uint32_t ford_lc_status_ts = 0U;
static bool ford_lc_held = false;
static uint8_t ford_lka_hold_frames = 0U;

// openpilot's own Lane_Assist_Data1, or an active steering request let through
static void ford_lka_hold(bool lat_active) {
  ford_lka_hold_frames = FORD_LKA_HOLD_FRAMES;
  if (lat_active) {
    ford_lc_held = true;
  }
}

static bool ford_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if ((bus_num == (int)FORD_CAM_BUS) && (addr == (int)FORD_Lane_Assist_Data1)) {
    bool lc_status_fresh = ford_lc_status_seen &&
                           (safety_get_ts_elapsed(microsecond_timer_get(), ford_lc_status_ts) <= FORD_LC_STATUS_MAX_AGE_US);
    if (!lc_status_fresh) {
      ford_lc_status_seen = false;  // stale stays stale: a uint32 us timer wrap (~71.6 min) must not make it fresh again
    }
    block_msg = !ford_lka_fwd_available || !lc_status_fresh || ford_lc_held || (ford_lka_hold_frames > 0U);
    if (ford_lka_hold_frames > 0U) {
      ford_lka_hold_frames--;
    }
    if (!block_msg) {
      // The module now gets the camera's frame, not openpilot's, so openpilot's angle-mode bit
      // read from its last own frame is stale: drop it. The next own frame sets it again.
      ford_bp_angle_mode_engaged = false;
    }
  }
  return block_msg;
}

static void ford_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == FORD_MAIN_BUS) {
    // lkafwd2pnw: the PSCM's lane-centering status. Signal: LatCtlSte_D_Stat (2 = active, 3 = ramp out)
    if (msg->addr == FORD_Lane_Assist_Data3_FD1) {
      unsigned int lc_state = msg->data[2] & 0x7U;
      ford_lc_held = (lc_state == 2U) || (lc_state == 3U);
      ford_lc_status_seen = true;
      ford_lc_status_ts = microsecond_timer_get();
    }

    // Update in motion state from standstill signal
    if (msg->addr == FORD_DesiredTorqBrk) {
      // Signal: VehStop_D_Stat
      vehicle_moving = ((msg->data[3] >> 3) & 0x3U) != 1U;
    }

    // Update vehicle speed
    if (msg->addr == FORD_BrakeSysFeatures) {
      // Signal: Veh_V_ActlBrk
      UPDATE_VEHICLE_SPEED(((msg->data[0] << 8) | msg->data[1]) * 0.01 * KPH_TO_MS);
    }

    // Check vehicle speed against a second source
    if (msg->addr == FORD_EngVehicleSpThrottle2) {
      // Disable controls if speeds from ABS and PCM ECUs are too far apart.
      // Signal: Veh_V_ActlEng
      float filtered_pcm_speed = ((msg->data[6] << 8) | msg->data[7]) * 0.01 * KPH_TO_MS;
      speed_mismatch_check(filtered_pcm_speed);
    }

    // Update vehicle yaw rate
    if (msg->addr == FORD_Yaw_Data_FD1) {
      // Signal: VehYaw_W_Actl
      // TODO: we should use the speed which results in the closest angle measurement to the desired angle
      float ford_yaw_rate = (((msg->data[2] << 8U) | msg->data[3]) * 0.0002) - 6.5;
      float current_curvature = ford_yaw_rate / SAFETY_MAX(vehicle_speed.values[0] / VEHICLE_SPEED_FACTOR, 0.1);
      // convert current curvature into units on CAN for comparison with desired curvature
      update_sample(&angle_meas, ROUND(current_curvature * FORD_STEERING_LIMITS.angle_deg_to_can));
    }

    // Update gas pedal
    if (msg->addr == FORD_EngVehicleSpThrottle) {
      // Pedal position: (0.1 * val) in percent
      // Signal: ApedPos_Pc_ActlArb
      gas_pressed = (((msg->data[0] & 0x03U) << 8) | msg->data[1]) > 0U;
    }

    // Update brake pedal and cruise state
    if (msg->addr == FORD_EngBrakeData) {
      // Signal: BpedDrvAppl_D_Actl
      brake_pressed = ((msg->data[0] >> 4) & 0x3U) == 2U;

      // Signal: CcStat_D_Actl
      unsigned int cruise_state = msg->data[1] & 0x07U;
      bool cruise_engaged = (cruise_state == 4U) || (cruise_state == 5U);
      // mads2pnw (Fable review 2026-09-05): port bp-7.0's acc_main_on write, which the angle2pnw
      // header comment above records as deliberately NOT ported. It is needed now: acc_main_on
      // FALLING is the ONE driver-reachable way to revoke latched lateral authority mid-drive
      // (turning ACC main off). State 3 is standby -- main on, not engaged -- so a brake press,
      // which drops 4/5 -> 3, does NOT clear it, which is exactly the behaviour we want.
      // acc_main_on is read by nothing else in this tree except the MADS state machine, so with
      // MADS off this line is inert. Note the MADS ACC-main RISING edge is NOT an engage source
      // here (see pnw/mads.h) -- this is revoke-only.
      acc_main_on = (cruise_state == 3U) || cruise_engaged;
      pcm_cruise_check(cruise_engaged);
    }
  }
}

// lightning-extra2pnw: the ONLY Pro Power payload openpilot may transmit, pinned in C.
//
// This exists because the allowlist alone bounds nothing (Fable review 2026-09-07, must-fix 2):
// with 0x455 merely permitted, the OFF-request pulse, an all-0xff payload, and a press WHILE MOVING
// were all accepted by the panda. Every "never turns it off / never while moving" guarantee lived
// in Python, which is exactly the arrangement safety.h warns against -- panda safety must not
// depend on the host being correct.
//
// Byte 1 == 0x40 is "pressing, requesting ON" (bit7 clear = pressing, bit6 set = ON). 0x00 would be
// "requesting OFF" and is refused here, so no host bug can turn the driver's setting off. All other
// bytes must be zero, matching every frame observed on the bus.
#define FORD_PPO_PRESS_ON 0x40U

static bool ford_ppo_tx_valid(const CANPacket_t *msg) {
  bool valid = (msg->data[0] == 0U) && (msg->data[1] == FORD_PPO_PRESS_ON);
  for (int i = 2; i < 8; i++) {
    valid = valid && (msg->data[i] == 0U);
  }
  // Pro Power is a parked-truck function. The panda holds this bound itself, from the same ABS
  // signal the host derives standstill from, so a host that gets it wrong cannot press while moving.
  return valid && !vehicle_moving;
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

  // lightning-extra2pnw: the Pro Power frame carries exactly one permitted payload, and only at a
  // standstill. See ford_ppo_tx_valid -- this is what makes the allowlist entry a bound rather
  // than a blank cheque.
  if (msg->addr == FORD_PnwProPowerOnboard) {
    tx = ford_ppo_tx_valid(msg);
  }

  // Safety check for ACCDATA accel and brake requests
  if (msg->addr == FORD_ACCDATA) {
    // Signal: AccPrpl_A_Rq
    int gas = ((msg->data[6] & 0x3U) << 8) | msg->data[7];
    // Signal: AccPrpl_A_Pred
    int gas_pred = ((msg->data[2] & 0x3U) << 8) | msg->data[3];
    // Signal: AccBrkTot_A_Rq
    int accel = ((msg->data[0] & 0x1FU) << 8) | msg->data[1];
    // Signal: CmbbDeny_B_Actl
    bool cmbb_deny = (msg->data[4] >> 5) & 1U;

    // Signal: AccBrkPrchg_B_Rq & AccBrkDecel_B_Rq
    bool brake_actuation = ((msg->data[6] >> 6) & 1U) || ((msg->data[6] >> 7) & 1U);

    bool violation = false;
    violation |= longitudinal_accel_checks(accel, FORD_LONG_LIMITS);
    violation |= longitudinal_gas_checks(gas, FORD_LONG_LIMITS);
    violation |= longitudinal_gas_checks(gas_pred, FORD_LONG_LIMITS);

    // Safety check for stock AEB
    violation |= cmbb_deny; // do not prevent stock AEB actuation

    violation |= !get_longitudinal_allowed() && brake_actuation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Steering_Data_FD1 button signals
  // Note: Many other signals in this message are not relevant to safety (e.g. blinkers, wiper switches, high beam)
  // which we passthru in OP.
  if (msg->addr == FORD_Steering_Data_FD1) {
    // Violation if resume button is pressed while controls not allowed, or
    // if cancel button is pressed when cruise isn't engaged.
    bool violation = false;
    violation |= ((msg->data[1] >> 0) & 1U) && !cruise_engaged_prev;   // Signal: CcAslButtnCnclPress (cancel)
    // madsresume2pnw: the resume gate now accepts EITHER authority.
    //
    // This DELIBERATELY REVERSES the pin that used to live at test_ford.py:301 ("the resume-button
    // gate reads controls_allowed only -- it is a LONGITUDINAL authority, and MADS must not touch
    // it"). That principle is real: keeping lateral and longitudinal authority separate is what
    // makes the brake -> "Steering only" state safe, because the driver owns the speed there. Widen
    // it and openpilot can hand itself the speed back, which is self-engagement.
    //
    // The owner made that call explicitly (2026-09-06), with the objection on the table, on this
    // reasoning: openpilot only ever resumes to the speed THE DRIVER set, never higher, and the
    // brake stays under the driver's foot at all times -- so the driver can always take it back.
    // Production ACC auto-resumes after a brief brake for the same reason.
    //
    // What the panda permits is narrow: pressing resume is allowed only while openpilot ALREADY
    // holds lateral authority the panda itself granted (controls_allowed_lateral, i.e. the
    // brake-induced lateral-only state, which can only exist on the opted-in Lightning -- MADS is
    // refused outside SAFETY_FORD by safety.h). WHEN to press is bounded entirely in openpilot
    // (brake released, one press per brake event, time-limited, lead/TTC gated, never above the
    // driver's own previous set). With MADS off, controls_allowed_lateral is permanently false and
    // this reads exactly as it did before.
    violation |= ((msg->data[3] >> 1) & 1U) && !controls_allowed && !controls_allowed_lateral;  // CcAsllButtnResPress (resume)
    // setgate2pnw (BluePilot ford-op/opendbc 31ff6da6): with ACC on but not engaged, a Set press
    // ENGAGES ACC, so a late ICBM tap just after a disengage could turn cruise back on. Every
    // set/resume variant now needs controls_allowed. openpilot only ever asserts SetInc/SetDec
    // itself; the other bits reach its frames only as copies of the driver's own button state.
    violation |= ((msg->data[3] >> 2) & 1U) && !controls_allowed;  // CcAslButtnSetPress
    violation |= ((msg->data[3] >> 3) & 1U) && !controls_allowed;  // CcAslButtnSetIncPress (ICBM restore)
    violation |= ((msg->data[3] >> 5) & 1U) && !controls_allowed;  // CcAslButtnResIncPress
    violation |= ((msg->data[3] >> 6) & 1U) && !controls_allowed;  // CcAslButtnResDecPress
    violation |= ((msg->data[2] >> 5) & 1U) && !controls_allowed;  // CcAslButtnCnclResPress
    // SET- takes the same authority as resume above, and no wider: gasset2pnw taps SET- with ACC off
    // to set the speed the driver just chose with the accelerator, out of the MADS lateral-only state
    // (carcontroller.py, latActive-gated). With MADS off, controls_allowed_lateral is always false.
    violation |= ((msg->data[3] >> 4) & 1U) && !controls_allowed && !controls_allowed_lateral;  // CcAslButtnSetDecPress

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
    unsigned int action = msg->data[0] >> 5;
    if (action != 0U) {
      tx = false;
    }

    // angle2pnw: angle_mode_engaged + shadow_curvature packed into bits with no DBC signal mapped
    // to them (byte4 bit0, bytes 5-6 -- confirmed unused on real F-150 dashcam routes; see
    // fordcan_pnw.py's create_lka_msg for the full layout and rationale). Read directly out of the
    // message being transmitted right now, same as curvature/path_angle elsewhere in this file --
    // no separate CAN ID, no RX round-trip.
    //
    // angle2pnw hardening round 2 (Fable+Gemini finding): this self-reported bit alone used to be
    // the ONLY thing gating the wide DBC path_angle range -- a message with the bit set but
    // controls_allowed false would still corroborate "angle mode" and (with the LMC/LMC2 checks
    // as they stood) get the wide range. The bit can now only be SET while controls_allowed is
    // true, and every use site below additionally requires controls_allowed at check-time
    // (angle_mode_active = ford_bp_angle_mode_engaged && controls_allowed in the LMC/LMC2 blocks)
    // -- belt and suspenders, since controls_allowed can drop between this TX and the next.
    // Explicitly force false (not "leave stale") while disengaged so a flag left True from a prior
    // engaged session can never linger into a new disengage. See
    // test_angle_mode_wide_range_requires_controls_allowed.
    // mads2pnw: `controls_allowed || controls_allowed_lateral` -- lateral AUTHORITY, which is what
    // this gate has always been about (the hardening's point is that a self-reported bit must not
    // corroborate angle mode while openpilot has no authority to steer). Byte-identical whenever
    // MADS is off: controls_allowed_lateral is then permanently false. See
    // test_mads_angle_mode_corroboration_survives_brake / the MADS-off hardening tests below.
    if (controls_allowed || controls_allowed_lateral) {
      ford_bp_angle_mode_engaged = (msg->data[4] & 0x1U) != 0U;
      ford_bp_shadow_curvature_raw = (int16_t)((msg->data[5] << 8) | msg->data[6]);
    } else {
      ford_bp_angle_mode_engaged = false;
    }

    // lkafwd2pnw: while openpilot sends its own, the camera's is not forwarded (ford_fwd_hook)
    if (tx) {
      ford_lka_hold(false);
    }
  }

  // Safety check for LateralMotionControl action
  if (msg->addr == FORD_LateralMotionControl) {
    // Signal: LatCtl_D_Rq
    bool steer_control_enabled = ((msg->data[4] >> 2) & 0x7U) != 0U;
    unsigned int raw_curvature = (msg->data[0] << 3) | (msg->data[1] >> 5);
    unsigned int raw_curvature_rate = ((msg->data[1] & 0x1FU) << 8) | msg->data[2];
    unsigned int raw_path_angle = (msg->data[3] << 3) | (msg->data[4] >> 5);
    unsigned int raw_path_offset = (msg->data[5] << 2) | (msg->data[6] >> 6);
    // unsigned int raw_ramp_type = (msg->data[6] >> 4) & 0x3U;

    // angle2pnw hardening round 2 (Gemini+Fable review): violation is split into two buckets so
    // the reset-bypass latch below can NEVER relax anything except genuine rate-of-change checks
    // (its only stated job). `violation` = value-range checks + the shadow-curvature deviation
    // check -- NEVER relaxed by the latch, in either mode. `roc_violation` = rate-of-change checks
    // (curvature's steer_angle_cmd_checks result, path_angle/path_offset/curvature_rate ROC) --
    // the ONLY thing the latch may zero, and only for RESET_BYPASS_LATCH_DURATION frames after a
    // genuine neutral/reset frame while engaged. Previously a single `violation` bool meant the
    // latch's engaged amnesty wiped BOTH buckets, so a single armed frame let a path_angle value at
    // the raw DBC extreme through -- see test_angle_mode_value_range_survives_latch_amnesty.
    bool violation = false;
    bool roc_violation = false;

    // angle2pnw hardening round 2: angle mode is only "active" for THIS frame's checks when BOTH
    // the corroborating bit was set AND controls_allowed is true right now -- a stale/self-reported
    // bit alone must never unlock the wide path_angle range or its looser ROC table (see the
    // ford_bp_angle_mode_engaged assignment above, which itself now only updates while
    // controls_allowed -- see test_angle_mode_wide_range_requires_controls_allowed).
    // mads2pnw: lateral authority, not longitudinal engagement -- see the corroboration gate above.
    bool angle_mode_active = ford_bp_angle_mode_engaged && (controls_allowed || controls_allowed_lateral);

    // Check curvature value limits (convert to signed values first)
    int desired_curvature = raw_curvature - FORD_INACTIVE_CURVATURE;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 0.00002) - 0.02
    // So: raw = (physical + 0.02) / 0.00002 = (physical + 0.02) * 50000
    int curvature_min_can = (int)(FORD_CURVATURE_MIN * FORD_STEERING_LIMITS.angle_deg_to_can);
    int curvature_max_can = (int)(FORD_CURVATURE_MAX * FORD_STEERING_LIMITS.angle_deg_to_can);
    violation |= (desired_curvature < curvature_min_can) || (desired_curvature > curvature_max_can);
    if (test) {
      FORD_SAFETY_DBG("CAN Out: `desired_curvature:%d, curvature_min_can:%d, curvature_max_can:%d, violation: %d\n",
                      desired_curvature, curvature_min_can, curvature_max_can, (int)violation);
    }

    // Check curvature rate value limits (convert to signed values first)
    int desired_curvature_rate = raw_curvature_rate - FORD_INACTIVE_CURVATURE_RATE;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 2.5E-007) - 0.001024
    // So: raw = (physical + 0.001024) / 2.5E-007 = (physical + 0.001024) * 4000000
    int curvature_rate_min_can = (int)(FORD_CURVATURE_RATE_MIN * FORD_CURVATURE_RATE_LIMITS_CAN.angle_deg_to_can);
    int curvature_rate_max_can = (int)(FORD_CURVATURE_RATE_MAX * FORD_CURVATURE_RATE_LIMITS_CAN.angle_deg_to_can);
    violation |= (desired_curvature_rate < curvature_rate_min_can) || (desired_curvature_rate > curvature_rate_max_can);
    if (test) {
      FORD_SAFETY_DBG("CAN Out: `desired_curvature_rate:%d, curvature_rate_min_can:%d, curvature_rate_max_can:%d, violation: %d\n",
                      desired_curvature_rate, curvature_rate_min_can, curvature_rate_max_can, (int)violation);
    }

    // Check path offset value limits (convert to signed values first)
    int desired_path_offset = raw_path_offset - FORD_INACTIVE_PATH_OFFSET;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 0.01) - 5.12
    // So: raw = (physical + 5.12) / 0.01 = (physical + 5.12) * 100
    int path_offset_min_can = (int)(FORD_PATH_OFFSET_MIN * FORD_PATH_OFFSET_LIMITS.angle_deg_to_can);
    int path_offset_max_can = (int)(FORD_PATH_OFFSET_MAX * FORD_PATH_OFFSET_LIMITS.angle_deg_to_can);
    violation |= (desired_path_offset < path_offset_min_can) || (desired_path_offset > path_offset_max_can);
    if (test) {
      FORD_SAFETY_DBG("CAN Out: `desired_path_offset:%d, path_offset_min_can:%d, path_offset_max_can:%d, violation: %d\n",
                      desired_path_offset, path_offset_min_can, path_offset_max_can, (int)violation);
    }

    // Check path angle value limits (convert to signed values first)
    int desired_path_angle = raw_path_angle - FORD_INACTIVE_PATH_ANGLE;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 0.0005) - 0.5
    // So: raw = (physical + 0.5) / 0.0005 = (physical + 0.5) * 2000
    // angle2pnw: angle mode uses path_angle as the actuator and may swing to the full DBC range,
    // corroborated by angle_mode_active (ford_bp_angle_mode_engaged && controls_allowed, see
    // above) so a frame can't unlock this wider range by merely setting curvature to 0, nor by a
    // self-reported bit alone while disengaged. Curvature mode (the default, and the ONLY mode
    // driven so far) always keeps the tight 0.25 cap, including at curvature == 0 (straight
    // driving, or the reset/human-turn frame below). This is a VALUE-RANGE check -- it accumulates
    // into `violation`, which the reset latch below can never relax.
    float path_angle_min_phys = angle_mode_active ? FORD_DBC_PATH_ANGLE_MIN : FORD_PATH_ANGLE_MIN;
    float path_angle_max_phys = angle_mode_active ? FORD_DBC_PATH_ANGLE_MAX : FORD_PATH_ANGLE_MAX;
    int path_angle_min_can = (int)(path_angle_min_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    int path_angle_max_can = (int)(path_angle_max_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    violation |= (desired_path_angle < path_angle_min_can) || (desired_path_angle > path_angle_max_can);
    if (test) {
      FORD_SAFETY_DBG("CAN Out: `desired_path_angle:%d, path_angle_min_can:%d, path_angle_max_can:%d, violation: %d\n",
                      desired_path_angle, path_angle_min_can, path_angle_max_can, (int)violation);
    }

    // Check angle error and steer_control_enabled for curvature
    // angle2pnw: angle mode holds curvature pinned at 0 while path_angle does the real steering,
    // so the deviation-vs-measured portion of steer_angle_cmd_checks would eventually trip as the
    // car actually turns (measured curvature moves, commanded curvature doesn't) -- skip applying
    // it when desired_curvature == 0 AND angle mode is genuinely active. Still call it
    // unconditionally to keep desired_angle_last in sync (its ROC state must track every frame
    // regardless of which branch below consumes the result).
    //
    // angle2pnw hardening round 2 (Gemini finding): this branch on desired_curvature alone,
    // regardless of mode, used to also apply in plain CURVATURE mode -- a curvature command of
    // exactly 0 would skip curvature_violation entirely, so a one-frame step from full-lock
    // straight to 0 defeated the ROC arm. Gating on `angle_mode_active` too restores byte-identical
    // curvature-mode behavior to the pre-angle2pnw baseline: curvature_violation (ROC-class, latch-
    // relaxable) always applies there. See test_curvature_zero_step_still_roc_checked.
    //
    // In genuine angle mode, steer_angle_cmd_checks also carried the controls_allowed gate every
    // prior mode relied on for every frame; restore that piece explicitly so a steer_control_enabled
    // frame at curvature == 0 can't bypass it. (bp-7.0 used `controls_allowed ||
    // controls_allowed_lateral` here for its MADS support; this tree has no MADS, so plain
    // controls_allowed -- strictly narrower -- is substituted.) This substitution is a disengaged-
    // steering guard, not a rate check -- it accumulates into `violation`, never latch-relaxable.
    bool curvature_violation = steer_angle_cmd_checks(desired_curvature, steer_control_enabled, FORD_STEERING_LIMITS);
    if (angle_mode_active && (desired_curvature == 0)) {
      // mads2pnw: restores bp-7.0's `controls_allowed || controls_allowed_lateral` here (the
      // substitution the angle2pnw header comment above records). Lateral gate only.
      violation |= steer_control_enabled && !(controls_allowed || controls_allowed_lateral);
    } else {
      roc_violation |= curvature_violation;
    }
    if (test) {
      FORD_SAFETY_DBG("CAN Out: 1. desired_curvature violation: %d\n", (int)(violation || roc_violation));
    }

    // angle2pnw: angle mode's own deviation-only check (no ROC -- path_angle_cmd_checks below
    // already rate-limits the real actuator) against shadow_curvature, once angle mode is
    // genuinely active (corroborated bit AND controls_allowed). If desired_curvature == 0 but
    // angle mode is not active, this is skipped -- that's ordinary curvature mode at zero (straight
    // driving or the reset/human-turn frame below), which needs no shadow-curvature check; it's
    // still bounded by the tight path_angle range above and steer_control_enabled's own checks.
    // This is a static per-frame proximity check with no rate component -- it accumulates into
    // `violation`, never latch-relaxable (see test_angle_mode_value_range_survives_latch_amnesty).
    if ((desired_curvature == 0) && angle_mode_active) {
      int shadow_curvature_can = FORD_BP_SHADOW_CURVATURE_TO_CAN(ford_bp_shadow_curvature_raw);
      violation |= ford_shadow_curvature_error_check(shadow_curvature_can, steer_control_enabled, FORD_STEERING_LIMITS);
    }

    // Check path angle rate of change limits. angle2pnw: use the dedicated angle-mode ROC table
    // only when angle mode is genuinely active -- see FORD_PATH_ANGLE_LIMITS_ANGLE's comment for
    // why this must be a separate table, not a runtime-widened shared one. ROC-class check --
    // accumulates into roc_violation, the latch's one legitimate relaxation target.
    const AngleSteeringLimits *path_angle_limits = angle_mode_active ? &FORD_PATH_ANGLE_LIMITS_ANGLE : &FORD_PATH_ANGLE_LIMITS;
    roc_violation |= path_angle_cmd_checks(desired_path_angle, steer_control_enabled, *path_angle_limits);
    if (test) {
      FORD_SAFETY_DBG("CAN Out: 2. desired_path_angle violation: %d\n", (int)(violation || roc_violation));
    }

    // Check path offset rate of change limits (ROC-class, latch-relaxable)
    roc_violation |= path_offset_cmd_checks(desired_path_offset, steer_control_enabled, FORD_PATH_OFFSET_LIMITS);
    if (test) {
      FORD_SAFETY_DBG("CAN Out: 3. desired_path_offset violation: %d\n", (int)(violation || roc_violation));
    }

    // Check curvature rate rate of change limits (ROC-class, latch-relaxable)
    roc_violation |= curvature_rate_cmd_checks(desired_curvature_rate, steer_control_enabled, FORD_CURVATURE_RATE_LIMITS_CAN);
    if (test) {
      FORD_SAFETY_DBG("CAN Out: 4. desired_curvature_rate violation: %d\n", (int)(violation || roc_violation));
    }

    // Reset latch: activate when both curvature and path_angle are zero (reset/neutral state).
    // This allows smooth ramp-up after human turn detection without blocking otherwise-legitimate
    // rate-of-change steps.
    // pnw-hardening (2026-07-11): the reset latch is gated on controls_allowed. Its only legitimate
    // job is to relax rate-of-change checks during the human-turn-reset ramp, which ALWAYS happens
    // while engaged. BluePilot's original set violation=false unconditionally, and because openpilot
    // sends neutral (curvature==0 && path_angle==0) frames continuously WHILE DISENGAGED, the latch
    // was ~permanently armed when disengaged -> a full bypass of controls_allowed (a buggy process
    // could steer while "off" and the panda would allow it). Forcing the counter to 0 whenever
    // !controls_allowed makes the disengaged-steering block fully enforced again, with ZERO loss of
    // the engaged ramp behavior. (Proven by test_reset_latch_blocked_when_disengaged.)
    // angle2pnw hardening round 2 (Fable finding): the latch used to zero the SAME `violation` bool
    // that value-range and shadow-curvature-deviation checks fed into, so an armed latch (which
    // re-arms on every straight-road neutral frame, not just after a human-turn) also wiped those
    // checks for the whole ~3s window -- a single frame could then carry a path_angle at the raw
    // DBC extreme (only reachable in angle mode, which is exactly when this mattered most). The
    // latch now only ever zeroes `roc_violation`; `violation` (value ranges + shadow-curvature
    // deviation) is accumulated above and enforced unconditionally, in both modes, latch or no
    // latch. See test_angle_mode_value_range_survives_latch_amnesty and
    // test_reset_latch_roc_relaxation_still_works (the latch's intended relaxation, unchanged).
    // mads2pnw: DELIBERATELY still plain `controls_allowed`, unlike the authority gates above.
    // This latch grants AMNESTY FROM CHECKS (it zeroes roc_violation for 60 frames), it does not
    // select which limits apply. Extending it to the MADS flag would re-open exactly the hole the
    // pnw-hardening below closed -- openpilot streams neutral frames continuously while
    // longitudinally disengaged, so with lateral latched they would keep the amnesty permanently
    // armed. MADS therefore runs with the ROC checks fully enforced, every frame. Reviewed and
    // chosen 2026-09-05 (Gemini finding 5 / Fable review).
    if (!controls_allowed) {
      reset_bypass_latch_counter = 0;                        // disengaged: latch inert, full checks
    } else if ((desired_curvature == 0) && (desired_path_angle == 0)) {
      // Reset detected, activate latch for ramp period (engaged only)
      reset_bypass_latch_counter = RESET_BYPASS_LATCH_DURATION;
      roc_violation = false;  // Immediate bypass for reset state -- ROC checks only
    } else if (reset_bypass_latch_counter > 0) {
      // Latch active, allow bypass during ramp-up period -- ROC checks only
      reset_bypass_latch_counter--;
      roc_violation = false;
    }

    // lmcrate2pnw: message-rate check (see ford_lat_ctl_rt_violation). Value class, never latch-relaxable.
    violation |= ford_lat_ctl_rt_violation(steer_control_enabled);

    if (violation || roc_violation) {
      tx = false;
    }
    if (tx && steer_control_enabled) {
      ford_lka_hold(true);  // lkafwd2pnw: the camera's Lane_Assist_Data1 is shut out from here (ford_fwd_hook)
    }
  }

  // Safety check for LateralMotionControl2 action
  if (msg->addr == FORD_LateralMotionControl2) {
    static const AngleSteeringLimits FORD_CANFD_STEERING_LIMITS = FORD_LIMITS(true);

    // Signal: LatCtl_D2_Rq
    bool steer_control_enabled = ((msg->data[0] >> 4) & 0x7U) != 0U;
    unsigned int raw_curvature = (msg->data[2] << 3) | (msg->data[3] >> 5);
    unsigned int raw_curvature_rate = (msg->data[6] << 3) | (msg->data[7] >> 5);
    unsigned int raw_path_angle = ((msg->data[3] & 0x1FU) << 6) | (msg->data[4] >> 2);
    unsigned int raw_path_offset = ((msg->data[4] & 0x3U) << 8) | msg->data[5];
    // unsigned int raw_ramp_type = (msg->data[0] >> 1) & 0x3U;  // Extract bits 1-2 from byte 0

    // angle2pnw hardening round 2: see the identical comment in the LMC (non-CANFD) block above --
    // `violation` (value ranges + shadow-curvature deviation) is never latch-relaxable;
    // `roc_violation` (rate-of-change checks) is the latch's only legitimate relaxation target.
    bool violation = false;
    bool roc_violation = false;
    // mads2pnw: lateral authority, not longitudinal engagement -- see the corroboration gate above.
    bool angle_mode_active = ford_bp_angle_mode_engaged && (controls_allowed || controls_allowed_lateral);

    // Check curvature value limits (convert to signed values first)
    int desired_curvature = raw_curvature - FORD_INACTIVE_CURVATURE;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 0.00002) - 0.02
    // So: raw = (physical + 0.02) / 0.00002 = (physical + 0.02) * 50000
    int curvature_min_can = (int)(FORD_CURVATURE_MIN * FORD_STEERING_LIMITS.angle_deg_to_can);
    int curvature_max_can = (int)(FORD_CURVATURE_MAX * FORD_STEERING_LIMITS.angle_deg_to_can);
    violation |= (desired_curvature < curvature_min_can) || (desired_curvature > curvature_max_can);
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: `desired_curvature: %d, curvature_min_can: %d, curvature_max_can: %d, violation: %d\n",
                      desired_curvature, curvature_min_can, curvature_max_can, (int)violation);
    }

    // Check curvature rate value limits (convert to signed values first)
    int desired_curvature_rate = raw_curvature_rate - FORD_CANFD_INACTIVE_CURVATURE_RATE;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 1E-006) - 0.001024
    // So: raw = (physical + 0.001024) / 1E-006 = (physical + 0.001024) * 1000000
    int curvature_rate_min_can = (int)(FORD_CURVATURE_RATE_MIN * FORD_CURVATURE_RATE_LIMITS_CANFD.angle_deg_to_can);
    int curvature_rate_max_can = (int)(FORD_CURVATURE_RATE_MAX * FORD_CURVATURE_RATE_LIMITS_CANFD.angle_deg_to_can);
    violation |= (desired_curvature_rate < curvature_rate_min_can) || (desired_curvature_rate > curvature_rate_max_can);
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: `desired_curvature_rate: %d, curvature_rate_min_can: %d, curvature_rate_max_can: %d, violation: %d\n",
                      desired_curvature_rate, curvature_rate_min_can, curvature_rate_max_can, (int)violation);
    }

    // Check path offset value limits (convert to signed values first)
    int desired_path_offset = raw_path_offset - FORD_INACTIVE_PATH_OFFSET;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 0.01) - 5.12
    // So: raw = (physical + 5.12) / 0.01 = (physical + 5.12) * 100
    int path_offset_min_can = (int)(FORD_PATH_OFFSET_MIN * FORD_PATH_OFFSET_LIMITS.angle_deg_to_can);
    int path_offset_max_can = (int)(FORD_PATH_OFFSET_MAX * FORD_PATH_OFFSET_LIMITS.angle_deg_to_can);
    violation |= (desired_path_offset < path_offset_min_can) || (desired_path_offset > path_offset_max_can);
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: `desired_path_offset: %d, path_offset_min_can: %d, path_offset_max_can: %d, violation: %d\n",
                      desired_path_offset, path_offset_min_can, path_offset_max_can, (int)violation);
    }

    // Check path angle value limits (convert to signed values first)
    int desired_path_angle = raw_path_angle - FORD_INACTIVE_PATH_ANGLE;
    // Convert physical limits to CAN units using DBC scaling: physical = (raw * 0.0005) - 0.5
    // So: raw = (physical + 0.5) / 0.0005 = (physical + 0.5) * 2000
    // angle2pnw: see the identical comment in the LMC (non-CANFD) block above -- VALUE-RANGE
    // check, never latch-relaxable.
    float path_angle_min_phys = angle_mode_active ? FORD_DBC_PATH_ANGLE_MIN : FORD_PATH_ANGLE_MIN;
    float path_angle_max_phys = angle_mode_active ? FORD_DBC_PATH_ANGLE_MAX : FORD_PATH_ANGLE_MAX;
    int path_angle_min_can = (int)(path_angle_min_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    int path_angle_max_can = (int)(path_angle_max_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    violation |= (desired_path_angle < path_angle_min_can) || (desired_path_angle > path_angle_max_can);
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: `desired_path_angle: %d, path_angle_min_can: %d, path_angle_max_can: %d, violation: %d\n",
                      desired_path_angle, path_angle_min_can, path_angle_max_can, (int)violation);
    }

    // Check angle error and steer_control_enabled for curvature
    // angle2pnw: see the identical comment in the LMC (non-CANFD) block above -- gated on
    // angle_mode_active (not just desired_curvature==0) so plain curvature mode stays
    // byte-identical to the pre-angle2pnw baseline, and the controls_allowed substitution in the
    // angle-mode branch accumulates into `violation` (never latch-relaxable), while the ordinary
    // curvature_violation result accumulates into `roc_violation` (latch-relaxable, as always).
    bool curvature_violation = steer_angle_cmd_checks(desired_curvature, steer_control_enabled, FORD_CANFD_STEERING_LIMITS);
    if (angle_mode_active && (desired_curvature == 0)) {
      // mads2pnw: restores bp-7.0's `controls_allowed || controls_allowed_lateral` here (the
      // substitution the angle2pnw header comment above records). Lateral gate only.
      violation |= steer_control_enabled && !(controls_allowed || controls_allowed_lateral);
    } else {
      roc_violation |= curvature_violation;
    }
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: 1. desired_curvature violation: %d\n", (int)(violation || roc_violation));
    }

    // angle2pnw: shadow-curvature deviation check -- see the identical comment in the LMC block
    // above. Static per-frame proximity check, no rate component -- `violation`, never
    // latch-relaxable.
    if ((desired_curvature == 0) && angle_mode_active) {
      int shadow_curvature_can = FORD_BP_SHADOW_CURVATURE_TO_CAN(ford_bp_shadow_curvature_raw);
      violation |= ford_shadow_curvature_error_check(shadow_curvature_can, steer_control_enabled, FORD_CANFD_STEERING_LIMITS);
    }

    // Check path angle rate of change limits. angle2pnw: dedicated angle-mode ROC table, see LMC
    // block above. ROC-class -- `roc_violation`, latch-relaxable.
    const AngleSteeringLimits *path_angle_limits = angle_mode_active ? &FORD_PATH_ANGLE_LIMITS_ANGLE : &FORD_PATH_ANGLE_LIMITS;
    roc_violation |= path_angle_cmd_checks(desired_path_angle, steer_control_enabled, *path_angle_limits);
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: 2. desired_path_angle violation: %d\n", (int)(violation || roc_violation));
    }

    // Check path offset rate of change limits (ROC-class, latch-relaxable)
    roc_violation |= path_offset_cmd_checks(desired_path_offset, steer_control_enabled, FORD_PATH_OFFSET_LIMITS);
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: 3. desired_path_offset violation: %d\n", (int)(violation || roc_violation));
    }

    // Check curvature rate rate of change limits (ROC-class, latch-relaxable)
    roc_violation |= curvature_rate_cmd_checks(desired_curvature_rate, steer_control_enabled, FORD_CURVATURE_RATE_LIMITS_CANFD);
    if (test) {
      FORD_SAFETY_DBG("CANFD Out: 4. desired_curvature_rate violation: %d\n", (int)(violation || roc_violation));
    }

    // Reset latch: activate when both curvature and path_angle are zero (reset/neutral state).
    // pnw-hardening (2026-07-11): gated on controls_allowed -- see the identical comment in the LMC
    // (non-CANFD) block above. angle2pnw hardening round 2: the latch now only ever zeroes
    // roc_violation (rate-of-change checks, its stated job); `violation` (value ranges +
    // shadow-curvature deviation) is enforced unconditionally regardless of latch state, in both
    // modes.
    // mads2pnw: DELIBERATELY still plain `controls_allowed`, unlike the authority gates above.
    // This latch grants AMNESTY FROM CHECKS (it zeroes roc_violation for 60 frames), it does not
    // select which limits apply. Extending it to the MADS flag would re-open exactly the hole the
    // pnw-hardening below closed -- openpilot streams neutral frames continuously while
    // longitudinally disengaged, so with lateral latched they would keep the amnesty permanently
    // armed. MADS therefore runs with the ROC checks fully enforced, every frame. Reviewed and
    // chosen 2026-09-05 (Gemini finding 5 / Fable review).
    if (!controls_allowed) {
      reset_bypass_latch_counter = 0;                        // disengaged: latch inert, full checks
    } else if ((desired_curvature == 0) && (desired_path_angle == 0)) {
      // Reset detected, activate latch for ramp period (engaged only)
      reset_bypass_latch_counter = RESET_BYPASS_LATCH_DURATION;
      roc_violation = false;  // Immediate bypass for reset state -- ROC checks only
    } else if (reset_bypass_latch_counter > 0) {
      // Latch active, allow bypass during ramp-up period -- ROC checks only
      reset_bypass_latch_counter--;
      roc_violation = false;
    }

    // lmcrate2pnw: message-rate check (see ford_lat_ctl_rt_violation). Value class, never latch-relaxable.
    violation |= ford_lat_ctl_rt_violation(steer_control_enabled);

    if (violation || roc_violation) {
      tx = false;
    }
    if (tx && steer_control_enabled) {
      ford_lka_hold(true);  // lkafwd2pnw: the camera's Lane_Assist_Data1 is shut out from here (ford_fwd_hook)
    }
    if(test) {
      FORD_SAFETY_DBG("CANFD Out - final: violation: %d\n", (int)(violation || roc_violation));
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

  static RxCheck ford_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
  };

  // lkafwd2pnw: with FORD_PARAM_LKA_FALLBACK on CAN FD, also the PSCM's lane-centering status
  // (ford_fwd_hook). 33 Hz, measured on the Lightning (0000044b--d61c7c6182--12: 2000 frames in 60 s on bus 0)
  static RxCheck ford_lka_fallback_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  #define FORD_COMMON_TX_MSGS \
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false}, \
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false}, \
    {FORD_ACCDATA_3, 0, 8, .check_relay = true},          \
    /* lkafwd2pnw: the camera's copy is forwarded or blocked by ford_fwd_hook alone */ \
    {FORD_Lane_Assist_Data1, 0, 8, .check_relay = true, .disable_static_blocking = true},  \
    {FORD_IPMA_Data, 0, 8, .check_relay = true},          \
    {FORD_PnwProPowerOnboard, 0, 8, .check_relay = false}, \

  static const CanMsg FORD_CANFD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  static const CanMsg FORD_CANFD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  // lanechgui2pnw (BluePilot ford-op/opendbc e46b94c5, #72): the same lists with the CAN FD cluster's
  // lane-change display (0x4D6). Only with safety-param bit FORD_PARAM_LANE_CHANGE_UI: the camera's
  // 0x4D6 is then blocked statically (check_relay) and openpilot is its ONLY sender, so the two can
  // never collide. Without the bit nothing changes: the camera's own 0x4D6 reaches the cluster and
  // openpilot may not send it. Display only, no actuation. No host sets the bit yet (panda side only,
  // so the later host change needs no second reflash).
  static const CanMsg FORD_CANFD_LONG_LANE_CHANGE_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
    {FORD_LaneChange_Disp, 0, 8, .check_relay = true},
  };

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
  const bool ford_canfd = GET_FLAG(param, FORD_PARAM_CANFD);

  bool ford_longitudinal = false;

#ifdef ALLOW_DEBUG
  const uint16_t FORD_PARAM_LONGITUDINAL = 1;
  ford_longitudinal = GET_FLAG(param, FORD_PARAM_LONGITUDINAL);
#endif

  // Longitudinal is the default for CAN, and optional for CAN FD w/ ALLOW_DEBUG
  ford_longitudinal = !ford_canfd || ford_longitudinal;

  // lkafwd2pnw: the camera's Lane_Assist_Data1 may be forwarded only with safety-param bit
  // FORD_PARAM_LKA_FALLBACK (driver toggle "Allow Ford lane keeping as fallback", default OFF) and only
  // on CAN FD, which sends the PSCM's lane-centering status. Without it the camera's frame is blocked
  // always and the 0x3CC RX check is not added: exactly the behaviour before lkafwd2pnw.
  const uint16_t FORD_PARAM_LKA_FALLBACK = 0x2000U;  // lkafwd2pnw: pnw bit, CAN FD only (next to BluePilot's 0x4000)
  ford_lka_fwd_available = ford_canfd && GET_FLAG(param, FORD_PARAM_LKA_FALLBACK);
  ford_lc_status_seen = false;
  ford_lc_status_ts = 0U;
  ford_lc_held = false;
  ford_lka_hold_frames = 0U;

  const uint16_t FORD_PARAM_LANE_CHANGE_UI = 0x4000U;  // lanechgui2pnw: BluePilot's bit, CAN FD only
  const bool ford_lane_change_ui = GET_FLAG(param, FORD_PARAM_LANE_CHANGE_UI);

  safety_config ret;
  if (ford_canfd && ford_lane_change_ui) {
    ret = ford_longitudinal ? BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_LONG_LANE_CHANGE_TX_MSGS) : \
                              BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_STOCK_LANE_CHANGE_TX_MSGS);
  } else if (ford_canfd) {
    ret = ford_longitudinal ? BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_LONG_TX_MSGS) : \
                              BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_STOCK_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_LONG_TX_MSGS);
  }
  if (ford_lka_fwd_available) {
    SET_RX_CHECKS(ford_lka_fallback_rx_checks, ret);
  }
  return ret;
}

const safety_hooks ford_hooks = {
  .init = ford_init,
  .rx = ford_rx_hook,
  .tx = ford_tx_hook,
  .fwd = ford_fwd_hook,  // lkafwd2pnw
  .get_counter = ford_get_counter,
  .get_checksum = ford_get_checksum,
  .compute_checksum = ford_compute_checksum,
  .get_quality_flag_valid = ford_get_quality_flag_valid,
};
