/**
 * mads2pnw -- "lateral survives a brake press".
 *
 * Ported from sunnypilot's MADS (Modular Assistive Driving System), by way of
 * sunny/bluepilot `vin-lightning-2024-25`
 * (opendbc/safety/sunnypilot/{mads.h,mads_declarations.h}).
 *
 * Original: Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other
 * contributors. Licensed under the MIT License; see sunnypilot's LICENSE.md.
 *
 * WHY IT IS NOT A WEAKENING OF THE BRAKE CHECK
 * generic_rx_checks() in safety.h still ends controls_allowed on the brake, in every path, for every
 * car. This adds a SECOND, PARALLEL authority flag, controls_allowed_lateral, that only the LATERAL tx
 * gates consult (get_lateral_allowed in lateral.h). Longitudinal, gas and every other gate look at
 * controls_allowed alone.
 *
 * The flag is opt-in three times over:
 *   1. it needs ALT_EXP_ENABLE_MADS in the alternative experience the host pushes;
 *   2. mads_update_control_state() gates the write on system_enabled;
 *   3. set_hooks_copy() (safety.h) refuses the bits outside the Ford and the Raven's internal panda, and
 *      clears the whole state on every safety mode change, also the drop to SILENT on a lost heartbeat.
 *
 * DELIBERATE DEVIATIONS FROM SUNNYPILOT/BLUEPILOT
 *   - Both non-openpilot ENGAGE sources are gone (the MADS button and the ACC main RISING edge). The one
 *     engage source is the rising edge of controls_allowed, plus the bounded late brake below. ACC main
 *     FALLING and the steering override stay: those are DISENGAGE sources.
 *   - ADDED: openpilot losing controls for any reason OTHER than the brake also ends lateral
 *     (MADS_DISENGAGE_REASON_OP_DISENGAGE), else a CANCEL press would leave lateral permitted.
 *   - mads_state_update() runs once per received message (rx_hook_copy), not once per relay-checked TX
 *     message, so its edge detection is deterministic.
 *   - A failed checksum, counter, quality flag or a lagging message ends lateral too.
 *   - The 1 Hz watchdog can only REVOKE: heartbeat_engaged_mads starts false, so a panda that never hears
 *     "openpilot still wants lateral" (USB 0xf3 param2) revokes after 3 ticks.
 *
 * All state is in SafetyState, so the dual computation runs and compares it like every other state.
 */

#ifndef SAFETY_PNW_MADS_DECLARATIONS_H
#define SAFETY_PNW_MADS_DECLARATIONS_H

#include <stdbool.h>
#include <stdint.h>

// disengage reasons, a bit field
#define MADS_DISENGAGE_REASON_NONE 0U
#define MADS_DISENGAGE_REASON_BRAKE 1U
#define MADS_DISENGAGE_REASON_LAG 2U  // car messages that lag, are invalid or do not agree
#define MADS_DISENGAGE_REASON_ACC_MAIN_OFF 8U
#define MADS_DISENGAGE_REASON_OP_DISENGAGE 16U
#define MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH 32U
#define MADS_DISENGAGE_REASON_STEERING_DISENGAGE 64U

// alternative experience bits
#define ALT_EXP_ENABLE_MADS 1024U
#define ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE 2048U
#define ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE 4096U

// madsbrakerace2pnw: how long after an OP_DISENGAGE revoke a brake may still RE-LATCH lateral.
//
// On the Ford the PCM drops cruise on light pedal travel, before BpedDrvAppl reports the brake, so
// controls_allowed falls while the brake still reads released. MEASURED FROM THE DRIVER'S OWN LOGS
// 2026-09-06 (cruiseState.enabled falling edge -> carState.brakePressed): 321 ms and 361 ms. 600 ms is
// ~1.7x the worst case.
//
// THE COST OF THIS BOUND IS THE CANCEL BRIDGE: within it, a CANCEL press followed by a brake re-latches
// lateral, because at the panda the two are the same event. See MADS2PNW.md.
//
// A TIME bound, not a count: mads_state_update() runs once per received message.
#define MADS_BRAKE_RELATCH_US 600000U

typedef struct {
  uint32_t active_reason;    // the reason that actually ended lateral
  uint32_t pending_reasons;  // every reason seen since lateral was last allowed
} MADSDisengageState;

typedef struct {
  bool current;
  bool previous;
} MADSBinaryState;

typedef struct {
  MADSBinaryState acc_main;
  MADSBinaryState op_controls_allowed;
  MADSBinaryState braking;
  MADSBinaryState steering_disengage;

  MADSDisengageState current_disengage;

  // madsbrakerace2pnw: time of the last OP_DISENGAGE revoke. The flag is needed: 0 is a valid timestamp
  uint32_t op_disengage_ts;
  bool op_disengage_pending;

  bool system_enabled;
  bool disengage_lateral_on_brake;
  bool pause_lateral_on_brake;
  bool controls_requested_lateral;
} MADSState;

#endif  // SAFETY_PNW_MADS_DECLARATIONS_H
