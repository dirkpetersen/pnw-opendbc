/**
 * mads2pnw -- see mads_declarations.h for the rationale, the opt-in chain and the deliberate deviations
 * from the sunnypilot/bluepilot source.
 *
 * Original: Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other
 * contributors. Licensed under the MIT License; see sunnypilot's LICENSE.md.
 */

#ifndef SAFETY_PNW_MADS_H
#define SAFETY_PNW_MADS_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/helpers.h"
#include "opendbc/safety/lateral.h"

static bool mads_rising(const MADSBinaryState state) {
  return state.current && !state.previous;
}

static bool mads_falling(const MADSBinaryState state) {
  return !state.current && state.previous;
}

static void mads_exit_controls(uint32_t reason) {
  // with MADS off nothing in this file changes the state
  if (safety.mads.system_enabled) {
    // always track this as a pending reason, any reason but OP_DISENGAGE also refuses the late-brake re-latch below
    safety.mads.current_disengage.pending_reasons |= reason;
  }

  // also a request that waits for the brake release (pause mode)
  safety.mads.controls_requested_lateral = false;

  if (safety.controls_allowed_lateral) {
    safety.mads.current_disengage.active_reason = reason;
    safety.controls_allowed_lateral = false;
  }
}

static void mads_update_control_state(void) {
  bool allowed = true;
  const bool brake_rising = mads_rising(safety.mads.braking);

  // the ONE engage source: openpilot itself becoming engaged
  if (mads_rising(safety.mads.op_controls_allowed)) {
    safety.mads.controls_requested_lateral = true;
    // madsheartbeat2pnw: a new engagement starts with a new count, as enter_controls() does. A late brake and the release of the brake do not
    safety.heartbeat_engaged_mads_mismatches = 0U;
  }

  // primary blockers: no further control processing on this cycle
  if (mads_falling(safety.mads.acc_main)) {
    mads_exit_controls(MADS_DISENGAGE_REASON_ACC_MAIN_OFF);
    allowed = false;
  }

  if (mads_rising(safety.mads.steering_disengage)) {
    mads_exit_controls(MADS_DISENGAGE_REASON_STEERING_DISENGAGE);
    allowed = false;
  }

  if (safety.mads.disengage_lateral_on_brake && brake_rising) {
    mads_exit_controls(MADS_DISENGAGE_REASON_BRAKE);
    allowed = false;
  }

  // pnw addition: openpilot losing controls for any reason other than the brake ends lateral too, right now
  if (mads_falling(safety.mads.op_controls_allowed) && !safety.mads.braking.current) {
    mads_exit_controls(MADS_DISENGAGE_REASON_OP_DISENGAGE);
    safety.mads.op_disengage_ts = safety_ts;
    safety.mads.op_disengage_pending = true;
    allowed = false;
  }

  // madsbrakerace2pnw: THE LATE BRAKE. A real brake rising edge within MADS_BRAKE_RELATCH_US of the revoke
  // above restores lateral. A CANCEL press without a brake can never do it, and neither can a brake while any
  // other reason stands: pending_reasons, not only active_reason, because the latch is already down here and a
  // second reason then only reaches pending_reasons. openpilot's own window must stay strictly shorter
  // (mads_pnw.MADS_BRAKE_GRACE_FRAMES).
  if (safety.mads.op_disengage_pending) {
    if (safety_get_ts_elapsed(safety_ts, safety.mads.op_disengage_ts) > MADS_BRAKE_RELATCH_US) {
      safety.mads.op_disengage_pending = false;
    } else if (brake_rising &&
               (safety.mads.current_disengage.active_reason == MADS_DISENGAGE_REASON_OP_DISENGAGE) &&
               (safety.mads.current_disengage.pending_reasons == MADS_DISENGAGE_REASON_OP_DISENGAGE)) {
      // it was the brake: pause mode restores lateral at its release
      safety.mads.current_disengage.active_reason = MADS_DISENGAGE_REASON_BRAKE;
      safety.mads.current_disengage.pending_reasons = MADS_DISENGAGE_REASON_BRAKE;
      safety.mads.controls_requested_lateral = true;
      safety.mads.op_disengage_pending = false;
    } else {
      // keep waiting for the brake
    }
  }

  // brake mode "pause": the brake blocks lateral, its release restores it if the brake was the only reason
  if (allowed && safety.mads.pause_lateral_on_brake) {
    if (brake_rising) {
      mads_exit_controls(MADS_DISENGAGE_REASON_BRAKE);
      allowed = false;
    } else if (mads_falling(safety.mads.braking) &&
               (safety.mads.current_disengage.active_reason == MADS_DISENGAGE_REASON_BRAKE) &&
               (safety.mads.current_disengage.pending_reasons == MADS_DISENGAGE_REASON_BRAKE)) {
      safety.mads.controls_requested_lateral = true;
    } else if (safety.mads.braking.current) {
      allowed = false;
    } else {
      // no brake
    }
  }

  // only reached with system_enabled (mads_state_update), so with MADS off the flag can never be set
  if (allowed && safety.mads.controls_requested_lateral && !safety.controls_allowed_lateral) {
    safety.mads.controls_requested_lateral = false;
    safety.controls_allowed_lateral = true;
    safety.mads.current_disengage.active_reason = MADS_DISENGAGE_REASON_NONE;
    safety.mads.current_disengage.pending_reasons = MADS_DISENGAGE_REASON_NONE;
  }
}

static void mads_state_update(bool op_acc_main, bool op_allowed, bool is_braking, bool steering_disengage) {
  if (safety.mads.system_enabled) {
    safety.mads.acc_main.current = op_acc_main;
    safety.mads.op_controls_allowed.current = op_allowed;
    safety.mads.braking.current = is_braking;
    safety.mads.steering_disengage.current = steering_disengage;

    mads_update_control_state();

    safety.mads.acc_main.previous = op_acc_main;
    safety.mads.op_controls_allowed.previous = op_allowed;
    safety.mads.braking.previous = is_braking;
    safety.mads.steering_disengage.previous = steering_disengage;
  }
}

// madsheartbeat2pnw: 1 Hz, the mirror of the controls_allowed watchdog. Only ever REVOKES.
static void mads_heartbeat_check(void) {
  // All of these become lateral authority later without a new engagement: a request, the late brake window, and in pause mode a brake
  // that is held. So openpilot must keep madsState.enabled up while the brake pauses lateral.
  const bool waiting = safety.mads.controls_requested_lateral || safety.mads.op_disengage_pending ||
                       (safety.mads.pause_lateral_on_brake &&
                        (safety.mads.current_disengage.active_reason == MADS_DISENGAGE_REASON_BRAKE) &&
                        (safety.mads.current_disengage.pending_reasons == MADS_DISENGAGE_REASON_BRAKE));
  if ((safety.controls_allowed_lateral || waiting) && !safety.heartbeat_engaged_mads) {
    safety.heartbeat_engaged_mads_mismatches += 1U;
    if (safety.heartbeat_engaged_mads_mismatches >= 3U) {
      mads_exit_controls(MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH);
    }
  } else {
    safety.heartbeat_engaged_mads_mismatches = 0U;
  }
}

// alt_exp: the policy bits of the alternative experience, 0 when this safety config may not have MADS
static void mads_init(uint32_t alt_exp) {
  safety.mads = (MADSState){0};
  safety.controls_allowed_lateral = false;
  safety.mads.system_enabled = GET_FLAG(alt_exp, ALT_EXP_ENABLE_MADS);
  safety.mads.disengage_lateral_on_brake = GET_FLAG(alt_exp, ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE);
  // the strict mode wins if both bits are set
  safety.mads.pause_lateral_on_brake = GET_FLAG(alt_exp, ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE) && !safety.mads.disengage_lateral_on_brake;
}

#endif  // SAFETY_PNW_MADS_H
