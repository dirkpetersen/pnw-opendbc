#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>

#define SAFETY_SET(field, val) \
  do { \
    (safety_a.state.field) = (val); \
    (safety_b.state.field) = (safety_a.state.field); \
  } while (false)

// TODO: time should just be passed into the hooks we expose
uint32_t timer_cnt = 0;
uint32_t timer_step = 0;
uint32_t microsecond_timer_get(void);
uint32_t microsecond_timer_get(void) {
  timer_cnt += timer_step;
  return timer_cnt;
}

#include "opendbc/safety/can.h"
#include "opendbc/safety/safety.h"
#include "opendbc/safety/ignition.h"

bool safety_config_valid() {
  if (safety_setup.current_safety_config.rx_checks_len <= 0) {
    printf("missing RX checks\n");
    return false;
  }

  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    const RxStatus status = safety.rx_status[i];
    bool valid = status.msg_seen && !status.lagging && status.valid_checksum && (status.wrong_counters < MAX_WRONG_COUNTERS) && status.valid_quality_flag;
    if (!valid) {
      // printf("i %d seen %d lagging %d valid checksum %d wrong counters %d valid quality flag %d\n", i, status.msg_seen, status.lagging, status.valid_checksum, status.wrong_counters, status.valid_quality_flag);
      return false;
    }
  }
  return true;
}

int get_rx_checks_len(void) {
  return safety_setup.current_safety_config.rx_checks_len;
}

// all RX checks valid, check stale last received age us ago
void set_rx_checks_received(int stale, uint32_t age) {
  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    SAFETY_SET(rx_status[i].msg_seen, true);
    SAFETY_SET(rx_status[i].valid_checksum, true);
    SAFETY_SET(rx_status[i].valid_quality_flag, true);
    SAFETY_SET(rx_status[i].wrong_counters, 0);
    SAFETY_SET(rx_status[i].last_timestamp, (i == stale) ? (timer_cnt - age) : timer_cnt);
  }
}

void set_controls_allowed(bool c){
  SAFETY_SET(controls_allowed, c);
}

void set_alternative_experience(int mode){
  safety_alternative_experience(mode);
}

void set_relay_malfunction(bool c){
  SAFETY_SET(relay_malfunction, c);
}

bool get_controls_allowed(void){
  return safety.controls_allowed;
}

bool get_ignition_can(void){
  return ignition_can;
}

bool get_relay_malfunction(void){
  return safety.relay_malfunction;
}

bool get_gas_pressed_prev(void){
  return safety.gas_pressed_prev;
}

void set_gas_pressed_prev(bool c){
  SAFETY_SET(gas_pressed_prev, c);
}

bool get_brake_pressed_prev(void){
  return safety.brake_pressed_prev;
}

bool get_regen_braking_prev(void){
  return safety.regen_braking_prev;
}

bool get_steering_disengage_prev(void){
  return safety.steering_disengage_prev;
}

bool get_cruise_engaged_prev(void){
  return safety.cruise_engaged_prev;
}

void set_cruise_engaged_prev(bool engaged){
  SAFETY_SET(cruise_engaged_prev, engaged);
}

bool get_vehicle_moving(void){
  return safety.vehicle_moving;
}

bool get_acc_main_on(void){
  return safety.acc_main_on;
}

float get_vehicle_speed_min(void){
  return safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR;
}

float get_vehicle_speed_max(void){
  return safety.vehicle_speed.max / VEHICLE_SPEED_FACTOR;
}

int get_current_safety_mode(void){
  return safety_setup.current_safety_mode;
}

int get_current_safety_param(void){
  return safety_setup.current_safety_param;
}

void set_timer(uint32_t t){
  timer_cnt = t;
}

void set_timer_step(uint32_t s){
  timer_step = s;
}

void set_torque_meas(int min, int max){
  SAFETY_SET(torque_meas.min, min);
  SAFETY_SET(torque_meas.max, max);
}

int get_torque_meas_min(void){
  return safety.torque_meas.min;
}

int get_torque_meas_max(void){
  return safety.torque_meas.max;
}

void set_torque_driver(int min, int max){
  SAFETY_SET(torque_driver.min, min);
  SAFETY_SET(torque_driver.max, max);
}

int get_torque_driver_min(void){
  return safety.torque_driver.min;
}

int get_torque_driver_max(void){
  return safety.torque_driver.max;
}

void set_rt_torque_last(int t){
  SAFETY_SET(rt_torque_last, t);
}

void set_desired_torque_last(int t){
  SAFETY_SET(desired_torque_last, t);
}

void set_desired_angle_last(int t){
  SAFETY_SET(desired_angle_last, t);
}

void set_angle_meas(int min, int max){
  SAFETY_SET(angle_meas.min, min);
  SAFETY_SET(angle_meas.max, max);
}

int get_angle_meas_min(void){
  return safety.angle_meas.min;
}

int get_angle_meas_max(void){
  return safety.angle_meas.max;
}

void set_desired_curvature_last(int t){
  SAFETY_SET(curvature_state.desired_last, t);
}

int get_desired_curvature_last(void){
  return safety.curvature_state.desired_last;
}

void set_curvature_meas(int min, int max){
  SAFETY_SET(curvature_state.meas.min, min);
  SAFETY_SET(curvature_state.meas.max, max);
}

int get_curvature_meas_min(void){
  return safety.curvature_state.meas.min;
}

int get_curvature_meas_max(void){
  return safety.curvature_state.meas.max;
}

// mads2pnw: heartbeat_engaged_mads itself is only written by safety_heartbeat, as in the firmware
bool get_controls_allowed_lateral(void){
  return safety.controls_allowed_lateral;
}

void set_controls_allowed_lateral(bool c){
  SAFETY_SET(controls_allowed_lateral, c);
}

uint32_t get_heartbeat_engaged_mads_mismatches(void){
  return safety.heartbeat_engaged_mads_mismatches;
}

int get_mads_disengage_reason(void){
  return (int)safety.mads.current_disengage.active_reason;
}

bool get_mads_system_enabled(void){
  return safety.mads.system_enabled;
}

// the bits openpilot sends over USB 0xdf, the next set_safety_hooks applies them
void set_mads_params(bool enable_mads, bool disengage_lateral_on_brake, bool pause_lateral_on_brake){
  int alt_exp = 0;
  if (enable_mads) {
    alt_exp |= ALT_EXP_ENABLE_MADS;
    if (disengage_lateral_on_brake) {
      alt_exp |= ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE;
    } else if (pause_lateral_on_brake) {
      alt_exp |= ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE;
    }
  }
  safety_alternative_experience(alt_exp);
}

// TEST HARNESS ONLY: MADS on in any safety mode, to cover the torque steering checks in lateral.h
void mads_force_system_state(bool enabled){
  current_copy = &safety_b;
  mads_init(enabled ? ALT_EXP_ENABLE_MADS : 0U);
  current_copy = &safety_a;
  mads_init(enabled ? ALT_EXP_ENABLE_MADS : 0U);
}

static void set_acc_main_on_copy(bool c){
  safety.acc_main_on = c;
  mads_state_update(c, safety.controls_allowed, safety.brake_pressed || safety.regen_braking, safety.steering_disengage);
}

void set_acc_main_on(bool c){
  current_copy = &safety_b;
  set_acc_main_on_copy(c);
  current_copy = &safety_a;
  set_acc_main_on_copy(c);
}

// ***** car specific helpers *****

void set_honda_alt_brake_msg(bool c){
  safety_a.setup.honda_alt_brake_msg = c;
  safety_b.setup.honda_alt_brake_msg = c;
}

void set_honda_fwd_brake(bool c){
  SAFETY_SET(honda_fwd_brake, c);
}

bool get_honda_fwd_brake(void){
  return safety.honda_fwd_brake;
}

void init_tests(void){
  SAFETY_SET(safety_mode_cnt, 2U);  // avoid ignoring relay_malfunction logic
  safety_alternative_experience(0);
  mads_force_system_state(false);
  SAFETY_SET(heartbeat_engaged_mads_mismatches, 0U);
  set_timer(0);
  timer_step = 0;
  SAFETY_SET(ts_steer_req_mismatch_last, 0);
  SAFETY_SET(valid_steer_req_count, 0);
  SAFETY_SET(invalid_steer_req_count, 0);

  // assumes autopark on safety mode init to avoid a fault. get rid of that for testing
  SAFETY_SET(tesla_autopark, false);

  ignition_can_reset();
}
