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

// MADS: corrupt one rx check, kind 0 checksum, 1 quality flag, 2 counter
void set_rx_check_invalid(int i, int kind) {
  if (kind == 0) {
    SAFETY_SET(rx_status[i].valid_checksum, false);
  } else if (kind == 1) {
    SAFETY_SET(rx_status[i].valid_quality_flag, false);
  } else {
    SAFETY_SET(rx_status[i].wrong_counters, MAX_WRONG_COUNTERS);
  }
}

// MADS: hooks that fail every rx check a mode does not ignore (bad checksum, stuck counter, bad quality)
static safety_hooks bad_frame_hooks;
static const safety_hooks *bad_frame_saved_hooks;

uint32_t bad_frame_checksum(const CANPacket_t *msg) {
  (void)msg;
  return 1U;
}

uint32_t bad_frame_computed_checksum(const CANPacket_t *msg) {
  (void)msg;
  return 0U;
}

uint8_t bad_frame_counter(const CANPacket_t *msg) {
  (void)msg;
  return 0U;
}

bool bad_frame_quality(const CANPacket_t *msg) {
  (void)msg;
  return false;
}

void set_bad_frame_hooks(bool on) {
  if (on) {
    bad_frame_saved_hooks = safety_a.setup.current_hooks;
    bad_frame_hooks = *bad_frame_saved_hooks;
    bad_frame_hooks.get_checksum = bad_frame_checksum;
    bad_frame_hooks.compute_checksum = bad_frame_computed_checksum;
    bad_frame_hooks.get_counter = bad_frame_counter;
    bad_frame_hooks.get_quality_flag_valid = bad_frame_quality;
    safety_a.setup.current_hooks = &bad_frame_hooks;
    safety_b.setup.current_hooks = &bad_frame_hooks;
    // counter 0 is never the expected next one, and wrong counters start saturated
    for (int i = 0; i < safety_a.setup.current_safety_config.rx_checks_len; i++) {
      SAFETY_SET(rx_status[i].last_counter, 0U);
      SAFETY_SET(rx_status[i].wrong_counters, MAX_WRONG_COUNTERS);
    }
  } else {
    safety_a.setup.current_hooks = bad_frame_saved_hooks;
    safety_b.setup.current_hooks = bad_frame_saved_hooks;
  }
}

int get_rx_check_bus(int i) {
  return safety_setup.current_safety_config.rx_checks[i].msg[safety.rx_status[i].index].bus;
}

int get_rx_check_len(int i) {
  return safety_setup.current_safety_config.rx_checks[i].msg[safety.rx_status[i].index].len;
}

// MADS: one tick against a single 2 Hz test rx check last seen age us ago, returns rx_checks_invalid
static const RxCheck test_low_rate_rx_check[] = {
  {.msg = {{0x123, 0, 8, 2U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
};
static const RxCheck test_low_rate_rx_check_exempt[] = {
  {.msg = {{0x123, 0, 8, 2U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
};

bool tick_with_low_rate_rx_check(bool exempt, uint32_t age) {
  const RxCheck *saved = safety_a.setup.current_safety_config.rx_checks;
  int saved_len = safety_a.setup.current_safety_config.rx_checks_len;
  const RxCheck *check = exempt ? test_low_rate_rx_check_exempt : test_low_rate_rx_check;
  safety_a.setup.current_safety_config.rx_checks = check;
  safety_b.setup.current_safety_config.rx_checks = check;
  safety_a.setup.current_safety_config.rx_checks_len = 1;
  safety_b.setup.current_safety_config.rx_checks_len = 1;
  set_rx_checks_received(0, age);
  safety_tick();
  bool invalid = safety_a.state.safety_rx_checks_invalid;
  safety_a.setup.current_safety_config.rx_checks = saved;
  safety_b.setup.current_safety_config.rx_checks = saved;
  safety_a.setup.current_safety_config.rx_checks_len = saved_len;
  safety_b.setup.current_safety_config.rx_checks_len = saved_len;
  return invalid;
}

// MADS: rx check config of the current mode, by index
int get_rx_check_addr(int i) {
  return safety_setup.current_safety_config.rx_checks[i].msg[safety.rx_status[i].index].addr;
}

int get_rx_check_frequency(int i) {
  return safety_setup.current_safety_config.rx_checks[i].msg[safety.rx_status[i].index].frequency;
}

bool get_rx_check_ignore_frequency(int i) {
  return safety_setup.current_safety_config.rx_checks[i].msg[safety.rx_status[i].index].ignore_frequency_check;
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

// MADS, ported from sunnypilot, see LICENSE.sunnypilot
// run on both copies so they stay equal
#define MADS_BOTH(call) \
  do { \
    current_copy = &safety_b; \
    call; \
    current_copy = &safety_a; \
    call; \
  } while (0)

void mads_apply_alternative_experience(int mode){
  MADS_BOTH(mads_set_alternative_experience(mode));
}

void tick_mads_state(bool vm, bool acc_main, bool op_allowed, bool braking, bool steering_disengage){
  MADS_BOTH(mads_state_update(vm, acc_main, op_allowed, braking, steering_disengage));
}

void mads_heartbeat_engaged_check_both(void){
  MADS_BOTH(mads_heartbeat_engaged_check());
}

bool get_controls_allowed_lateral(void){
  return safety.controls_allowed_lateral;
}

bool get_controls_requested_lateral(void){
  return safety.mads.controls_requested_lateral;
}

bool get_enable_mads(void){
  return safety_setup.mads_system_enabled;
}

bool get_disengage_lateral_on_brake(void){
  return safety_setup.mads_disengage_lateral_on_brake;
}

bool get_pause_lateral_on_brake(void){
  return safety_setup.mads_pause_lateral_on_brake;
}

void set_acc_main_on(bool c){
  SAFETY_SET(acc_main_on, c);
}

void set_current_safety_param_sp(uint16_t param){
  safety_param_sp(param);
}

uint16_t get_current_safety_param_sp(void){
  return safety_setup.current_safety_param_sp;
}

void set_mads_button_press(int c){
  SAFETY_SET(mads_button_press, (ButtonState)c);
}

int get_mads_button_press(void){
  return safety.mads_button_press;
}

void set_controls_allowed_lateral(bool c){
  SAFETY_SET(controls_allowed_lateral, c);
}

bool get_mads_force_disengage_on_brake(void){
  return safety_setup.mads_force_disengage_on_brake;
}

bool get_mads_acc_main(void){
  return safety.mads.acc_main.current;
}

int mads_get_current_disengage_reason(void){
  return safety.mads.active_reason;
}

void mads_set_current_disengage_reason(int reason){
  SAFETY_SET(mads.active_reason, reason);
}

void set_controls_requested_lateral(bool c){
  SAFETY_SET(mads.controls_requested_lateral, c);
}

void set_mads_params(bool enable_mads, bool disengage_lateral_on_brake, bool pause_lateral_on_brake){
  int mode = safety_setup.alternative_experience & ~(ALT_EXP_ENABLE_MADS | ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE | ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE);
  if (enable_mads) {
    mode |= ALT_EXP_ENABLE_MADS;
    if (disengage_lateral_on_brake) {
      mode |= ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE;
    } else if (pause_lateral_on_brake) {
      mode |= ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE;
    } else {
    }
  }
  safety_alternative_experience(mode);
}

void set_heartbeat_engaged_mads(bool c){
  safety_heartbeat_mads(c);
}

void set_steering_disengage(bool c){
  SAFETY_SET(steering_disengage, c);
}

uint32_t get_hyundai_acc_main_on_mismatches(void){
  return safety.hyundai_acc_main_on_mismatches;
}

void init_tests(void){
  SAFETY_SET(safety_mode_cnt, 2U);  // avoid ignoring relay_malfunction logic
  safety_alternative_experience(0);
  safety_param_sp(0);
  safety_heartbeat_mads(false);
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
