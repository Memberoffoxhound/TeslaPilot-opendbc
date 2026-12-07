// Ported from sunnypilot, see LICENSE.sunnypilot.
// State lives in the safety copy so the redundant copies stay in sync.
#pragma once

#include "opendbc/safety/declarations.h"

static EdgeTransition m_get_edge_transition(bool current, bool last) {
  EdgeTransition state;
  if (current && !last) {
    state = MADS_EDGE_RISING;
  } else if (!current && last) {
    state = MADS_EDGE_FALLING;
  } else {
    state = MADS_EDGE_NO_CHANGE;
  }
  return state;
}

void mads_state_init(void) {
  safety.mads = (MADSState){
    .mads_button = {.current = MADS_BUTTON_UNAVAILABLE, .last = MADS_BUTTON_UNAVAILABLE, .transition = MADS_EDGE_NO_CHANGE},
  };
  safety.mads_button_press = MADS_BUTTON_UNAVAILABLE;
  safety.controls_allowed_lateral = false;
}

void mads_exit_controls(DisengageReason reason) {
  // with MADS on, track every reason as pending, only the one that disengaged is active
  if (safety_setup.mads_system_enabled) {
    safety.mads.pending_reasons |= (int)reason;
  }
  if (safety.controls_allowed_lateral) {
    safety.mads.active_reason = (int)reason;
    safety.mads.controls_requested_lateral = false;
    safety.controls_allowed_lateral = false;
  }
}

static void m_update_button_state(ButtonStateTracking *button_state) {
  if (button_state->current != MADS_BUTTON_UNAVAILABLE) {
    button_state->transition = m_get_edge_transition(button_state->current == MADS_BUTTON_PRESSED, button_state->last == MADS_BUTTON_PRESSED);
    button_state->last = button_state->current;
  }
}

static void m_update_binary_state(BinaryStateTracking *state) {
  state->transition = m_get_edge_transition(state->current, state->previous);
  state->previous = state->current;
}

static void m_update_control_state(void) {
  MADSState *m = &safety.mads;
  bool allowed = true;

  // requests come from main cruise, the MADS button, or openpilot engaging
  if ((m->acc_main.transition == MADS_EDGE_RISING) ||
      (m->mads_button.transition == MADS_EDGE_RISING) ||
      (m->op_controls_allowed.transition == MADS_EDGE_RISING)) {
    m->controls_requested_lateral = true;
  }

  // hard exits, nothing else is processed this cycle
  if (m->acc_main.transition == MADS_EDGE_FALLING) {
    mads_exit_controls(MADS_DISENGAGE_REASON_ACC_MAIN_OFF);
    allowed = false;
  }

  if (m->mads_steering_disengage.transition == MADS_EDGE_RISING) {
    mads_exit_controls(MADS_DISENGAGE_REASON_STEERING_DISENGAGE);
    allowed = false;
  }

  const bool disengage_on_brake = safety_setup.mads_disengage_lateral_on_brake || safety_setup.mads_force_disengage_on_brake;
  const bool pause_on_brake = safety_setup.mads_pause_lateral_on_brake && !safety_setup.mads_force_disengage_on_brake;

  if (disengage_on_brake && (m->braking.transition == MADS_EDGE_RISING)) {
    mads_exit_controls(MADS_DISENGAGE_REASON_BRAKE);
    allowed = false;
  }

  // pause on brake, resume on release if brake was the only reason
  if (allowed && pause_on_brake) {
    if (m->braking.transition == MADS_EDGE_RISING) {
      mads_exit_controls(MADS_DISENGAGE_REASON_BRAKE);
      allowed = false;
    } else if ((m->braking.transition == MADS_EDGE_FALLING) &&
               (m->active_reason == (int)MADS_DISENGAGE_REASON_BRAKE) &&
               (m->pending_reasons == (int)MADS_DISENGAGE_REASON_BRAKE)) {
      m->controls_requested_lateral = true;
    } else if (m->braking.current) {
      allowed = false;
    } else {
    }
  }

  // only ever set when MADS is on
  if (allowed && safety_setup.mads_system_enabled && m->controls_requested_lateral && !safety.controls_allowed_lateral) {
    m->controls_requested_lateral = false;
    safety.controls_allowed_lateral = true;
    m->active_reason = (int)MADS_DISENGAGE_REASON_NONE;
    m->pending_reasons = (int)MADS_DISENGAGE_REASON_NONE;
  }
}

void mads_heartbeat_engaged_check(void) {
  if (safety.controls_allowed_lateral && !safety.heartbeat_engaged_mads) {
    safety.heartbeat_engaged_mads_mismatches += 1U;
    if (safety.heartbeat_engaged_mads_mismatches >= 3U) {
      mads_exit_controls(MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH);
    }
  } else {
    safety.heartbeat_engaged_mads_mismatches = 0U;
  }
}

void mads_set_alternative_experience(int mode) {
  safety_setup.mads_system_enabled = (mode & ALT_EXP_ENABLE_MADS) != 0;
  safety_setup.mads_disengage_lateral_on_brake = (mode & ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE) != 0;
  safety_setup.mads_pause_lateral_on_brake = (mode & ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE) != 0;
  mads_state_init();
}

void mads_state_update(bool op_vehicle_moving, bool op_acc_main, bool op_allowed, bool is_braking, bool steering_disengage) {
  MADSState *m = &safety.mads;
  m->is_vehicle_moving = op_vehicle_moving;
  m->acc_main.current = op_acc_main;
  m->op_controls_allowed.current = op_allowed;
  m->mads_button.current = safety.mads_button_press;
  m->braking.current = is_braking;
  m->mads_steering_disengage.current = steering_disengage;

  m_update_binary_state(&m->acc_main);
  m_update_binary_state(&m->op_controls_allowed);
  m_update_binary_state(&m->braking);
  m_update_binary_state(&m->mads_steering_disengage);
  m_update_button_state(&m->mads_button);

  m_update_control_state();
}
