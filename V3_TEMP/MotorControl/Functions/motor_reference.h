#ifndef MOTOR_REFERENCE_H
#define MOTOR_REFERENCE_H

#include "motor_types.h"

/* Reference generation only. Speeds in IfCommand are mechanical rad/s;
 * HSO speeds and control angles are electrical rad/s and rad. */
float MotorReference_RevupGoal(const MotorCommand_t *command, float ceiling_rad_s);
IfRamp_t MotorReference_RevupRamp(const MotorStartupConfig_t *startup, const MotorCommand_t *command,
                                  int direction, uint8_t pole_pairs);
float MotorReference_AlignmentId(float target_a, float elapsed_s, float ramp_s);
/* Updates the caller-owned filtered current and returns absolute alpha/beta errors in A. */
AlphaBeta_t MotorReference_AlignmentError(AlphaBeta_t *filtered, PhaseCurrent_t current,
                                          float target_a, float dt_s);
float MotorReference_SeedAngle(const MotorFeedback_t *frame, float omega_e, uint32_t tick_hz);
float MotorReference_AngleAt(const ElectricalReference_t *rotor, uint32_t timestamp, float seconds_per_tick);
ControlReference_t MotorReference_FromObserver(const ElectricalReference_t *estimate, DQ_t target, uint32_t sequence);
/* Import a qualified startup and match the voltage of the running FOC. */
bool MotorReference_ImportStartup(Foc_t *foc,const MotorConfig_t *motor,
                                  const StartupHandover_t *entry,const ElectricalReference_t *estimate,float seconds_per_tick,
                                  bool preserve_current, bool match_voltage, ControlReference_t *reference);
/* Interpolate electrical rad/s for an accepted blend fraction in [0,1]. */
float MotorReference_BlendSpeed(float if_omega_e, float hso_omega_e, float fraction);
/* Updates elapsed fraction. On successful calculation, out holds the blended
 * angle, angular speed and equivalent D/Q currents at the frame's current tick. */
bool MotorReference_Blend(const MotorFeedback_t *frame, const ElectricalReference_t *estimate, uint8_t pole_pairs,
                         uint32_t tick_hz, float dt_s, float duration_s,
                         float *fraction, ControlReference_t *out);
/* One release step towards target; returns true when the target is reached exactly. */
bool MotorReference_ReleaseId(float *id_a, float target_a, float rate_a_s, float dt_s);
/* Consume the published plan at a current sample. dt_s is required only when
 * advancing I/f; field and ramp age belong exclusively to the fast task. */
ControlReference_t MotorReference_ForFrame(const ControlPlan_t *plan, uint32_t tick, uint32_t sequence,
                                           uint8_t pole_pairs, float dt_s, IfCommand_t *field, float *ramp_age_s);
#endif
