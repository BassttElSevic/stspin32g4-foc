#include "motor_reference.h"
#include <math.h>

float MotorReference_RevupGoal(const MotorCommand_t *command, float ceiling_rad_s)
{
    if (command->mode == MOTOR_SPEED) return fminf(ceiling_rad_s, fabsf(command->speed_rad_s));
    return command->iq_a == 0.0f ? 0.0f : ceiling_rad_s;
}

IfRamp_t MotorReference_RevupRamp(const MotorStartupConfig_t *c, const MotorCommand_t *command,
                                  int direction, uint8_t pole_pairs)
{
    float torque = c->revup_iq_a;
    if (command->mode == MOTOR_CURRENT) torque = fminf(torque, fabsf(command->iq_a));
    return (IfRamp_t){
        .speed_target_rad_s = direction * MotorReference_RevupGoal(command, c->revup_ceiling_rad_s),
        .acceleration_rad_s2 = c->revup_ceiling_rad_s / c->revup_speed_s,
        .ramp_s = c->revup_current_s, .alignment_a = c->alignment_current_a,
        .drive_d_a = c->revup_id_a, .drive_q_a = direction * torque, .pole_pairs = pole_pairs
    };
}

float MotorReference_AlignmentId(float target_a, float elapsed_s, float ramp_s)
{
    return target_a * Math_Clamp(elapsed_s / ramp_s, 0.0f, 1.0f);
}

AlphaBeta_t MotorReference_AlignmentError(AlphaBeta_t *filtered, PhaseCurrent_t current,
                                          float target_a, float dt_s)
{
    const AlphaBeta_t ab = Math_Clarke(current);
    const float weight = dt_s / (0.001f + dt_s);
    filtered->alpha += weight * (ab.alpha - filtered->alpha);
    filtered->beta += weight * (ab.beta - filtered->beta);
    return (AlphaBeta_t){fabsf(filtered->alpha - target_a), fabsf(filtered->beta)};
}

float MotorReference_SeedAngle(const MotorFeedback_t *frame, float omega_e, uint32_t tick_hz)
{
    const float age = (int32_t)(frame->current_tick - frame->terminal.voltage_tick) / (float)tick_hz;
    return frame->field.angle_rad - omega_e * age;
}

float MotorReference_AngleAt(const ElectricalReference_t *rotor, uint32_t timestamp, float seconds_per_tick)
{
    return rotor->theta_e + rotor->omega_e * (int32_t)(timestamp - rotor->tick) * seconds_per_tick;
}

ControlReference_t MotorReference_FromObserver(const ElectricalReference_t *estimate, DQ_t target, uint32_t sequence)
{
    return (ControlReference_t){
        .rotor = {.theta_e = estimate->theta_e, .omega_e = estimate->omega_e,
                  .tick = estimate->tick, .sequence = sequence, .valid = estimate->valid},
        .reference_a = target, .tracking = true
    };
}

bool MotorReference_ImportStartup(Foc_t *foc,const MotorConfig_t *motor,
                                  const StartupHandover_t *entry,const ElectricalReference_t *estimate,float seconds_per_tick,
                                  bool preserve_current, bool match_voltage, ControlReference_t *reference)
{
    ControlReference_t next=MotorReference_FromObserver(estimate,(DQ_t){0},entry->source_sequence);
    const float theta_sample=MotorReference_AngleAt(&next.rotor,entry->current_tick,seconds_per_tick);
    const float theta_latch=MotorReference_AngleAt(&next.rotor,entry->voltage_latch_tick,seconds_per_tick);
    next.reference_a=entry->reference_a;
    if(preserve_current){
        float sn,cs;
        if(!Math_FastSinCos(theta_sample-entry->startup_angle_rad,&sn,&cs))return false;
        next.reference_a=Math_Park((AlphaBeta_t){entry->reference_a.d,entry->reference_a.q},sn,cs);
    }
    if(!match_voltage){*reference=next;return true;}
    float si,ci,sv,cv;
    if(!Math_FastSinCos(theta_sample,&si,&ci) || !Math_FastSinCos(theta_latch,&sv,&cv))return false;
    const DQ_t measured=Math_Park(Math_Clarke(entry->current_a),si,ci);
    const DQ_t applied=Math_Park(entry->fundamental_v,sv,cv);
    FOC_MatchVoltage(foc,applied,measured,next.reference_a,next.rotor.omega_e,
                     motor->ld_h,motor->lq_h,motor->flux_linkage_wb);
    *reference=next;
    return true;
}

static float blend_weight(float t)
{
    return t * t * (3.0f - 2.0f * t);
}

float MotorReference_BlendSpeed(float if_omega_e, float hso_omega_e, float fraction)
{
    return if_omega_e + blend_weight(fraction) * (hso_omega_e - if_omega_e);
}

bool MotorReference_Blend(const MotorFeedback_t *frame, const ElectricalReference_t *estimate, uint8_t pole_pairs,
                         uint32_t tick_hz, float dt_s, float duration_s,
                         float *fraction, ControlReference_t *out)
{
    *fraction = fminf(1.0f, *fraction + dt_s / duration_s);
    const float t = *fraction;
    const float weight = blend_weight(t);
    const float field_omega = frame->field.speed_rad_s * pole_pairs;
    const float age = (uint32_t)(frame->current_tick - estimate->tick) / (float)tick_hz;
    const float delta = Math_SignedArc(estimate->theta_e + estimate->omega_e * age - frame->field.angle_rad);
    const float correction = weight * delta;
    float sn, cs;
    if (!Math_FastSinCos(correction, &sn, &cs)) return false;
    /* Rotate the reference in the opposite frame so the winding-current vector is continuous. */
    DQ_t target = Math_Park((AlphaBeta_t){frame->field.current_a.d, frame->field.current_a.q}, sn, cs);
    *out = (ControlReference_t){
        .rotor = {.theta_e = Math_WrapRadians(frame->field.angle_rad + correction),
                  .omega_e = field_omega + weight * (estimate->omega_e - field_omega)
                             + 6.0f * t * (1.0f - t) * delta / duration_s,
                  .tick = frame->current_tick, .sequence = frame->sequence, .valid = true},
        .reference_a = target, .tracking = true
    };
    return true;
}

bool MotorReference_ReleaseId(float *id_a, float target_a, float rate_a_s, float dt_s)
{
    const float step = rate_a_s * dt_s;
    if (fabsf(target_a - *id_a) > step) {
        *id_a = Math_SlewStep(*id_a, target_a, step);
        return false;
    }
    *id_a = target_a;
    return true;
}

ControlReference_t MotorReference_ForFrame(const ControlPlan_t *plan, uint32_t tick, uint32_t sequence,
                                           uint8_t pole_pairs, float dt_s, IfCommand_t *field, float *ramp_age_s)
{
    if (plan->reference_source == REF_ALIGNMENT) {
        *field = (IfCommand_t){0};
        *ramp_age_s = 0.0f;
        return (ControlReference_t){.rotor = {.tick = tick, .sequence = sequence, .valid = true},
                                    .reference_a = {plan->alignment_id_a, 0}};
    }
    if (plan->advance_if) {
        *ramp_age_s = fminf(*ramp_age_s + dt_s, plan->imposed_field.ramp_s);
        IfField_Step(field, &plan->imposed_field, true, dt_s, *ramp_age_s);
    }
    if (plan->reference_source == REF_CURRENT_FREQUENCY) {
        return (ControlReference_t){.rotor = {.theta_e = field->angle_rad, .omega_e = field->speed_rad_s * pole_pairs,
                                              .tick = tick, .sequence = sequence, .valid = true},
                                    .reference_a = field->current_a};
    }
    return plan->reference;
}
