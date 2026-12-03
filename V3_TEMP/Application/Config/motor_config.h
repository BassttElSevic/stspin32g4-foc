#ifndef PROJECT_MOTOR_CONFIG_H
#define PROJECT_MOTOR_CONFIG_H
#ifdef MOTOR_3508
#include "motor_3508_config.h"
#else
#define MOTOR_NAME "T-Motor MN501-S KV240"
#define MOTOR_POLE_PAIRS 14u
#define MOTOR_ROTOR_DIRECTION 1
/* Static identification on this square board, MN501-S KV240; phase model. */
#define MOTOR_NOMINAL_PHASE_R_OHM 0.04669f
#define MOTOR_NOMINAL_LD_H 25.12e-6f
#define MOTOR_NOMINAL_LQ_H 22.03e-6f
#define MOTOR_PHASE_FLUX_WB 0.00164f
#endif
/* Phase-peak amperes. The phase trip has headroom above the regulated limit. */
#if defined(BOARD_R010)
/* Commissioning limits. The zero-offset calibration checks the measured
 * headroom of each phase against the trip threshold before enabling PWM. */
#define MOTOR_CURRENT_LIMIT_A 4.0f
#define MOTOR_PHASE_CURRENT_TRIP_A 6.0f
#else
#if defined(BOARD_24V) && !defined(SWD_BENCH) && !defined(ROTATING_HFI)
#define MOTOR_CURRENT_LIMIT_A 30.0f
#else
#define MOTOR_CURRENT_LIMIT_A 9.10f
#endif
#ifdef ROTATING_HFI
#define MOTOR_PHASE_CURRENT_TRIP_A 20.0f
#else
#define MOTOR_PHASE_CURRENT_TRIP_A 40.0f
#endif
#endif
#ifndef MOTOR_3508
#ifdef HFI_FW_TRIAL
#include "hfi_trial_config.h"
#define MOTOR_MAX_SPEED_RPM FW_TRIAL_MAX_RPM
#else
#define MOTOR_MAX_SPEED_RPM 650.0f
#endif
/* RUN estimate tracking and direction change. Startup uses startup_config.h. */
#define OBSERVER_FLUX_TOLERANCE 0.55f
#define OBSERVER_DELTA_RPM 25.0f
#define OBSERVER_DELTA_RATIO 0.15f
#endif
#define MOTOR_SPEED_LIMIT_RAD_S (MOTOR_MAX_SPEED_RPM*0.10471975512f)
#endif
