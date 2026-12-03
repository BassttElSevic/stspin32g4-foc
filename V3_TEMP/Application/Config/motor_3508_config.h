#ifndef PROJECT_MOTOR_3508_CONFIG_H
#define PROJECT_MOTOR_3508_CONFIG_H

#define MOTOR_NAME "RoboMaster M3508 P19"

/* DJI RoboMaster M3508 P19 motor manual: per-phase Rs 0.194 ohm,
 * inductance 0.097 mH, seven pole pairs, 3591:187 reduction. Equal
 * Ld and Lq are initial estimates for loop design. Replace them
 * independently with the incremental inductances measured on this motor.
 * Values here apply at the motor shaft upstream of the P19 gearbox. */
#define MOTOR_POLE_PAIRS           7u
#define MOTOR_GEAR_RATIO           (3591.0f/187.0f)
#define MOTOR_NOMINAL_PHASE_R_OHM  0.194f
#define MOTOR_NOMINAL_LD_H         97.0e-6f
#define MOTOR_NOMINAL_LQ_H         97.0e-6f
/* Peak phase flux linkage (Wb), using electrical angular speed in rad/s. */
#define MOTOR_PHASE_FLUX_WB        0.0f

/* Operating envelope and observer acceptance settings for this bench.
 * Zero values mark unconfigured fields. The current ceiling and hardware
 * trip threshold come from the selected board/shunt profile. */
#define MOTOR_ROTOR_DIRECTION      1
#define MOTOR_MAX_SPEED_RPM        0.0f
#define OBSERVER_FLUX_TOLERANCE    0.0f
#define OBSERVER_DELTA_RPM         0.0f
#define OBSERVER_DELTA_RATIO       0.0f

/* ADC commissioning samples with the bridge off. The separate current
 * sweep uses a fixed electrical angle and does not run the HSO. Enable
 * the motion build only after populating and checking the model above. */
#define MOTOR_3508_DRIVE_CONFIGURED 0
#if !defined(COMMISSION_ADC) && !defined(CURRENT_SWEEP) && !defined(SIX_STEP_JOG) && !MOTOR_3508_DRIVE_CONFIGURED
#error "Enter the M3508 model and limits in motor_3508_config.h first; use COMMISSION_ADC=1 for bridge-off sampling"
#endif

#endif
