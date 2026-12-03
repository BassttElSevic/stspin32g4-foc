#ifndef PROJECT_CONTROL_CONFIG_H
#define PROJECT_CONTROL_CONFIG_H
/* SI gains: V/A and V/(A*s). AUTO_RL derives gains from R/L and bandwidth. */
#define CONTROL_CURRENT_PI_AUTO_RL 1
#ifndef CONTROL_CURRENT_BANDWIDTH_HZ
#ifdef MOTOR_3508
/* Initial loop design target in Hz; measure the closed-loop response on the bench. */
#define CONTROL_CURRENT_BANDWIDTH_HZ 300.0f
#else
#define CONTROL_CURRENT_BANDWIDTH_HZ 1000.0f
#endif
#endif
#define CONTROL_CURRENT_KP 0.2f
#define CONTROL_CURRENT_KI 50.0f
/* Absolute software ceiling. FOC limits each frame by measured bus and sampling span. */
#define CONTROL_VOLTAGE_LIMIT_V 15.0f
#define CONTROL_MODULATION_LIMIT 0.95f
/* Control feedback is the HSO SpeedLP output at every operating speed. */
#define CONTROL_HSO_SPEED_LP_HZ 25.0f
#ifndef SPEED_CONTROLLER_TYPE
#define SPEED_CONTROLLER_TYPE SPEED_CTRL_LADRC
#endif
/* 0 preserves the rate-dependent HSO divider, or specify 1/2/4/8 control frames. */
#ifndef CONTROL_HSO_FRAME_STRIDE
#define CONTROL_HSO_FRAME_STRIDE 0u
#endif
/* MN501-S mechanical speeds. Speed feedback is consumed by the 1 kHz task. */
#define CONTROL_SMC_SWITCH_A 0.95f
/* Match the PI's proportional slope around zero error on the ±120 rpm fixture. */
#define CONTROL_SMC_BOUNDARY_RAD_S 40.0f
#define CONTROL_SMC_LEAD_S 0.012f
#define CONTROL_SMC_ACCEL_FILTER_S 0.012f
#define CONTROL_SMC_LOAD_RATE_A_S 3.2f
#define CONTROL_SMC_LOAD_LIMIT_A 0.35f
#define CONTROL_SPEED_KP 0.12f
#define CONTROL_SPEED_KI 0.25f
#define CONTROL_SPEED_KD_S 0.0f
#define CONTROL_SPEED_D_FILTER_S 0.0f
/* SWD LADRC defaults. b0 is a starting estimate of Kt/J. */
#ifdef HFI_FW_TRIAL
#define CONTROL_BENCH_LADRC_BANDWIDTH_HZ 15.0f
#else
#define CONTROL_BENCH_LADRC_BANDWIDTH_HZ 1.25f
#endif
#define CONTROL_BENCH_ESO_BANDWIDTH_HZ 5.0f
#define CONTROL_BENCH_ESO_B0_RAD_S2_PER_A 350.0f
#ifdef HFI_FW_TRIAL
#include "hfi_trial_config.h"
#define CONTROL_HSO_SPEED_RAMP_RPM_S FW_TRIAL_ACCEL_RPM_S
#else
#define CONTROL_HSO_SPEED_RAMP_RPM_S 1000.0f
#endif
/* Peak opposing-torque current below the taper voltage. */
#if defined(BOARD_R010)
#define CONTROL_BRAKE_MAX_A 0.50f
#define CONTROL_BRAKE_TAPER_V 25.0f
#define CONTROL_BRAKE_CUTOFF_V 26.8f
#elif defined(HFI_FW_TRIAL)
#define CONTROL_BRAKE_MAX_A FW_TRIAL_BRAKE_IQ_MAX_A
#define CONTROL_BRAKE_TAPER_V 25.0f
#define CONTROL_BRAKE_CUTOFF_V 26.8f
#elif defined(BOARD_24V) && !defined(SWD_BENCH)
#define CONTROL_BRAKE_MAX_A 10.0f
#define CONTROL_BRAKE_TAPER_V 25.0f
#ifndef CONTROL_BRAKE_CUTOFF_V
#define CONTROL_BRAKE_CUTOFF_V 26.8f
#endif
#else
#define CONTROL_BRAKE_MAX_A 0.50f
#define CONTROL_BRAKE_TAPER_V 24.6f
#ifndef CONTROL_BRAKE_CUTOFF_V
#define CONTROL_BRAKE_CUTOFF_V 25.8f
#endif
#endif
#endif
